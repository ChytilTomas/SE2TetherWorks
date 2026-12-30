using System.Collections.Concurrent;
using Keen.Game2.Simulation.GameSystems.Explosions;
using Keen.Game2.Simulation.GameSystems.ProjectileSystems;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.Core.Physics;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Signals;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Physics;
using SE2Core;
using SE2TetherWorks.Looks;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// Shots, rockets and explosions cut a cable. A cable is no entity, so the game's own rays never meet it: the hooks only write down what is fired and what blows up on the server,
/// and the plugin's next tick looks whether a cable was in the way. Nothing is changed for the game: what cuts a cable flies on.
/// </summary>
internal static class Damage
{
    /// <summary>So near to its surface a shot hits a cable, m: the Light one is 18 mm thick, and nobody could hit that.</summary>
    private const double Near = .05;
    private const int Most = 4096;

    private abstract record Event;
    /// <summary>Hits at once, as far as it reaches. From a weapon (where that is now), or from a place.</summary>
    private sealed record Shot(ProjectileDefinition What, Entity? Source, RelativeTransform Offset, WorldTransform From, DEntity Own) : Event;
    /// <summary>What a rocket or a meteor flew in a tick.</summary>
    private sealed record Flight(Vector3D From, Vector3D To) : Event;
    private sealed record Blast(Vector3D At, double Radius, EntityLayerFilter? Cover) : Event;

    private static readonly ConcurrentQueue<Event> Events = new();
    private static volatile bool _listens;      // no cable is out: nothing is written down

    public static void Declare(Feature f)
    {
        f.Postfix(typeof(ProjectileSystemSessionComponent), nameof(ProjectileSystemSessionComponent.ShootProjectile), typeof(Damage), nameof(Fired), pick: m => m.GetParameters().Length > 2);
        f.Postfix(typeof(ProjectileSystemSessionComponent), nameof(ProjectileSystemSessionComponent.ShootProjectile), typeof(Damage), nameof(Splinter), pick: m => m.GetParameters().Length == 2);
        f.Postfix(typeof(ProjectileVisualsServerSessionComponent), nameof(ProjectileVisualsServerSessionComponent.ShowTracer), typeof(Damage), nameof(Flew));
        // all three are called through an interface: what the game calls within one of its own files, small as it is, may be built into the caller, past any hook
        f.Postfix(typeof(ExplosionsServerSessionComponent), nameof(ExplosionsServerSessionComponent.CreateExplosionAsync), typeof(Damage), nameof(Exploded), allOverloads: true);
    }

    private static bool Counts(Component of) => _listens && Events.Count < Most && Sessions.Server is { } server && ReferenceEquals(of.Entity.Scene, server.Scene);

    // any thread
    private static void Fired(ProjectileSystemSessionComponent __instance, ProjectileDefinition projectileDefinition, RelativeTransform offsetFromEntityTransform, Entity sourceEntity, DEntity? filterEntity)
    {
        if (projectileDefinition is not SimulatedProjectileDefinition && Counts(__instance))
            Events.Enqueue(new Shot(projectileDefinition, sourceEntity, offsetFromEntityTransform, default, filterEntity ?? default));
    }
    private static void Splinter(ProjectileSystemSessionComponent __instance, HitscanProjectileDefinition projectileDefinition, WorldTransform shotTransform)
    {
        if (Counts(__instance)) Events.Enqueue(new Shot(projectileDefinition, null, default, shotTransform, default));
    }
    private static void Flew(ProjectileVisualsServerSessionComponent __instance, ProjectileDefinition projectile, Vector3D startPosition, Vector3D endPosition)
    {
        if (projectile is SimulatedProjectileDefinition && Counts(__instance)) Events.Enqueue(new Flight(startPosition, endPosition));
    }
    private static void Exploded(ExplosionsServerSessionComponent __instance, ExplosionHit explosion, bool applyDamage)
    {
        if (!applyDamage || !Counts(__instance)) return;
        foreach (var (_, damage) in explosion.Definition.DamageTypeToDamage)
            if (damage > 0)     // a flash grenade does none
            {
                Events.Enqueue(new Blast(explosion.Center, explosion.Radius, explosion.Definition.CoverLayers?.Filter));
                return;
            }
    }

    public static void Forget() { _listens = false; Events.Clear(); }

    /// <summary>Server tick, before the solver: everything stands where the shots of the last tick found it.</summary>
    public static void Strike(IPhysics physics, Func<IProjectileSystem> shots, IEnumerable<(Tether Cable, double Radius)> cables, bool wanted)
    {
        var all = wanted ? cables.ToArray() : [];
        _listens = all.Length > 0;
        if (Events.IsEmpty) return;
        if (all.Length == 0) { Events.Clear(); return; }
        var lines = new (Vector3D[] Line, int Per)[all.Length];
        for (int left = Events.Count; left > 0 && Events.TryDequeue(out var what); left--)
        {
            var (a, b, reach, by) = what switch
            {
                Shot s when At(s) is { } from => (from.Position, from.Position + (Vector3D)Vector3.Normalize(from.Orientation.GetForward()) * s.What.Range, Near, "a shot"),
                Flight f => (f.From, f.To, Near, "a shot"),
                Blast e => (e.At, e.At, e.Radius, "an explosion"),
                _ => (default, default, double.NaN, ""),        // the weapon is gone
            };
            if (!double.IsFinite(reach + a.X + a.Y + a.Z + b.X + b.Y + b.Z)) continue;
            double stopped = double.NaN;
            for (int i = 0; i < all.Length; i++)
            {
                var (cable, radius) = all[i];
                if (cable.Struck != null || cable.Chain is not { } chain) continue;
                if (lines[i].Line == null) lines[i] = Drawn(chain);
                var (line, per) = lines[i];
                var (gap, piece, u, way) = Struck.Nearest(line, a, b);
                if (!(gap <= reach + radius)) continue;
                var at = line[piece] + (line[piece + 1] - line[piece]) * u;
                if (what is Blast { Cover: { } cover } && ExplosionsServerSessionComponent.IsBehindCover(physics, a, at, cover)) continue;
                if (what is Shot shot)      // only now, for the few that come near one: what stands before the cable stops it
                {
                    if (double.IsNaN(stopped)) stopped = shots().TryGetShotHit(shot.What, At(shot)!.Value, shot.Own, out var hit, out _) ? (hit - a).Length() : double.PositiveInfinity;
                    if (stopped < way - radius - Near) continue;
                }
                double fromB = (1 - (piece % per + u) / per) * chain.Rest[piece / per];
                for (int k = piece / per + 1; k < chain.Pieces; k++) fromB += chain.Rest[k];
                cable.Struck = new(fromB, at, by);
                Log.Write(FormattableString.Invariant($"STRUCK cable {cable.Id} by {by}: {gap:0.000} m from its middle, {fromB:0.0} m before the head"));
            }
        }
    }

    private static WorldTransform? At(Shot s) => s.Source == null ? s.From : !EntityInternalSignalsApi.Constructed(s.Source) ? null : s.Source.Data.GetWorldTransform() * s.Offset;

    /// <summary>The cable as it is drawn: a piece can be 8 m long, and one that sags is seen well below the straight line.</summary>
    private static (Vector3D[] Line, int Per) Drawn(Chain chain)
    {
        const int per = 8;
        var nodes = chain.Shape();
        var line = new Vector3D[chain.Pieces * per + 1];
        for (int i = 0; i < chain.Pieces; i++)
            for (int k = 0; k < per; k++)
                line[i * per + k] = k == 0 ? nodes[i] : chain.Slides[i] || chain.Slides[i + 1] ? nodes[i] + (nodes[i + 1] - nodes[i]) * ((double)k / per) : CableEnd.Smooth(nodes, i, (double)k / per).At;
        line[^1] = nodes[^1];
        return (line, per);
    }
}
