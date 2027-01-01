using Keen.Game2.Simulation.GameSystems.Definitions;
using Keen.Game2.Simulation.GameSystems.RangedAffectGenerators.Atmosphere;
using Keen.Game2.Simulation.GameSystems.RangedAffectGenerators.Wind;
using Keen.Game2.Simulation.GameSystems.Weather;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.GameSystems.Gravity;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Library.Utils;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Data;
using Keen.VRage.Physics.Queries;
using Keen.VRage.Physics.Triggers;
using SE2Core;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// The game's own wind, for the cables. In 4.1.1.97 only sandstorms and snowstorms have any. The game gives it to grids that can move, loose items and people, and to no station; so it is read at its source, and a cable on a
/// station has it as well. Speed, gusts, how it begins and ends and where it reaches are worked out by the game's own code, the density of the air is what the game keeps for the winch's grid.
///
/// Nothing but the cables, a head that hangs free and broken ends get anything here: what hangs on a cable has its wind from the game.
/// </summary>
internal sealed class Storms(Session session, IPhysics physics, Action<string> say)
{
    /// <summary>One place of every cable is looked at in so many ticks.</summary>
    private const int Every = 3;
    /// <summary>So far up the wind something gives shelter, m, as in the game.</summary>
    private const double Reach = 25;
    /// <summary>
    /// It is looked for a little above the cable and slightly upwards: behind a thing the air is calm for about ten times its height, and low bumps in the ground are no shelter.
    /// </summary>
    private const double Above = .3, Rises = .1;

    /// <summary>The storms of this world, looked for twice a second: the game keeps a list of them only for its picture.</summary>
    private const int Seeks = 30;
    private readonly List<DEntityContext> _sources = [];
    private void Seek()
    {
        _sources.Clear();
        foreach (var one in session.GetEntitiesOfType<WindGeneratorComponent>()) _sources.Add(one.Data);
    }

    private readonly List<(WindGeneratorData Data, WorldTransform At)> _winds = [];
    private int _tick;
    private bool _blew;
    // since the wind began, for the log
    private double _fastest, _seconds, _quiet;

    /// <summary>Before every tick: where does wind blow now? False: nowhere.</summary>
    public bool Blow()
    {
        _tick++;
        if (_tick % Seeks == 1) Seek();
        _winds.Clear();
        foreach (var one in _sources)
            if (session.Scene.Lives(one.Entity) && one.TryGet<WindGeneratorData>(out var data) && data.CurrentGlobalScale > 0) _winds.Add((data, one.GetWorldTransform()));
        if (_called is { } test && _tick == test.Look) Arrived(test);
        return _winds.Count > 0;
    }

    /// <param name="grid">The winch's.</param>
    public void On(Tether t, DEntityContext grid, TetherSettings s, double headRadius, double h)
    {
        if (t.Chain is not { } chain || !grid.TryGet<GravityEffectData>(out var falls) || !grid.TryGet<AirData>(out var air) || !(air.Density > 0)) return;
        var way = WindGeneratorComponent.ComputeWindDirection(falls.GravitySum, WindGeneratorComponent.DebugWindAzimuthDegrees);
        var middle = new WorldTransform(chain.X[chain.Pieces / 2]);
        WindData blows = default;
        float behind = 1;       // share of the wind behind something
        foreach (var (data, at) in _winds)
        {
            float before = blows.Speed;
            WindAccumulator.Accumulate(ref blows, way, data.CurrentGlobalScale, middle, at, in data);
            if (blows.Speed > before) behind = data.OcclusionEnabled ? data.OcclusionStrengthMultiplier : 1;
        }
        if (!(blows.Speed > 0)) return;
        var wind = t.Wind ??= new();
        (wind.Blows, wind.Density, wind.Diameter, wind.HeadRadius) = ((Vector3D)way * blows.Speed, air.Density * s.WindStrength, s.DiameterM, headRadius);
        wind.Goes(chain.Length, h);
        if ((_tick + t.Id) % Every == 0)
        {
            var up = (Vector3D)falls.GravitySum;
            up = up.LengthSquared() > 0 ? -Vector3D.Normalize(up) : default;
            wind.Found(behind < 1 && Covered(PlaceOf(chain, wind.Looks) + up * Above, Vector3D.Normalize(up * Rises - (Vector3D)way)) ? behind : 1);
        }
        _fastest = Math.Max(_fastest, blows.Speed);
    }

    private static Vector3D PlaceOf(Chain chain, double u)
    {
        double left = u * chain.Length;
        for (int i = 0; i < chain.Pieces; left -= chain.Rest[i++])
            if (left <= chain.Rest[i]) return chain.X[i] + (chain.X[i + 1] - chain.X[i]) * Math.Max(0, left / chain.Rest[i]);
        return chain.X[chain.Pieces];
    }

    /// <summary>Is there anything up the wind? People do not count, nor what a sensor watches.</summary>
    private bool Covered(Vector3D from, Vector3D way)
    {
        using var hits = new Buffer<SweepQueryHit>(16, Allocator.Heap, "SE2TetherWorks.Shelter");
        var ray = RayCastArgs.CreateFromDirection(from, (Vector3)way, (float)Reach);
        physics.CastRay(hits, in ray, CollisionPreset.Default);
        foreach (var hit in hits)
            if (new DEntityContext(session.Scene, hit.Body) is var body && session.Scene.Lives(hit.Body) && !BodyReader.IsPerson(body) && !body.Has<TriggerEntityData>()) return true;
        return false;
    }

    /// <summary>After every tick. When it begins and ends; with the test keys on, every ten seconds what it does.</summary>
    public void Says(bool blows, double h, IEnumerable<Tether> cables, bool details)
    {
        bool any = blows && cables.Any(t => t.Wind is { } w && w.Blows != default);
        if (any != _blew)
        {
            _blew = any;
            Log.Write(any ? "WIND begins to blow on the cables" : FormattableString.Invariant($"WIND is over for the cables after {_seconds:0} s, at most {_fastest:0.0} m/s"));
            (_seconds, _fastest, _quiet) = (0, 0, 0);
        }
        if (!any) return;
        _seconds += h;
        if (!details || (_quiet -= h) > 0) return;
        _quiet = 10;
        Log.Write("WIND " + string.Join("; ", cables.Where(t => t.Wind != null && t.Chain != null).Take(8).Select(t => FormattableString.Invariant(
            $"cable {t.Id}: {t.Wind!.Blows.Length():0.0} m/s, air {t.Wind.Density:0.00}, {t.Wind.Open:P0} of it at {t.Wind.Places} places, {Leans(t):0.0} degrees, {t.Tension:0} N, {(t.Rest != null ? "rests" : "moves")}"))));
    }
    /// <summary>How far the line between its ends is from hanging straight down.</summary>
    private static double Leans(Tether t) => (t.PointB - t.PointA) is var line && line.LengthSquared() > 0 && t.GravityA.LengthSquared() > 0
        ? Math.Acos(Math.Clamp(Vector3D.Dot(Vector3D.Normalize(line), Vector3D.Normalize(t.GravityA)), -1, 1)) * 180 / Math.PI : 0;

    // ------------------------------------------------------------------------------------------------ the test key

    private (PlanetWeatherServerComponent Planet, StringId Storm, Vector3D At, int Look, int Times)? _called;

    /// <summary>For the tests, by key: brings a storm with wind over this place, or ends all weather on that planet.</summary>
    public string Call(Vector3D at)
    {
        PlanetWeatherServerComponent? planet = null;
        double near = double.MaxValue;
        foreach (var one in session.GetEntitiesOfType<PlanetWeatherServerComponent>())
            // by its type: some planets, Verdure among them, have it without the name the game would look for
            if ((one.Data.GetWorldTransform().Position - at).LengthSquared() is var far && far < near && one.Components.OfType<PlanetWeatherServerComponent>().FirstOrDefault() is { } found) (planet, near) = (found, far);
        if (planet == null) return "Test: no planet with weather here";
        Seek();
        if (_called != null || Blow())
        {
            _called = null;
            planet.OnClearAllWeatherEvents();
            Log.Write("WIND test: the weather is cleared");
            return "Test: the weather is cleared";
        }
        var storms = Singleton<DefinitionManager>.Instance.GetPostProcessor<WeatherEventDefinitionPostProcessor>().PrefabsById.Keys
            .Where(k => k.String.Contains("Storm", StringComparison.OrdinalIgnoreCase)).OrderBy(k => k.String.Length).ThenBy(k => k.String).ToArray();
        if (storms.Length == 0) return "The game has no storm by that name";
        Log.Write($"WIND test: {storms[0].String} is called, of {string.Join(", ", storms.Select(x => x.String))}");
        Bring(planet, storms[0], at, 1);
        return "Test: a storm is called";
    }
    private void Bring(PlanetWeatherServerComponent planet, StringId storm, Vector3D at, int times)
    {
        planet.OnSpawnWeatherEvent(storm, at);
        _called = (planet, storm, at, _tick + 2 * Seeks, times);
    }
    /// <summary>The game puts storms on fixed places some kilometres apart and makes each as wide as it likes: if this one hardly reaches here, another is called.</summary>
    private void Arrived((PlanetWeatherServerComponent Planet, StringId Storm, Vector3D At, int Look, int Times) test)
    {
        _called = null;
        double here = 0;
        foreach (var one in _sources)
            if (session.Scene.Lives(one.Entity) && one.TryGet<WindGeneratorData>(out var data) && data.AffectDistance > 0)
                here = Math.Max(here, WeatherIntensityHelper.ComputeSpatialIntensity(test.At, one.GetWorldTransform().Position, data.AffectDistance));
        if (here < .7 && test.Times < 10)
        {
            test.Planet.OnClearAllWeatherEvents();
            Bring(test.Planet, test.Storm, test.At, test.Times + 1);
            return;
        }
        string says = here > 0 ? FormattableString.Invariant($"Test: a storm is coming, {here:P0} of its strength here") : "Test: no storm comes here";
        say(says + $", after {test.Times} calls");
    }
}
