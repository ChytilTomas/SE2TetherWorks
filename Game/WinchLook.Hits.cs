using System.Reflection;
using Keen.Game2.Client.GameSystems.Decals;
using Keen.Game2.Client.WorldObjects.CubeBlocks.Effects;
using Keen.Game2.Client.WorldObjects.CubeBlocks.Render;
using Keen.Game2.Client.WorldObjects.CubeGrids;
using Keen.Game2.Simulation.GameSystems.Decals;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeGrids.Damage;
using Keen.Game2.Simulation.WorldObjects.CubeGrids.Physicss;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.Core.Model;
using Keen.VRage.Core.Physics;
using Keen.VRage.Core.Render.Materials;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Library.Utils;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Components;
using Keen.VRage.Physics.Queries;
using Keen.VRage.Render.Contracts;
using Keen.VRage.Render.Data;
using SE2Core;
using SE2TetherWorks.Looks;

namespace SE2TetherWorks.Game;

/// <summary>
/// Marks of shots and explosions on the winch's moving parts. The game looks for the surface under a hit on the housing only and would paint the wall behind the head.
/// Damage needs nothing here: in the housing the parts stand within the block's own cells and solid shape. A head outside is no block; shots pass through it, as before.
/// </summary>
internal static partial class WinchLook
{
    private delegate Buffer<DecalInstanceParameters> ResolveDecals(BlockDecalReceiverComponentBase receiver, BaseDecalDefinition decal, MaterialDefinition? material);
    private delegate void PlaceDecal(BlockDecalReceiverComponent receiver, DecalInstanceParameters decal, DecalPlacementParameters relativeToParent, DecalPlacementParameters relativeToEntity, DecalParentMethod parent, bool assignFractures, float offset);
    private static ResolveDecals? _resolve;
    private static PlaceDecal? _place;
    private const float MarkDepth = .06f;       // not deeper than the thinnest part: a deeper box would also mark what is behind
    private const float SurfaceSearch = .5f;    // the visible surface lies up to this far in front of the solid shape that stopped the shot
    [ThreadStatic] private static List<DecalInstance>? _marking;

    public static void DeclareHits(Feature f)
    {
        Log.Write($"Moving part check: build {typeof(WinchLook).Module.ModuleVersionId}.");
        _resolve = (f.NeedMethod(typeof(BlockDecalReceiverComponentBase), "ResolveDecalInstances", [typeof(BaseDecalDefinition), typeof(MaterialDefinition)]) as MethodInfo)?.CreateDelegate<ResolveDecals>();
        _place = (f.NeedMethod(typeof(BlockDecalReceiverComponent), "CreateDecal") as MethodInfo)?.CreateDelegate<PlaceDecal>();
        f.Prefix(typeof(BlockDecalReceiverComponent), nameof(BlockDecalReceiverComponent.OnDecalRequested), typeof(WinchLook), nameof(BeforeMark));
        f.Postfix(typeof(BlockDecalReceiverComponent), "TrackInstanceByBlockIntegrity", typeof(WinchLook), nameof(AfterMark));
        f.Prefix(typeof(GridDecalReceiverComponent), "OnExplosionHit", typeof(WinchLook), nameof(BeforeExplosionMark));
    }

    private static Drawn? DrawnOf(Entity block) => block.TryGet<BlockRenderComponent>() is { } render && Winches.TryGetValue(render, out var drawn) && drawn.Parts[Carrier].Model.IsValid ? drawn : null;

    private static bool BeforeMark(BlockDecalReceiverComponent __instance, BaseDecalDefinition decal, DecalPlacementParameters placementParameters) =>
        DrawnOf(__instance.Entity) is not { } drawn || !Mark(__instance, drawn, decal, placementParameters);

    private static void AfterMark(DecalInstance instance) => _marking?.Add(instance);

    private static bool BeforeExplosionMark(GridExplosionHitInfo explosion, GridDecalReceiverComponent __instance, GridPhysicsComponent ____gridPhysics)
    {
        if (Winches.IsEmpty || explosion.ExplosionDefinition.ExplosionDecal is not { } decal || explosion.BlocksAffected == 0)
            return true;
        var grid = __instance.Entity.Data.GetWorldTransform();
        var centre = (Vector3)WorldTransform.TransformInv(explosion.Position, grid);
        var direction = explosion.ExplosionNormal is { } normal ? (Vector3)WorldTransform.TransformDirectionInv(normal, grid) : Vector3.Zero;
        using var hits = Keen.VRage.Library.Memory.Buffer.Inline1<ColliderNearestQueryHit>("TetherWorksExplosionMark");
        ((IPhysicsColliderProvider)____gridPhysics).Collider.QueryPoint(hits, new PointQueryArgs { Position = centre + direction, MaxDistance = explosion.Radius }, Quaternion.Identity, CollisionPreset.Closest);
        if (hits.Count == 0 || ____gridPhysics.TryGetEntityFromSubCollider(hits[0].SubCollider) is not { } block || DrawnOf(block) is not { } drawn || block.TryGet<BlockDecalReceiverComponent>() is not { } receiver)
            return true;
        var position = (Vector3)hits[0].Position;
        float left = explosion.Radius * explosion.Radius - (centre - position).LengthSquared();
        var surface = explosion.ExplosionNormal.HasValue ? direction : hits[0].SeparatingNormal;
        if (left <= 0 || surface.LengthSquared() < .5f)
            return true;
        return !Mark(receiver, drawn, decal, new DecalPlacementParameters(position, surface, -surface).InvTransformBy(block.Data.Get<RelativeTransform>()), MathF.Sqrt(left));
    }

    /// <summary>Marks a moving part if it is the first visible surface along the shot. The mark hangs on that part and moves with it.</summary>
    private static bool Mark(BlockDecalReceiverComponent receiver, Drawn drawn, BaseDecalDefinition decal, DecalPlacementParameters inBlock, float? blast = null)
    {
        if (receiver.Entity.GetSession().TryGet<IColliderProvider>() is not { } shapes || Of(drawn.Winch.Kind) is not { } models)
            return false;
        var inGrid = inBlock.TransformBy(drawn.Block.Data.Get<RelativeTransform>());       // the parts are placed in the grid, the shot in the block
        var shown = drawn.Parts.Select((p, i) => (Part: p, i)).Where(p => p.i != Lost && p.Part.Model.IsValid).ToArray();
        if (FirstSurface(shapes, models.Base, inBlock, [.. shown.Select(p => (p.Part.Asset, inGrid.InvTransformBy(p.Part.At)))]) is not { Part: >= 0 } target)
            return false;
        var (part, name) = (shown[target.Part].Part, Names[shown[target.Part].i]);
        using var instances = _resolve!(receiver, decal, target.Material);
        var placed = new List<DecalInstance>();
        _marking = placed;
        try
        {
            for (int i = 0; i < instances.Count; i++)
            {
                var mark = instances[i];
                mark.Flags &= DecalFlags.Transparent | DecalFlags.Blocks;
                if (mark.Flags == 0)
                    continue;
                mark.Size = blast is { } scale ? mark.Size * scale : new Vector3(mark.Size.X, mark.Size.Y, MathF.Min(mark.Size.Z, MarkDepth));
                _place!(receiver, mark, target.Placement, inBlock, new DecalParentMethod(receiver.Entity.DEntity, part.Model), false, .5f);
            }
        }
        finally { _marking = null; }
        lock (part.Marks)
            foreach (var mark in placed) part.Marks.Add(mark);
        foreach (var mark in placed) mark.SubscribeToDestruction(receiver.Entity.Scene, drawn.Forget);
        if (placed.Count == 0)
            return false;
        Said(blast.HasValue ? "explosion mark on winch" : "impact mark on winch", name);
        return true;
    }

    /// <summary>The first visible surface along a shot given in the space of the housing and of each part. Part -1: the housing. The placement is in the space of what was hit.</summary>
    internal static (int Part, float Distance, DecalPlacementParameters Placement, MaterialDefinition? Material)? FirstSurface(IColliderProvider shapes, Guid housing, DecalPlacementParameters onHousing, (Guid Asset, DecalPlacementParameters Shot)[] parts)
    {
        (int, float Distance, DecalPlacementParameters, MaterialDefinition?)? first = Surface(shapes, housing, onHousing) is { } own ? (-1, own.Distance, own.Placement, own.Material) : null;
        for (int i = 0; i < parts.Length; i++)
            if (Surface(shapes, parts[i].Asset, parts[i].Shot) is { } hit && (first is not { } other || hit.Distance < other.Distance))
                first = (i, hit.Distance, hit.Placement, hit.Material);
        return first;
    }

    private static (float Distance, DecalPlacementParameters Placement, MaterialDefinition? Material)? Surface(IColliderProvider shapes, Guid asset, DecalPlacementParameters placement)
    {
        var handle = new ResourceHandle<ModelAsset>(asset);
        if (shapes.TryGetPreciseCollider(handle) is not ICompositeCollider mesh)
            return null;
        using var hits = Keen.VRage.Library.Memory.Buffer.Inline1<ColliderSweepQueryHit>("TetherWorksMarkSurface");
        mesh.CastRay(hits, new RayCastArgs { Position = placement.Position - placement.ProjectionDirection * SurfaceSearch, Direction = placement.ProjectionDirection * 5 }, Quaternion.Identity, CollisionPreset.Closest);
        if (hits.Count == 0)
            return null;
        var hit = hits[0];
        var materials = shapes.TryGetPreciseColliderMaterials(handle);
        var material = mesh.GetSubColliderOrTriangle(hit.SubCollider, out _, out _, out ushort tag) && tag < materials.Length ? materials[tag] : null;
        placement.Position = (Vector3)hit.Position;
        placement.SurfaceNormal = hit.Normal;
        return ((float)hit.Fraction, placement, material);
    }

    // The game reuses a removed mark elsewhere, so it must leave the list at that moment.
    private static void ForgetMark(Drawn drawn, Entity tracker, DecalInstance mark)
    {
        foreach (var part in drawn.Parts)
            lock (part.Marks) part.Marks.Remove(mark);
        mark.UnsubscribeFromDestruction(tracker.Scene, drawn.Forget);
    }

    /// <summary>Before a part's model is disposed: a mark does not notice that its model is gone, and the game's own way to destroy it comes only after the step.</summary>
    private static void RemoveMarks(Drawn drawn, Part part)
    {
        DecalInstance[] marks;
        lock (part.Marks) marks = [.. part.Marks];
        foreach (var mark in marks)
        {
            var tracker = Entity.FromDataEntity(new DEntityContext(drawn.Block.Entity.Scene, mark.DecalTracker));
            tracker.Get<DecalTrackerComponent>().CleanUpDecal(tracker.Data.Get<DecalTrackerComponent.DecalTrackerData>(), tracker.DEntity);
        }
    }
}
