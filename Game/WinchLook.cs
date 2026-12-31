using System.Collections.Concurrent;
using System.Collections.Immutable;
using System.Diagnostics;
using Keen.Game2.Client.GameSystems.Decals;
using Keen.Game2.Client.GameSystems.Render;
using Keen.Game2.Client.WorldObjects.CubeBlocks.Render;
using Keen.Game2.Client.WorldObjects.CubeGrids;
using Keen.Game2.Simulation.GameSystems.GridId;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.Models;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.Core.Model;
using Keen.VRage.Core.Render.Materials;
using Keen.VRage.DCS.Builders;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.ObjectBuilders;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Collections.Readers;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Utils;
using Keen.VRage.Render.Contracts;
using Keen.VRage.Render.Data;
using Keen.VRage.Render.Materials;
using Keen.VRage.Render.Materials.Templates;
using SE2Core;
using SE2TetherWorks.Looks;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// The moving parts of a winch: carrier, ring, ball and head. The game knows only the housing; these are drawn here, where <see cref="WinchPose"/> puts
/// them, with the housing's colour, damage and lamps. A picture only: nothing of it touches the simulation. Client thread.
/// </summary>
internal static partial class WinchLook
{
    /// <summary>The ids of the exported models (bin/asset/NAME/NAME-manifest.json; tests/content.sh compares them).</summary>
    /// <param name="Whole">Carrier, ring, ball, head.</param>
    internal sealed record Models(WinchShape Shape, Guid Base, Guid Fractured, Guid Damaged, Guid[] Whole, Guid[] Dented)
    {
        public Guid[] Housing { get; } = [Base, Fractured, Damaged];
    }
    private const int Carrier = 0, Ring = 1, Ball = 2, Head = 3, Lost = 4, Count = 5;
    private static readonly string[] Names = ["carrier", "ring", "ball", "head", "head of the broken cable"];
    internal static readonly Models Light = new(WinchShape.Light,
        new("10aa29b7-62cf-595a-8133-917d83b30808"), new("093b0ee1-dbb5-5944-94c6-e726629a3633"), new("be079b14-36a5-5028-a896-fa53d0b564d1"),
        [new("c5141934-6dcc-50a1-83b9-7ce69e5a140b"), new("ef82f1b4-0d9d-5c6f-b049-4db32d44af76"), new("16d8ed50-d6c7-506a-b58b-179d3d8088b8"), new("c2466d90-212c-57ac-ac1e-18f2d149782c")],
        [new("4a395cd9-ca48-580c-8f06-b335cc8cc432"), new("ba53edf9-f898-5446-a694-157f61469d05"), new("adf44204-ba4a-5fb9-bcfa-5ac357e971d3"), new("3c909590-740c-5f12-9d89-8248be011e5f")]);
    internal static readonly Models Medium = new(WinchShape.Medium,
        new("3f7dfb69-a80a-51cd-a9ad-a63111a27ed3"), new("6ab794d9-4a85-5155-b809-b54f1405064f"), new("650972e8-9c4e-5864-9f6b-d7b9be070741"),
        [new("7deadc5a-4d4e-597d-88e7-186e1253c489"), new("575e83cc-a050-5994-907d-a38bb29c62f6"), new("4f87ccc2-2754-56ba-8686-94775f6a640b"), new("0766a786-d6cf-53c2-886e-6095097b2bb0")],
        [new("842f8819-3131-5f37-b7a2-4850b3e567ad"), new("a46728ef-0f98-5097-b63b-148b9da99b8f"), new("e43ff348-19a8-559d-869c-42fcd043cdca"), new("5a8479e8-4fac-58b1-b72b-460f0e12284f")]);
    internal static readonly Models Heavy = new(WinchShape.Heavy,
        new("f6ee014a-bfe9-52a8-a77b-4d73a3410d76"), new("a983c50b-cefa-5367-81d6-7565f56f0606"), new("4866028f-b5c9-5954-b5f6-c07b5172218e"),
        [new("44a414cf-7d68-5057-82af-71e2a9340a4a"), new("cd89b67a-ae6c-5aaf-849d-e2a40d602c4e"), new("ba72a52a-504b-5855-b13a-60db80027b5a"), new("cdba7092-65bb-5199-8024-7cb7412caff3")],
        [new("bd219bb0-41e5-5c6d-b945-178de84c0f42"), new("43de9729-fc46-5897-9c49-93b639efb83d"), new("27b830ea-3646-56cb-bcf1-f4f6543d3997"), new("c6034c91-596d-5dc4-99b2-569518c6e87f")]);
    internal static Models Of(CableKind kind) => kind switch { CableKind.Light => Light, CableKind.Heavy => Heavy, _ => Medium };

    /// <summary>One drawn part, and the marks of hits that hang on it.</summary>
    private sealed class Part
    {
        public ModelEntity Model;
        public RelativeTransform At;        // in the grid
        public Guid Asset;                  // the model it shows now
        public readonly HashSet<DecalInstance> Marks = [];
    }
    private sealed class Drawn(CubeBlockComponent block, BlockModelRenderer renderer, GridRenderComponent grid, WinchBlockComponent winch)
    {
        public readonly CubeBlockComponent Block = block;
        public readonly BlockModelRenderer Renderer = renderer;
        public readonly GridRenderComponent Grid = grid;
        public readonly WinchBlockComponent Winch = winch;
        public Part[] Parts = [new(), new(), new(), new(), new()];
        public HeadLook Head = new(), Lost = new();
        /// <summary>How much cable before the head touches nothing, as far as it is drawn: a touch that begins or ends must not make the cable jump.</summary>
        public double? Free, FreeLost, Clear;
        /// <summary>How often the cable had been reset when it was last drawn.</summary>
        public int? Resets;
        public readonly OutletLook Outlet = new();
        public ColorHSV? Color;
        public Lamp? Lamp;
        public bool Damaged;
        public void Forget(Entity tracker, DecalInstance mark) => ForgetMark(this, tracker, mark);
    }
    private static readonly ConcurrentDictionary<BlockRenderComponent, Drawn> Winches = new();

    /// <param name="Node">For each point the node of the solver's cable next to it; empty where the solver has no cable.</param>
    /// <param name="Side">Across the cable, turning with the head; null where it hangs on none.</param>
    /// <param name="Nozzle">So much of it is inside the winch's nozzle, and <paramref name="Neck"/> inside the head's neck, m.</param>
    internal sealed record Line(Vector3D[] Points, int[] Node, Vector3? Side = null, double Nozzle = 0, double Neck = 0);
    /// <summary>How the cable of each winch drawn here is drawn, by its number: into the head's neck, or the piece between the carrier and a head in its guide. Null while there is nothing to draw.</summary>
    internal static readonly Dictionary<int, Line?> Guided = [];
    /// <summary>The same for the torn-off end with the lost head on it.</summary>
    internal static readonly Dictionary<int, Line> Torn = [];
    /// <summary>The same for what hangs from the winch after a break.</summary>
    internal static readonly Dictionary<int, Line> Hanging = [];
    private static long _last;

    public static void Declare(Feature f)
    {
        foreach (var field in new[] { "_block", "_renderer", "_gridRender" })
            f.NeedField(typeof(BlockRenderComponent), field);
        f.Postfix(typeof(BlockRenderComponent), "Init", typeof(WinchLook), nameof(AfterInit), args: []);
        f.Prefix(typeof(BlockRenderComponent), "Destroy", typeof(WinchLook), nameof(BeforeDestroy), args: []);
        f.NeedField(typeof(PreviewHostComponent), "_definition");
        f.Postfix(typeof(PreviewHostComponent), "CollectBlockRenderState", typeof(WinchLook), nameof(AfterPreview), args: [typeof(EntityObjectBuilder)]);
    }

    private static void AfterInit(BlockRenderComponent __instance, CubeBlockComponent ____block, BlockModelRenderer? ____renderer, GridRenderComponent ____gridRender)
    {
        if (____renderer != null && ____block.Entity.TryGet<WinchBlockComponent>() is { } winch)
            Winches[__instance] = new(____block, ____renderer, ____gridRender, winch);
    }

    private static void BeforeDestroy(BlockRenderComponent __instance)
    {
        if (!Winches.TryRemove(__instance, out var drawn))
            return;
        HideAll(drawn);
    }

    /// <summary>Never throws: the game's own Destroy runs behind it.</summary>
    private static void HideAll(Drawn drawn)
    {
        foreach (var part in drawn.Parts)
            try { Hide(drawn, part); }
            catch (Exception ex) { Log.Write($"A part of a winch could not be taken away: {ex.GetType().Name}: {ex.Message}"); }
    }

    /// <summary>After this feature has been switched off by a fault: no part may stay behind in the world, and the lamps go dark.</summary>
    public static void Clear()
    {
        Guided.Clear();
        Torn.Clear();
        Hanging.Clear();
        foreach (var component in Winches.Keys)
            if (Winches.TryRemove(component, out var drawn))
            {
                HideAll(drawn);
                try { component.SetMaterialReplacements(typeof(WinchLook), null); }
                catch (Exception ex) { Log.Write($"The lamps of a winch could not be reset: {ex.GetType().Name}: {ex.Message}"); }
            }
    }

    private static void Hide(Drawn drawn, Part part)
    {
        if (!part.Model.IsValid)
            return;
        RemoveMarks(drawn, part);
        part.Model.Dispose();
        part.Model = default;
    }

    /// <summary>The game shows the finished housing from 100 % down to the least progress at which the block works; below that its bare pieces, without moving parts.</summary>
    private static bool Complete(CubeBlockDefinition block, float progress) => BlockModelComponentDefinition.RemapBlockBuildProgressToModelStageProgress(block, progress) >= 1;

    /// <param name="cables">The nodes of each cable and part as they are shown, with the client's grids.</param>
    /// <param name="grid">Where the client has the grid of that number nearest to a point.</param>
    public static void Update(Scene scene, RenderContracts render, Tethers.View? view, Vector3D[][] cables, Vector3D[] facings, Vector3D[][] parts, Func<int, Vector3D, WorldTransform?> grid)
    {
        long now = Stopwatch.GetTimestamp();
        float seconds = _last == 0 ? .016f : (float)Math.Clamp(Stopwatch.GetElapsedTime(_last, now).TotalSeconds, 0, .1);
        _last = now;
        Guided.Clear();
        Torn.Clear();
        Hanging.Clear();
        if (Winches.IsEmpty)
            return;
        var known = new Dictionary<(int, Vector3I), int>();
        for (int i = 0; i < (view?.Cables.Length ?? 0); i++)
            known.TryAdd(Key(view!.Cables[i].A.GridId, view.Cables[i].A.Local), i);
        foreach (var (component, drawn) in Winches)
            if (ReferenceEquals(drawn.Block.Entity.Scene, scene))
                Update(component, drawn, Of(drawn.Winch.Kind), render, view, known, cables, facings, parts, grid, seconds);
    }

    private static (int, Vector3I) Key(int grid, Vector3 local) => (grid, new((int)MathF.Round(local.X * 50), (int)MathF.Round(local.Y * 50), (int)MathF.Round(local.Z * 50)));

    private static void Update(BlockRenderComponent component, Drawn drawn, Models models, RenderContracts render, Tethers.View? view, Dictionary<(int, Vector3I), int> known,
        Vector3D[][] cables, Vector3D[] facings, Vector3D[][] parts, Func<int, Vector3D, WorldTransform?> grid, float seconds)
    {
        if (!drawn.Grid.RenderRootEntity.IsValid)
            return;
        var block = drawn.Block;
        var ship = block.Grid.Entity.Data.GetWorldTransform();
        var place = block.Data.Get<RelativeTransform>();
        var c = known.TryGetValue(Key(GridHelper.GetGridId(block.Grid.Entity.Data), RelativeTransform.Transform(models.Shape.Outlet, place)), out int n) ? view!.Cables[n] : null;
        bool complete = Complete(block.Definition, block.BuildProgress);
        var w = c?.Winch;
        var head = w?.Head ?? HeadState.Docked;
        if (w != null && drawn.Resets != w.Resets)
        {
            if (drawn.Resets != null)       // Reset cable: like a new winch, nothing is drawn on its way home
            {
                drawn.Head.Forget();
                drawn.Outlet.Forget();
                (drawn.Free, drawn.Clear) = (null, null);
            }
            drawn.Resets = w.Resets;
        }
        bool gone = head is HeadState.Gone;
        bool outside = !gone && head is not (HeadState.Docked or HeadState.Undocking or HeadState.Docking);
        int stump = gone && c != null ? Array.FindIndex(view!.Parts, p => p.Id == c.Id && p.A.GridId >= 0) : -1;      // what a broken cable left hanging from the winch

        // the head of a cable that broke stays the same object, with the marks on it
        var rest = c == null ? null : view!.Parts.FirstOrDefault(p => p.Id == c.Id && p.HeadFacing != null);
        if (rest != null && !drawn.Parts[Lost].Model.IsValid && drawn.Parts[Head].Model.IsValid && gone)
            ((drawn.Parts[Head], drawn.Parts[Lost]), (drawn.Head, drawn.Lost)) = ((drawn.Parts[Lost], drawn.Parts[Head]), (drawn.Lost, drawn.Head));

        // lamps, colour and damage as the housing has them
        var lamp = !complete ? Lamp.Dark : w?.Lamp ?? Lamp.Dark;
        bool relight = drawn.Lamp != lamp;
        if (relight)
        {
            component.SetMaterialReplacements(typeof(WinchLook), Replacements(models, lamp));
            drawn.Lamp = lamp;
        }
        bool recolor = !Nullable.Equals(block.Color, drawn.Color);
        drawn.Color = block.Color;
        bool damaged = drawn.Renderer.DamagedRenderModel.IsValid;
        if (damaged && !drawn.Damaged)
            Said("damaged model shown on", "winch parts");
        drawn.Damaged = damaged;

        var blockAt = ship * (WorldTransform)place;
        var along = new Vector3(0, 0, 1);
        if ((outside ? cables[n] : stump >= 0 ? parts[stump] : null) is { Length: > 1 } nodes && nodes[1] - nodes[0] is var way && way.LengthSquared() > 1e-8)
            along = (Vector3)WorldTransform.TransformDirectionInv(way, blockAt);
        var winch = SettingsFile.Current.Class(drawn.Winch.Kind).Winch;
        var pose = WinchPose.Of(models.Shape, head, !gone || stump >= 0, w?.Length ?? 0, winch.GuideM, along);

        void Show(int which, RelativeTransform inGrid)
        {
            var part = drawn.Parts[which];
            var asset = (damaged ? models.Dented : models.Whole)[Math.Min(which, Head)];
            bool fresh = !part.Model.IsValid, swap = fresh || part.Asset != asset;
            if (fresh)
                part.Model = render.CreateModelEntity("TetherWorks winch part", new ResourceHandle(asset), inGrid, drawn.Grid.RenderRootEntity, RenderFlags.Visible | RenderFlags.IsBlockGrid);
            else
            {
                if (swap)       // inside its entity: the marks hang on it
                    part.Model.UpdateModel(new ResourceHandle(asset));
                if (!part.At.Equals(inGrid))
                    part.Model.UpdateTransform(inGrid);
            }
            (part.At, part.Asset) = (inGrid, asset);
            if (recolor || swap)
                part.Model.SetEntityCustomData<ColoringCustomData>(block.Color is { } hsv ? new ColoringCustomData { PrimaryColoringHSV = hsv } : null);
            if (relight || swap)
            {
                if (which != Lost && Material(lamp) is { } material) part.Model.SetMaterial(LampPart, material);
                else part.Model.ResetMaterial(LampPart);      // a head that broke off is dark
            }
        }
        RelativeTransform InGrid(Vector3D at, Quaternion turn) => new((Vector3)WorldTransform.TransformInv(at, ship), Quaternion.Normalize(Quaternion.Inverse(ship.Orientation) * turn));

        // a cable goes into the neck of the head as it is drawn, not into its middle
        Line Into(Vector3D[] cable, Vector3 where, Quaternion turn, double free, ref double? drawnFree)
        {
            free = Math.Min(free, CableEnd.Reach(models.Shape.Neck));
            free = drawnFree is { } was ? was + (free - was) * (1 - Math.Exp(-10 * seconds)) : free;
            drawnFree = free;
            var (points, node) = CableEnd.Into(cable, WorldTransform.Transform((Vector3D)where, blockAt), WorldTransform.TransformDirection(Vector3.Transform(new Vector3(0, 0, -1), turn), blockAt), models.Shape.Neck, free);
            return new(points, node, Across(turn), 0, models.Shape.Neck);
        }
        Vector3 Across(Quaternion turn) => WorldTransform.TransformDirection(Vector3.Transform(new Vector3(1, 0, 0), turn), blockAt);
        Line? line = null;
        if (outside)
        {
            Vector3D at = cables[n][^1];
            line = new(cables[n], [.. Enumerable.Range(0, cables[n].Length)]);      // tied to a block
            Vector3? square = head == HeadState.Locked && c!.B.GridId >= 0 && grid(c.B.GridId, at) is { } held ? WorldTransform.TransformDirection(new Vector3(1, 0, 0), held) : null;
            if (head == HeadState.Fixed)        // tied to a block, not held by a magnet: no head
            {
                Hide(drawn, drawn.Parts[Head]);
                drawn.Head.Forget();
            }
            else
            {
                var (where, turn) = drawn.Head.Out((Vector3)WorldTransform.TransformInv(at, blockAt), blockAt.Orientation, (Vector3)facings[n], square, seconds);
                Show(Head, place * new RelativeTransform(where, turn));
                line = Into(cables[n], where, turn, c!.Free, ref drawn.Free);
            }
        }
        else if (pose.Head is { } inside && complete)
        {
            var (where, turn) = drawn.Head.Guided(inside, blockAt.Orientation, models.Shape.Rim(winch.HeadRadiusM), seconds);
            Show(Head, place * new RelativeTransform(where, turn));
            pose = pose.Behind(models.Shape, where);
            along = where - pose.Pivot;      // the outlet looks at the head as it is drawn, so the two come straight together
            if (head != HeadState.Docked || (where - inside).LengthSquared() > 1e-4f)      // a head from the side is drawn home a little after the solver has it there
                line = new([WorldTransform.Transform((Vector3D)pose.Pivot, blockAt), WorldTransform.Transform((Vector3D)where, blockAt)], [], Across(turn));
        }
        else
        {
            Hide(drawn, drawn.Parts[Head]);
            drawn.Head.Forget();
        }

        if (complete)
        {
            var (ring, ball) = drawn.Outlet.To(along, seconds);
            Line OutOf(Line of, double clear)
            {
                clear = Math.Min(clear, CableEnd.Leave(models.Shape.Nozzle));
                clear = drawn.Clear is { } was ? was + (clear - was) * (1 - Math.Exp(-10 * seconds)) : clear;
                drawn.Clear = clear;
                var (points, node) = CableEnd.From(of.Points, of.Node, WorldTransform.TransformDirection(Vector3.Transform(new Vector3(0, 0, 1), ball), blockAt), models.Shape.Nozzle, of.Side == null ? 0 : models.Shape.Neck, clear);
                return of with { Points = points, Node = node, Nozzle = models.Shape.Nozzle };
            }
            if (line != null)
                line = OutOf(line, c!.Clear);
            else if (stump >= 0 && parts[stump].Length > 1)
                Hanging[c!.Id] = OutOf(new(parts[stump], [.. Enumerable.Range(0, parts[stump].Length)]), view!.Parts[stump].Clear);
            Show(Carrier, place * new RelativeTransform(pose.Pivot, Quaternion.Identity));
            Show(Ring, place * new RelativeTransform(pose.Pivot, ring));
            Show(Ball, place * new RelativeTransform(pose.Pivot, ball));
        }
        else
        {
            for (int k = Carrier; k <= Ball; k++)
                Hide(drawn, drawn.Parts[k]);
            drawn.Outlet.Forget();
        }

        if (rest != null)
        {
            var torn = parts[Array.IndexOf(view!.Parts, rest)];
            var at = torn[^1];
            var (_, turn) = drawn.Lost.Out((Vector3)WorldTransform.TransformInv(at, blockAt), blockAt.Orientation, (Vector3)rest.HeadFacing!.Value, null, seconds);
            Show(Lost, InGrid(at, blockAt.Orientation * turn));
            Torn[rest.Id] = Into(torn, (Vector3)WorldTransform.TransformInv(at, blockAt), turn, rest.Free, ref drawn.FreeLost);
        }
        else
        {
            Hide(drawn, drawn.Parts[Lost]);
            drawn.Lost.Forget();
        }
        if (c != null)
            Guided[c.Id] = line;
    }

    // ------------------------------------------------------------------------------------------------ lamps

    /// <summary>Every lamp of the models wears the game's own dark lamp; the pieces of the broken housing carry their number before it.</summary>
    private static readonly StringId LampPart = StringId.Get("EmissiveOff");
    private static readonly StringId[] LampParts = [LampPart, .. Enumerable.Range(1, 8).Select(i => StringId.Get($"Fracture_{i:00}-EmissiveOff"))];
    private static readonly Dictionary<(Models, Lamp), DictionaryReader<ResourceHandle<ModelAsset>, ImmutableArray<MeshPartMaterialPair>>?> Ready = [];
    private static readonly Guid DarkLamp = new("44ad07bb-69e2-5737-9eb0-dae185027d3f");      // Winch/Materials/EmissiveOff.def
    private static readonly HashSet<Guid> Missing = [];

    private static MaterialDefinition? Material(Lamp lamp)
    {
        if (Lamps.Material(lamp) is not { } id)
            return null;
        if (Singleton<DefinitionManager>.Instance.TryGetDefinition<MaterialDefinition>(id, out var material))
            return material;
        if (Missing.Add(id))
            Log.Write($"The lamp material {lamp} ({id}) is not there: that lamp stays dark");
        return null;
    }

    private static DictionaryReader<ResourceHandle<ModelAsset>, ImmutableArray<MeshPartMaterialPair>>? Replacements(Models models, Lamp lamp)
    {
        if (Ready.TryGetValue((models, lamp), out var ready))
            return ready;
        // dark is set like any other lamp: taking the replacement away left the last colour on a winch that was damaged in the same moment
        var material = lamp == Lamp.Dark && Singleton<DefinitionManager>.Instance.TryGetDefinition<MaterialDefinition>(DarkLamp, out var dark) ? dark : Material(lamp);
        if (material == null)
            return null;
        ImmutableArray<MeshPartMaterialPair> lamps = [.. LampParts.Select(part => new MeshPartMaterialPair(part, material))];
        return Ready[(models, lamp)] = models.Housing.ToDictionary(model => new ResourceHandle<ModelAsset>(model), _ => lamps);
    }

    // ------------------------------------------------------------------------------------------------ the block in the hand, projections

    /// <summary>The game's preview shows the housing alone. The parts stand as in a new winch: docked.</summary>
    private static void AfterPreview(PreviewHostComponent __instance, EntityObjectBuilder block, EntityObjectBuilder? __result, PreviewHostDefinition ____definition)
    {
        if (__result == null || !block.Has<WinchBlockComponent>() || !__result.Has<BlockPreviewComponent>())
            return;
        var kind = WinchKinds.Of(block.Definition<CubeBlockComponent, CubeBlockDefinition>().Guid);
        var models = Of(kind);
        var cube = block.OB<CubeBlockComponent, CubeBlockObjectBuilder>();
        if (__instance.UseBuildStages && !Complete(block.Definition<CubeBlockComponent, CubeBlockDefinition>(), cube.BuildProgress))
            return;
        var pose = WinchPose.Of(models.Shape, HeadState.Docked, true, 0, 0, default);
        for (int i = Carrier; i <= Head; i++)
        {
            var part = ____definition.BlockPreviewPrefab.Get();
            part.GetChildTransform() = new RelativeTransform(i == Head ? pose.Head!.Value : pose.Pivot, Quaternion.Identity);
            var look = part.OB<BlockPreviewComponent, BlockPreviewObjectBuilder>();
            look.Model = new ResourceHandle<ModelAsset>(models.Whole[i]);
            look.Color = cube.Color;
            __result.AddDirectChild(part);
        }
    }

    // ------------------------------------------------------------------------------------------------ for the log

    private static readonly HashSet<string> SaidOnce = [];
    /// <summary>One line per kind of hit: the evidence that the game reached this code (the asset gate reads it).</summary>
    private static void Said(string what, string part)
    {
        lock (SaidOnce)
            if (!SaidOnce.Add(what + part)) return;
        Log.Write($"Moving part check: {what} {part}.");
    }
}
