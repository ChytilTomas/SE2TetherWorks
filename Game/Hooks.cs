using System.Diagnostics;
using System.Reflection;
using Keen.Game2.Client.GameSystems.BlockPlacement.BlockPlacer;
using Keen.Game2.Client.GameSystems.UI3D;
using Keen.Game2.Game.SessionComponents;
using Keen.Game2.Simulation.GameSystems.BlockPlacement;
using Keen.Game2.Simulation.GameSystems.GridId;
using Keen.Game2.Simulation.RuntimeSystems.CoreScenes;
using Keen.Game2.Simulation.WorldObjects.CubeGrids;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.Core.Input;
using Keen.VRage.Core.Platform;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.ObjectBuilders;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Input;
using Keen.VRage.Input.EngineComponents;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Utils;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Queries;
using Keen.VRage.Render.EngineComponents;
using Keen.VRage.Voxels.Client.Render;
using SE2Core;
using SE2TetherWorks.Looks;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// The plugin's hooks. Threads: the server scene's tick solves (<see cref="Tethers"/>); the client scene's tick reads the keys and the client's
/// drawing shows the cables. They exchange only a queue of commands and an immutable view.
/// </summary>
[FeatureDeclarations]
internal static class Hooks
{
    private static Feature _physics = null!, _keys = null!, _drawing = null!, _building = null!, _sound = null!, _look = null!, _marks = null!, _ropes = null!, _smooth = null!, _saving = null!, _damage = null!, _wind = null!;

    private sealed class Key(string id, string normal)
    {
        private readonly DigitalInput _input = PluginKeys.Get(id, normal);
        private bool _down = true;      // a key held while the world loads, or since a menu was open, is not a press
        public string Label { get; } = PluginKeys.Label(id, normal);
        public bool Held { get; private set; }
        public bool Pressed { get; private set; }
        public void Read(IInputDevice? device, bool accepted)
        {
            bool down = device?.GetDigitalState(_input) == true;
            Pressed = down && !_down && accepted;
            Held = down && accepted && (Held || Pressed);
            _down = down;
        }
    }
    private sealed record KeySet(Key End, Key Head, Key Push, Key Longer, Key Shorter, Key Next, Key Switch, Key GridSwitch, Key Faster, Key Slower, Key ReleaseLast, Key ReleaseAll, Key Storm)
    {
        public Key[] All { get; } = [End, Head, Push, Longer, Shorter, Next, Switch, GridSwitch, Faster, Slower, ReleaseLast, ReleaseAll, Storm];
    }

    // client thread
    private static KeySet? _keySet;
    private static bool _winding;
    private static int _press;
    // engine thread -> server thread
    private static PauseManager? _serverPause;
    private static Session? _pauseOf;       // engine thread

    public static void Declare()
    {
        _physics = Feature.Define("Cable physics", f => f.Prefix(typeof(Scene), nameof(Scene.Tick), typeof(Hooks), nameof(ServerTick), args: [typeof(bool)]));
        _smooth = Feature.Define("Cables go with the picture", f => f.Postfix(typeof(Scene), nameof(Scene.Tick), typeof(Hooks), nameof(AfterServerTick), args: [typeof(bool)]), _physics);
        _keys = Feature.Define("Keys", f => f.Postfix(typeof(Scene), nameof(Scene.Tick), typeof(Hooks), nameof(ClientTick), args: [typeof(bool)]), _physics);
        _drawing = Feature.Define("Lines and readings", f => f.Postfix(typeof(UI3DSessionComponent), nameof(UI3DSessionComponent.UpdateTransform), typeof(Hooks), nameof(Draw)), _physics);
        _building = Feature.Define("Nothing is built through a cable", f =>
        {
            f.Postfix(typeof(BlockPlacementTester), nameof(BlockPlacementTester.CanBlockBePlaced), typeof(Hooks), nameof(MayBeBuilt));
            f.Prefix(typeof(BlockPlacerNetworkStories), "PlaceOnTargetImpl", typeof(Hooks), nameof(MayBeFirst));
            f.Postfix(typeof(BlockPlacementValidation), nameof(BlockPlacementValidation.ValidatePlacement), typeof(Hooks), nameof(MayBeBuiltPreview));
            f.Postfix(typeof(BlockPlacementValidation), nameof(BlockPlacementValidation.ValidateSupports), typeof(Hooks), nameof(MayBeSupportedPreview));
            _support = f.NeedField(typeof(BlockPlacementSupports), "_collider");
            _supportSize = f.NeedField(typeof(BlockPlacementSupports), "_supportSize");
            _canPlace = f.NeedProperty(typeof(BlockPlacementValidation), nameof(BlockPlacementValidation.CanPlace));
        }, _physics);
        _look = Feature.Define("Moving parts and lamps of the winch", WinchLook.Declare, _keys);        // drawn from the client's tick, as the sounds
        _ropes = Feature.Define("Steel cables", _ => { }, _keys);      // drawn from the client's tick too; without it they are lines
        _marks = Feature.Define("Marks of hits on moving parts", WinchLook.DeclareHits, _look);
        _sound = Feature.Define("Sounds of the winches", WinchSounds.Declare, _keys);      // played from the client's tick, which is that feature's hook
        _saving = Feature.Define("Saving of winches and cables", Saving.Declare);
        _wind = Feature.Define("Storms blow on cables", _ => { }, _physics);
        _damage = Feature.Define("Shots and explosions cut cables", Damage.Declare, _physics);
        Notices.Declare();
    }

    public static void InWind(Action what) => _wind.Run(what);

    /// <summary>Has .NET translate the plugin's own part of a tick before the first one. Runs nothing of it.</summary>
    public static int Prepare()
    {
        int done = 0;
        foreach (var type in new[] { typeof(Tethers), typeof(BodyReader), typeof(Magnet), typeof(GridPower), typeof(Access), typeof(Readings), typeof(BuildGuard), typeof(Damage), typeof(Storms), typeof(Saving), typeof(SavedText), typeof(SavedWinch), typeof(SavedCable), typeof(Sounds.Hearing), typeof(Sounds.SoundRules), typeof(WinchSounds), typeof(WinchVoices), typeof(WinchLook), typeof(CableLook), typeof(Looks.RopeMesh), typeof(Looks.WinchPose), typeof(Looks.HeadLook), typeof(Looks.Lamps) }.SelectMany(t => t.GetNestedTypes(System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public).Append(t)))
            foreach (var method in type.GetMethods((System.Reflection.BindingFlags)0x3E))      // declared here, static or not, public or not
                if (!type.ContainsGenericParameters && !method.ContainsGenericParameters && !method.IsAbstract)
                    try { System.Runtime.CompilerServices.RuntimeHelpers.PrepareMethod(method.MethodHandle); done++; }
                    catch (Exception ex) { Log.Write($"Not prepared: {type.Name}.{method.Name}: {ex.Message}"); }
        return done;
    }

    /// <summary>Engine thread, once a second.</summary>
    public static void Tick()
    {
        SettingsFile.Check();
        if (Sessions.Client == null) CableLook.Clear();      // no tick of that world comes any more
        if (_sound.On) _sound.Run(() => WinchSounds.Check(Sessions.Client)); else WinchSounds.Stop("switched off");
        _physics.Run(() =>
        {
            PauseManager? pause = null;
            if (Sessions.Server is { } server && Singleton<VRageCore>.Instance.Engine?.Scene?.UserObject is GameCoreScene core)
                pause = (core.GameServer?.TryGet<WorldSessionComponent>() is { } world && ReferenceEquals(world.OwnedSession, server) ? world
                    : core.Entities.Select(e => e.TryGet<WorldSessionComponent>()).FirstOrDefault(w => ReferenceEquals(w?.OwnedSession, server)))?.Pause;
            if (!ReferenceEquals(Sessions.Server, _pauseOf))
            {
                _pauseOf = Sessions.Server;
                if (_pauseOf != null)
                    Log.Write(pause != null ? "READY cables work in this world" : "WAITING the world's pause state is not known: no cable can work until it is");
            }
            else if (pause != null && Volatile.Read(ref _serverPause) == null)
                Log.Write("READY cables work in this world");
            Volatile.Write(ref _serverPause, pause);
        });
    }

    private static void ServerTick(Scene __instance)
    {
        if (Sessions.Server is not { } server || !ReferenceEquals(server.Scene, __instance))
            return;
        try { Tethers.Tick(server, paused: !(Volatile.Read(ref _serverPause) is { IsPaused: false } pause && ReferenceEquals(pause.Scene, __instance))); }      // not known yet = paused
        catch
        {
            Tethers.StopPower();
            throw;      // the core switches the feature off and says so
        }
    }

    private static void AfterServerTick(Scene __instance)
    {
        if (Sessions.Server is { IsUnloading: false } server && ReferenceEquals(server.Scene, __instance))
            Showing.Add(server);
    }

    private static void ClientTick(Scene __instance)
    {
        if (Sessions.Client is not { } client || !ReferenceEquals(client.Scene, __instance))
            return;
        if (client.IsUnloading || Sessions.Server is not { } server)
        {
            _shown = null;
            CableLook.Clear();
            return;
        }
        Place(client);
        _ropes.Run(ShowRopes);
        if (!_ropes.On) CableLook.Clear();
        _sound.Run(() => WinchSounds.Update(client, _shown?.View, _shown?.Cables));
        var keys = _keySet ??= new(new("end", "Keyboard::Numpad1"), new("head", "Keyboard::Numpad7"), new("push", "Keyboard::Numpad3"), new("longer", "Keyboard::Numpad8"),
            new("shorter", "Keyboard::Numpad2"), new("next", "Keyboard::Numpad5"), new("switch", "Keyboard::Numpad4"), new("gridSwitch", "Keyboard::Numpad9"),
            new("faster", "Keyboard::NumpadAdd"), new("slower", "Keyboard::NumpadSubtract"), new("release", "Keyboard::NumpadDecimal"), new("releaseAll", "Keyboard::Numpad0"), new("storm", "Keyboard::Numpad6"));
        var engine = Singleton<VRageCore>.Instance.Engine;
        var window = engine.Single<IPlatformWindows>().Window;
        var keyboard = engine.Get<InputEngineComponent>().DeviceManager.Keyboard;
        foreach (var key in keys.All)
            key.Read(keyboard, SettingsFile.Current.TestKeys && window.IsActive && !window.ShowCursor);      // the cursor shows in every menu
        void Send(Tethers.Ask what)
        {
            var camera = RenderEngineComponent.Instance.RenderContracts.GetSettings().CameraTransform;
            Tethers.Send(new(server, what, camera.Position, camera.Orientation * new Vector3(0, 0, -1), _press));
        }
        if (keys.End.Pressed) Send(Tethers.Ask.End);
        if (keys.Head.Pressed) Send(Tethers.Ask.Head);
        if (keys.Push.Pressed) Send(Tethers.Ask.Push);
        if (keys.Next.Pressed) Send(Tethers.Ask.Next);
        if (keys.Switch.Pressed) Send(Tethers.Ask.Switch);
        if (keys.GridSwitch.Pressed) Send(Tethers.Ask.GridSwitch);
        if (keys.Faster.Pressed) Send(Tethers.Ask.Faster);
        if (keys.Slower.Pressed) Send(Tethers.Ask.Slower);
        if (keys.ReleaseLast.Pressed) Send(Tethers.Ask.ReleaseLast);
        if (keys.ReleaseAll.Pressed) Send(Tethers.Ask.ReleaseAll);
        if (keys.Storm.Pressed) Send(Tethers.Ask.Storm);
        bool winding = keys.Longer.Held != keys.Shorter.Held;       // the server makes the steps, evenly
        if (keys.Longer.Pressed || keys.Shorter.Pressed) _press++;
        if (winding) Send(keys.Longer.Held ? Tethers.Ask.Out : Tethers.Ask.In);
        else if (_winding) Send(Tethers.Ask.Stop);
        _winding = winding;
    }

    // ------------------------------------------------------------------------------------------------ building

    private static PropertyInfo? _canPlace;
    private static FieldInfo? _support, _supportSize;
    private static WorldTransform _previewAt;       // client thread: where the preview was last looked at
    private static long _refusedAt, _refusalSaid;   // any thread

    /// <summary>
    /// The game's own answer to "may these blocks be there?", asked for everything that is built or pasted on a grid, projected or brought back by undo, in
    /// Creative and in Survival alike. A cable is in the way like another grid is. Only on the server, which decides: the client keeps the answers for a place, and a
    /// cable moves. The first block of a NEW grid the server puts down without asking (4.1.1): <see cref="MayBeFirst"/>.
    /// </summary>
    private static void MayBeBuilt(Session session, ColliderQueryArgs collisionTest, ref CubeGridComponent? possibleGridMerge, ref BuildResultEnum __result)
    {
        if (!ReferenceEquals(session, Sessions.Server) || Tethers.Shown is not { } view || !ReferenceEquals(view.Server, session) || collisionTest.Collider is not { } blocks)
            return;
        if (InTheWay(blocks, collisionTest.Transform, view, null, null) is not { } what)
            return;
        __result |= BuildResultEnum.FailedOccupiedCollision;
        possibleGridMerge = null;       // else "it only touches the grid it merges with" would let it pass
        SayRefused(collisionTest.Transform.Position, what);
    }

    /// <summary>
    /// The server is about to put down a new grid, one block or a pasted ship. Nothing is placed if a cable is in the way, which is also the game's own answer when
    /// the block limit is reached. The preview has said no before; this counts when the cable moved in between.
    /// </summary>
    private static bool MayBeFirst(PlacementRequestTarget target, ref Keen.VRage.Library.Threading.Task<(Entity AffectedGrid, BoundingBoxI PlacedAABB, int PlacedBlocks)?> __result)
    {
        if (target.Grid != null || target.Bundle is not { } grid || Sessions.Server is not { } server || Tethers.Shown is not { } view || !ReferenceEquals(view.Server, server))
            return true;
        var place = grid.RootBuilders[0].OB<WorldTransformComponent, WorldTransformComponentObjectBuilder>().Transform;
        var (blocks, boxes) = ComplexTopologyAggregator.BuildPreviewCollider(grid, server.Get<IPhysics>(), ComplexTopologyAggregator.IncludedParts.All);
        string? what;
        try { what = InTheWay(blocks, place, view, null, null); }
        finally
        {
            foreach (var box in boxes) box.Dispose();       // as the game does it: the boxes are ours, other shapes in it are the blocks' own
            blocks.Dispose();
        }
        if (what == null)
            return true;
        SayRefused(place.Position, what);
        __result = Keen.VRage.Library.Threading.Task.FromResult<(Entity AffectedGrid, BoundingBoxI PlacedAABB, int PlacedBlocks)?>(null);
        return false;
    }

    private static void SayRefused(Vector3D at, string what)
    {
        Refused();
        long now = Stopwatch.GetTimestamp(), said = Volatile.Read(ref _refusalSaid);
        if (said != 0 && Stopwatch.GetElapsedTime(said, now).TotalSeconds < 5)
            return;     // a welder held on a projected block asks again and again
        Volatile.Write(ref _refusalSaid, now);
        Log.Write($"BUILDING refused at {at}: {what} is in the way");
    }

    /// <summary>The client's preview, every frame: red, and a click does nothing. By the cables as they are seen.</summary>
    private static void MayBeBuiltPreview(BlockPlacementValidation __instance, ActiveBundleData activePrefab, in BlockPlacerEntityComponent.TransformsData transforms)
    {
        _previewAt = transforms.SnappedTransform;
        if (_shown is not { } shown || !ReferenceEquals(shown.View.Server, Sessions.Server) || activePrefab == null)
            return;
        if (InTheWay(activePrefab.MainCollider, transforms.SnappedTransform, shown.View, shown.Cables, shown.Parts) == null
            && (activePrefab.SubgridCollider.GetInstanceCount() == 0 || InTheWay(activePrefab.SubgridCollider, transforms.SnappedTransform, shown.View, shown.Cables, shown.Parts) == null))
            return;
        Refuse(__instance);
    }

    /// <summary>In Survival the game puts a column of supports under a block in the air. Asked right after the preview of that block.</summary>
    private static void MayBeSupportedPreview(BlockPlacementValidation __instance, BlockPlacementSupports supports)
    {
        if (supports.Supports is not { } column || _shown is not { } shown || !ReferenceEquals(shown.View.Server, Sessions.Server))
            return;
        var one = (IPhysicsCollider)_support!.GetValue(supports)!;
        int size = (int)_supportSize!.GetValue(supports)!;
        var place = _previewAt;
        for (int i = 0; i < column.Length; i++)
        {
            place.Position = CubeGridCoords.GridToWorld(column.Position + column.Direction * (i * size), _previewAt);
            if (InTheWay(one, place, shown.View, shown.Cables, shown.Parts) == null)
                continue;
            Refuse(__instance);
            return;
        }
    }

    private static void Refuse(BlockPlacementValidation preview)
    {
        _canPlace!.SetValue(preview, preview.CanPlace | BuildResultEnum.FailedOccupiedCollision);
        Refused();
    }

    /// <summary>Asked every frame while a block is held in a cable: said once, and again only after it was clear for a while.</summary>
    private static void Refused()
    {
        long now = Stopwatch.GetTimestamp(), before = Interlocked.Exchange(ref _refusedAt, now);
        if (before == 0 || Stopwatch.GetElapsedTime(before, now).TotalSeconds > 3)
            Notices.Warn("A cable is in the way");
    }

    /// <summary>The first cable, part of a broken one or head that is where the blocks would be.</summary>
    /// <param name="cables">Where the cables are, if not where the solver has them.</param>
    private static string? InTheWay(IPhysicsCollider blocks, WorldTransform place, Tethers.View view, Vector3D[][]? cables, Vector3D[][]? parts)
    {
        for (int i = 0; i < view.Cables.Length; i++)
        {
            var c = view.Cables[i];
            if (c.Winch.Head is HeadState.Docked or HeadState.Gone)
                continue;       // nothing of it is outside
            var nodes = cables?[i] ?? (c.Nodes.Length > 1 ? c.Nodes : [c.A.Point, c.B.Point]);
            if (BuildGuard.Through(blocks, place, nodes, c.Winch.CableRadius))
                return $"cable {c.Id}";
            if (c.Winch.Head != HeadState.Fixed && BuildGuard.Through(blocks, place, [nodes[^1], nodes[^1]], c.Winch.HeadRadius))
                return $"the head of cable {c.Id}";
        }
        for (int i = 0; i < view.Parts.Length; i++)
        {
            var nodes = parts?[i] ?? view.Parts[i].Nodes;
            if (BuildGuard.Through(blocks, place, nodes, view.Parts[i].Radius) || view.Parts[i].HeadFacing != null && BuildGuard.Through(blocks, place, [nodes[^1], nodes[^1]], view.Parts[i].HeadRadius))
                return "a part of a broken cable";
        }
        return null;
    }

    // ------------------------------------------------------------------------------------------------ temporary display

    private static readonly ColorSRGB LockedColor = new(90, 255, 110), BrokenColor = new(255, 70, 60), SlackColor = new(90, 200, 255), SteelColor = new(165, 170, 178), TautColor = new(255, 140, 40), MarkColor = new(255, 255, 80), TextColor = new(255, 255, 255);

    /// <param name="Cables">The nodes of each cable, moved with the client's grids; only the two ends for a straight one.</param>
    /// <param name="Facings">Which way each head looks, turned with the client's grid while it holds one.</param>
    private sealed record Placed(Tethers.View View, Vector3D[][] Cables, Vector3D[] Facings, Vector3D[][] Parts, Vector3D? Marked);
    private static Placed? _shown;      // client thread

    /// <summary>
    /// The client shows grids a moment later than the server moves them: the ends follow the client's own grids, and the nodes between them follow the ends,
    /// each by its share, or on a free cable by how much it flies along with the winch. Apart from that they are where the solver has them.
    /// </summary>
    private static void Place(Session client)
    {
        Tethers.View? now = null;
        _smooth.Run(() => now = Showing.Now(client));
        if ((now ?? Tethers.Shown) is not { } view)
        {
            _shown = null;
            _look.Run(() => WinchLook.Update(client.Scene, RenderEngineComponent.Instance.RenderContracts, null, [], [], [], (_, _) => null));
            if (!_look.On) WinchLook.Clear();
            return;
        }
        ReadBumps();
        var grids = new List<(int Id, WorldTransform At)>();
        if (view.Cables.Length > 0 || view.Parts.Length > 0 || view.Marked != null)
            foreach (var grid in client.GetEntitiesOfType<CubeGridComponent>())
                grids.Add((GridHelper.GetGridId(grid.Data), grid.Data.GetWorldTransform()));
        Vector3D Where(Tethers.EndView end) => grids.Where(g => g.Id == end.GridId && g.Id >= 0).Select(g => WorldTransform.Transform((Vector3D)end.Local, g.At))
            .DefaultIfEmpty(end.Point).MinBy(p => (p - end.Point).LengthSquared());        // the nearest: a preview may carry the same number
        Vector3D[] Nodes(Tethers.EndView endA, Tethers.EndView endB, Vector3D[] simulated, Vector3D[]? moved)
        {
            Vector3D a = Where(endA), b = endB.GridId < 0 ? endB.Point + a - endA.Point : Where(endB);        // the head hangs on no grid: as late as the winch
            int last = simulated.Length - 1;
            if (last < 1)
                return [a, b];
            var nodes = new Vector3D[last + 1];
            Vector3D lateA = a - simulated[0], lateB = b - simulated[last];
            CableLook.Late(lateA.Length());
            for (int i = 0; i <= last; i++)
                nodes[i] = simulated[i] + (endB.GridId < 0 && moved?.Length == last + 1 ? lateA * RopeLine.Along(moved[i], moved[0]) : lateA + (lateB - lateA) * ((double)i / last));
            return nodes;
        }
        Vector3D Facing(Tethers.CableView c) => c.Winch.FacingOnB is { } on && c.B.GridId >= 0
            ? grids.Where(g => g.Id == c.B.GridId).OrderBy(g => (g.At.Position - c.B.Point).LengthSquared()).Select(g => (Vector3D)WorldTransform.TransformDirection(on, g.At)).DefaultIfEmpty(c.Winch.Facing).First() : c.Winch.Facing;
        var shown = _shown = new(view, [.. view.Cables.Select(c => Nodes(c.A, c.B, c.Nodes, c.Moved))], [.. view.Cables.Select(Facing)], [.. view.Parts.Select(p => Nodes(p.A, p.B, p.Nodes, p.Moved))], view.Marked is { } m ? Where(m) : null);
        _look.Run(() => WinchLook.Update(client.Scene, RenderEngineComponent.Instance.RenderContracts, view, shown.Cables, shown.Facings, shown.Parts,
            (id, near) => grids.Where(g => g.Id == id).OrderBy(g => (g.At.Position - near).LengthSquared()).Select(g => (WorldTransform?)g.At).FirstOrDefault()));
        if (!_look.On) WinchLook.Clear();
    }

    /// <summary>How far the game draws the ground out of its real place, by its own settings; nothing when the player's graphics settings leave the bumps out.</summary>
    private static Bumps.Heights _bumps;
    private static int _bumpsIn;
    private static bool _noBumps;
    private static void ReadBumps()
    {
        if (_noBumps || _bumpsIn-- > 0)
            return;
        _bumpsIn = 60;      // the player may change the graphics settings while playing
        try { _bumps = TerrainBumps(); }
        catch (Exception e)
        {
            (_noBumps, _bumps) = (true, default);
            Log.Write($"The game does not say how it draws the ground, cables on it may look sunken: {e.GetType().Name}: {e.Message}");
        }
    }
    private static Bumps.Heights TerrainBumps()
    {
        var s = Singleton<VRageCore>.Instance.Engine.Get<TriplanarMaterialsComponent>().TriplanarSettings;
        return s.TessellationEnabled ? new(Math.Max(0, s.TessellationDisplacementOffset + s.TessellationDisplacementRange), Math.Max(0, s.TessellationCliffDisplacementOffset + s.TessellationCliffDisplacementRange),
            s.TessellationFadeOutBegin, s.TessellationFadeOutEnd) : default;
    }

    /// <summary>
    /// The cable as thick as it is, but never thinner than can be seen. A smooth curve through the simulated nodes; it is divided further only where
    /// it would show corners: at sharp bends and close to the camera.
    /// </summary>
    private static void DrawCable(UI3DSessionComponent ui, Vector3D[] nodes, Bumps.Place[] onGround, double radius, Vector3D eye, ColorSRGB color)
    {
        var heights = _bumps;
        double Nearer(int i) => i < onGround.Length ? Bumps.Nearer(nodes[i], onGround[i], eye, heights) : 0;
        const double pixel = 0.001;         // about this share of the distance; only decides how finely to draw
        const float thinnest = 1.25f;       // half the width, in pixels
        void Piece(Vector3D from, Vector3D to, double nearFrom, double nearTo)
        {
            if ((to - from).LengthSquared() < 1e-8)
                return;
            (from, to) = (from + (eye - from) * nearFrom, to + (eye - to) * nearTo);
            double radius1 = radius * (1 - (nearFrom + nearTo) / 2);
            bool close = radius1 > thinnest * pixel * Math.Max((from - eye).Length(), (to - eye).Length());
            ui.DrawLine((Vector3)(from - eye), color, (Vector3)(to - eye), color, close ? (float)radius1 : thinnest, UI3DSessionComponent.DepthBehavior.InFront, constantThickness: !close);
        }
        for (int i = 0; i + 1 < nodes.Length; i++)
        {
            var (a, b, slopeA, slopeB) = CableEnd.Piece(nodes, i);
            var step = b - a;
            double corner = Math.Max((slopeA - step).Length(), (slopeB - step).Length()) / 4;       // how far the curve leaves the straight piece, at most
            double near = Math.Max(1, Math.Min((a - eye).Length(), (b - eye).Length()) - step.Length() / 2);
            int parts = (int)Math.Clamp(Math.Ceiling(Math.Sqrt(corner / (pixel * near))), 1, 12);
            var from = a;
            double nearA = Nearer(i), nearB = Nearer(i + 1), nearFrom = nearA;
            for (int p = 1; p <= parts; p++)
            {
                double u = (double)p / parts;
                var to = p == parts ? b : CableEnd.Hermite(a, slopeA, b, slopeB, u);
                double nearTo = nearA + (nearB - nearA) * u;
                Piece(from, to, nearFrom, nearTo);
                (from, nearFrom) = (to, nearTo);
            }
        }
    }

    /// <summary>Every cable and every part of a broken one as a steel rope: along the line the winch's look has for it, else through its nodes.</summary>
    private static void ShowRopes()
    {
        if (!CableLook.Ready)
            return;
        CableLook.Begin();
        if (_shown is { } shown)
        {
            var render = RenderEngineComponent.Instance.RenderContracts;
            var eye = render.GetSettings().CameraTransform.Position;
            for (int i = 0; i < shown.View.Cables.Length; i++)
            {
                var c = shown.View.Cables[i];
                if (_look.On && WinchLook.Guided.TryGetValue(c.Id, out var line))
                {
                    if (line != null)
                        CableLook.Show(render, c.Id, 0, line.Points, line.Node, c.OnGround, _bumps, c.Winch.CableRadius, line.Side, eye, line.Nozzle, line.Neck, CableEnd.Steel(shown.Cables[i], c.From, line.Points));
                }
                else if (c.Winch.Head != HeadState.Gone)
                    CableLook.Show(render, c.Id, 0, shown.Cables[i], null, c.OnGround, _bumps, c.Winch.CableRadius, null, eye, steel: c.From);
            }
            for (int i = 0; i < shown.View.Parts.Length; i++)
            {
                var p = shown.View.Parts[i];
                var torn = !_look.On ? null : p.HeadFacing != null ? WinchLook.Torn.GetValueOrDefault(p.Id) : p.A.GridId >= 0 ? WinchLook.Hanging.GetValueOrDefault(p.Id) : null;
                int part = 1;
                for (int k = 0; k < i; k++)
                    if (shown.View.Parts[k].Id == p.Id) part++;
                CableLook.Show(render, p.Id, part, torn?.Points ?? shown.Parts[i], torn?.Node, p.OnGround, _bumps, p.Radius, torn?.Side, eye, torn?.Nozzle ?? 0, torn?.Neck ?? 0, torn == null ? p.From : CableEnd.Steel(shown.Parts[i], p.From, torn.Points));
            }
        }
        CableLook.End();
    }

    private static void Draw(UI3DSessionComponent __instance)
    {
        if (_shown is not { } shown || !ReferenceEquals(shown.View.Server, Sessions.Server))
            return;
        var view = shown.View;
        bool readings = SettingsFile.Current.ShowReadings;       // for diagnosis only: without it nothing is drawn but the cable itself, and that only if the rope is missing
        bool message = readings && view.Message != null && Stopwatch.GetElapsedTime(view.MessageAt).TotalSeconds < 6;
        if (view.Cables.Length == 0 && view.Marked == null && !message)
            return;
        void Cross(Vector3D at, ColorSRGB color)
        {
            if (!readings) return;
            foreach (var axis in new Vector3D[] { new(.25, 0, 0), new(0, .25, 0), new(0, 0, .25) })
                __instance.DrawLine(at - axis, color, at + axis, color, 3f, UI3DSessionComponent.DepthBehavior.Both);
        }
        static Bumps.Place[] On(WinchLook.Line line, Bumps.Place[] ground) => ground.Length == 0 ? [] : [.. line.Node.Select(k => k < ground.Length ? ground[k] : default)];
        bool lines = !_ropes.On || !CableLook.Ready;
        for (int i = 0; i < view.Cables.Length; i++)
        {
            if (_look.On && WinchLook.Guided.TryGetValue(view.Cables[i].Id, out var line))
            {
                if (line != null && lines)
                    DrawCable(__instance, line.Points, On(line, view.Cables[i].OnGround), view.Cables[i].Winch.CableRadius, __instance.CameraTransform, SteelColor);
                continue;
            }
            if (view.Cables[i].Winch.Head == HeadState.Gone)
            {
                Cross(shown.Cables[i][0], view.Cables[i].Winch.State == WinchState.NoCable ? SteelColor : BrokenColor);
                continue;
            }
            bool taut = readings && view.Cables[i].State == TetherState.Taut;
            if (lines) DrawCable(__instance, shown.Cables[i], view.Cables[i].OnGround, view.Cables[i].Winch.CableRadius, __instance.CameraTransform, taut ? TautColor : SteelColor);
            Cross(shown.Cables[i][0], taut ? TautColor : SlackColor);
            Cross(shown.Cables[i][^1], taut ? TautColor : SlackColor);
            if (view.Cables[i].Winch is { Head: not HeadState.Fixed } winch)
                DrawHead(shown.Cables[i][^1], shown.Facings[i], (float)winch.HeadRadius, winch.Magnet switch { MagnetState.Locked => LockedColor, MagnetState.Attracting or MagnetState.Ready => TautColor, MagnetState.Seeking => SlackColor, _ => MarkColor });
        }
        for (int i = 0; i < view.Parts.Length; i++)
        {
            bool own = _look.On && WinchLook.Guided.ContainsKey(view.Parts[i].Id);
            var torn = own && view.Parts[i].HeadFacing != null ? WinchLook.Torn.GetValueOrDefault(view.Parts[i].Id) : null;
            if (lines) DrawCable(__instance, torn?.Points ?? shown.Parts[i], torn == null ? view.Parts[i].OnGround : On(torn, view.Parts[i].OnGround), view.Parts[i].Radius, __instance.CameraTransform, own || !readings ? SteelColor : BrokenColor);
            if (!own && view.Parts[i].HeadFacing is { } facing)
                DrawHead(shown.Parts[i][^1], facing, (float)view.Parts[i].HeadRadius, BrokenColor);
        }
        // For the tests, and if the head's model cannot be shown: a round plate, the magnet's face, and a tip where the cable goes in. As large as the head that touches things.
        void DrawHead(Vector3D at, Vector3D facing, float radius, ColorSRGB color)
        {
            if (!readings && _look.On) return;
            if (!(facing.LengthSquared() > 1e-6))
                facing = new Vector3D(0, -1, 0);
            var side = Vector3D.Normalize(facing.Cross(Math.Abs(facing.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
            var other = facing.Cross(side);
            Vector3D plate = at + facing * radius, tip = at - facing * radius;
            const int corners = 8;
            Vector3D Round(int k) => plate + (side * Math.Cos(k * 2 * Math.PI / corners) + other * Math.Sin(k * 2 * Math.PI / corners)) * radius;
            for (int k = 0; k < corners; k++)
            {
                __instance.DrawLine(Round(k), color, Round(k + 1), color, 3f, UI3DSessionComponent.DepthBehavior.Both);
                if (k % 2 == 0)
                    __instance.DrawLine(Round(k), color, tip, color, 3f, UI3DSessionComponent.DepthBehavior.Both);
            }
        }
        if (shown.Marked is { } marked)
            Cross(marked, MarkColor);
        if (!readings)
            return;
        var camera = RenderEngineComponent.Instance.RenderContracts.GetSettings().CameraTransform;
        Vector3D Screen(double right, double up) => camera.Position + (Vector3D)(camera.Orientation * new Vector3((float)right, (float)up, -3));
        double y = 1.1;
        void Line(string text, ColorSRGB color) { __instance.AddText(Screen(0, y), text, color, null, 0.7f); y -= 0.11; }
        if (message)
            Line(view.Message!, MarkColor);
        if (view.Cables.Length == 0)
            return;
        Line(FormattableString.Invariant($"{view.Cables.Length} winches, {view.Stats.Taut} taut, {view.Stats.Iterations} rounds, {view.Stats.Microseconds:0} us, surfaces {view.Stats.SurfaceMicroseconds:0} us, {view.Stats.Contacts} contacts, surroundings {view.Stats.AroundMicroseconds:0} us"), TextColor);
        foreach (var c in view.Cables.TakeLast(4))
        {
            var w = c.Winch;
            var color = w.State == WinchState.BrokenCable ? BrokenColor : w.Unstable || w.State is WinchState.Stalled or WinchState.NoPower or WinchState.BrakeOverload or WinchState.MagneticOverload ? TautColor : w.Selected ? SlackColor : SteelColor;
            string state = Tethers.Words(w.State);
            if (w.State is WinchState.BrokenCable or WinchState.NoCable)
            {
                Line($"{(w.Selected ? "> " : "")}{c.Id}: {Tethers.NameOf(w.Kind)}, {state} - {w.Failure}", color);
                continue;
            }
            Line(FormattableString.Invariant($"{(w.Selected ? "> " : "")}{c.Id}: {Tethers.NameOf(w.Kind)}, {state}{(w.On ? "" : " (off)")}{(w.Trouble == null ? "" : $" - {w.Trouble}")}   head {w.Head}, magnet {w.Magnet}{(w.Magnet == MagnetState.Locked ? $" {w.MagnetLoad / 1000:0.0} kN, {w.MagnetUse:P0}" : "")}   length {w.Length:0.00} of {w.MaxLength:0} m   {w.Speed:+0.00;-0.00;0.00} m/s   tension {c.TensionA / 1000:0.0} of {w.Strength / 1000:0} kN"), color);
            Line(FormattableString.Invariant($"motor {w.Power / 1000:0.0} kW, load {w.Load:P0}, used {w.Electricity / 1000:0} kJ   brake {(w.Brake ? "ON" : "open")}, {w.BrakeLoad:P0}   distance {c.Distance:0.00}  sag {c.Sag:0.00} m{(w.Misses == 0 ? "" : $"   {w.Misses} not exact")}"), color);
        }
    }
}
