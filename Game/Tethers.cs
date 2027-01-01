using System.Collections.Concurrent;
using Keen.Game2.Simulation.GameSystems.ProjectileSystems;
using Keen.Game2.Simulation.WorldObjects.Shared;
using Keen.Game2.Simulation.GameSystems.GridId;
using Keen.Game2.Simulation.GameSystems.Movement;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.MechanicalBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeGrids;
using Keen.Game2.Simulation.WorldObjects.CubeGrids.Physicss;
using Keen.Game2.Simulation.WorldObjects.Characters;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.GameSystems.Gravity;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.Core.Game.GameSystems.SpaceProbe;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.DCS.Signals;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Data;
using Keen.VRage.Physics.Queries;
using Keen.VRage.Physics.Triggers;
using Keen.VRage.Voxels.Components;
using SE2Core;
using SE2TetherWorks.Looks;
using SE2TetherWorks.Solver;
using SE2TetherWorks.Sounds;

namespace SE2TetherWorks.Game;

/// <summary>
/// The cables of the running world, on the server. Everything here runs in the server scene's tick, before the game's own jobs: thrusters,
/// dampeners and Havok then work with speeds the cable has already changed, like with any other force.
/// </summary>
internal static class Tethers
{
    public enum Ask { End, Head, Push, ReleaseLast, ReleaseAll, Out, In, Stop, Next, Switch, GridSwitch, Faster, Slower, Storm }
    /// <param name="Press">Counts the presses of the keys for out and in: as long as one is held, it is one command.</param>
    public readonly record struct Command(Session Server, Ask What, Vector3D Eye, Vector3 Look, int Press);

    /// <summary>One fixed point: a grid, a place on it and the direction away from its surface, both in the grid's own coordinates, and the block there.</summary>
    private sealed class End(Entity grid, Entity block, Vector3 local, Vector3 outwards)
    {
        public Entity Grid => grid;
        public Entity Block => block;
        public Vector3 Local => local;
        /// <summary>Its number when the cable was fixed; a grid that is gone cannot be asked any more.</summary>
        public int Id { get; } = GridHelper.GetGridId(grid.Data);
        public Vector3D Point => WorldTransform.Transform((Vector3D)local, grid.Data.GetWorldTransform());
        public Vector3D Outwards => (Vector3D)WorldTransform.TransformDirection(outwards, grid.Data.GetWorldTransform());
        public EndView View => new(GridHelper.GetGridId(grid.Data), local, Point);
    }
    /// <summary>
    /// A winch at end A with its cable. End B: the grid that the cable is fixed to (tests) or that the head holds on to; null while the head hangs free or is
    /// in the housing. Without a winch block only for tests.
    /// </summary>
    /// <param name="magnet">The head in the world; none for a fixed cable.</param>
    private sealed class Cable(Winch winch, End a, End? b, GridPower power, WinchBlockComponent? block, Magnet? magnet)
    {
        public CableKind Kind { get; } = block?.Kind ?? CableKind.Medium;
        /// <summary>The settings with the values of its class, as the file has them now.</summary>
        public TetherSettings Own => OwnOf(Kind);
        /// <summary>What still flies about of its last cable, and with it the head it had.</summary>
        public Rest? Left;
        public WinchBlockComponent? Block => block;
        public Winch Winch => winch;
        public GridPower Power => power;
        /// <summary>Null while the head is in the housing or its guide: then there is no cable outside.</summary>
        public Tether? Tether => winch.Cable;
        public int Id => winch.Id;
        public End A => a;
        public End? B { get; set; } = b;
        public Magnet? Magnet { get; set; } = magnet;
        public bool GroundSaid;
        public string? LiesOn;      // for the log
        public Entity? HeldGround;
        public double LiesQuiet;
        public int BodyA = -1;
        public Judge? Judge;
        public Solids.Region Around { get; } = new();
        public double TouchQuiet;   // seconds until the log may say again that the cable touches something
        public (int Ticks, Vector3D Sum, double Most, double Fast, double Turns, double Mass) Push;
        public double PushQuiet;
        public bool Touched;
        public bool WasTaut;
        public int Logged;
        public double Quiet;        // seconds until the next catch may be logged
        public bool Described;
        // the keys: the client repeats it while one is held, and without news the winch is let go; only a new press takes it again
        public int Press;
        public double HeldFor;
        public int Quieter;         // ticks until the panel's readings may change again
        // since the drum began to turn, for the log
        public bool Moving;
        public (double Length, double Lowest, double Highest, int Catches, double Electricity, double Work, double Heat, double Seconds) Since;
        public (WinchState State, HeadState Head) Said = (winch.State, winch.HeadState);
        public int Resets;
        public (MagnetState Magnet, string? Trouble) SaidMagnet = (winch.Magnet, null);
        // ticks the solver did not get exact, for the log
        public int Misses, GraveMisses;
        public double MissesQuiet;
        public bool Unstable;
        // a load that swings near the limit makes the brake slip again and again
        public double OverloadQuiet;
        // for the ear only
        public Hearing Ears { get; } = new(winch.Id);
        public Heard? Heard;
        public Vector3D BrokeAt;
    }

    /// <summary>The parts of a broken cable until they are taken away. "B": what its head holds, or what the cable was fixed to.</summary>
    private sealed class Rest(Stump stump, Magnet? magnet, End? b)
    {
        public Stump Stump => stump;
        public Magnet? Magnet => magnet;
        public End? B { get; set; } = b;
        public Solids.Region Near { get; } = new();
        public Solids.Region Far { get; } = new();
    }

    public readonly record struct EndView(int GridId, Vector3 Local, Vector3D Point);
    /// <param name="Nodes">The simulated cable itself, end A first. Empty for the straight cable without mass.</param>
    /// <param name="Edges">Which nodes stand on an edge that the cable runs over.</param>
    /// <param name="B">Its grid is -1 when it is the head.</param>
    /// <param name="Free">So much of the cable before the head touches nothing, m. Only for the drawing.</param>
    /// <param name="Clear">The same after the winch.</param>
    public sealed record CableView(int Id, EndView A, EndView B, TetherState State, double Length, double Distance, double Speed, double Tension, double TensionA, double TensionB, double Peak, double Sag, Vector3D[] Nodes, bool[] Edges, Bumps.Place[] OnGround, WinchView Winch, Heard? Heard, double Free, double Clear)
    {
        /// <summary>How far each point went in the tick; null when it is drawn as the tick has it. Only for the drawing.</summary>
        public Vector3D[]? Moved { get; init; }
        /// <summary>Where it touches something, by the tick's own nodes. Only for the drawing.</summary>
        public RopeLine.Rest[]? Rests { get; init; }
        /// <summary>How much steel is in each piece. Only for the drawing.</summary>
        public double[]? Steel { get; init; }
        /// <summary>How much steel is between each point of the line and the head. Only for the drawing.</summary>
        public double[]? From { get; init; }
    }
    /// <param name="Speed">How fast cable comes out, m/s, negative = goes in.</param>
    public sealed record WinchView(bool Selected, bool On, WinchState State, HeadState Head, double Length, double MaxLength, double Speed, double Power, double Electricity, double Load, bool Brake, double BrakeLoad, string? Trouble, int Misses, bool Unstable, MagnetState Magnet, double MagnetLoad, double MagnetUse, Vector3D Facing, Vector3? FacingOnB, double HeadRadius, CableKind Kind, double CableRadius, double Strength, string? Failure, Lamp Lamp, int Resets);
    /// <summary>One part of a broken cable. Grid -1: a loose end or the head.</summary>
    /// <param name="HeadFacing">Null where there is no head on it.</param>
    public sealed record PartView(int Id, EndView A, EndView B, Vector3D[] Nodes, bool[] Edges, Bumps.Place[] OnGround, double Radius, Vector3D? HeadFacing, double HeadRadius, double Free, double Clear)
    {
        public Vector3D[]? Moved { get; init; }
        public RopeLine.Rest[]? Rests { get; init; }
        /// <summary>How much steel is in each piece. Only for the drawing.</summary>
        public double[]? Steel { get; init; }
        /// <summary>How much steel is between each point of the line and the head. Only for the drawing.</summary>
        public double[]? From { get; init; }
    }
    /// <summary>What the client shows. Immutable; replaced every tick.</summary>
    public sealed record View(Session Server, EndView? Marked, CableView[] Cables, PartView[] Parts, SolverStats Stats, string? Message, long MessageAt);

    private static readonly ConcurrentQueue<Command> Commands = new();
    private static View? _view;

    // server thread
    private static Session? _session;
    private static BodyReader? _reader;
    private static IPhysics? _physics;
    private static Solids? _solids;
    private static Hinges? _hinges;
    private static readonly Joints Joined = new();
    private static Lands? _lands;
    private static Ground? _ground;
    private static Storms? _storms;
    private static int _groundTurn;
    private static IVelocityLimitProvider? _limits;
    private static readonly List<Cable> Cables = [];
    private static readonly List<Tether> Solving = [];
    private static readonly HashSet<Entity> Gone = [];
    private static readonly List<(Entity Entity, Action<Entity> Handler)> Watched = [];
    /// <summary>Which new grids broke off which watched one since the last tick.</summary>
    private static readonly List<(Entity From, Entity Part)> Splits = [];
    private static End? _first;
    private static readonly object Keys = new();      // who holds a winch when a key does
    private static int _selected = All;      // number of a winch, or all of them
    private const int All = -1;
    private static int _lastId;
    private static int _timed;               // the first ticks with a cable: is anything slow only once?
    private static string? _message;
    private static long _messageAt;

    public static View? Shown => Volatile.Read(ref _view);
    public static void Send(Command command) => Commands.Enqueue(command);

    public static void Tick(Session server, bool paused)
    {
        if (!ReferenceEquals(server, _session) || server.IsUnloading)
        {
            Forget();
            if (server.IsUnloading)
                return;
            _session = server;
            _physics = server.Get<IPhysics>();
            _limits = server.Get<IVelocityLimitProvider>();
            _reader = new BodyReader(server.Scene, _physics) { SpinMost = _limits.AngularVelocityLimit };
            _lands = new Lands(server.Scene, _physics, new GroundNews(TerrainOf, OnTerrainChange));
            _solids = new Solids(server.Scene, _physics, MayTouch, BlockOfShape, _lands) { Says = Log.Write, Listens = OnShapeChange, Gravity = GravityOf, Fastest = _limits.LinearVelocityLimit };
            _storms = new Storms(server, _physics, text => { Say(text); Notices.Warn(text); });
            _hinges = new Hinges(server.Scene, _physics, body => _solids?.Changed(body), (of, head, foot, pivot, axis) => _solids?.Close(of, head, foot, pivot, axis));
            var probe = server.Get<ISpaceProbeSystem>();
            _ground = new Ground(box => LoadGround(server.Scene, probe, box), space => _ = GiveBack(space, server.Scene), Log.Write);
        }
        DropGone();
        Saving.NoWorld();
        if (paused || Cables.Count == 0) ExpectGround(alone: true);      // so that ground is there when the first tick of a loaded world comes
        if (paused)
        {
            Commands.Clear();       // else all of it would happen at once afterwards
            return;                 // Havok stands still: an impulse now would be given again and again
        }
        while (Commands.TryDequeue(out var command))
            if (ReferenceEquals(command.Server, server))
                try { Do(server, command); }
                catch (Exception ex)        // a key that fails must not take the cables with it
                {
                    Log.Write($"FAULT key {command.What}: {ex}");
                    Say($"That key failed ({command.What}). See the plugin log.");
                }
        TakeBlocks(server);
        SolverStats stats = default;
        if (Cables.Count > 0)
        {
            long start = System.Diagnostics.Stopwatch.GetTimestamp();
            try { stats = Solve(); }
            catch (Exception ex)
            {
                Log.Write($"FAULT all cables released: {ex}");
                foreach (var c in Cables.ToArray())
                    Release(c, "fault in the plugin");
            }
            Listen();
            ReportCommands();
            Report();
            ShowInPanels();
            Took(System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds, stats);
            if (_timed < 3 && stats.Tethers > 0 && ++_timed is int tick)
                Log.Write(FormattableString.Invariant($"TIME tick {tick} with a cable: {System.Diagnostics.Stopwatch.GetElapsedTime(start).TotalMilliseconds:0.00} ms in all, {stats.Microseconds / 1000:0.00} ms of it in the solver"));
        }
        if (Cables.Count > 0 || _first != null || _view?.Cables.Length > 0 || _view?.Marked != null || _message != _view?.Message || _messageAt != (_view?.MessageAt ?? 0))
            Volatile.Write(ref _view, new View(server, _first?.View, [.. Cables.Select(Show)], [.. Cables.SelectMany(ShowParts)], stats, _message, _messageAt));
    }

    private static readonly List<double> _took = [];
    private static double _rested, _solved;
    /// <summary>For the log, once a minute of ticks: what the cables cost, and how many of them were at rest.</summary>
    private static void Took(double ms, in SolverStats stats)
    {
        _took.Add(ms);
        _solved += stats.Microseconds / 1000;
        foreach (var t in Solving) if (t.Rest != null) _rested++;
        if (_took.Count < 3600) return;
        _took.Sort();
        Log.Write(FormattableString.Invariant($"TIME of {_took.Count} ticks with {Cables.Count} cables, {_rested / _took.Count:0.0} of them at rest on average: {_took.Average():0.00} ms a tick in all, {_solved / _took.Count:0.00} of it in the solver; half below {_took[1800]:0.00}, 1 in 100 above {_took[3564]:0.0}, worst {_took[^1]:0.0}"));
        _took.Clear();
        (_rested, _solved) = (0, 0);
    }

    private static bool _deaf;
    /// <summary>What is heard of each winch in this tick. It only reads, and a fault in it silences the winches and nothing else.</summary>
    private static void Listen()
    {
        if (_deaf) return;
        try
        {
            foreach (var c in Cables) c.Heard = c.Ears.Listen(c.Winch, c.Kind, c.Own, _physics!.StepDelta, c.BrokeAt, WinchSounds.Say);
        }
        catch (Exception ex)
        {
            _deaf = true;
            foreach (var c in Cables) c.Heard = null;
            Log.Write($"FAULT in the sounds, the winches are silent from now on: {ex}");
        }
    }

    /// <summary>After a fault that switches the plugin off: no winch may go on taking electricity, and no ground stays loaded for a cable.</summary>
    public static void StopPower()
    {
        foreach (var c in Cables)
            try { c.Power.Close(); }
            catch (Exception ex) { Log.Write($"The electricity of winch {c.Id} was not switched off: {ex.Message}"); }
        Volatile.Write(ref _view, null);     // else nothing could be built where the cables were
        _ground?.Rest();
        try { _solids?.Forget(); }       // nobody would take in any more what the ground and the grids go on telling
        catch (Exception ex) { Log.Write($"Shapes of grids and ground were not given back: {ex.Message}"); }
    }

    /// <summary>The world is left, or another one is there.</summary>
    public static void Forget()
    {
        if (_session == null)
            return;
        if (Cables.Count > 0)
            Log.Write($"CABLES {Cables.Count} dropped with the world");       // the consumers of their winches go with it
        if (!_session.IsUnloading)
            _ground?.Rest();
        Cables.Clear();
        Damage.Forget();
        foreach (var block in WinchBlockComponent.All.Keys)
            if (block.IsIn(_session.Scene))
                WinchBlockComponent.All.TryRemove(block, out _);
        _selected = All;
        Solving.Clear();
        Gone.Clear();
        lock (Splits) Splits.Clear();
        Watched.Clear();        // the listeners go with the session
        _first = null;
        _session = null;
        _solids?.Forget();
        _solids = null;
        _hinges = null;
        Joined.All.Clear();
        _lands = null;
        _ground = null;
        _storms = null;
        _reader = null;
        _physics = null;
        _limits = null;
        _message = null;
        Commands.Clear();
        Volatile.Write(ref _view, null);
        Readings.Close();
        Moments.Forget();
    }

    private static Places CountOut(TetherSettings settings)
    {
        var places = new Places(settings.MaxTethers);
        foreach (var c in Cables) places.Count(c.Winch, c.Left != null);
        return places;
    }

    private static SolverStats Solve()
    {
        double h = _physics!.StepDelta;
        var settings = SettingsFile.Current;
        _reader!.Clear();
        Solving.Clear();
        KeepGround(settings);
        _solids!.Next();        // first of all what has changed: a head on ground that was dug away lets go before the cable pulls at it
        // First what motor and brake want and all grids, then the heads.
        var places = CountOut(settings);
        foreach (var c in Cables)
        {
            var own = c.Own;
            var (gravityA, gravityB) = Gravity(c);
            if (c.HeldFor > 0 && (c.HeldFor -= h) <= 0)
                c.Winch.Control.LetGo(Keys);
            c.Magnet?.LookOut(c.Winch, c.A.Point, c.A.Outwards, own.Winch, JudgeFor(c));
            if (!places.Give(c.Winch))
                Notices.Warn($"{Places.Says(places.Out)}: dock one before you let out another");
            c.Winch.Before(h, own, c.Power.Given, c.Power.Available, own.Winch.HeadMassKg * Math.Max(0, Vector3D.Dot(gravityA, c.A.Outwards)));
            c.BodyA = _reader.Read(c.A.Grid.Data);
            if (c.Tether is not { } t)
                continue;
            t.Own = own;
            (t.BodyA, t.PointA, t.GravityA, t.GravityB, t.FallsA) = (c.BodyA, c.A.Point, gravityA, gravityB, Falls(c.BodyA, gravityA));
            if (c.Magnet == null && c.B is { } b)
            {
                (t.BodyB, t.PointB) = (_reader.Read(b.Grid.Data), b.Point);
                t.FallsB = Falls(t.BodyB, gravityB);
            }
            Solving.Add(t);
        }
        Vector3D Falls(int body, Vector3D gravity) { if (body < 0) return default; var (gains, share) = _reader!.Falls(body, gravity, h); return gains * share; }
        Damage.Strike(_physics!, _session!.Get<IProjectileSystem>, Cables.Where(c => c.Tether is { State: not TetherState.Released }).Select(c => (c.Tether!, c.Own.DiameterM / 2)), settings.CablesTakeDamage);
        long looking = System.Diagnostics.Stopwatch.GetTimestamp();
        foreach (var c in Cables)
            if (c.Magnet is { } magnet)
            {
                magnet.People = PeoplePush(c.Own);
                magnet.Before(c.Winch, c.Tether?.GravityB ?? default, h, c.Own.Winch, c.BodyA, JudgeFor(c), () => Holds(c.B));
                Follow(c, magnet);
            }
        foreach (var c in Cables)
            if (c.Left is { } left)
            {
                left.Stump.Before(b => _reader.Add(b), h);
                if (c.BodyA < 0) left.Stump.DropNear();
                if (left.Stump.Near is { } near)
                {
                    (near.BodyA, near.PointA, near.FallsA) = (c.BodyA, c.A.Point, Falls(c.BodyA, near.GravityA));
                    Solving.Add(near);
                }
                if (left.Stump.Far is not { Cable: { } rest } far)
                    continue;
                if (left.Magnet is { } holds)
                {
                    holds.People = PeoplePush(c.Own);
                    holds.Before(far, rest.GravityB, h, c.Own.Winch, c.BodyA, JudgeFor(c), () => Holds(left.B));
                    if (far.HeadState != HeadState.Locked)
                        left.B = null;      // it has let go: what pulls at the head from now on must not reach the grid
                }
                else if (left.B is { } b)
                {
                    (rest.BodyB, rest.PointB) = (_reader.Read(b.Grid.Data), b.Point);
                    rest.FallsB = Falls(rest.BodyB, rest.GravityB);
                }
                Solving.Add(rest);
            }
        double surfaces = System.Diagnostics.Stopwatch.GetElapsedTime(looking).TotalMicroseconds;
        long around = System.Diagnostics.Stopwatch.GetTimestamp();
        Surround(settings, h);
        _hinges!.Find(_reader, Joined, h);
        Blow(settings, h);
        double surroundings = System.Diagnostics.Stopwatch.GetElapsedTime(around).TotalMicroseconds;
        bool records = settings.ReadingsPerSecond > 0;
        if (records) { Moments.Says ??= Log.Write; Moments.Note(_reader.Bodies); }
        var stats = Solving.Count == 0 ? default : TetherSolver.Solve(_reader.Bodies, Solving, h, settings, _limits!.LinearVelocityLimit, Joined.All.Count > 0 ? Joined : null);
        if (records)
            foreach (var c in Cables)
                if (c.Tether is { } seen && Solving.Contains(seen) && Moments.Look(c.Id, seen, c.Own.MaxTensionN, _reader.Bodies, Joined, h, Path.GetDirectoryName(Log.Path) ?? Path.GetTempPath()) is { } file)
                    Log.Write($"MOMENT cable {c.Id}: every tick around it is in {file}");
        stats = stats with { SurfaceMicroseconds = surfaces, AroundMicroseconds = surroundings };
        foreach (var c in Cables)
        {
            if (c.Tether is { } t)
            {
                BodyReader.Apply(t, c.A.Grid.Data, c.B?.Grid.Data);
                PushBack(t);
                if (t.State == TetherState.Released)
                    continue;       // Report takes it out
                c.Magnet?.After(c.Winch, h, c.Own.Winch);
            }
            if (c.Left is { } left)
            {
                if (left.Stump.Near is { } near)
                {
                    BodyReader.Apply(near, c.A.Grid.Data, null);
                    PushBack(near);
                }
                if (left.Stump.Far is { Cable: { } rest } far)
                {
                    BodyReader.Apply(rest, null, left.B?.Grid.Data);
                    PushBack(rest);
                    left.Magnet?.After(far, h, c.Own.Winch);
                    if (left.Magnet != null && far.HeadState != HeadState.Locked)
                        left.B = null;
                }
                left.Stump.After(_reader.Bodies, h);
                if (left.Stump.Age >= settings.BrokenCableS || left.Stump is { Near: null, Far: null })
                {
                    c.Left = null;
                    Unwatch();
                    Log.Write(FormattableString.Invariant($"BROKEN {c.Id}: the parts are taken away after {left.Stump.Age:0.0} s"));
                }
            }
            if (c.Tether is { BrokeAt: > 0 } broke)
                Break(c, broke, h);
            if (c.BodyA < 0)
                continue;
            var at = c.A.Point;
            var velocity = _reader.Bodies[c.BodyA].VelocityAt(at);
            BodyReader.Push(c.A.Grid.Data, at, c.Winch.After(h, c.Own, at + velocity * h, velocity, c.A.Outwards));
            c.Power.Ask(c.Winch.Asks);
        }
        Readings.Tick(h, Cables.Select(c => (c.Winch, c.Kind, c.BodyA)), _reader.Bodies, stats, settings.ReadingsPerSecond);
        return stats;
    }

    /// <summary>Terrain has bodies only where the game is asked for them: around every head and along every cable, whole or broken.</summary>
    private static void KeepGround(TetherSettings settings)
    {
        _ground!.Next();
        _groundTurn++;
        ExpectGround(alone: false);
        foreach (var c in Cables)
        {
            if ((c.Winch.Head ?? c.Left?.Stump.Far?.Head) is { } head)
                _ground.Need(head.X, head.V, HeadRoom);
            else if (c.Magnet != null && c.Winch.Control.Way > 0)
                _ground.Need(c.A.Point, default, HeadRoom);
            if (!settings.CableTouches || (_groundTurn + c.Id) % 5 != 0) continue;       // it looks far enough ahead for that
            Along(c.Tether);
            Along(c.Left?.Stump.Near);
            Along(c.Left?.Stump.Far?.Cable);
        }
        static void Along(Tether? t)
        {
            if (t is { Chain: { } chain } && t.State != TetherState.Released) _ground!.Need(chain.X.AsSpan(0, chain.Pieces + 1), chain.V.AsSpan(0, chain.Pieces + 1), CableRoom);
        }
    }
    /// <summary>So far around a head and a cable the terrain is kept, m. A place of it is only read right with all pieces that reach into it (<see cref="Lands"/>).</summary>
    private const double HeadRoom = 12, CableRoom = 8;

    // The terrain may only be loaded and given back on the scene's own thread; the game moves the work there, or goes on at once if it is there already.

    private static async Task<IDisposable> LoadGround(Scene scene, ISpaceProbeSystem probe, BoundingBoxD box)
    {
        await scene.MoveToDCS();
        return await probe.PreloadAsync(box, Precision.High);
    }

    private static async Task GiveBack(Task<IDisposable> loaded, Scene scene)
    {
        try
        {
            var space = await loaded;
            await scene.MoveToDCS();
            space.Dispose();
        }
        catch (Exception ex) { Log.Write($"Ground that is not needed any more was not given back: {ex.Message}"); }
    }

    /// <summary>
    /// The planet, asteroid or boulder that a piece of terrain belongs to. By looking through its parts: Entity.TryGet finds a part only under the name of its own type, and only
    /// drifting asteroids call this one so. For a planet it is "VoxelPlanetPhysicsComponent", for a boulder "RigidBodyComponent": those were never listened to (4.1.1.97).
    /// </summary>
    private static object? TerrainOf(DEntityContext body)
    {
        if (Entity.TryGetFromDataEntity(body) is not { } entity) return null;
        foreach (var part in entity.Components) if (part is VoxelPhysicsComponent) return entity;
        return null;
    }

    /// <summary>The game's own signal for terrain whose shape was changed, by a drill or in any other way, and for pieces of it that come and go.</summary>
    private static IDisposable? OnTerrainChange(object terrain, Action<BoundingBoxD> changed)
    {
        if (terrain is not Entity entity || !EntityInternalSignalsApi.Constructed(entity)) return null;
        VoxelPhysicsComponent.OnVoxelPhysicsChunkChangedSignal.ExternalApi news = (_, where, _) => changed(where);
        VoxelPhysicsComponent.OnVoxelPhysicsChunkChangedSignal.Subscribe(entity, news);
        return new Undo(() => { if (EntityInternalSignalsApi.Constructed(entity)) VoxelPhysicsComponent.OnVoxelPhysicsChunkChangedSignal.Unsubscribe(entity, news); });
    }

    /// <summary>
    /// Tells every cable what it may touch in this tick. That is terrain, and every grid, the winch it comes out of too: it leaves that above its shape (test OutletShape), so there is nothing to
    /// leave out, and it cannot run through its own winch. Only while an empty head comes home over the rim that block is not there, for the head nor for its cable (<see cref="Winch.ComingHome"/>).
    /// </summary>
    private static void Surround(TetherSettings settings, double h)
    {
        _solids!.Moving = settings.CableTouchesMoving;
        foreach (var c in Cables)
        {
            _solids.People = c.BodyA < 0 ? 0 : PeoplePush(settings);      // against what, if the winch's grid has no body?
            double radius = settings.Class(c.Kind).DiameterM / 2;
            void Set(Tether? t, Solids.Region around, bool openA, bool openB)
            {
                if (t == null || t.State == TetherState.Released) return;
                if (!settings.CableTouches) { t.Rub = null; return; }
                t.Rub ??= new CableTouch { OpenA = openA, OpenB = openB };
                t.Rub.Housing = t == c.Tether && c.Winch.ComingHome ? c.A.Block : null;
                _solids!.Set(t.Rub, around, t, radius, settings.CableFriction, _reader!, h, c.BodyA < 0 ? default : _reader!.Bodies[c.BodyA].V);
            }
            Set(c.Tether, c.Around, false, false);
            Set(c.Left?.Stump.Near, c.Left?.Near!, false, true);
            Set(c.Left?.Stump.Far?.Cable, c.Left?.Far!, true, false);
        }
    }

    /// <summary>The wind for everything that is solved in this tick. Should the game have changed there, it is calm and all else goes on.</summary>
    private static void Blow(TetherSettings settings, double h)
    {
        foreach (var t in Solving)
            if (t.Wind is { } calm) calm.Blows = default;
        Hooks.InWind(() =>
        {
            bool blows = settings.WindStrength > 0 && _storms!.Blow();
            if (blows)
                foreach (var c in Cables)
                {
                    void On(Tether? t) { if (t is { State: not TetherState.Released }) _storms!.On(t, c.A.Grid.Data, c.Own, c.Own.Winch.HeadRadiusM, h); }
                    On(c.Tether);
                    On(c.Left?.Stump.Near);
                    On(c.Left?.Stump.Far?.Cable);
                }
            _storms!.Says(blows, h, Solving, settings.TestKeys);
        });
    }

    private static double PeoplePush(TetherSettings settings) => settings.CableTouchesMoving ? settings.EngineerPushSpeed : 0;

    /// <summary>Of solid things only grids; terrain is read in its own way (<see cref="Lands"/>). And people, if they do not sit. What a sensor watches is no thing.</summary>
    private static bool MayTouch(DEntityContext body) => !body.Has<TriggerEntityData>() && Entity.TryGetFromDataEntity(body) is { } entity && (entity.TryGet<GridPhysicsComponent>() != null || Walks(body, entity));
    /// <summary>Somebody who is there with his own body. In a seat he goes where that goes, and the game gives him no shape there.</summary>
    private static bool Walks(DEntityContext body, Entity entity) => BodyReader.IsPerson(body) && entity.TryGet<SeatableComponent>()?.CurrentSeat == null;

    /// <summary>The block that a shape of a grid belongs to. Null for armour, whose shapes the game joins over several blocks; the winch is no armour.</summary>
    private static object? BlockOfShape(DEntityContext body, SubColliderKey key) => Entity.TryGetFromDataEntity(body)?.TryGet<GridPhysicsComponent>()?.TryGetEntityFromSubCollider(key);

    /// <summary>
    /// The game's own signals for a grid whose shapes change: a block more or less, a block that got another shape while it is built or breaks, and armour, whose
    /// shapes the game makes anew a little later. They may come from any thread.
    /// </summary>
    private static IDisposable? OnShapeChange(DEntityContext body, Action changed)
    {
        if (Entity.TryGetFromDataEntity(body) is not { } grid || !EntityInternalSignalsApi.Constructed(grid))
            return null;
        if (grid.TryGet<GridPhysicsComponent>() == null)
            return new Undo(() => { });     // a person who crouches gets another shape instead of a changed one, and that is seen
        CubeGridComponent.BlocksChangedSignal.ExternalApi blocks = (_, _) => changed();
        CubeGridComponent.BlockColliderChangedSignal.ExternalApi shape = (_, _, _) => changed();
        GridPhysicsComponent.SectorCollidersChangedSignal.ExternalApi armour = (_, _) => changed();
        CubeGridComponent.BlocksChangedSignal.Subscribe(grid, blocks);
        CubeGridComponent.BlockColliderChangedSignal.Subscribe(grid, shape);
        GridPhysicsComponent.SectorCollidersChangedSignal.Subscribe(grid, armour);
        return new Undo(() =>
        {
            if (!EntityInternalSignalsApi.Constructed(grid))
                return;     // it has left the world, and its listeners with it
            CubeGridComponent.BlocksChangedSignal.Unsubscribe(grid, blocks);
            CubeGridComponent.BlockColliderChangedSignal.Unsubscribe(grid, shape);
            GridPhysicsComponent.SectorCollidersChangedSignal.Unsubscribe(grid, armour);
        });
    }
    private sealed class Undo(Action what) : IDisposable { public void Dispose() => what(); }

    /// <summary>
    /// The solver found more pull than the cable carries. It has pulled with its strength in this tick and is cut now; its parts fly on with what they have.
    /// The magnet goes with the lost head; the winch has none until its block is welded whole again. The block loses the cable's parts in the next tick (<see cref="TakeBlocks"/>).
    /// </summary>
    private static void Break(Cable c, Tether t, double h)
    {
        string details = FormattableString.Invariant($"{c.Kind}, {t.BrokeWith:0.00} times what it carries, at node {t.BrokeAt} of {t.Chain?.Pieces}, length {t.RestLength:0.00} m, distance {t.Distance:0.00} m, ends part at {t.RelativeSpeed:0.00} m/s, head {c.Winch.HeadState}{(c.B is { } held ? $", {Describe(held)}" : "")}");
        c.BrokeAt = t.Struck is { } struck ? struck.At : t.Chain is { } chain && t.BrokeAt <= chain.Pieces ? chain.X[t.BrokeAt] : c.A.Point;
        c.Left = new(c.Winch.Break(h, c.Own), c.Magnet, c.B);
        c.Magnet = NewMagnet(c.Kind);
        c.B = null;
        if (c.Block is { } block)
            block.Cable = CableState.Breaking;
        (c.Described, c.WasTaut, c.Misses, c.Unstable, c.Logged) = (false, false, 0, false, 0);
        Say($"Winch {c.Id}: the cable broke, {c.Winch.Failure}. Weld the winch to fit a new one", details);
        Notices.Warn($"{NameOf(c.Kind)}: the cable {(t.Struck is { } by ? $"was cut by {by.By}" : "broke")}. Repair the winch to get a new one");
    }

    /// <summary>
    /// What the head of this winch may touch and lock on to. Any grid, whoever owns it: that is the game's own rule for its magnetic plate, by the same tag. And all terrain: planets, asteroids, boulders.
    /// Never the grid of the winch (<see cref="Magnet"/> sees to that, docked parts included). Only read from the other grid; nothing is opened there.
    /// </summary>
    private static Judge JudgeFor(Cable c) => c.Judge ??= (DEntityContext body, SubColliderKey sub, Vector3D at, Vector3 normal, out object? part) =>
    {
        part = null;
        var entity = Entity.TryGetFromDataEntity(body);
        if (entity?.TryGet<GridPhysicsComponent>() is not { } physics)
        {
            if (entity != null && _physics!.GetBodyCollider(body) is IVoxelCollider)
            {
                part = entity;
                return SurfaceKind.Magnetic;
            }
            if (entity != null && BodyReader.IsPerson(body)) return Walks(body, entity) ? SurfaceKind.Person : SurfaceKind.Passed;        // never something to hold on to
            return entity?.TryGet<CharacterLifeComponent>() != null || body.Has<TriggerEntityData>() ? SurfaceKind.Passed : SurfaceKind.Solid;       // what a sensor watches is no thing
        }
        var block = physics.TryGetBlockFromHit(sub, at, normal);
        if (block != null && ReferenceEquals(block, c.A.Block))
            return c.Winch.ComingHome ? SurfaceKind.Passed : SurfaceKind.Solid;      // its own housing
        if (block == null || !BodyReader.IsBody(body) || !body.Has<MagneticBlockDetectionComponent.MagneticTag>())
            return SurfaceKind.Solid;
        part = (entity, block);
        return SurfaceKind.Magnetic;
    };

    /// <summary>Is the block that the head holds still part of the same grid? A grid that breaks apart gives its blocks to a new one. What was removed is seen to in <see cref="DropGone"/>.</summary>
    private static bool Holds(End? held) =>
        held is not { } end || ReferenceEquals(end.Block.TryGet<CubeBlockComponent>()?.Grid.Entity, end.Grid);

    /// <summary>End B follows the head: the block it holds, or none. Ground has no end of its own: it does not move and takes no force.</summary>
    private static void Follow(Cable c, Magnet magnet)
    {
        if (magnet.Part is Entity terrain && !ReferenceEquals(terrain, c.HeldGround))
            VoxelStorageComponentBase.TryMakeSerializableVoxel(terrain);        // as the game's magnetic plate does it: a boulder that somebody holds on to is kept
        c.HeldGround = magnet.Part as Entity;
        if (c.Winch.HeadState == HeadState.Locked)
        {
            if (c.B != null || magnet.Part is not (Entity grid, Entity block))
                return;
            c.B = new End(grid, block, magnet.Local, default);
            Watch(c.B);
        }
        else if (c.B != null)
        {
            c.B = null;
            Unwatch();
        }
    }

    private static TetherSettings? _ownFrom;
    private static readonly TetherSettings[] Owns = new TetherSettings[3];
    /// <summary>The same object as long as the file stays the same.</summary>
    private static TetherSettings OwnOf(CableKind kind)
    {
        var all = SettingsFile.Current;
        if (!ReferenceEquals(all, _ownFrom))
        {
            foreach (var k in Enum.GetValues<CableKind>())
                Owns[(int)k] = all.For(k);
            _ownFrom = all;
        }
        return Owns[(int)kind];
    }

    /// <summary>
    /// How a loose thing falls at both ends of the cable: the gravity the game keeps for each grid (static ones too), times the engine's own multiplier,
    /// both read now. A grid without has none, or is not told yet: then the other end's counts for both.
    /// </summary>
    private static Vector3D GravityOf(DEntityContext body) => body.TryGet<GravityEffectData>(out var g) ? (Vector3D)g.GravitySum * _physics!.GravityMultiplier : Vector3D.Zero;

    /// <summary>What the cable does to the grids it lies on. Nothing if it has just let go: then nothing of this tick was found for it.</summary>
    private static void PushBack(Tether t) { if (t.State != TetherState.Released && t.Rub is { } rub) _solids!.GiveBack(rub); }

    private static (Vector3D A, Vector3D B) Gravity(Cable c)
    {
        Vector3D? At(End end) => end.Grid.Data.TryGet<GravityEffectData>(out var g) ? (Vector3D)g.GravitySum * _physics!.GravityMultiplier : null;
        var a = At(c.A);
        var b = c.B is { } far ? At(far) : null;
        return (a ?? b ?? Vector3D.Zero, b ?? a ?? Vector3D.Zero);
    }

    /// <summary>Logs what changed and removes what was released.</summary>
    private static void Report()
    {
        foreach (var c in Cables)
        {
            ReportWinch(c);
            ReportMagnet(c);
            ReportGround(c);
            if (c.Tether is not { } t)
                continue;
            bool taut = t.State == TetherState.Taut;
            if (!c.Described)
            {
                c.Described = true;
                Log.Write(FormattableString.Invariant($"CABLE {t.Id}: {c.Kind}, {(t.Chain is { } chain ? $"flexible, {chain.Pieces} pieces of {chain.PieceLength:0.##} m, {c.Own.MassPerMetreKg * t.RestLength:0} kg" : "straight, no mass")}, falls at {t.GravityA.Length():0.00} and {t.GravityB.Length():0.00} m/s2"));
            }
            c.Quiet -= _physics!.StepDelta;
            if (taut && !c.WasTaut && c.Quiet <= 0)
            {
                Log.Write($"TAUT cable {t.Id}: catch {t.Catches}{(t.Catches - c.Logged > 1 ? $" ({t.Catches - c.Logged - 1} not listed)" : "")}, ends part at {t.RelativeSpeed:0.000} m/s, distance {t.Distance:0.000}, length {t.RestLength:0.000} m");
                (c.Logged, c.Quiet) = (t.Catches, 0.5);
            }
            c.WasTaut = taut;
            ReportExactness(c, t);
            ReportTouch(c, t);
        }
        foreach (var c in Cables.Where(c => c.Tether?.State == TetherState.Released).ToArray())
            Release(c, c.Tether!.Fault ?? "no reason given");
    }

    /// <summary>Every change of what the winch does, and one line when the drum comes to rest: was the pull even, and what did it cost?</summary>
    private static void ReportWinch(Cable c)
    {
        var w = c.Winch;
        double pull = c.Tether?.Tension ?? 0;
        int catches = c.Tether?.Catches ?? 0;
        bool moving = w.Rate != 0;
        if (moving && !c.Moving)
            c.Since = (w.Length, pull, pull, catches, w.Electricity, w.Work, w.Heat, 0);
        if (moving || c.Moving)
            c.Since = c.Since with { Lowest = Math.Min(c.Since.Lowest, pull), Highest = Math.Max(c.Since.Highest, pull), Seconds = c.Since.Seconds + _physics!.StepDelta };
        if (!moving && c.Moving)
            Log.Write(FormattableString.Invariant($"WOUND winch {c.Id}: {c.Since.Length:0.00} -> {w.Length:0.00} m in {c.Since.Seconds:0.0} s, tension {c.Since.Lowest / 1000:0.0} to {c.Since.Highest / 1000:0.0} kN, {Math.Max(0, catches - c.Since.Catches)} catches, electricity {(w.Electricity - c.Since.Electricity) / 1000:0.0} kJ, work {(w.Work - c.Since.Work) / 1000:0.0} kJ, heat {(w.Heat - c.Since.Heat) / 1000:0.0} kJ"));
        c.Moving = moving;
        c.OverloadQuiet -= _physics!.StepDelta;
        if (w.Resets != c.Resets)
        {
            c.Resets = w.Resets;
            Say($"Winch {c.Id}: cable reset, head docked");
        }
        if (c.Said == (w.State, w.HeadState))
            return;
        bool again = (w.State == WinchState.BrakeOverload || c.Said.State == WinchState.BrakeOverload) && c.OverloadQuiet > 0;
        if (w.State == WinchState.BrakeOverload)
            c.OverloadQuiet = 10;
        if (again)
        {
            c.Said = (w.State, w.HeadState);
            return;
        }
        string said = FormattableString.Invariant($"length {w.Length:0.00} m, {w.Rate:+0.00;-0.00;0.00} m/s, pull {pull / 1000:0.0} kN, brake {(w.Brake ? $"on, {w.BrakeLoad:P0}" : "open")}, {w.Power / 1000:0.0} kW, slipped {w.Slipped:0.00} m in all");
        if (w.State != c.Said.State && w.State is WinchState.Stalled or WinchState.NoPower or WinchState.BrakeOverload)
            Say(w.State switch
            {
                WinchState.Stalled => $"Winch {c.Id} stalled: {w.Trouble}",
                WinchState.NoPower => $"Winch {c.Id} has no electricity: the brake holds",
                _ => $"Winch {c.Id}: more pull than the brake can hold, it slips",
            }, said);
        else
            Log.Write($"WINCH {c.Id}: {w.State}, head {w.HeadState} [{said}]");
        if (w.State != c.Said.State && w.State == WinchState.BrakeOverload)
            Notices.Warn($"{NameOf(c.Kind)}: overloaded, the brake slips");
        c.Said = (w.State, w.HeadState);
    }

    /// <summary>What a player reads. Light, Medium and Heavy are the classes inside: definitions, settings, saved worlds, the log.</summary>
    internal static string NameOf(CableKind kind) => kind switch { CableKind.Light => "Winch 1 m", CableKind.Heavy => "Winch 3 m", _ => "Winch 1.5 m" };
    /// <summary>The names of the states as the player sees them, in the panel and on the screen.</summary>
    internal static string Words(WinchState state) => state switch
    {
        WinchState.NoPower => "No Power",
        WinchState.BrakeOverload => "Brake Overload",
        WinchState.MagneticOverload => "Magnetic Overload",
        WinchState.BrokenCable => "Broken Cable",
        WinchState.NoCable => "Not Finished",
        WinchState.FreeSpool => "Free Spool",
        _ => state.ToString(),
    };

    /// <summary>What was asked of the magnets since the last tick, by whom, and what came of it. Before the changes themselves, so that the log reads in order.</summary>
    private static void ReportCommands()
    {
        while (WinchCommands.Waiting.TryDequeue(out var said))
        {
            var c = Cables.Find(x => ReferenceEquals(x.Block, said.Block));
            if (c?.Winch is not { } w) { Log.Write($"COMMAND to a winch without a cable: {said.What}, from {said.From}"); continue; }
            string now = $"head {w.HeadState}, magnet {w.Magnet}, attraction {(w.Control.Attraction ? "on" : "off")}, auto lock {(w.Control.AutoLock ? "on" : "off")}{(w.Rests ? ", both wait until the head is clear" : "")}, {(w.MagnetPulls ? "may pull" : "pulls nothing")}{(w.MagnetTrouble is { } trouble ? $", {trouble}" : "")}";
            Log.Write($"COMMAND {c.Id}: {said.What}, from {said.From} [after it: {now}]");
        }
    }

    /// <summary>Every change of the magnet, with what it holds. Seeking and attracting may take turns quickly near the end of its reach: that is not listed.</summary>
    private static void ReportMagnet(Cable c)
    {
        var w = c.Winch;
        var now = (w.Magnet, w.MagnetTrouble);
        if (now == c.SaidMagnet)
            return;
        var before = c.SaidMagnet;
        c.SaidMagnet = now;
        if (now.MagnetTrouble == before.Trouble && (before.Magnet, now.Magnet) is (MagnetState.Attracting or MagnetState.Seeking or MagnetState.Ready, MagnetState.Attracting or MagnetState.Seeking))
            return;
        string details = FormattableString.Invariant($"length {w.Length:0.00} m, pull {(c.Tether?.Tension ?? 0) / 1000:0.0} kN, head at {w.Head?.V.Length() ?? 0:0.00} m/s{(c.Magnet is { Rereads: > 0 } looked ? $", held ground looked at {looked.Rereads} times" : "")}");
        if (now.Magnet == MagnetState.Locked && before.Magnet != MagnetState.Locked && c.B is { } held)
            Say($"Winch {c.Id}: head locked to {(c.Magnet?.Seated == true ? "an anchor on " : "")}grid {held.Id}", $"{details}, {Describe(held)}");
        else if (now.Magnet == MagnetState.Locked && before.Magnet != MagnetState.Locked && c.HeldGround is { } ground)
            Say($"Winch {c.Id}: head locked to terrain", FormattableString.Invariant($"{details}, {ground}, at {w.Head!.X.X:0.0} {w.Head.X.Y:0.0} {w.Head.X.Z:0.0}"));
        else if (now.MagnetTrouble != null && now.MagnetTrouble != before.Trouble)
        {
            Say($"Winch {c.Id}: head {Words(now.Magnet)}, {now.MagnetTrouble}", details);
            if (before.Magnet == MagnetState.Locked && w.MagnetOverloaded) Notices.Warn($"{NameOf(c.Kind)}: overloaded, the magnet let go");
        }
        else if (before.Magnet == MagnetState.Locked)
            Say($"Winch {c.Id}: head released", details);
        else
            Log.Write($"MAGNET {c.Id}: {now.Magnet} [{details}]");
    }

    /// <summary>What a free head lies on, each time that changes and at most once a second; and once, that the ground around it is there.</summary>
    private static void ReportGround(Cable c)
    {
        if (!c.GroundSaid && c.Winch.Head is { } head && _ground is { } ground && ground.Ready(head.X))
        {
            c.GroundSaid = true;
            Log.Write(FormattableString.Invariant($"GROUND {c.Id}: the terrain around head and cable is kept loaded (if there is any), {ground.Count} boxes, the slowest after {ground.Took:0} ms"));
        }
        c.LiesQuiet -= _physics!.StepDelta;
        string? on = c.Winch.HeadState == HeadState.Free && c.Magnet?.Against is { } body
            ? Entity.TryGetFromDataEntity(body) is { } entity && entity.TryGet<GridPhysicsComponent>() != null ? $"grid {GridHelper.GetGridId(entity.Data)}" : "terrain" : null;
        if (on == c.LiesOn || c.LiesQuiet > 0)
            return;
        (c.LiesOn, c.LiesQuiet) = (on, 1);
        Log.Write(FormattableString.Invariant($"HEAD {c.Id}: {(on == null ? "touches nothing" : "touches " + on)} [length {c.Winch.Length:0.00} m, distance {c.Tether?.Distance ?? 0:0.00} m, head at {c.Winch.Head?.V.Length() ?? 0:0.00} m/s]"));
    }

    private static string Words(MagnetState state) => state.ToString().ToLowerInvariant();

    /// <summary>The cable begins to lie on something, or no longer does: at most one line in ten seconds.</summary>
    private static void ReportTouch(Cable c, Tether t)
    {
        c.TouchQuiet -= _physics!.StepDelta;
        ReportPush(c, t);
        bool touches = t.Rub is { Count: > 0 };
        if (touches == c.Touched || c.TouchQuiet > 0)
            return;
        (c.Touched, c.TouchQuiet) = (touches, 10);
        Log.Write(touches
            ? FormattableString.Invariant($"CONTACT cable {c.Id}: touches at {t.Rub!.Count} places ({t.Rub.OnGround} on terrain) with {t.Rub.Force / 1000:0.00} kN, bent over {t.Chain?.SlideCount ?? 0} edges, {t.Rub.Depth * 1000:0.0} mm deep, {t.Rub.Obstacles.Count} bodies near, {t.Rub.Pairs} shapes looked at in {t.Rub.Microseconds:0} us ({_solids!.Fetched} cells of grids read so far, {_solids.Unmatched} shapes without a block; terrain: {_lands!.Known} pieces known, {_lands.Fetched} cells read, {_lands.Made} of them new; {_lands.News!.Told} changes told by {_lands.News.Listening} planets or asteroids, {_lands.News.Silent} pieces tell nothing)")
            : $"CONTACT cable {c.Id}: free again");
    }

    /// <summary>What the cable did to grids that move, summed up: at most one line in ten seconds.</summary>
    private static void ReportPush(Cable c, Tether t)
    {
        double h = _physics!.StepDelta;
        if (t.Rub is { } rub && t.State != TetherState.Released)
            foreach (var r in rub.Reactions)
            {
                double force = r.Impulse.Length() / h;
                if (force <= 0 || (uint)r.Obstacle >= (uint)rub.Obstacles.Count || (uint)rub.Obstacles[r.Obstacle].Body >= (uint)_reader!.Bodies.Length) continue;
                var body = _reader.Bodies[rub.Obstacles[r.Obstacle].Body];
                c.Push = (c.Push.Ticks + 1, c.Push.Sum + r.Impulse, Math.Max(c.Push.Most, force), Math.Max(c.Push.Fast, body.V.Length()), Math.Max(c.Push.Turns, body.W.Length()), body.InvMass > 0 ? 1 / body.InvMass : 0);
            }
        if ((c.PushQuiet -= h) > 0 || c.Push.Ticks == 0) return;
        var p = c.Push;
        Log.Write(FormattableString.Invariant($"PUSH cable {c.Id}: on grids that move in {p.Ticks} ticks, at most {p.Most / 1000:0.00} kN, together {p.Sum.X:0},{p.Sum.Y:0},{p.Sum.Z:0} Ns, grid of {p.Mass:0} kg at up to {p.Fast:0.00} m/s and {p.Turns:0.00} rad/s; {Joined.All.Count} hinges and pistons known, {Exact(t)}"));
        (c.Push, c.PushQuiet) = (default, 10);
        static string Exact(Tether t) => $"{t.Misses} ticks not solved to the last digit";
    }

    /// <summary>
    /// Ticks in which the solver ran out of passes. Summed up, at most one line in ten seconds; harmless ones are off by less than a millimetre.
    /// Several bad ones in a row are something else, and are said on the screen too.
    /// </summary>
    private static void ReportExactness(Cable c, Tether t)
    {
        c.MissesQuiet -= _physics!.StepDelta;
        string Worst() => FormattableString.Invariant($"worst {t.WorstMissM * 1000:0.000} mm = {t.WorstMissN / 1000:0.0} kN");
        if (t.Unstable && !c.Unstable)
            Say($"Cable {c.Id}: the solver does not settle. Please keep the log.", $"{t.GraveInRow} ticks in a row off by more than 1 mm, {Worst()}, tension {t.Tension / 1000:0.0} kN, length {t.RestLength:0.00} m");
        c.Unstable = t.Unstable;
        if (t.Misses == c.Misses || c.MissesQuiet > 0)
            return;
        if (t.Misses > c.Misses)
            Log.Write($"EXACTNESS cable {c.Id}: {t.Misses - c.Misses} ticks not solved to the last digit ({(t.Unstable ? "UNSTABLE" : t.GraveMisses > c.GraveMisses ? $"{t.GraveMisses - c.GraveMisses} by more than 1 mm: A FAULT" : "less than 1 mm: harmless")}), so far {Worst()}");
        (c.Misses, c.GraveMisses, c.MissesQuiet) = (t.Misses, t.GraveMisses, 10);
    }

    private static readonly Tether NoCable = new(0, 0);

    private static CableView Show(Cable c)
    {
        var (w, t, own) = (c.Winch, c.Tether ?? NoCable, c.Own);
        var a = c.A.View;
        var b = c.B?.View ?? new EndView(-1, default, w.Head?.X ?? a.Point + c.A.Outwards * w.Length);
        var winch = new WinchView(_selected == All || _selected == c.Id, w.SwitchedOn, w.State, w.HeadState, w.Length, Math.Min(own.MaxLengthM, w.Control.MaxLength), w.Rate, w.Power, w.Electricity, w.Load, w.Brake, w.BrakeLoad, w.Trouble, t.Misses, t.Unstable, w.Shown, w.MagnetLoad, w.MagnetUse, w.Head?.Facing ?? c.A.Outwards, c.B is { } held && w.HeadState == HeadState.Locked ? WorldTransform.TransformDirectionInv((Vector3)w.Head!.Facing, held.Grid.Data.GetWorldTransform()) : null, own.Winch.HeadRadiusM, c.Kind, SettingsFile.Current.Class(c.Kind).DiameterM / 2, own.MaxTensionN, w.Failure, LampOf(c, t), w.Resets);
        Vector3D[] nodes = t.Chain?.Shape() ?? [];
        return new(c.Id, a, b, t.State, w.Length, (b.Point - a.Point).Length(), t.RelativeSpeed, t.Tension, t.TensionA, t.TensionB, t.PeakTension, t.Chain?.Sag ?? 0, nodes, EdgesOf(t.Chain), Bumps.Of(t), winch, c.Heard, FreeBeforeHead(t, nodes), FreeAfterWinch(t, nodes)) { Rests = RestsOf(t), Steel = SteelOf(t.Chain) };
    }

    private static double[]? SteelOf(Chain? chain) => chain?.Rest.AsSpan(0, chain.Pieces).ToArray();
    private static bool[] EdgesOf(Chain? chain) => chain == null ? [] : chain.Slides.AsSpan(0, chain.Pieces + 1).ToArray();

    /// <summary>What it lies on or nearly does. Not a person, nor ground that it is dug out of.</summary>
    private static RopeLine.Rest[]? RestsOf(Tether t)
    {
        if (t.Rub is not { } rub || rub.Contacts.Length == 0) return null;
        var rests = new List<RopeLine.Rest>(rub.Contacts.Length);
        foreach (ref readonly var touch in rub.Contacts)
            if (touch.Most <= 0) rests.Add(new(touch.Piece, touch.U, touch.Normal));
        rests.Sort((a, b) => a.Piece.CompareTo(b.Piece));
        return [.. rests];
    }

    /// <summary>From the last place where the cable touches something to its end B, along the cable.</summary>
    private static double FreeBeforeHead(Tether t, Vector3D[] nodes)
    {
        int piece = -1; double u = 0;
        if (t.Rub is { } rub)
            foreach (ref readonly var touch in rub.Contacts)
                if (touch.Load > 0 && (touch.Piece > piece || touch.Piece == piece && touch.U > u)) (piece, u) = (touch.Piece, touch.U);
        if (piece < 0 || piece + 1 >= nodes.Length) return double.PositiveInfinity;
        double free = (1 - u) * (nodes[piece + 1] - nodes[piece]).Length();
        for (int i = piece + 1; i + 1 < nodes.Length; i++) free += (nodes[i + 1] - nodes[i]).Length();
        return free;
    }

    /// <summary>From the winch to the first place where the cable touches something.</summary>
    private static double FreeAfterWinch(Tether? t, Vector3D[] nodes)
    {
        int piece = int.MaxValue; double u = 0;
        if (t?.Rub is { } rub)
            foreach (ref readonly var touch in rub.Contacts)
                if (touch.Load > 0 && (touch.Piece < piece || touch.Piece == piece && touch.U < u)) (piece, u) = (touch.Piece, touch.U);
        if (piece + 1L >= nodes.Length) return double.PositiveInfinity;
        double free = u * (nodes[piece + 1] - nodes[piece]).Length();
        for (int i = 0; i < piece; i++) free += (nodes[i + 1] - nodes[i]).Length();
        return free;
    }

    /// <summary>What winch and head say with their lamps. Without a winch block (tests) as if one were there and well.</summary>
    private static Lamp LampOf(Cable c, Tether t)
    {
        var (w, block) = (c.Winch, c.Block);
        double share = Math.Max(t.Tension / c.Own.MaxTensionN, w.HeadState == HeadState.Locked ? w.MagnetUse : 0);
        return Lamps.Of(new(block?.Functional ?? true, w.State is WinchState.BrokenCable or WinchState.NoCable, c.Power.Available && w.State != WinchState.NoPower && (block?.Supplied ?? true), block?.Enabled ?? w.SwitchedOn, w.Shown, share, w.Control.Attraction || w.Control.AutoLock));
    }

    private static IEnumerable<PartView> ShowParts(Cable c)
    {
        if (c.Left is not { } left)
            yield break;
        double radius = SettingsFile.Current.Class(c.Kind).DiameterM / 2;
        if (left.Stump.Near?.Chain?.Shape() is { Length: > 1 } near)
            yield return new(c.Id, c.A.View, new(-1, default, near[^1]), near, EdgesOf(left.Stump.Near.Chain), Bumps.Of(left.Stump.Near), radius, null, 0, double.PositiveInfinity, FreeAfterWinch(left.Stump.Near, near)) { Rests = RestsOf(left.Stump.Near), Steel = SteelOf(left.Stump.Near.Chain) };
        if (left.Stump.Far is { } far && far.Cable?.Chain?.Shape() is { Length: > 1 } rest)
            yield return new(c.Id, new(-1, default, rest[0]), left.B?.View ?? new(-1, default, rest[^1]), rest, EdgesOf(far.Cable.Chain), Bumps.Of(far.Cable), radius, far.Head?.Facing, c.Own.Winch.HeadRadiusM, FreeBeforeHead(far.Cable, rest), double.PositiveInfinity) { Rests = RestsOf(far.Cable), Steel = SteelOf(far.Cable.Chain) };
    }

    // ------------------------------------------------------------------------------------------------ keys

    private static void Do(Session server, Command c)
    {
        var settings = SettingsFile.Current;
        switch (c.What)
        {
            case Ask.End: MarkEnd(server, c, settings); break;
            case Ask.Head: PlaceHead(server, c, settings); break;
            case Ask.Push: PushGrid(server, c, settings); break;
            case Ask.Storm: Hooks.InWind(() => { string says = _storms!.Call(c.Eye); Say(says); Notices.Warn(says); }); break;
            case Ask.ReleaseLast when _first != null: _first = null; Unwatch(); Say("First end forgotten"); break;
            case Ask.ReleaseLast when Cables.Count > 0: Release(Cables[^1], "by key"); break;
            case Ask.ReleaseAll:
                _first = null;
                foreach (var cable in Cables.ToArray())
                    Release(cable, "by key");
                Unwatch();
                break;
            case Ask.Out or Ask.In:
                foreach (var cable in Selected())
                {
                    cable.HeldFor = 0.25;
                    if (cable.Press == c.Press)
                        continue;
                    cable.Press = c.Press;
                    if (MayUse(server, cable))
                        cable.Winch.Control.Hold(Keys, c.What == Ask.Out ? 1 : -1);
                }
                break;
            case Ask.Stop:
                foreach (var cable in Cables)
                    cable.Winch.Control.LetGo(Keys);
                break;
            case Ask.Next when Cables.Count > 0:
                int at = Cables.FindIndex(x => x.Id == _selected);
                _selected = at + 1 < Cables.Count ? Cables[at + 1].Id : All;
                Say(_selected == All ? "All winches" : $"Winch {_selected}");
                break;
            case Ask.Switch:
                var some = Selected().Where(x => MayUse(server, x)).ToArray();
                bool on = !some.Any(x => x.Block?.Enabled ?? x.Winch.SwitchedOn);
                foreach (var cable in some)
                    if (cable.Block is { } block) block.Enabled = on;       // the block's own switch; the winch follows it
                    else cable.Winch.Switch(on);
                if (some.Length > 0)
                    Say($"Winch {Names(some)} switched {(on ? "on" : "off")}");
                break;
            case Ask.GridSwitch:
                foreach (var same in Selected().Where(x => MayUse(server, x)).GroupBy(x => x.A.Grid).ToArray())
                    Say($"The electricity of grid {same.First().A.Id} is {(same.First().Power.Toggle() ? "on" : "off")}");
                break;
            case Ask.Faster or Ask.Slower:
                var tuned = Selected().Where(x => MayUse(server, x)).ToArray();
                foreach (var cable in tuned)
                {
                    var control = cable.Winch.Control;
                    float most = WinchBlockComponent.FastestOf(cable.Kind);
                    double speed = Math.Min(control.HeldVelocity, most) + (c.What == Ask.Faster ? 0.25 : -0.25);
                    if (cable.Block is { } own) own.SetControlVelocity((float)speed);
                    else control.HeldVelocity = Math.Clamp(speed, WinchControl.LeastVelocity, most);
                }
                if (tuned.Length > 0)
                    Say(FormattableString.Invariant($"Winch {Names(tuned)}: control velocity {tuned[0].Winch.Control.HeldVelocity:0.00} m/s"));
                break;
        }
    }

    private static List<Cable> Selected() => Cables.Where(c => _selected == All || c.Id == _selected).ToList();
    private static string Names(IEnumerable<Cable> cables) => string.Join(", ", cables.Select(c => c.Id));

    private static bool MayUse(Session server, Cable c)
    {
        bool may = Access.MayUse(server, c.A.Grid, c.A.Block);
        if (!may)
            Say($"Winch {c.Id}: you have no access to the block it stands on");
        return may;
    }

    /// <summary>The first end is the winch, the second the load.</summary>
    private static void MarkEnd(Session server, Command c, TetherSettings settings)
    {
        if (Aim(server, c, settings, out string? refusal) is not { } end)
        {
            Say(refusal!);
            return;
        }
        if (_first is not { } first)
        {
            if (BlockOf(end) is { } housing)
                end = EndOf(housing);
            if ((BlockOf(end) == null ? Refused(server, end, settings) : Access.MayUse(server, end.Grid, end.Block) ? null : "you have no access to that winch") is { } not)
            {
                Say($"No winch: {not}");
                return;
            }
            _first = end;
            Watch(end);
            Say("Winch end set. Aim at another grid for the load.", Describe(end));
            return;
        }
        var block = BlockOf(first);
        settings = OwnOf(block?.Kind ?? CableKind.Medium);
        double distance = (end.Point - first.Point).Length();
        string? why = ReferenceEquals(first.Grid, end.Grid) ? "both ends are on the same grid"
            : distance > settings.MaxLengthM ? FormattableString.Invariant($"too far: {distance:0} m, limit {settings.MaxLengthM:0} m")
            : block == null ? Refused(server, first, settings)
            : block.Cable != CableState.Whole ? "that winch has none itself, weld it up first" : null;
        if (why != null)
        {
            Say($"No cable: {why}");
            return;
        }
        _first = null;
        if (Cables.Find(x => block != null && ReferenceEquals(x.Block, block)) is { } old)
            Release(old, "its cable is fixed to a load instead");
        block?.Control.Stop();
        Watch(first);
        Watch(end);
        var winch = Winch.Fixed(++_lastId, settings.Winch, Math.Clamp(distance + settings.ExtraLengthM, settings.MinLengthM, settings.MaxLengthM), block?.Control);
        Cables.Add(new Cable(winch, first, end, new GridPower(server, first.Grid, first.Block), block, null));
        Say(FormattableString.Invariant($"Winch {winch.Id} with a fixed cable: {winch.Length:0.00} m"), $"{Describe(first)} <-> {Describe(end)}");
    }

    /// <summary>A winch whose cable ends in its own head, in the housing at first.</summary>
    private static void PlaceHead(Session server, Command c, TetherSettings settings)
    {
        if (Aim(server, c, settings, out string? refusal) is not { } end || (refusal = BlockOf(end) != null ? "a winch block has its own head" : Refused(server, end, settings)) != null)
        {
            Say($"No winch: {refusal}");
            return;
        }
        Watch(end);
        var winch = Winch.Docked(++_lastId, OwnOf(CableKind.Medium).Winch);
        Cables.Add(new Cable(winch, end, null, new GridPower(server, end.Grid, end.Block), null, NewMagnet(CableKind.Medium)));
        Say($"Winch {winch.Id} with a head, docked", Describe(end));
    }

    private static Magnet NewMagnet(CableKind kind) => new(_session!.Scene, _physics!, _reader!, GravityOf, _lands, at => _ground?.Ready(at) == true) { Anchors = new AnchorsOf(_session!.Scene, kind, k => OwnOf(k).Winch), Taken = Taken };

    /// <summary>Does another head sit in this anchor? The head of a torn off cable too, as long as it is there.</summary>
    private static bool Taken(Magnet me, object anchor)
    {
        foreach (var c in Cables)
            if (c.Magnet is { } m && m != me && m.Sits(anchor) || c.Left?.Magnet is { } left && left != me && left.Sits(anchor)) return true;
        return false;
    }

    /// <summary>For a winch without its block, which only the tests know.</summary>
    private static string? Refused(Session server, End winch, TetherSettings settings) =>
        !settings.TestWinchOnAnyBlock ? "that is not a winch block"
        : CountOut(settings).Out is var number && number >= settings.MaxTethers ? Places.Says(number)
        : Access.MayBuild(server, winch.Grid) ? null : "you may not build on that grid";

    // ------------------------------------------------------------------------------------------------ winch blocks

    private static WinchBlockComponent? BlockOf(End end) => end.Block.TryGet<WinchBlockComponent>();
    private static End EndOf(WinchBlockComponent block)
    {
        var (at, way) = block.OnGrid;
        return new End(block.Grid, block.Entity, at, way);
    }

    /// <summary>Every winch block of the world has its winch: one without gets a new one, with the head in the housing. And each follows its block's switch.</summary>
    private static void TakeBlocks(Session server)
    {
        foreach (var block in WinchBlockComponent.All.Keys)
        {
            if (!block.IsIn(server.Scene))
                continue;       // the client's picture of it
            var c = Cables.Find(x => ReferenceEquals(x.Block, block));
            if (c != null && !ReferenceEquals(c.A.Grid, block.Grid))
            {
                Release(c, "its block belongs to another grid now");
                c = null;
            }
            if (!LookAfterCable(c, block))
                c = null;
            if (c == null)
            {
                if (block.Rest > 0) { block.Rest--; block.Show("Status: Not ready"); continue; }
                if (!BodyReader.IsBody(block.Grid.Data))
                    continue;       // not in the world yet
                var end = EndOf(block);
                if (block.Pending != null)
                {
                    if (block.Cable != CableState.Whole) block.Pending = null;       // its parts are no longer all there
                    else if (!PutBack(server, block, end, out c)) continue;
                }
                Watch(end);
                if (c != null)
                {
                    c.Winch.Switch(block.Working && block.Built);
                    continue;
                }
                bool free = block.Control.FreeSpool;        // no command is carried on, but a switch is no command: it was saved with the world
                block.Control.Stop();
                block.Control.FreeSpool = free;
                var drum = OwnOf(block.Kind).Winch;
                c = new Cable(block.Cable != CableState.Whole ? Winch.WithoutCable(++_lastId, drum, block.Control, unfinished: block.Cable == CableState.Unfinished) : Winch.Docked(++_lastId, drum, block.Control), end, null, new GridPower(server, end.Grid, end.Block), block, NewMagnet(block.Kind));
                Cables.Add(c);
                Log.Write($"WINCH {c.Id}: {block.Kind}, {block.Cable switch { CableState.Whole => "ready, head in the housing", CableState.Unfinished => "not finished, no cable yet", _ => "its cable is broken" }} [{Describe(end)}]");
            }
            c.Winch.Switch(block.Working && block.Built);
        }
    }

    // ------------------------------------------------------------------------------------------------ saved cables

    /// <summary>So long a cable waits for the ground around it, or for the grid that its head held, ticks.</summary>
    private const int GroundWait = 90, GridWait = 30;

    /// <summary>The winch's grid as a save sees it: every place is on the grid, every speed is against the outlet's.</summary>
    private static SavedCable.Frame FrameOf(End a)
    {
        var data = a.Grid.Data;
        var place = data.GetWorldTransform();
        var speed = Vector3D.Zero;
        if (data.TryGet<RigidBodyData>(out var motion) && data.TryGet<RigidBodyMassProperties>(out var mass))
            speed = (Vector3D)motion.LinearVelocity + ((Vector3D)motion.AngularVelocity).Cross(a.Point - WorldTransform.Transform((Vector3D)mass.CenterOfMass, place));
        return new(x => WorldTransform.TransformInv(x, place), v => (Vector3D)WorldTransform.TransformDirectionInv((Vector3)v, place), x => WorldTransform.Transform(x, place), v => (Vector3D)WorldTransform.TransformDirection((Vector3)v, place), speed);
    }

    /// <summary>Adds where this winch's cable is, if it is outside. Called while the world is saved, on the scene's own thread between two ticks.</summary>
    public static void Save(WinchBlockComponent block, SavedWinch to)
    {
        if (block.Pending is { } waiting)       // saved again before it was put back
            (to.Out, to.Holds) = (waiting.Out, waiting.Holds);
        else if (Cables.Find(x => ReferenceEquals(x.Block, block)) is { } c && (to.Out = c.Winch.Save(FrameOf(c.A))) is { Locked: true })
            to.Holds = c.Magnet?.Save(GridHelper.GetGridId);
    }

    /// <summary>Terrain for the cables that are not back yet.</summary>
    private static void ExpectGround(bool alone)
    {
        bool first = alone;
        foreach (var block in WinchBlockComponent.All.Keys)
        {
            if (block.Pending?.Out is not { } saved || !block.IsIn(_session!.Scene) || saved.Fault(OwnOf(block.Kind).MaxLengthM) != null) continue;
            SavedCable.Frame f;
            try { if (!BodyReader.IsBody(block.Grid.Data)) continue; f = FrameOf(EndOf(block)); }
            catch (NullReferenceException) { continue; }        // the world is still being put together
            if (first) _ground!.Next();
            first = false;
            _ground!.Need(f.At(saved.Head), default, HeadRoom);
            var nodes = new Vector3D[saved.X.Length / 3];
            for (int i = 0; i < nodes.Length; i++) nodes[i] = f.At(saved.X, i);
            _ground.Need(nodes, new Vector3D[nodes.Length], CableRoom);
        }
    }

    /// <summary>
    /// Puts a saved cable back. What hangs on a head must not fall meanwhile: a head that held something is locked again at once if that is there; a free one waits until its ground is loaded.
    /// Returns false while it waits. "c" stays null if it cannot be put back: then the winch starts with its head docked.
    /// </summary>
    private static bool PutBack(Session server, WinchBlockComponent block, End end, out Cable? c)
    {
        c = null;
        var (saved, own) = (block.Pending!, OwnOf(block.Kind));
        try
        {
            var it = saved.Out!;
            if (it.Fault(own.MaxLengthM) is { } bad)
            {
                block.Pending = null;
                Log.Write($"NOT RESTORED the cable of a {block.Kind} winch, its head is docked: {bad}");
                return true;
            }
            var f = FrameOf(end);
            var head = f.At(it.Head);
            if (!it.Locked && !(_ground!.Ready(head) && Enumerable.Range(0, it.X.Length / 3).All(i => _ground.Ready(f.At(it.X, i)))) && ++block.Waited < GroundWait) { block.Show("Status: Loading"); return false; }
            var winch = Winch.Restored(_lastId + 1, own, it, f, end.Point, block.Control);
            var magnet = NewMagnet(block.Kind);
            var made = new Cable(winch, end, null, new GridPower(server, end.Grid, end.Block), block, magnet);
            string? why = null;
            if (it.Locked)
            {
                why = saved.Holds == null ? "what it held was not saved" : saved.Holds.Fault();
                if (why == null)
                {
                    var grid = saved.Holds!.Ground ? null : server.GetEntitiesOfType<CubeGridComponent>().FirstOrDefault(g => GridHelper.GetGridId(g.Data) == saved.Holds.Grid);
                    why = magnet.Restore(saved.Holds, grid?.Data, head, own.Winch, JudgeFor(made));
                    if (why != null && !saved.Holds.Ground && ++block.Waited < GridWait) { made.Power.Close(); block.Show("Status: Loading"); return false; }
                }
                if (why != null) winch.LetGo(why);
            }
            _lastId++;
            block.Pending = null;
            Cables.Add(c = made);
            Follow(c, magnet);
            Log.Write(FormattableString.Invariant($"RESTORED winch {c.Id}: {block.Kind}, {winch.Length:0.00} m outside in {it.Rest.Length} pieces, {it.Edges.Count} edges, head {(winch.HeadState != HeadState.Locked ? "free" : c.B is { } b ? $"on grid {b.Id}{(magnet.Seated ? ", in its anchor" : "")}" : "on terrain")}{(why == null ? "" : $", let go: {why}")}, waited {block.Waited} ticks [{Describe(end)}]"));
            if (why != null) Notices.Warn($"{NameOf(block.Kind)}: the magnet lost its hold while the world was loaded, {why}");
            return true;
        }
        catch (Exception ex)        // a world is worth more than a cable
        {
            block.Pending = null;
            c = null;
            Log.Write($"FAULT a saved cable was not put back, its head is docked: {ex}");
            return true;
        }
    }

    /// <summary>
    /// Is the cable still what the block's parts say? Unfinished and broken winches get theirs when the last part is welded in, with the head in the housing and
    /// no old command; one that has all its cable's parts ground out loses it. Returns false when the winch is to start afresh.
    /// </summary>
    private static bool LookAfterCable(Cable? c, WinchBlockComponent block)
    {
        bool broken = block.Cable == CableState.Broken;
        long before = block.PartsInside;
        switch (block.LookAfterCable())
        {
            case CableStep.Damage:
                Log.Write(FormattableString.Invariant($"DAMAGE winch {c?.Id}: the broken cable takes {before - block.PartsInside} of {before} parts, {block.PartsOfCable} belong to a cable; {block.Health}{(block.Cable == CableState.Broken ? "" : "; NOT DONE, tried again")}"));
                break;
            case CableStep.Fit when c != null:
                c.Winch.FitCable();
                c.Quieter = 0;
                if (broken) Say($"Winch {c.Id}: repaired, new cable with its head docked", block.Health);
                else Log.Write($"WINCH {c.Id}: finished, head in the housing");
                break;
            case CableStep.TakeOff when c != null:
                Release(c, "its parts were ground out of the winch");
                return false;
        }
        return true;
    }

    /// <summary>The readings of the control panel, ten times a second.</summary>
    private static void ShowInPanels()
    {
        foreach (var c in Cables)
        {
            if (c.Block is not { } block)
                continue;
            block.FollowFreeSpool();
            if (--c.Quieter > 0)
                continue;
            c.Quieter = 6;
            var w = c.Winch;
            // to the centimetre and to ten newtons: a controller that watches them is not to be told of every tremble
            block.Tell(new(w.HeadState == HeadState.Locked, w.Broken && w.State == WinchState.BrokenCable, MathF.Round((float)w.Length, 2), MathF.Round((float)((c.Tether?.Tension ?? 0) / 1000), 2)));
            if (w.Broken)
            {
                // which parts they are is shown by the game itself, to whoever points a welder at the winch
                block.Show(PanelText.OfBroken(w.State, w.Failure, block.Parts - block.PartsInside, block.Parts));
                continue;
            }
            block.Show(PanelText.Of(w, c.Own, c.Tether?.Tension ?? 0, block.Built));
        }
    }

    // ------------------------------------------------------------------------------------------------ aiming

    private static End? Aim(Session server, Command c, TetherSettings settings, out string? refusal)
    {
        using var hits = new Buffer<SweepQueryHit>(32, Allocator.Heap, "SE2TetherWorks.Aim");
        var args = RayCastArgs.CreateFromDirection(c.Eye, c.Look, (float)settings.AimRangeM);
        _physics!.CastRay(hits, in args, CollisionPreset.Default);
        foreach (var h in hits.ToArray().OrderBy(h => h.Fraction))
        {
            var entity = Entity.TryGetFromDataEntity(new DEntityContext(server.Scene, h.Body));
            if (entity?.TryGet<CharacterLifeComponent>() != null)
                continue;       // the engineer in front of the camera
            if (entity?.TryGet<GridPhysicsComponent>() is not { } physics || !BodyReader.IsBody(entity.Data))
                break;          // ground, an item: nothing to fix a cable to
            if (physics.TryGetBlockFromHit(h.SubCollider, h.Position, h.Normal) is not { } block)
                break;
            refusal = null;
            var at = entity.Data.GetWorldTransform();
            var away = h.Normal.LengthSquared() > 0.5f ? h.Normal : -c.Look;
            return new End(entity, block, (Vector3)WorldTransform.TransformInv(h.Position, at), WorldTransform.TransformDirectionInv(Vector3.Normalize(away), at));
        }
        refusal = FormattableString.Invariant($"No grid there (within {settings.AimRangeM:0} m)");
        return null;
    }

    /// <summary>For the tests: gives a grid, and all that is docked to it, some speed. An impulse at its centre of mass, no turn.</summary>
    private static void PushGrid(Session server, Command c, TetherSettings settings)
    {
        if (Aim(server, c, settings, out string? refusal) is not { } end)
        {
            Say(refusal!);
            return;
        }
        if (_reader!.ReadAlone(end.Grid.Data) is not { InvMass: > 0, Valid: true } body)
        {
            Say("This grid is static");
            return;
        }
        BodyReader.Push(end.Grid.Data, body.Com, (Vector3D)c.Look * (settings.PushSpeed / body.InvMass));
        Say(FormattableString.Invariant($"Pushed with {settings.PushSpeed:0.0} m/s"), Describe(end));
    }

    // ------------------------------------------------------------------------------------------------ ends that disappear

    private static void Watch(End end)
    {
        foreach (var entity in new[] { end.Grid, end.Block })
        {
            if (Watched.Any(w => ReferenceEquals(w.Entity, entity)))
                continue;
            Action<Entity> handler = e =>
            {
                Gone.Add(e);
                foreach (var c in Cables)       // now, while its block is still there, like the consumers of the game's own blocks
                    if (Uses(c.A, e))
                        c.Power.Close();
            };
            _session!.OnBeforeEntityRemovedFromScene.Add(entity, handler);
            Watched.Add((entity, handler));
            if (ReferenceEquals(entity, end.Grid) && entity.TryGet<CubeGridComponent>() != null)
                CubeGridComponent.SplitGridSpawnedSignal.Subscribe(entity, OnSplit);
        }
    }

    /// <summary>From within the game's own work on the grid: only noted here.</summary>
    private static void OnSplit(Entity from, Entity part) { lock (Splits) Splits.Add((from, part)); }

    private static void Unwatch()
    {
        for (int i = Watched.Count - 1; i >= 0; i--)
        {
            var (entity, handler) = Watched[i];
            if (Uses(_first, entity) || Cables.Any(c => Uses(c.A, entity) || Uses(c.B, entity) || Uses(c.Left?.B, entity)))
                continue;
            if (!Gone.Contains(entity))
            {
                _session!.OnBeforeEntityRemovedFromScene.Remove(entity, handler);
                if (entity.TryGet<CubeGridComponent>() != null)
                    CubeGridComponent.SplitGridSpawnedSignal.Unsubscribe(entity, OnSplit);
            }
            Watched.RemoveAt(i);
        }
    }

    private static bool Uses(End? end, Entity entity) => end != null && (ReferenceEquals(end.Grid, entity) || ReferenceEquals(end.Block, entity));

    /// <summary>The new grids that broke off this end's grid. The game does not move blocks: it removes those of the part and makes them anew there, in the same places of a grid that stands where the old one does.</summary>
    private static Entity[] PartsOf(End end) { lock (Splits) return [.. Splits.Where(s => ReferenceEquals(s.From, end.Grid)).Select(s => s.Part)]; }

    /// <summary>
    /// The winch stood on a part that broke off: its new block takes over winch, cable and head as they are, so nothing is laid again and nothing jumps. Its drum stands; that is the game's own rule
    /// for a block that leaves the world. Null if there is no such block, or no cable outside: then it starts afresh.
    /// </summary>
    private static Cable? CarryWinch(Cable c)
    {
        if (c.Block == null || c.Tether == null)
            return null;
        foreach (var part in PartsOf(c.A))
            foreach (var block in WinchBlockComponent.All.Keys)
            {
                if (!block.IsIn(_session!.Scene) || !ReferenceEquals(block.Grid, part) || block.Kind != c.Kind || block.Cable != CableState.Whole || !BodyReader.IsBody(part.Data)
                    || (block.OnGrid.At - c.A.Local).LengthSquared() > 1e-4f)
                    continue;
                var end = EndOf(block);
                block.TakeOver(c.Winch.Control);
                block.Pending = null;
                c.Power.Close();
                var moved = new Cable(c.Winch, end, c.B, new GridPower(_session, end.Grid, end.Block), block, c.Magnet) { Left = c.Left, HeldGround = c.HeldGround, Resets = c.Resets, BrokeAt = c.BrokeAt };
                Cables[Cables.IndexOf(c)] = moved;
                Watch(end);
                Log.Write($"SPLIT winch {c.Id} goes on with its cable on the part that broke off grid {c.A.Id} [{Describe(end)}]");
                return moved;
            }
        return null;
    }

    /// <summary>A fault in it costs this one hold, not all cables.</summary>
    private static T? Carried<T>(Cable c, Func<T?> carry)
    {
        try { return carry(); }
        catch (Exception ex) { Log.Write($"FAULT winch {c.Id} was not carried on after its grid broke apart: {ex}"); return default; }
    }

    /// <summary>What the head holds is on a part that broke off: it goes on holding the same block there.</summary>
    private static bool CarryHead(Cable c, Magnet magnet, End held)
    {
        foreach (var part in PartsOf(held))
        {
            string? why = magnet.MoveTo(part.Data, c.Own.Winch, JudgeFor(c));
            if (why == null && magnet.Part is (Entity grid, Entity block))
            {
                c.B = new End(grid, block, magnet.Local, default);
                Watch(c.B);
                Log.Write($"SPLIT winch {c.Id}: its head goes on holding on the part that broke off grid {held.Id} [{Describe(c.B)}]");
                return true;
            }
            Log.Write($"SPLIT winch {c.Id}: its head does not hold on to grid {GridHelper.GetGridId(part.Data)}, which broke off grid {held.Id}: {why}");
        }
        return false;
    }

    /// <summary>Before anything else in the tick: a cable whose block or grid has left the world is gone before it could pull once more. What only went to a new grid with a part that broke off goes on there.</summary>
    private static void DropGone()
    {
        if (Gone.Count == 0)
        {
            lock (Splits) Splits.Clear();
            return;
        }
        if (_first is { } first && (Gone.Contains(first.Grid) || Gone.Contains(first.Block)))
        {
            _first = null;
            Say($"First end forgotten: {Missing(first)}");
        }
        foreach (var each in Cables.ToArray())
        {
            var c = each;
            if (c.Left is { B: { } held } left && Missing(held) is { } gone)
            {
                if (left.Magnet == null) left.Stump.DropFar();
                else left.Stump.Far?.LetGo(gone);
                left.B = null;
            }
            string? lost = c.B is { } far ? Missing(far) : null;
            if (Missing(c.A) is { } why)
            {
                if (Carried(c, () => CarryWinch(c)) is not { } moved)
                {
                    Release(c, why);
                    continue;
                }
                c = moved;
            }
            if (lost != null && c.Magnet == null)
                Release(c, lost);
            else if (lost != null && !Carried(c, () => CarryHead(c, c.Magnet!, c.B!)))
            {   // a head only lets go: cable and winch stay
                c.Winch.LetGo(lost);
                c.B = null;
            }
        }
        Unwatch();
        Gone.Clear();
        lock (Splits) Splits.Clear();
    }

    /// <summary>What of this end has left the world, or null. A whole grid and its blocks leave together; the grid counts then.</summary>
    private static string? Missing(End end) =>
        Gone.Contains(end.Grid) ? $"grid {end.Id} was removed" : Gone.Contains(end.Block) ? $"the block it was fixed to was removed from grid {end.Id}" : null;

    private static void Release(Cable c, string why)
    {
        var (t, w) = (c.Tether, c.Winch);
        double tension = t?.Tension ?? 0;
        t?.Release(why);
        c.Power.Close();
        Cables.Remove(c);
        if (Cables.Count == 0)
        {
            _ground?.Rest();
            _solids?.Forget();      // nobody takes in any more what grids and ground go on telling
        }
        if (c.Block is { } block)
        {
            block.Control.Stop();
            block.Control.Wish = WinchWish.None;
            block.Tell(default);
            block.Rest = 60;        // then it starts afresh, with its head in the housing
        }
        if (_selected == c.Id)
            _selected = All;
        Say($"Cable {c.Id} released: {why}", FormattableString.Invariant($"tension {tension / 1000:0.0} kN, peak {(t?.PeakTension ?? 0) / 1000:0.0} kN, catches {t?.Catches ?? 0}, electricity {w.Electricity / 1000:0.0} kJ, work {w.Work / 1000:0.0} kJ, heat {w.Heat / 1000:0.0} kJ, brake slipped {w.Slipped:0.00} m, {t?.Misses ?? 0} ticks not exact"));
        if (Gone.Count == 0)
            Unwatch();
    }

    // ------------------------------------------------------------------------------------------------ words

    private static string Describe(End end)
    {
        double mass = _reader!.ReadAlone(end.Grid.Data) is { InvMass: > 0 } body ? 1 / body.InvMass : 0;
        return $"grid {GridHelper.GetGridId(end.Grid.Data)} ({(mass > 0 ? $"{mass:0} kg" : "static")}), block {end.Block.DebugName}";
    }

    /// <summary>For the log, and on the screen with ShowReadings. What a player has to know goes to <see cref="Notices"/>.</summary>
    internal static void Say(string message, string? details = null)
    {
        (_message, _messageAt) = (message, System.Diagnostics.Stopwatch.GetTimestamp());
        Log.Write(details == null ? message : $"{message} [{details}]");
    }
}
