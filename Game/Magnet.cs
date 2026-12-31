using Keen.VRage.Core;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Data;
using Keen.VRage.Physics.Queries;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>What a surface is to the head. Passed: it is not there for it (the winch it belongs to). Solid: it lies on it. Magnetic: it may lock on it too. Person: is pushed aside, and only so far.</summary>
internal enum SurfaceKind { Passed, Solid, Magnetic, Person }

/// <summary>Says what a hit belongs to. "part": what the head would be fixed to (the block); it has to be known for <see cref="SurfaceKind.Magnetic"/>.</summary>
internal delegate SurfaceKind Judge(DEntityContext body, SubColliderKey sub, Vector3D at, Vector3 normal, out object? part);

/// <summary>An anchor of the head's own class near it: the body it belongs to, the middle of its socket's floor, and the way out of the socket. "Part": the same as the judge says of its block.</summary>
internal readonly record struct Anchor(DEntityContext Body, object Part, Vector3D Floor, Vector3D Face);

/// <summary>Knows the anchors. Only those a head of this class fits into are named; what any anchor holds, and whether its socket is still whole, it says of every part.</summary>
internal interface IAnchors
{
    void Near(Vector3D at, double reach, List<Anchor> found);
    AnchorGrip Grip(object part);
}

/// <summary>
/// The head of one winch in the world: which surfaces are near it, what the magnet pulls at, where it holds on. It finds; the solver (<see cref="HeadTouch"/>,
/// <see cref="CableHead"/>) works out all forces, and the winch says what the magnet may do. Every impulse goes to a grid at the place where it acts.
/// No connection of the game is made between the grids, and nothing else passes between them.
/// Only engine types: the bench compiles this file too.
///
/// Every tick: <see cref="Before"/> once the winch end is read, then the solver, then <see cref="After"/>.
/// </summary>
/// <param name="gravity">How this body falls, m/s²: what the engine will add to its speed in the coming step.</param>
/// <param name="lands">The ground it may hold on to. Null: only grids.</param>
/// <param name="loaded">Is the ground at this place there, if there is any? Ground that is not loaded is not gone.</param>
internal sealed class Magnet(Scene scene, IPhysics physics, BodyReader reader, Func<DEntityContext, Vector3D> gravity, Lands? lands = null, Func<Vector3D, bool>? loaded = null)
{
    /// <summary>Surfaces are looked for this far around the head, plus as far as it flies in a tick: a taut cable can throw it quickly.</summary>
    private const double Near = 2;
    /// <summary>The same for terrain it touches. What the magnet pulls at further away is looked for by itself (<see cref="LookFor"/>).</summary>
    private const double SoilAround = 0.5;
    /// <summary>Touching: no more air than this.</summary>
    private const double Close = 0.01;
    /// <summary>Points that leave the plane of a nearer surface of the same body by less belong to the same flat wall.</summary>
    private const double Flat = 0.01;
    /// <summary>The nearest point lies on a flat face, not on an edge, if the directions differ by less than this.</summary>
    private static readonly double FaceCos = Math.Cos(20 * Math.PI / 180);

    /// <summary>At most so many contacts with terrain; the rest is for blocks.</summary>
    private const int MostSoil = 4;

    private readonly HeadTouch _touch = new();
    private readonly Soil _soil = new();
    private readonly List<(DEntity Body, SubColliderKey Key)> _soilOf = [];
    private readonly DEntity[] _bodies = new DEntity[HeadTouch.Most];
    private DEntity _pulled, _held;
    private Hold? _hold;
    private Vector3D _local;
    private Vector3 _localNormal;

    /// <summary>
    /// Ground that a head holds on to. It never moves, so the head's place is one in the world, and no body belongs to it: the game puts new pieces in place of old ones.
    /// Nothing of it is read again while nobody says that it has changed.
    /// </summary>
    private sealed class Hold(Vector3D at, Vector3D normal, double[] far)
    {
        public readonly Vector3D At = at, Normal = normal;
        public readonly double[] Far = far;
        public readonly List<Lands.Piece> Pieces = [];
        /// <summary>Ticks since it was read, and ticks since a piece of it was missing.</summary>
        public int Since, Missing;
        /// <summary>From a save, and not read in this world yet: it is taken for whole until its ground is loaded.</summary>
        public bool Unread;
    }
    /// <summary>Ground that nobody tells about is read again after so many ticks.</summary>
    private const int Stale = 30;
    /// <summary>A piece of ground that is missing may be on its way back: so many ticks it is waited for, if the ground there is loaded and if it is not.</summary>
    private const int Swaps = 10, Loads = 300;
    /// <summary>What a magnet could take hold of. "Bad": why not here, though it is near enough.</summary>
    private readonly record struct Target(int Body, DEntity Of, Vector3D Point, Vector3D Away, Vector3D Face, double Gap, string? Bad, object? Part, double[]? Far);
    private readonly Soil _near = new();
    private readonly List<Lands.Piece> _nearOf = [], _pieces = [];

    /// <summary>Null: there are none.</summary>
    public IAnchors? Anchors { get; init; }
    private readonly AnchorGuide _guide = new();
    private readonly List<Anchor> _anchors = [];
    private readonly List<AnchorGuide.Spot> _spots = [];
    private bool _seated;
    /// <summary>The locked head sits in an anchor of its class.</summary>
    public bool Seated => _hold == null && _seated;
    /// <summary>It sits in this one.</summary>
    public bool Sits(object part) => Seated && Equals(Part, part);
    /// <summary>Does the head of another winch sit in this one already? Heads do not touch each other, so nothing else would keep the second one out.</summary>
    public Func<Magnet, object, bool>? Taken { get; init; }

    /// <summary>What a locked head holds on to; for the caller, who knows what it is and when it is gone.</summary>
    public object? Part { get; private set; }
    /// <summary>The body it is locked to; none if it holds on to ground.</summary>
    public DEntityContext? Held => _hold == null ? new(scene, _held) : null;
    public bool OnGround => _hold != null;
    /// <summary>For the readings: how often ground it holds on to was read again.</summary>
    public int Rereads { get; private set; }
    /// <summary>The head's place on what it holds, in the coordinates of that body.</summary>
    public Vector3 Local => (Vector3)_local;
    /// <summary>What the magnet did to the head in the last tick, N·s.</summary>
    public Vector3D Pulls => _touch.Pull;
    /// <summary>For the readings: does it lie on something, and how much air is there to what it pulls at.</summary>
    public bool Touching => _touch.Touching;
    /// <summary>What it lies on or is pressed against; the first one, if there are several.</summary>
    public DEntityContext? Against
    {
        get
        {
            for (int i = 0; i < _touch.Count; i++)
                if (_touch.Contacts[i].On)
                    return new(scene, _bodies[i]);
            return null;
        }
    }
    public double Gap { get; private set; }
    /// <summary>It touches a magnetic surface but may not lock yet, and why.</summary>
    public string? NotYet { get; private set; }

    /// <summary>For a head that would leave the housing, or go into it: is the way free? Only looked at when that matters. Not only straight ahead: the head is a ball.</summary>
    public void LookOut(Winch winch, Vector3D at, Vector3D outwards, WinchSettings s, Judge judge)
    {
        winch.Blocked = false;
        if (winch.HeadState == HeadState.Free && winch.Head is { } head && winch.Length < 1.5 * s.GuideM)
        {
            var home = at - head.X;
            double far = home.Length();
            winch.Blocked = far > 1e-3 && Meets(head.X, home / far, far, judge);
            return;
        }
        if (winch.Control.Way <= 0 || winch.HeadState is not (HeadState.Docked or HeadState.Undocking)) return;
        var side = Vector3D.Normalize(outwards.Cross(Math.Abs(outwards.X) < .7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
        var other = outwards.Cross(side);
        winch.Blocked = Meets(at, outwards, s.GuideM + s.HeadRadiusM, judge);
        for (int i = 0; i < 8 && !winch.Blocked; i++)
        {   // as far as the ball reaches there, and with a little room: a wall right beside it is no obstacle
            double turn = i * Math.PI / 4;
            winch.Blocked = Meets(at + (side * Math.Cos(turn) + other * Math.Sin(turn)) * (Rim * s.HeadRadiusM), outwards, s.GuideM + s.HeadRadiusM * Math.Sqrt(1 - Rim * Rim), judge);
        }
    }
    private const double Rim = .9;

    /// <summary>Is there anything on this line that the head cannot pass?</summary>
    private bool Meets(Vector3D from, Vector3D way, double far, Judge judge)
    {
        using var hits = new Buffer<SweepQueryHit>(16, Allocator.Heap, "SE2TetherWorks.LookOut");
        var ray = RayCastArgs.CreateFromDirection(from, (Vector3)way, (float)far);
        physics.CastRay(hits, in ray, CollisionPreset.Default);
        foreach (var hit in hits)
            if (scene.Lives(hit.Body) && judge(new(scene, hit.Body), hit.SubCollider, hit.Position, hit.Normal, out _) is not (SurfaceKind.Passed or SurfaceKind.Person)) return true;     // nobody can shut a winch by standing before it
        return false;
    }

    /// <summary>Puts the far end of the cable where it is now: on the head, or on the body it holds. "own": the winch's body, which is never locked to.</summary>
    /// <param name="part">Is what it holds still where it was? Asked every tick; false lets go.</param>
    public void Before(Winch winch, Vector3D fall, double h, WinchSettings s, int own, Judge judge, Func<bool> part)
    {
        if (winch.Head is not { } head || winch.Cable is not { } cable) { Forget(cable: winch.Cable); return; }
        _touch.Clear();
        NotYet = null;
        if (winch.HeadState == HeadState.Locked)
        {
            if (_hold is { } ground ? !Stands(ground, s.HeadRadiusM, judge) : !scene.Lives(_held) || !BodyReader.IsBody(new(scene, _held)) || !part())
                winch.LetGo(_hold != null ? "the ground it held is gone or has changed" : "what it held is gone");
        }
        if (winch.HeadState != HeadState.Locked) (Part, _hold) = (null, null);
        if (winch.HeadState != HeadState.Locked)
        {
            Look(winch, head, fall, h, s, own, judge, cable);
            if (winch.HeadState != HeadState.Locked)
            {
                cable.Touch = _touch;
                cable.FallsB = default;
                (cable.BodyB, cable.PointB) = (reader.Add(head.Body(fall, h)), head.X);
                return;
            }
        }
        cable.Touch = null;
        if (_hold is { } on)
        {
            (cable.BodyB, cable.PointB, cable.FallsB) = (reader.Ground(), on.At, default);
            head.Facing = -on.Normal;
        }
        else
        {
            var held = new DEntityContext(scene, _held);
            var place = held.Get<WorldTransform>();
            (cable.BodyB, cable.PointB) = (reader.Read(held), WorldTransform.Transform(_local, in place));
            cable.FallsB = Falls(held, cable.BodyB, h);
            head.Facing = -(Vector3D)WorldTransform.TransformDirection(_localNormal, place);
        }
        head.Ride(ref reader.Bodies[cable.BodyB], cable.PointB, fall, h);
    }

    /// <summary>What a locked head holds, for the save. "number": the number of a grid in this world.</summary>
    public SavedHold? Save(Func<DEntityContext, int> number) =>
        _hold is { } on ? new() { Ground = true, At = SavedCable.Numbers(on.At, 1e7), Normal = SavedCable.Numbers(on.Normal, 1e9), Far = [.. on.Far.Select(x => double.IsFinite(x) ? x : (double?)null)] }
        : Part == null || !scene.Lives(_held) ? null
        : new() { Grid = number(new(scene, _held)), Seated = _seated, At = SavedCable.Numbers(_local, 1e7), Normal = SavedCable.Numbers(_localNormal, 1e9) };

    /// <summary>
    /// Takes hold again of what a save says, exactly where it was: nothing is moved. What stands there now has to be the same: a magnetic surface of that grid right at the head, and for one that sat in
    /// an anchor, that anchor. Ground is believed until it is loaded (<see cref="Hold.Unread"/>). Returns why it holds nothing, or null.
    /// </summary>
    /// <param name="body">The grid it held; not asked for with ground.</param>
    public string? Restore(SavedHold from, DEntityContext? body, Vector3D head, WinchSettings s, Judge judge)
    {
        var (at, normal) = (SavedCable.Vector(from.At), SavedCable.Vector(from.Normal));
        if (from.Ground)
        {
            if (lands == null) return "it held ground, and none is known";
            if ((at - head).Length() > Drifted) return "the ground it held is somewhere else";
            _hold = new(at, normal, [.. from.Far!.Select(x => x ?? double.NaN)]) { Unread = true };
            return null;
        }
        if (body is not { } grid || !BodyReader.IsBody(grid)) return "the grid it held is not there";
        var place = grid.Get<WorldTransform>();
        at = WorldTransform.Transform(at, place);
        var face = WorldTransform.TransformDirection((Vector3)normal, place);
        if ((at - head).Length() > Drifted) return "the grid it held is somewhere else";
        object? part = null;
        if (from.Seated && Anchors != null)
        {
            _anchors.Clear();
            Anchors.Near(at, 1, _anchors);
            foreach (var a in _anchors) if (a.Body.Entity.Equals(grid.Entity) && Sits(at, a, s.HeadRadiusM, Same)) part = a.Part;
            _anchors.Clear();
        }
        bool seated = part != null;
        if (part == null)
        {
            float far = (float)(s.HeadRadiusM + Same);
            using var hits = new Buffer<NearestQueryHit>(32, Allocator.Heap, "SE2TetherWorks.Restore");
            physics.QueryPoint(hits, new PointQueryArgs(at, far) { Position = at, MaxDistance = far }, CollisionPreset.Default);
            double least = double.MaxValue;
            foreach (ref var hit in hits.Data)
            {
                if (!hit.Body.Equals(grid.Entity) || !(hit.SeparatingDistance < least) || Math.Abs(hit.SeparatingDistance - s.HeadRadiusM) > Same) continue;
                var away = hit.SeparatingNormal.LengthSquared() > .5f ? hit.SeparatingNormal : face;
                if (judge(grid, hit.SubCollider, hit.Position, away, out var block) == SurfaceKind.Magnetic && block != null) (least, part) = (hit.SeparatingDistance, block);
            }
        }
        if (part == null) return "the block it held is not there";
        (Part, _hold, _held, _seated) = (part, null, grid.Entity, seated);
        (_local, _localNormal) = (SavedCable.Vector(from.At), (Vector3)normal);
        return null;
    }
    /// <summary>
    /// A grid broke apart, and the block that the head holds is on the part that has become this new grid, in the same place: the game makes such blocks anew. Holds on to it there, exactly as before.
    /// Returns why not, or null; then nothing has changed.
    /// </summary>
    public string? MoveTo(DEntityContext grid, WinchSettings s, Judge judge)
    {
        if (_hold != null || Part == null) return "it holds no grid";
        if (!BodyReader.IsBody(grid)) return "the new grid is not there yet";
        var from = new SavedHold { Seated = _seated, At = SavedCable.Numbers(_local, 1e7), Normal = SavedCable.Numbers(_localNormal, 1e9) };
        return Restore(from, grid, WorldTransform.Transform(_local, grid.Get<WorldTransform>()), s, judge);
    }

    /// <summary>The head of a save and what it held belong together if they are no further apart than this, m; and a surface is the same one up to so much air or depth.</summary>
    private const double Drifted = .5, Same = .03;

    /// <summary>Gives everything the head touches, pulls at or holds its share, and moves the head on. The cable's own pull on what it holds is given by <see cref="BodyReader.Apply"/>.</summary>
    public void After(Winch winch, double h, WinchSettings s)
    {
        if (winch.Head is not { } head || winch.Cable is not { State: not TetherState.Released } cable) return;
        ref readonly var body = ref reader.Bodies[cable.BodyB];
        if (winch.HeadState == HeadState.Locked)
        {
            var weight = head.Rode(body, h);
            if (Held is { } held) BodyReader.Push(held, cable.PointB, weight);
            var grip = Part != null && Anchors != null ? Anchors.Grip(Part) : AnchorGrip.None;
            winch.Holds((cable.ImpulseOnB - cable.SideOnA + weight) / h, -head.Facing, s, grip with { Seats = grip.Seats && _seated });
            return;
        }
        for (int i = 0; i < _touch.Count; i++)
            BodyReader.Push(new(scene, _bodies[i]), _touch.At, -_touch.Contacts[i].Impulse);
        if (_touch.PulledBody >= 0 && !_atGround)
            BodyReader.Push(new(scene, _pulled), _touch.PulledPoint, -_touch.Pull);
        head.Take(body, h, _touch.Out);
    }

    /// <summary>
    /// How much of the speed it gains by falling a body already moves with in the same tick. The engine adds gravity in as many small steps as its solver
    /// takes, and moves the body after each: (n + 1) / 2n. Measured in the bench for several n; read from the engine, as the game sets it.
    /// </summary>
    internal static double FallShare(IPhysics physics) { int n = Math.Max(1, physics.SolverSettings.NumSolverIterations); return (n + 1) / (2.0 * n); }

    private Vector3D Falls(DEntityContext e, int body, double h) { var (gains, share) = reader.Falls(body, gravity(e), h); return gains * share; }

    private void Forget(Tether? cable) { _touch.Clear(); (Part, _hold) = (null, null); if (cable != null) cable.Touch = null; }

    private void Look(Winch winch, CableHead head, Vector3D fall, double h, WinchSettings s, int own, Judge judge, Tether cable)
    {
        double radius = s.HeadRadiusM;
        var toCable = cable.Chain is { } chain ? chain.X[chain.Pieces] - chain.X[chain.Pieces - 1] : head.X - cable.PointA;
        (winch.Attracting, winch.ToAnchor, winch.Ready, winch.NotReady, _seated) = (false, false, false, null, false);
        if (!winch.MagnetPulls) _guide.Forget();
        _touch.Friction = s.HeadFriction;
        double turn = s.TurnSpeed * Math.PI / 180 * h;

        LookDown(head, radius, h, judge);
        int soil = _touch.Count;

        double far = radius + Math.Max(Near, s.CaptureRangeM) + head.V.Length() * h;
        using var hits = new Buffer<NearestQueryHit>(32, Allocator.Heap, "SE2TetherWorks.Head");
        physics.QueryPoint(hits, new PointQueryArgs(head.X, (float)far) { Position = head.X, MaxDistance = (float)far }, CollisionPreset.Default);
        hits.Data.Sort((a, b) => a.SeparatingDistance.CompareTo(b.SeparatingDistance));
        NearestQueryHit? pulled = null;
        object? held = null;
        // What it could hold is looked for while the magnet pulls; to know when a head that let go is clear of it; and as soon as the head touches anything, however it came there.
        bool looks = winch.MagnetPulls || winch.Rests;
        for (int i = 0; i < soil && !looks; i++) looks = _touch.Contacts[i].Gap <= Close;
        foreach (ref var hit in hits.Data)
        {
            if (!double.IsFinite(hit.SeparatingDistance) || !scene.Lives(hit.Body)) continue;       // a grid that was removed is still found for a moment
            if (!(hit.SeparatingNormal.LengthSquared() > 0.5f)) hit.SeparatingNormal = Outwards(hit, head.X, -toCable);
            double gap = hit.SeparatingDistance - radius;
            bool wants = pulled == null && gap <= s.CaptureRangeM && (looks || gap <= Close);
            var normal = Vector3D.Normalize((Vector3D)hit.SeparatingNormal);
            bool same = _touch.Count >= HeadTouch.Most;
            for (int i = soil; i < _touch.Count && !same; i++)
                same = _bodies[i].Equals(hit.Body) && Vector3D.Dot(hit.Position - _touch.Contacts[i].Point, _touch.Contacts[i].Normal) < Flat;
            if (same && !wants) continue;
            var context = new DEntityContext(scene, hit.Body);
            var kind = judge(context, hit.SubCollider, hit.Position, hit.SeparatingNormal, out var block);
            if (kind == SurfaceKind.Passed || kind == SurfaceKind.Person && !Stops(context, normal, gap, head, own, h)) continue;
            int body = BodyReader.IsBody(context) ? reader.Read(context) : reader.Ground();
            if (!same)
            {
                _bodies[_touch.Count] = hit.Body;
                _touch.Contacts[_touch.Count++] = new Contact { Body = body, Point = hit.Position, Normal = normal, Gap = gap, Falls = kind == SurfaceKind.Person ? default : Falls(context, body, h) };
            }
            if (wants && kind == SurfaceKind.Magnetic && block != null && body != own && physics.GetBodyCollider(hit.Body) is not IVoxelCollider) (pulled, held) = (hit, block);
        }
        Target? found = looks ? LookFor(head.X, s, judge) : null;
        if (pulled is { } near && !(near.SeparatingDistance - radius > found?.Gap))
        {
            var out1 = Vector3D.Normalize((Vector3D)near.SeparatingNormal);
            var behind = FaceBehind(near, out1) ?? out1;
            found = new(reader.Read(new(scene, near.Body)), near.Body, near.Position, out1, behind, near.SeparatingDistance - radius, Vector3D.Dot(behind, out1) >= FaceCos ? null : "on an edge", held, null);
        }
        var mode = winch.Control.Mode;
        switch (Seek(winch, head, cable.PointA, fall, h, s, own, judge, mode, looks, found is { Bad: null }))
        {
            case Sought.Led: return;
            case Sought.Waits: head.Face(toCable, turn); return;
            case Sought.None when mode == TetherAttachmentMode.AnchorsOnly:
                if (winch.Rests && _anchors.Count == 0) winch.Control.Clear();
                if (found is { Gap: <= Close }) NotYet = winch.NotReady = "it is set to anchors only";
                head.Face(toCable, turn);
                return;
        }
        if (found == null)
            for (int i = 0; i < _touch.Count; i++)      // it lies on its own ship or base: says so, or it looks like a fault
                if (_touch.Contacts[i].Body == own && _touch.Contacts[i].Gap <= Close) winch.NotReady = "on the winch's own grid only an anchor holds it";
        if (found is not { } to) { if (winch.Rests && _anchors.Count == 0) winch.Control.Clear(); head.Face(toCable, turn); return; }
        if (!winch.MagnetPulls && to.Gap > Close) { head.Face(toCable, turn); return; }

        var (at, away, face) = (to.Body, to.Away, to.Face);
        var falls = to.Far == null ? Falls(new(scene, to.Of), at, h) : default;
        Gap = to.Gap;
        head.Face(-face, turn);
        var speed = head.V - reader.Bodies[at].VelocityAt(to.Point);
        if (Gap <= Close)
        {
            NotYet = to.Bad ?? (speed.Length() > s.LockSpeed ? "too fast" : Vector3D.Dot(head.Facing, -face) < Math.Cos(s.LockAngle * Math.PI / 180) ? "turning" : null);
            (winch.Ready, winch.NotReady) = (NotYet == null, NotYet);
            if (NotYet == null && winch.MayLock)
            {
                Part = to.Part;
                if (to.Far != null) { _hold = new(head.X, face, to.Far); lands!.Read(Around(_hold, radius), _near, _nearOf, _hold.Pieces); }
                else
                {
                    var place = new DEntityContext(scene, to.Of).Get<WorldTransform>();
                    _held = to.Of;
                    _local = WorldTransform.TransformInv(head.X, place);
                    _localNormal = WorldTransform.TransformDirectionInv((Vector3)face, place);
                }
                winch.Lock();
                return;
            }
        }
        if (!winch.MagnetPulls) return;
        // On an edge the pull goes further onto the face, else the head would stay there for ever: so far that it slides off a corner of three faces as well,
        // against the friction there. (One radius was too little: it sat on the edge of a box for five seconds until that had turned.)
        var goal = to.Point;
        if (to.Bad != null)
        {
            var inwards = face * Vector3D.Dot(away, face) - away;
            if (inwards.LengthSquared() > 1e-6) goal += Vector3D.Normalize(inwards) * (4 * radius);
        }
        var way = Vector3D.Normalize(goal - head.X);
        // Never faster together than the approach speed: both give way to the pull, a light part at its edge much more than its mass says.
        double pull = Math.Min(s.PullAt(Gap) * h, Math.Max(0, s.ApproachSpeed - Vector3D.Dot(speed + fall * h - falls, way)) / (1 / head.Mass + reader.Bodies[at].Mobility(goal, way)));
        (_touch.Pull, _touch.PulledPoint, _touch.PulledBody, _pulled) = (way * pull, goal, at, to.Of);
        _atGround = to.Far != null;
        winch.Attracting = true;
    }
    private bool _atGround;

    private enum Sought { None, Waits, Led }

    /// <summary>
    /// The way to an anchor. Pulled is only at one of the head's class, whose front it can see: nothing solid may stand between. And only by force: the magnet steers the head over the socket and
    /// down into it, against its weight, its swing and the pull of its cable as far as its strength goes. Locked is where it then lies, so nothing is ever moved into place.
    /// </summary>
    private Sought Seek(Winch winch, CableHead head, Vector3D outlet, Vector3D fall, double h, WinchSettings s, int own, Judge judge, TetherAttachmentMode mode, bool looks, bool surface)
    {
        _anchors.Clear(); _spots.Clear();
        if (Anchors == null || s.CaptureRangeM <= 0 || !looks && !Touches()) return Sought.None;
        double radius = s.HeadRadiusM;
        Anchors.Near(head.X, s.CaptureRangeM * AnchorGuide.Keeps, _anchors);
        for (int i = _anchors.Count - 1; i >= 0; i--)
            if ((_anchors[i].Floor + _anchors[i].Face * radius - head.X).Length() > s.CaptureRangeM * AnchorGuide.Keeps || !scene.Lives(_anchors[i].Body.Entity) || !BodyReader.IsBody(_anchors[i].Body) || reader.Read(_anchors[i].Body) == own && AtHome(winch, (_anchors[i].Floor + _anchors[i].Face * radius - outlet).Length(), s) || Vector3D.Dot(head.X - _anchors[i].Floor, _anchors[i].Face) < .9 * radius) _anchors.RemoveAt(i);
        for (int i = _anchors.Count - 1; i >= 0; i--)
        {
            if (Taken?.Invoke(this, _anchors[i].Part) != true) continue;
            if (Sits(head.X, _anchors[i], radius, Close)) { NotYet = winch.NotReady = "another head is in this anchor"; return Sought.Waits; }
            _anchors.RemoveAt(i);
        }
        foreach (var a in _anchors) _spots.Add(new(a.Part, (a.Floor + a.Face * radius - head.X).Length()));
        int at = -1;
        bool waits = false;
        // it sits in one already, however it came there: that is one in every mode
        for (int i = 0; i < _anchors.Count && at < 0; i++) if (Sits(head.X, _anchors[i], radius, Down)) at = i;
        if (at >= 0) _guide.Sits();
        else if (winch.MagnetPulls && mode != TetherAttachmentMode.AnySurface)
            at = _guide.Choose(_spots, s.CaptureRangeM, Touches(), surface && mode == TetherAttachmentMode.PreferAnchors, i => Free(head.X, _anchors[i], radius, judge), out waits);
        // let down without the magnet's lead: from where a plain surface would be taken it counts as sitting, or it would be locked there as if there were no socket
        bool sits = at >= 0 && Sits(head.X, _anchors[at], radius, Down);
        for (int i = 0; i < _anchors.Count && at < 0; i++) if (Sits(head.X, _anchors[i], radius, Close)) (at, sits) = (i, true);
        if (at < 0) return waits ? Sought.Waits : Sought.None;

        var to = _anchors[at];
        int body = reader.Read(to.Body);
        var rel = head.X - to.Floor;
        double up = Vector3D.Dot(rel, to.Face), air = Math.Max(0, up - radius);
        var side = rel - to.Face * up;
        head.Face(-to.Face, s.TurnSpeed * Math.PI / 180 * h);
        Gap = _spots[at].Far;
        var speed = head.V - reader.Bodies[body].VelocityAt(head.X);
        if (sits)
        {
            NotYet = speed.Length() > s.LockSpeed ? "too fast" : Vector3D.Dot(head.Facing, -to.Face) < Straight ? "turning" : null;
            (winch.Ready, winch.NotReady) = (NotYet == null, NotYet);
            if (NotYet == null && winch.MayLock)
            {
                var place = to.Body.Get<WorldTransform>();
                (Part, _held, _seated) = (to.Part, to.Body.Entity, true);
                _local = WorldTransform.TransformInv(head.X, place);
                _localNormal = WorldTransform.TransformDirectionInv((Vector3)to.Face, place);
                _guide.Forget();
                winch.Lock();
                return Sought.Led;
            }
        }
        else if (Touches()) NotYet = winch.NotReady = "on its way to an anchor";
        if (!winch.MagnetPulls) return Sought.Led;
        var missing = AnchorGuide.Course(side, air, to.Face, s.ApproachSpeed) - (speed + fall * h - Falls(to.Body, body, h));
        (_touch.Pull, _touch.PulledPoint, _touch.PulledBody, _pulled) = (AnchorGuide.Pull(reader.Bodies[body], head.X, head.Mass, missing, s.PullAt(Gap, anchor: true) * h), head.X, body, to.Body.Entity);
        _atGround = false;
        (winch.Attracting, winch.ToAnchor) = (true, true);
        return Sought.Led;
    }
    /// <summary>
    /// A winch may use the anchors of its own grid, but none of that grid's other surfaces: an anchor is put there on purpose, the rest is what the head has to get past. What cable and head then pull
    /// at stays inside that one body. Only the way home comes first: while the cable is wound in, an own anchor beside the housing takes no head.
    /// </summary>
    internal static bool AtHome(Winch winch, double fromOutlet, WinchSettings s) => winch.WindsIn && fromOutlet < 3 * s.GuideM + s.CaptureRangeM;

    /// <summary>In an anchor the head faces exactly the way of the socket: not off by more than this.</summary>
    private static readonly double Straight = Math.Cos(1 * Math.PI / 180);
    private bool Touches() { for (int i = 0; i < _touch.Count; i++) if (_touch.Contacts[i].Gap <= Close) return true; return false; }

    /// <summary>It sits with no more air under it than this, m: a plain surface is taken a little earlier (<see cref="Close"/>), but an anchor is there to be exact.</summary>
    private const double Down = .005;
    private static bool Sits(Vector3D head, in Anchor a, double radius, double most)
    {
        var rel = head - a.Floor;
        double up = Vector3D.Dot(rel, a.Face);
        return up - radius <= most && (rel - a.Face * up).Length() <= AnchorGuide.Slack;
    }

    /// <summary>Is there nothing solid between the head and the place where it would sit, and is the socket empty? That place is above the rim of the socket, so an anchor never hides itself from its front.</summary>
    private bool Free(Vector3D head, in Anchor a, double radius, Judge judge)
    {
        var way = a.Floor + a.Face * radius - head;
        double far = way.Length();
        // and nothing in the socket or right over it: that would be below the middle of the ball
        return (far < .02 || !Meets(head, way / far, far, judge)) && !Meets(a.Floor + a.Face * radius, -a.Face, radius - .01, judge);
    }

    /// <summary>
    /// Does this person stop the head? Not if he would go faster than <see cref="People"/> against the winch by it, nor if it is in him already (it came out of the housing there): then it
    /// passes, until it is clear of him.
    /// </summary>
    private bool Stops(DEntityContext person, Vector3D normal, double gap, CableHead head, int own, double h)
    {
        if (People <= 0 || own < 0 || !BodyReader.IsBody(person) || reader.Read(person) is var i && reader.Bodies[i].InvMass <= 0) return false;
        ref readonly var body = ref reader.Bodies[i];
        if (_through.Contains(person.Entity)) { if (gap <= Close) return false; _through.Remove(person.Entity); }
        double mass = 1 / body.InvMass, both = Vector3D.Dot(reader.Bodies[own].V - (head.V * head.Mass + body.V * mass) / (head.Mass + mass), normal);
        if (gap >= -Inside && (both <= People || gap > Vector3D.Dot(body.V - head.V, normal) * h + Close)) return true;
        _through.Add(person.Entity);
        return false;
    }
    /// <summary>As <see cref="TetherSettings.EngineerPushSpeed"/>.</summary>
    public double People { get; set; } = 8;
    private const double Inside = .05;
    private readonly HashSet<DEntity> _through = [];

    /// <summary>
    /// Ground that the magnet reaches: planets, asteroids and boulders, all that is made of the game's terrain. The order was every such surface; the game's own magnetic plate
    /// leaves some asteroids out, by a mark that is missing in their definition (4.1.1.97).
    /// </summary>
    private Target? LookFor(Vector3D at, WinchSettings s, Judge judge)
    {
        if (lands == null) return null;
        var room = new Vector3D(s.HeadRadiusM * 2 + s.CaptureRangeM);
        lands.Read(new BoundingBoxD(at - room, at + room), _near, _nearOf, _pieces);
        if (!_near.Nearest(at, s.HeadRadiusM, out var near) || near.Gap > s.CaptureRangeM) return null;
        var body = _nearOf[near.Of].Body;
        if (judge(new(scene, body), default, near.Point, (Vector3)near.Normal, out var part) != SurfaceKind.Magnetic) return null;
        var far = new double[Soil.Places];
        bool fits = _near.Fits(at, s.HeadRadiusM, near, out var normal, far);
        return new(reader.Ground(), body, near.Point, near.Normal, normal, near.Gap, fits ? null : "too uneven", part, far);
    }

    private static BoundingBoxD Around(Hold hold, double radius) { var room = new Vector3D(radius + .5); return new(hold.At - room, hold.At + room); }

    /// <summary>
    /// Is the ground still there that the head holds on to? A notice says which piece has changed, 31 m wide, not where: then it is looked at, and only then. The head lets go
    /// before the cable is solved, so ground that is gone never pulls.
    /// </summary>
    private bool Stands(Hold hold, double radius, Judge judge)
    {
        var box = Around(hold, radius);
        if (hold.Unread)
        {
            lands!.Read(box, _near, _nearOf, _pieces);
            if (!_near.Holds(hold.At, hold.Normal, radius, hold.Far)) return ++hold.Missing <= (loaded?.Invoke(hold.At) == false ? Loads : Swaps);
            (hold.Unread, hold.Missing) = (false, 0);
            hold.Pieces.Clear(); hold.Pieces.AddRange(_pieces);
            if (_near.Nearest(hold.At, radius, out var near) && judge(new(scene, _nearOf[near.Of].Body), default, near.Point, (Vector3)near.Normal, out var part) == SurfaceKind.Magnetic) Part = part;
            return true;
        }
        bool whole = true, told = true;
        foreach (var piece in hold.Pieces) { whole &= lands!.Use(piece); told &= piece.Told; }
        if (whole && !lands!.Changed(box.Min, box.Max) && (told || ++hold.Since < Stale)) return true;
        Rereads++;
        hold.Since = 0;
        lands!.Read(box, _near, _nearOf, _pieces);
        if (_near.Holds(hold.At, hold.Normal, radius, hold.Far))
        {
            hold.Missing = 0;
            hold.Pieces.Clear(); hold.Pieces.AddRange(_pieces);
            return true;
        }
        // Not there as it was: that is final, unless a piece is missing. The game may also put a new piece in the place of the one that was dug in: then none is.
        return !whole && _pieces.Count < hold.Pieces.Count && ++hold.Missing <= (loaded?.Invoke(hold.At) == false ? Loads : Swaps);
    }

    /// <summary>
    /// Terrain. The engine's search for the nearest point does not see it at all, and its search with a ball leaves out the triangle right under the ball: up
    /// to 0.11 m too much air (both measured on the engine's own terrain, 4.1.1.97, test TerrainSeen). So the triangles near the head are taken as they are.
    /// </summary>
    private void LookDown(CableHead head, double radius, double h, Judge judge)
    {
        _soil.Clear();
        _soilOf.Clear();
        var way = head.V * h;
        var margin = new Vector3D(radius + SoilAround);
        var box = new BoundingBoxD(Vector3D.Min(head.X, head.X + way) - margin, Vector3D.Max(head.X, head.X + way) + margin);
        using var bodies = new Buffer<DEntity>(16, Allocator.Heap, "SE2TetherWorks.Terrain");
        Lands.Search(physics, box, bodies);
        foreach (var body in bodies)
        {
            if (!scene.Lives(body) || !new DEntityContext(scene, body).Has<RigidBodyData>() || physics.GetBodyCollider(body) is not IVoxelCollider terrain) continue;
            var place = new DEntityContext(scene, body).Get<WorldTransform>();
            Lands.Triangles(terrain, place, box, (key, a, b, c) => { int before = _soil.Count; _soil.Add(a, b, c); if (_soil.Count > before) _soilOf.Add((body, key)); });
        }
        if (_soil.Count == 0) return;
        _soil.Look(head.X, way, radius);
        foreach (var near in _soil.Found)
        {
            var (body, key) = _soilOf[near.Of];
            if (_touch.Count >= MostSoil) break;
            if (judge(new(scene, body), key, near.Point, (Vector3)near.Normal, out _) is SurfaceKind.Passed or SurfaceKind.Person) continue;
            _bodies[_touch.Count] = body;
            _touch.Contacts[_touch.Count++] = new Contact { Body = reader.Ground(), Point = near.Point, Normal = near.Normal, Gap = near.Gap };
        }
    }

    /// <summary>
    /// The engine leaves the direction out for a fixed grid with nothing moving near it (HavokSessionComponent.QueryPointOnNonSimulatedStaticEntities, 4.1.1.97).
    /// It is the line between the two points.
    /// </summary>
    private static Vector3 Outwards(in NearestQueryHit hit, Vector3D head, Vector3D otherwise)
    {
        var way = (head - hit.Position) * (hit.SeparatingDistance < 0 ? -1 : 1);
        return (Vector3)Vector3D.Normalize(way.Length() > 1e-5 ? way : otherwise);
    }

    /// <summary>The direction of the face that the nearest point belongs to; at an edge or a corner that point's own direction lies between two faces.</summary>
    private Vector3D? FaceBehind(in NearestQueryHit near, Vector3D away)
    {
        var start = near.Position + away * 0.1;
        using var hits = new Buffer<SweepQueryHit>(8, Allocator.Heap, "SE2TetherWorks.Face");
        var ray = RayCastArgs.CreateFromDirection(start, (Vector3)(-away), 0.2f);
        physics.CastRay(hits, in ray, CollisionPreset.Default);
        double best = double.MaxValue;
        Vector3D? face = null;
        foreach (var hit in hits)
            if (hit.Body.Equals(near.Body) && hit.Fraction < best && hit.Normal.LengthSquared() > 0.5f && Vector3D.Dot(hit.Normal, away) > 0.1)
                (best, face) = (hit.Fraction, Vector3D.Normalize((Vector3D)hit.Normal));
        return face;
    }
}
