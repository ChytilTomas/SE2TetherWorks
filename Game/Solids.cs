using Keen.VRage.Core;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Geometry;
using Keen.VRage.Physics.Queries;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// What cables can touch: the engine's own collision shapes, read as they are. The engine hands out every convex shape near a box whole, in the coordinates of
/// its grid, turned and placed as the block is (measured, test ShapesSeen). They are kept in cells of a few metres, for all cables together, until the grid
/// changes; so a cable that lies still costs no question to the engine at all.
/// Only engine types: the bench compiles this file too.
/// </summary>
/// <param name="counts">May the cable touch this body?</param>
/// <param name="owner">The block that a shape belongs to, if it is known.</param>
/// <param name="lands">The ground. It is read differently: one surface, and no solid shapes. Null: cables do not touch it.</param>
internal sealed class Solids(Scene scene, IPhysics physics, Func<DEntityContext, bool> counts, Func<DEntityContext, SubColliderKey, object?>? owner = null, Lands? lands = null)
{
    private const double Cell = 4;
    /// <summary>Bodies are looked for this far around a cable, m, and looked for again when it has come half as far, or after so many ticks.</summary>
    private const double Around = 3;
    /// <summary>So much of a cable is looked around at once, m.</summary>
    private const double Stretch = 16;
    private const int Again = 10;
    /// <summary>What no cable was near for so many ticks is forgotten.</summary>
    private const int Forgets = 600;
    /// <summary>If the engine cannot say when a shape changes: read it anew after so many ticks.</summary>
    private const int Stale = 30;
    /// <summary>
    /// People step over what lies on the ground: as high as this, m, they do not touch a cable. Without it the narrow foot of the engine's shape for them squeezed a cable against the floor like a wedge, with
    /// all that a walking engineer can push (test PersonWalks).
    /// </summary>
    internal const double Step = 0.2;
    /// <summary>How thick a surface counts that is not made of convex shapes, m.</summary>
    private const double Plate = 0.05;
    /// <summary>Ground is looked for further away, m: a cell of it is only read right with all pieces that reach into it.</summary>
    private const double LandAround = 7;

    /// <summary>One body with its shapes.</summary>
    private sealed class Solid(Solids all, DEntity body, IPhysicsCollider collider) : IShapes
    {
        private readonly Dictionary<(int, int, int), (Hull[] Hulls, int Until)> _cells = [];
        private Dictionary<int, Hull> _known = [], _former = [];
        private readonly ISparseGridCollider? _grid = collider as ISparseGridCollider;
        private readonly bool _person = BodyReader.IsPerson(new(all._scene, body));
        public IPhysicsCollider Collider => collider;
        public DEntity Body => body;
        public int Used;
        private int _changes, _seen, _children, _settles;
        private IDisposable? _told;

        public void Listen() => _told = all.Listens?.Invoke(new(all._scene, body), () => Interlocked.Increment(ref _changes));      // from any thread
        public void Tell() => Interlocked.Increment(ref _changes);
        public void Leave() { _told?.Dispose(); _told = null; }

        /// <summary>Once per tick: what is known counts only as long as the shape is as it was.</summary>
        public void Check(int tick)
        {
            Used = tick;
            foreach (var (of, c) in Collars) if (tick - c.Used > Stale && !all.Holds(body, c)) { Collars.Remove(of); Version++; }
            int now = Volatile.Read(ref _changes), children = _grid?.ChildCount ?? 0;
            if (now == _seen && children == _children) return;
            (_seen, _children) = (now, children);
            _settles = tick + 2 * Stale;        // the game makes some shapes a little after it said so: until then look once more
            Version++;
            _cells.Clear();
            (_known, _former) = (_former, _known);      // what stays as it was stays the same object: the cables know it
            _known.Clear();
        }

        public int Version { get; private set; }
        public readonly Dictionary<object, Collar> Collars = [];
        public void Wear(object of, Collar collar) { Collars[of] = collar; Version++; }
        public bool Near(in Vector3D min, in Vector3D max, List<Hull> into)
        {
            long stamp = ++all._stamp;
            bool final = true;
            for (int x = (int)Math.Floor(min.X / Cell); x <= (int)Math.Floor(max.X / Cell); x++)
                for (int y = (int)Math.Floor(min.Y / Cell); y <= (int)Math.Floor(max.Y / Cell); y++)
                    for (int z = (int)Math.Floor(min.Z / Cell); z <= (int)Math.Floor(max.Z / Cell); z++)
                    {
                        // not all in the same tick, where nobody says when something changes
                        if (!_cells.TryGetValue((x, y, z), out var cell) || all._tick >= cell.Until)
                            _cells[(x, y, z)] = cell = (Fetch(new Vector3D(x, y, z) * Cell), _told != null && all._tick > _settles ? int.MaxValue : all._tick + Stale + ((x * 7 + y * 13 + z * 29) & 15));
                        final &= cell.Until == int.MaxValue;
                        foreach (var hull in cell.Hulls)
                            if (hull.Seen != stamp) { hull.Seen = stamp; into.Add(hull); }
                    }
            foreach (var c in Collars.Values) { Add(c.Hull, min, max); Add(c.Whole, min, max); }
            void Add(Hull? h, in Vector3D from, in Vector3D to)
            {
                if (h != null && h.Min.X <= to.X && h.Min.Y <= to.Y && h.Min.Z <= to.Z && h.Max.X >= from.X && h.Max.Y >= from.Y && h.Max.Z >= from.Z) into.Add(h);
            }
            return final;
        }

        private Hull[] Fetch(Vector3D corner)
        {
            all.Fetched++;
            var found = new List<Hull>();
            Read(collider, new BoundingBox((Vector3)corner, (Vector3)(corner + new Vector3D(Cell))), found, id =>
            {
                if (_known.TryGetValue(id, out var hull)) return hull;
                return _former.TryGetValue(id, out hull) ? _known[id] = hull : null;
            }, (id, hull) => _known[id] = hull, key => all.Owner(body, key), () => all.Unmatched++, _person ? Step : 0);
            return [.. found];
        }
    }

    /// <summary>What closes the slot under the head of a rotor (<see cref="Close"/>). "At", "Way": pivot and axis as the head has them; "Low", "Down": as what it stands on has them.</summary>
    private sealed class Collar { public Hull? Hull, Whole; public Vector3D At, Way, Low, Down; public DEntity Foot; public IPhysicsCollider? Under; public int Used, Looked; }
    /// <summary>So thick is the neck in the model as a share of the head's shape where that is widest: 0.148 of 0.173 m and 0.809 of 0.918 m, on one side (test RotorNeck).</summary>
    private const double Neck = .87;
    /// <summary>The head of a rotor is at most this far over its base, m; the game raises it by up to .2.</summary>
    private const double Raised = .35;
    /// <summary>So deep the neck reaches into the base, m, where there is as much of it: a cable cannot get there.</summary>
    internal const double Sunk = .08;
    /// <summary>What is no higher than this over the lowest place of a head is its bottom, m.</summary>
    private const double Level = .003;

    /// <summary>
    /// The game's shapes of a rotor leave its head in the air: 25 mm over the base of the small one, 98 mm over that of the big one, with nothing between them. The model has a neck there, 0.15 and 0.82 m thick on one side.
    /// A cable that a rotor wound up was drawn into that slot, pressed with up to 10 MN, and came out on the other side, right through the axle (the fourth test in the game, 2026-12-29; tests RotorNeck, RotorSlips).
    /// So the head gets its neck, for cables only: a prism from the base up to the head, turning with the head. It is measured from the shapes themselves. A real hinge has no such slot, and gets none.
    /// The bottom of the small rotor's head is square, and its corners stick out over the round neck by 27 mm, 26 mm over the base. A Medium cable is 28 mm thick: wound around the neck it lay in the way of these
    /// corners, and four times a turn they pressed it on the base with 2.4 MN. The arm was thrown and the slack cable broke (the seventh test in the game, 2026-12-29). So for a cable that does not fit under
    /// the bottom the neck has these corners too: they push it aside.
    /// To be called in every tick, for every rotor near a cable.
    /// </summary>
    public void Close(object of, DEntity head, DEntity foot, Vector3D pivot, Vector3D axis)
    {
        if (!_solids.TryGetValue(head, out var solid) || !_scene.Lives(foot) || physics.GetBodyCollider(foot) is not { } under) return;
        var (at, way) = Seen(head, pivot, axis);
        var (low, down) = Seen(foot, pivot, axis);
        if (solid.Collars.TryGetValue(of, out var was))
        {
            was.Used = _tick;
            bool same = ReferenceEquals(was.Under, under) && was.Foot.Equals(foot) && (was.At - at).Length() < .005 && (was.Low - low).Length() < .005;
            if (_tick - was.Looked < (same ? Forgets : Again)) return;
        }
        var hull = Prism(solid.Collider, under, at, way, low, down, out var whole);
        if (was != null && (Alike(was.Hull, hull) || was.Hull is { } old && hull != null && Reaches(old, hull, way))) { (was.Under, was.Foot, was.Looked) = (under, foot, _tick); return; }
        if (hull != null) Says?.Invoke(FormattableString.Invariant($"ROTOR its neck for cables: {(hull.Max - hull.Min).X:0.000} x {(hull.Max - hull.Min).Y:0.000} x {(hull.Max - hull.Min).Z:0.000} m{(whole != null ? $"; for cables too thick for its slot of {whole.Slit * 1000:0.0} mm with the corners of the head, {(whole.Max - whole.Min).X:0.000} x {(whole.Max - whole.Min).Z:0.000} m" : "")}"));
        solid.Wear(of, new() { Hull = hull, Whole = whole, At = at, Way = way, Low = low, Down = down, Foot = foot, Under = under, Used = _tick, Looked = _tick });
        static bool Alike(Hull? a, Hull? b) => a == null || b == null ? a == b : (a.Min - b.Min).Length() < .003 && (a.Max - b.Max).Length() < .003;
    }
    /// <summary>
    /// A head that is struck comes up by some centimetres for a moment. The neck is on the head and reaches into the base, so it still closes the slot, and stays the same shape: with a new one under
    /// the cable each time the cable took it for something built over it, and got in as far as the axle (2 of 34 windings on the bench; the sixth test in the game, 2026-12-29).
    /// </summary>
    internal static bool Reaches(Hull neck, Hull now, Vector3D way)
    {
        var (a, b) = (Along(neck), Along(now));
        // at the head they are the same; at the base the old one may end up to the depth of a new one higher, or as much lower
        bool top = Math.Abs(a.High - b.High) < .003 && Math.Abs(a.Low - b.Low) < Sunk - .01, bottom = Math.Abs(a.Low - b.Low) < .003 && Math.Abs(a.High - b.High) < Sunk - .01;
        var aside = (neck.Min + neck.Max - now.Min - now.Max) / 2;
        return (top || bottom) && (aside - way * Vector3D.Dot(aside, way)).Length() < .02;
        (double Low, double High) Along(Hull h)
        {
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            for (int i = 0; i < 8; i++)
            {
                double at = Vector3D.Dot(new Vector3D((i & 1) == 0 ? h.Min.X : h.Max.X, (i & 2) == 0 ? h.Min.Y : h.Max.Y, (i & 4) == 0 ? h.Min.Z : h.Max.Z), way);
                (low, high) = (Math.Min(low, at), Math.Max(high, at));
            }
            return (low, high);
        }
    }
    private (Vector3D At, Vector3D Way) Seen(DEntity body, in Vector3D at, in Vector3D way)
    {
        var place = new DEntityContext(_scene, body).Get<WorldTransform>();
        var from = WorldTransform.TransformInv(at, place);
        return (from, Vector3D.Normalize(WorldTransform.TransformInv(at + way, place) - from));
    }
    /// <summary>Nobody told of this rotor any more, but its head still stands where it stood: a locked one.</summary>
    private bool Holds(DEntity head, Collar c)
    {
        if (!_scene.Lives(c.Foot) || !_scene.Lives(head)) return false;
        var place = new DEntityContext(_scene, c.Foot).Get<WorldTransform>();
        var pivot = WorldTransform.Transform(c.Low, in place);
        var (at, way) = Seen(head, pivot, WorldTransform.Transform(c.Low + c.Down, in place) - pivot);
        return (at - c.At).Length() < .02 && Vector3D.Dot(way, c.Way) > .999;
    }

    /// <summary>From the top of the foot to the bottom of the head, in the head's coordinates; null if there is no slot between them.</summary>
    /// <param name="whole">The same with all that is under the bottom of the head, for cables that do not fit in the slot.</param>
    internal static Hull? Prism(IPhysicsCollider head, IPhysicsCollider foot, Vector3D at, Vector3D way, Vector3D low, Vector3D down, out Hull? whole)
    {
        whole = null;
        const float around = .6f;
        List<Hull> over = [], under = [];
        Read(head, new BoundingBox((Vector3)at - new Vector3(around), (Vector3)at + new Vector3(around)), over);
        Read(foot, new BoundingBox((Vector3)low - new Vector3(around), (Vector3)low + new Vector3(around)), under);
        foreach (int sign in new[] { 1, -1 })
        {
            Vector3D up = way * sign, lift = down * sign;
            var (from, wide, _, lowest) = End(over, at, up, true);
            var (to, base_, deep, _) = End(under, low, lift, false);
            double gap = from - to, thick = Neck * wide;
            if (!(gap > .001 && gap < Raised && Math.Abs(from) < around && Math.Abs(to) < around) || !(thick > .02)) continue;
            bool sinks = deep > Sunk + .02;
            var one = Vector3D.Normalize(up.Cross(Math.Abs(up.X) < .7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
            var two = up.Cross(one);
            const int sides = 16;
            var round = new (double X, double Y)[sides];
            for (int i = 0; i < sides; i++) round[i] = (Math.Cos(2 * Math.PI * i / sides) * thick, Math.Sin(2 * Math.PI * i / sides) * thick);
            if (lowest != null)
            {
                // only what is right over the base: further up the head may be wider, and under that is room
                var bottom = lowest.Corners.Where(c => Vector3D.Dot(c - at, up) - lowest.Round < from + Level).Select(c => (Vector3D.Dot(c - at, one), Vector3D.Dot(c - at, two)));
                whole = Between(Outline(bottom.Concat(round)), base_ > wide && sinks ? to - Sunk : to, 0);
                if (whole != null) whole.Slit = gap;
            }
            return Between(round, base_ > thick && sinks ? to - Sunk : to, 0);

            Hull? Between((double X, double Y)[] ring, double bottom, double skin)
            {
                int n = ring.Length;
                if (n < 3) return null;
                var corners = new Vector3D[2 * n];
                var surface = new List<(int, int, int)>();
                for (int i = 0; i < n; i++)
                {
                    var side = one * ring[i].X + two * ring[i].Y;
                    (corners[i], corners[i + n]) = (at + up * bottom + side, at + up * from + side);
                    int next = (i + 1) % n;
                    surface.Add((i, next, next + n));
                    surface.Add((i, next + n, i + n));
                    if (i > 1) { surface.Add((0, i, i - 1)); surface.Add((n, n + i - 1, n + i)); }
                }
                return Hull.Build(corners, surface.ToArray(), skin);
            }
        }
        return null;

        // The corners of what these points enclose, in order; points closer than 2 mm to a side do not count.
        static (double X, double Y)[] Outline(IEnumerable<(double X, double Y)> points)
        {
            var all = points.OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
            var ring = new List<(double X, double Y)>();
            foreach (var row in new[] { all, Enumerable.Reverse(all).ToArray() })
            {
                int first = ring.Count;
                foreach (var p in row)
                {
                    while (ring.Count > first + 1 && !Bends(ring[^2], ring[^1], p)) ring.RemoveAt(ring.Count - 1);
                    if (ring.Count == first || Math.Abs(ring[^1].X - p.X) + Math.Abs(ring[^1].Y - p.Y) > 1e-3) ring.Add(p);
                }
                if (ring.Count > first) ring.RemoveAt(ring.Count - 1);      // the next row begins with it
            }
            return [.. ring];
            static bool Bends((double X, double Y) a, (double X, double Y) b, (double X, double Y) c)
            {
                double x = c.X - a.X, y = c.Y - a.Y;
                return x * (b.Y - a.Y) - y * (b.X - a.X) < -1e-4 * Math.Sqrt(x * x + y * y);
            }
        }

        // Where these shapes begin (or end) along the axis, and how wide the one there is, to one side.
        static (double At, double Wide, double Deep, Hull? Which) End(List<Hull> hulls, Vector3D at, Vector3D up, bool first)
        {
            double best = first ? double.PositiveInfinity : double.NegativeInfinity, deep = 0;
            Hull? which = null;
            foreach (var h in hulls)
            {
                double lo = double.NegativeInfinity, hi = double.PositiveInfinity;
                foreach (var f in h.Faces)
                {
                    double along = Vector3D.Dot(f.Normal, up), room = f.Far + h.Round - Vector3D.Dot(f.Normal, at);
                    if (along > 1e-6) hi = Math.Min(hi, room / along);
                    else if (along < -1e-6) lo = Math.Max(lo, room / along);
                    else if (room < 0) hi = double.NegativeInfinity;
                }
                if (lo < hi && (first ? lo < best : hi > best)) (best, which, deep) = (first ? lo : hi, h, hi - lo);
            }
            if (which == null) return (double.NaN, 0, 0, null);
            Vector3D size = which.Max - which.Min;      // blocks stand along the axes of their grid
            double wide = double.PositiveInfinity;
            if (Math.Abs(up.X) < .7) wide = Math.Min(wide, size.X / 2);
            if (Math.Abs(up.Y) < .7) wide = Math.Min(wide, size.Y / 2);
            if (Math.Abs(up.Z) < .7) wide = Math.Min(wide, size.Z / 2);
            return (best, wide, deep, which);
        }
    }

    /// <summary>The convex shapes of a collider that are near a box, both in the collider's own coordinates.</summary>
    /// <param name="known">A shape that was read before, by its number; "made" is told every new one.</param>
    public static void Read(IPhysicsCollider collider, in BoundingBox box, List<Hull> found, Func<int, Hull?>? known = null, Action<int, Hull>? made = null, Func<SubColliderKey, object?>? owner = null, Action? unmatched = null, double step = 0)
    {
        using var geometry = new SimpleGeometry();
        collider.AppendGeometry(geometry, box);
        var points = geometry.Vertices.Data;
        var triangles = geometry.Triangles.Data;
        if (triangles.Length == 0) return;
        var leaves = new List<(SubColliderKey Key, IConvexCollider? Shape)>();
        if (collider is ICompositeCollider composite)
        {
            using var keys = new Buffer<SubColliderKey>(64, Allocator.Heap, "SE2TetherWorks.Shapes");
            collider.QueryAabb(keys, box, CollisionPreset.Default);
            foreach (var key in keys)
                leaves.Add((key, composite.GetSubColliderOrTriangle(key, out var leaf, out _, out _) ? null : leaf as IConvexCollider));
        }
        else leaves.Add((SubColliderKey.Invalid, collider as IConvexCollider));

        // Triangles that share corners are one shape.
        var group = new int[points.Length];
        for (int i = 0; i < group.Length; i++) group[i] = i;
        int Top(int i) { while (group[i] != i) i = group[i] = group[group[i]]; return i; }
        foreach (var t in triangles)
        {
            int a = Top(t.V0), b = Top(t.V1), c = Top(t.V2), low = Math.Min(a, Math.Min(b, c));
            group[a] = group[b] = group[c] = low;
        }
        var shapes = new SortedDictionary<int, (List<int> Points, List<(int, int, int)> Surface)>();
        var place = new int[points.Length];
        for (int i = 0; i < points.Length; i++)
        {
            if (!shapes.TryGetValue(Top(i), out var shape)) shapes[Top(i)] = shape = ([], []);
            place[i] = shape.Points.Count;
            shape.Points.Add(i);
        }
        foreach (var t in triangles) shapes[Top(t.V0)].Surface.Add((place[t.V0], place[t.V1], place[t.V2]));

        int next = 0;
        foreach (var (_, (of, surface)) in shapes)
        {
            if (surface.Count == 0) continue;
            var corners = new Vector3D[of.Count];
            for (int i = 0; i < corners.Length; i++) corners[i] = (Vector3D)(Vector3)points[of[i]];
            // Both lists come in the same order (test ShapesSeen); the size of the first sides says whether they really do.
            int leaf = -1;
            for (int i = 0; i < leaves.Count && leaf < 0; i++)
                if (Same(leaves[(next + i) % leaves.Count].Shape, corners)) leaf = (next + i) % leaves.Count;
            double round = 0;
            object? block = null;
            if (leaf >= 0)
            {
                next = leaf + 1;
                round = leaves[leaf].Shape!.ConvexRadius;
                block = owner?.Invoke(leaves[leaf].Key);
            }
            else unmatched?.Invoke();
            if (step > 0) Lift(corners, surface, step);
            var hash = new HashCode();
            foreach (var c in corners) hash.Add(c);
            int id = hash.ToHashCode();
            var hull = known?.Invoke(id);
            if (hull != null) hull.Owner = block ?? hull.Owner;
            if (hull == null && Hull.Sharp(corners, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(surface), round) is { } whole)
            {
                whole.Owner = block;
                hull = whole;
                made?.Invoke(id, whole);
            }
            if (hull != null) { found.Add(hull); continue; }
            foreach (var (a, b, c) in surface)      // a surface that is no convex shape
                if (Hull.Plate(corners[a], corners[b], corners[c], Plate, round) is { } plate) { plate.Owner = block; found.Add(plate); }
        }

        // Cut off flat at this height: every corner below goes up along the side it stands on.
        static void Lift(Vector3D[] corners, List<(int, int, int)> surface, double step)
        {
            var was = (Vector3D[])corners.Clone();
            static Vector3D Flat(Vector3D v) => new(v.X, 0, v.Z);
            for (int i = 0; i < was.Length; i++)
            {
                if (was[i].Y >= step) continue;
                double best = double.MinValue;
                corners[i].Y = step;
                foreach (var (a, b, c) in surface)
                {
                    if (a != i && b != i && c != i) continue;
                    foreach (int k in new[] { a, b, c })
                    {
                        if (was[k].Y <= step) continue;
                        double same = Vector3D.Dot(Flat(was[k]), Flat(was[i])) / Math.Max(1e-9, Flat(was[k]).Length());
                        if (same > best) (best, corners[i]) = (same, was[i] + (was[k] - was[i]) * ((step - was[i].Y) / (was[k].Y - was[i].Y)));
                    }
                }
            }
        }

        static bool Same(IConvexCollider? shape, Vector3D[] corners)
        {
            if (shape == null || shape.Vertices.Length != corners.Length) return false;
            for (int i = 1; i < Math.Min(4, corners.Length); i++)
                if (Math.Abs((shape.Vertices[i] - shape.Vertices[0]).Length() - (corners[i] - corners[0]).Length()) > 1e-3) return false;
            return true;
        }
    }

    /// <summary>What one cable remembers between ticks: the bodies around it.</summary>
    public sealed class Region
    {
        internal readonly List<DEntity> Bodies = [];
        internal readonly List<Lands.Piece> Ground = [];
        /// <summary>How far it has moved since they were looked for, at most, and how far it may.</summary>
        internal double Moved, Reach;
        internal Vector3D A, B, Min, Max;
        internal int Looked = int.MinValue / 2;
    }

    /// <summary>
    /// Calls back when the shapes of a body change; null where nobody says so, and then they are read anew twice a second. Never bind the engine's own event
    /// (IPhysicsCollider.Mutated) for this: it is native, and on a shape that cannot change it takes the whole process down.
    /// </summary>
    public Func<DEntityContext, Action, IDisposable?>? Listens { get; init; }

    /// <summary>The shapes of this body are others now, and nobody else will say so: the stages of a piston are moved without a word.</summary>
    public void Changed(DEntity body) { if (_solids.TryGetValue(body, out var solid)) solid.Tell(); }
    /// <summary>Do bodies that can move count as well (Phase 6C)?</summary>
    public bool Moving { get; set; }
    /// <summary>Until people go this fast they are pushed, m/s against the winch (<see cref="TetherSettings.EngineerPushSpeed"/>). 0: they are not touched.</summary>
    public double People { get; set; } = 8;
    /// <summary>How fast the engine lets a body go at most, m/s.</summary>
    public double Fastest { get; set; } = 300;
    /// <summary>For the log.</summary>
    public Action<string>? Says { get; set; }
    /// <summary>How a body falls, m/s²: what the engine will add to its speed in the coming step.</summary>
    public Func<DEntityContext, Vector3D>? Gravity { get; init; }
    private readonly Scene _scene = scene;

    private readonly Dictionary<DEntity, Solid> _solids = [];
    private int _tick;
    private long _stamp;
    /// <summary>For the readings: cells read from the engine, and shapes the engine's list of leaves did not name, so far.</summary>
    public int Fetched { get; private set; }
    public int Unmatched { get; private set; }
    /// <summary>How often the engine was asked for bodies.</summary>
    public int Looks { get; private set; }

    private object? Owner(DEntity body, SubColliderKey key) => owner?.Invoke(new(_scene, body), key);

    /// <summary>Once per tick, before the cables.</summary>
    public void Next()
    {
        lands?.Next(++_tick);
        if (lands == null) _tick++;
        if (_tick % 60 != 0) return;
        foreach (var (body, solid) in _solids.ToArray())
            if (_tick - solid.Used > Forgets || !_scene.Lives(body)) { solid.Leave(); _solids.Remove(body); }
    }

    public void Forget()
    {
        foreach (var solid in _solids.Values) solid.Leave();
        _solids.Clear();
        lands?.Forget();
    }

    /// <summary>
    /// After the solver: every body that can move gets what the cable did to it. One call for each cable, in the same tick as <see cref="Set"/>; for a body that the game moves as one
    /// with others only the touched one is pushed, and the game adds it up for all of them.
    /// </summary>
    public void GiveBack(CableTouch touch)
    {
        foreach (var r in touch.Reactions)
            if (touch.Obstacles[r.Obstacle].Shapes is Solid solid && _scene.Lives(solid.Body))
            {
                var e = new DEntityContext(_scene, solid.Body);
                BodyReader.Push(e, r.At, r.Impulse);
                BodyReader.Turn(e, r.Turn);
            }
    }

    /// <param name="winch">How fast the winch goes that the cable belongs to; null: the body at its first end.</param>
    /// <summary>Says what this cable may touch in this tick: bodies that stand still, and with <see cref="Moving"/> all others too.</summary>
    public void Set(CableTouch touch, Region region, Tether t, double radius, double friction, BodyReader reader, double h, Vector3D? winch = null)
    {
        touch.Obstacles.Clear();
        (touch.Radius, touch.Friction) = (radius, friction);
        double fast = 0;
        if (t.Chain is { } chain)
            for (int i = 0; i <= chain.Pieces; i++) fast = Math.Max(fast, chain.V[i].Length());
        region.Moved += Math.Max(fast * h, Math.Max((t.PointA - region.A).Length(), (t.PointB - region.B).Length()));
        (region.A, region.B) = (t.PointA, t.PointB);
        if (_tick - region.Looked >= Again || lands?.Changed(region.Min, region.Max) == true || region.Moved + 2 * fast * h + radius > region.Reach)
        {
            (region.Moved, region.Reach, region.Looked) = (0, Around + fast * h * Again, _tick);
            region.Bodies.Clear();
            region.Ground.Clear();
            (region.Min, region.Max) = (new(double.MaxValue), new(double.MinValue));
            LookAround(t, region, region.Reach, true);
        }
        // What moves can come from further away than the cable itself ever gets: as fast as the engine lets it, in one tick. So it is looked for in every one, those above too: left out there, what lies in between was gone
        // from the list for one tick in ten, and woke every cable at rest.
        if (Moving) LookAround(t, region, radius + (2 * fast + Fastest) * h + .5, false);
        foreach (var body in region.Bodies)
        {
            if (!_scene.Lives(body)) continue;
            var e = new DEntityContext(_scene, body);
            int index = reader.Read(e);
            bool person = BodyReader.IsPerson(e);
            if (person && People <= 0) continue;
            if (index < 0 || !Moving && reader.Bodies[index].InvMass > 0 || physics.GetBodyCollider(body) is not { } collider) continue;
            if (!_solids.TryGetValue(body, out var solid) || !ReferenceEquals(solid.Collider, collider))
            {
                solid?.Leave();
                _solids[body] = solid = new Solid(this, body, collider);
                solid.Listen();
            }
            if (solid.Used != _tick) solid.Check(_tick);
            var place = e.Get<WorldTransform>();
            Vector3D Turned(Vector3 v) => Vector3D.Normalize((Vector3D)WorldTransform.TransformDirection(v, place));      // the game's turning is only as good as a float; a direction a hair too long would make a contact give way by less than nothing
            var obstacle = new Obstacle { Body = index, Shapes = solid, Origin = WorldTransform.Transform(Vector3D.Zero, in place), X = Turned(new(1, 0, 0)), Y = Turned(new(0, 1, 0)), Z = Turned(new(0, 0, 1)) };
            if (person) (obstacle.Bears, obstacle.Frame) = (People, winch ?? reader.Bodies[t.BodyA].V);
            else if (reader.Bodies[index].InvMass > 0 && Gravity is { } gravity) (obstacle.Gains, obstacle.Share) = reader.Falls(index, gravity(e), h);
            touch.Obstacles.Add(obstacle);
        }
        for (int i = region.Ground.Count - 1; i >= 0; i--) if (!lands!.Use(region.Ground[i])) region.Ground.RemoveAt(i);
        foreach (var piece in region.Ground)
        {
            var land = piece.Of;
            bool known = false;
            foreach (var o in touch.Obstacles) known |= ReferenceEquals(o.Shapes, land);
            if (!known) touch.Obstacles.Add(new() { Body = reader.Ground(), Shapes = land, Origin = land.Origin, X = land.X, Y = land.Y, Z = land.Z });
        }
    }

    /// <summary>
    /// The bodies near the cable, a stretch at a time. By the distance to a point and not by a box: for bodies that stand still with nothing moving near them, the
    /// engine's search in a box (IPhysics.QueryAABB) forgets that they are turned, and misses them (4.1.1; test ShapesSeen).
    /// </summary>
    private void LookAround(Tether t, Region region, double far, bool ground)
    {
        int n = t.Chain?.Pieces ?? 1;
        Vector3D Node(int i) => i == 0 ? t.PointA : i == n ? t.PointB : t.Chain!.X[i];
        for (int i = 0; i < n;)
        {
            Vector3D min = Node(i), max = min;
            int first = i;
            while (i < n)
            {
                Vector3D low = Vector3D.Min(min, Node(i + 1)), high = Vector3D.Max(max, Node(i + 1));
                if (i > first && (high - low).Length() > Stretch) break;
                (min, max) = (low, high);
                i++;
            }
            var at = (min + max) / 2;
            double reach = (max - min).Length() / 2 + far;
            Looks++;
            using var hits = new Buffer<NearestQueryHit>(32, Allocator.Heap, "SE2TetherWorks.Around");
            physics.QueryPoint(hits, new PointQueryArgs(at, (float)reach) { Position = at, MaxDistance = (float)reach }, CollisionPreset.Bodies);
            if (ground)
            {
                var around = new BoundingBoxD(min - new Vector3D(far + LandAround), max + new Vector3D(far + LandAround));
                (region.Min, region.Max) = (Vector3D.Min(region.Min, around.Min), Vector3D.Max(region.Max, around.Max));
                lands?.Find(around, region.Ground);
            }
            foreach (var hit in hits)
                if (!region.Bodies.Contains(hit.Body) && _scene.Lives(hit.Body) && counts(new(_scene, hit.Body))) region.Bodies.Add(hit.Body);
        }
    }
}
