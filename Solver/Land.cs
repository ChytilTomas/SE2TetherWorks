using System.Runtime.InteropServices;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// One triangle of the ground as a shape the cable can touch. It is not a plate on its own: it knows its neighbours. An edge between two triangles is there for
/// the cable only if the ground really has a ridge there, and only in the directions in which that ridge sticks out; the many edges inside of a field or in a
/// hollow are not. Its sides are the planes half way to its neighbours, so that below the surface the shapes neither overlap nor leave gaps.
/// The ground pushes outwards only: a cable that is under it, because the ground was made there or came late, can come out everywhere.
/// </summary>
internal sealed partial class Hull
{
    /// <summary>So far down a triangle of the ground reaches, m. Only a matter of how long the steps along a fast piece's way may be.</summary>
    private const double Crust = 0.3;
    /// <summary>Bends less than this, rad, and it is no ridge: a piece of 1 m sinks in by a quarter of a millimetre at most. The engine's heights have 255 steps to a metre, so that every slope has such bends.</summary>
    private const double Even = 1e-3;

    /// <summary>A triangle of the ground: its only real side is the first of <see cref="Faces"/>.</summary>
    public bool Ground { get; private init; }
    /// <summary>For the ground: is there a ridge along each of its three sides? 1 or -1. <see cref="Edges"/> has those that this triangle keeps.</summary>
    private int[] _ridges = [];
    /// <summary>For each side: along the neighbour, away from the side.</summary>
    private Vector3D[] _beyond = [];
    /// <summary>For each side: the normal of the neighbour there.</summary>
    private Vector3D[] _beside = [];
    /// <summary>For each side: does the ground rise beyond it? Then the side is never what is nearest. (Where the engine lets four triangles share one side, it could look so from behind the next one.)</summary>
    private bool[] _hollow = [];
    /// <summary>For each corner: where the other corners around it are, and which way is out.</summary>
    private Vector3D[][] _around = [];
    private Vector3D[] _outwards = [];
    /// <summary>The corners that stick out, of those that this triangle keeps for all around them.</summary>
    private int[] _peaks = [];

    /// <summary>Straight up from its sides: outwards within its plane.</summary>
    private Face[] _walls = [];

    /// <summary>Are all four places, and so all between them, further than this from the triangle on one and the same side of it? Most pairs end here.</summary>
    public bool Clear(in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, double reach)
    {
        ref readonly var top = ref Faces[0];
        if (Beyond(top, a, b, a1, b1, reach)) return true;
        foreach (ref readonly var w in _walls.AsSpan()) if (Beyond(w, a, b, a1, b1, reach)) return true;
        return false;
    }
    private static bool Beyond(in Face f, in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, double reach)
    {
        double least = f.Far + reach;
        return Vector3D.Dot(a, f.Normal) > least && Vector3D.Dot(b, f.Normal) > least && Vector3D.Dot(a1, f.Normal) > least && Vector3D.Dot(b1, f.Normal) > least;
    }

    /// <summary>The part of a piece that is straight above this triangle, how high it is where that begins and ends, and whether the ground has a ridge there.</summary>
    public bool Above(in Vector3D a, in Vector3D b, out double from, out double to, out double low, out double high, out bool ridge1, out bool ridge2)
    {
        (from, to, ridge1, ridge2) = (0, 1, false, false);
        ref readonly var top = ref Faces[0];
        low = Vector3D.Dot(a, top.Normal) - top.Far;
        high = Vector3D.Dot(b, top.Normal) - top.Far;
        for (int i = 0; i < 3; i++)
        {
            double sa = Vector3D.Dot(a, _walls[i].Normal) - _walls[i].Far, sb = Vector3D.Dot(b, _walls[i].Normal) - _walls[i].Far;
            if (sa > 0 && sb > 0) return false;
            if (sa > 0) { double at = sa / (sa - sb); if (at > from) (from, ridge1) = (at, _ridges[i] >= 0); }
            else if (sb > 0) { double at = sa / (sa - sb); if (at < to) (to, ridge2) = (at, _ridges[i] >= 0); }
        }
        (low, high) = (low + (high - low) * from, low + (high - low) * to);
        return to > from;
    }

    /// <summary>
    /// How far a place is from this triangle, m, and is it in the ground, seen from there? Where a side or a corner is the nearest, all triangles that meet there decide together, each by
    /// its angle: the one rule that is right for every shape. The plane of one of them alone says "inside" of places beside a steep step that hang in the air.
    /// </summary>
    public double Away(in Vector3D p, out bool inside)
    {
        ref readonly var t = ref _triangles[0];
        var q = Closest(p, t.A, t.B, t.C);
        var from = p - q;
        const double at = 1e-9;
        for (int i = 0; i < 3; i++)
            if ((q - (i == 0 ? t.A : i == 1 ? t.B : t.C)).LengthSquared() < at * at) { inside = Vector3D.Dot(from, _outwards[i]) < 0; return from.Length(); }
        var up = Faces[0].Normal;
        for (int i = 0; i < 3; i++)
            if (Vector3D.Dot(q, _walls[i].Normal) - _walls[i].Far > -at) { up += _beside[i]; break; }
        inside = Vector3D.Dot(from, up) < 0;
        return from.Length();
    }

    /// <summary>Along this way from a place: does it come out of the ground through this triangle, and after how many m?</summary>
    public bool Leaves(in Vector3D p, in Vector3D way, out double far)
    {
        ref readonly var top = ref Faces[0];
        double up = Vector3D.Dot(way, top.Normal);
        far = 0;
        if (up < 1e-3) return false;
        far = (top.Far - Vector3D.Dot(p, top.Normal)) / up;
        if (far < 0) return false;
        var x = p + way * far;
        foreach (ref readonly var w in _walls.AsSpan()) if (Vector3D.Dot(x, w.Normal) - w.Far > 1e-6) return false;
        return true;
    }
    /// <summary>Its normal, as long as the triangle is large.</summary>
    public Vector3D Wide { get { ref readonly var t = ref _triangles[0]; return (t.B - t.A).Cross(t.C - t.A) / 2; } }

    /// <summary>The plane through a place, square to this direction, cuts the triangle along a line: which place on it is the nearest?</summary>
    public bool Cut(in Vector3D p, in Vector3D along, out Vector3D q)
    {
        ref readonly var t = ref _triangles[0];
        double a = Vector3D.Dot(t.A - p, along), b = Vector3D.Dot(t.B - p, along), c = Vector3D.Dot(t.C - p, along);
        q = default;
        if (a > 0 && b > 0 && c > 0 || a < 0 && b < 0 && c < 0) return false;
        Vector3D one = default, two = default;
        int n = 0;
        void Side(in Vector3D from, in Vector3D to, double f, double g)
        {
            if (f > 0 == g > 0) return;
            var x = from + (to - from) * (f / (f - g));
            if (n++ == 0) one = x; else two = x;
        }
        Side(t.A, t.B, a, b); Side(t.B, t.C, b, c); Side(t.C, t.A, c, a);
        if (n < 2) return false;
        var way = two - one;
        double l2 = way.LengthSquared();
        q = l2 > 1e-18 ? one + way * Math.Clamp(Vector3D.Dot(p - one, way) / l2, 0, 1) : one;
        return true;
    }

    private bool NearestOnGround(in Vector3D p, double reach, out double far, out Vector3D normal, out bool edge)
    {
        (far, normal, edge) = (0, default, false);
        ref readonly var top = ref Faces[0];
        double s = Vector3D.Dot(p, top.Normal) - top.Far;
        if (s <= 0 || s > reach) return false;
        ref readonly var t = ref _triangles[0];
        var q = Closest(p, t.A, t.B, t.C);
        double d2 = (p - q).LengthSquared();
        if (d2 > reach * reach) return false;
        far = Math.Sqrt(d2);
        normal = top.Normal;
        if (d2 <= s * s * (1 + 1e-9)) return true;
        var way = (p - q) / far;
        const double lean = 1e-7;
        edge = true;
        // On a side or a corner it is the nearest place of the whole ground only if the ground does not come closer right beside it.
        for (int i = 0; i < 3; i++)
        {
            var corner = i == 0 ? t.A : i == 1 ? t.B : t.C;
            if ((q - corner).LengthSquared() > 1e-18) continue;
            if (!Points(i, way, lean)) return false;
            normal = way;
            return true;
        }
        int side = -1;
        double least = double.MaxValue;
        for (int i = 0; i < 3; i++) { double off = Math.Abs(Vector3D.Dot(q, Faces[i + 1].Normal) - Faces[i + 1].Far); if (off < least) (least, side) = (off, i); }
        if (_hollow[side] || Vector3D.Dot(way, _beyond[side]) > lean) return false;
        normal = way;
        return true;
    }

    /// <summary>Is this a direction in which the ground around a corner nowhere comes closer than the corner itself?</summary>
    private bool Points(int corner, in Vector3D way, double lean)
    {
        if (Vector3D.Dot(way, _outwards[corner]) <= 0) return false;
        foreach (ref readonly var to in _around[corner].AsSpan()) if (Vector3D.Dot(way, to) > lean) return false;
        return true;
    }

    public int Peaks => _peaks.Length;
    /// <summary>The place between the ends of a straight piece that is nearest to a corner of the ground, if it is the corner that is nearest there.</summary>
    public bool Peak(int i, in Vector3D a, in Vector3D b, double reach, out double u, out double far, out Vector3D normal, out Vector3D corner)
    {
        ref readonly var t = ref _triangles[0];
        corner = _peaks[i] == 0 ? t.A : _peaks[i] == 1 ? t.B : t.C;
        var way = b - a;
        double l2 = way.LengthSquared();
        (far, normal) = (0, default);
        u = l2 > 1e-12 ? Vector3D.Dot(corner - a, way) / l2 : 0;
        if (!(u > 0 && u < 1)) return false;
        normal = a + way * u - corner;
        far = normal.Length();
        if (far > reach || far < 1e-9) return false;
        normal /= far;
        return Points(_peaks[i], normal, 1e-6);
    }

    /// <summary>Puts the ground's triangles together: who is beside whom, and where the ridges are.</summary>
    internal sealed class Land
    {
        /// <summary>Corners closer than this are the same, m: the engine's numbers are single precision, and pieces of terrain that meet are placed one by one.</summary>
        private const double Same = 5e-4;
        private readonly List<Vector3D> _corners = [];
        private readonly Dictionary<(int, int, int), List<int>> _at = [];
        private readonly List<(int A, int B, int C, Vector3D Normal)> _all = [];
        private readonly HashSet<(int, int, int)> _has = [];
        private readonly Dictionary<(int, int), List<int>> _sides = [];
        private readonly Dictionary<int, List<int>> _of = [];
        private readonly List<ulong> _marks = [];      // one number for each corner's place

        public int Count => _all.Count;
        public void Clear() { _corners.Clear(); _at.Clear(); _all.Clear(); _has.Clear(); _sides.Clear(); _of.Clear(); _marks.Clear(); }

        private int Corner(in Vector3D p)
        {
            const double cell = .25;
            int x0 = (int)Math.Floor((p.X - Same) / cell), y0 = (int)Math.Floor((p.Y - Same) / cell), z0 = (int)Math.Floor((p.Z - Same) / cell), x1 = (int)Math.Floor((p.X + Same) / cell), y1 = (int)Math.Floor((p.Y + Same) / cell), z1 = (int)Math.Floor((p.Z + Same) / cell);
            for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++)
                        if (_at.TryGetValue((x, y, z), out var there))
                            foreach (int i in there) if ((_corners[i] - p).LengthSquared() < Same * Same) return i;
            var key = ((int)Math.Floor(p.X / cell), (int)Math.Floor(p.Y / cell), (int)Math.Floor(p.Z / cell));
            (CollectionsMarshal.GetValueRefOrAddDefault(_at, key, out _) ??= []).Add(_corners.Count);
            _corners.Add(p);
            ulong mark = 14695981039346656037;
            foreach (double x in (ReadOnlySpan<double>)[p.X, p.Y, p.Z]) { mark = (mark ^ (ulong)(long)Math.Round(x * 1024)) * 1099511628211; mark ^= mark >> 32; }
            _marks.Add(mark);
            return _corners.Count - 1;
        }

        /// <summary>The corners in the order that has the open air where (B - A) x (C - A) points. The same one twice, as where two pieces of terrain meet, counts once.</summary>
        public void Add(in Vector3D pa, in Vector3D pb, in Vector3D pc)
        {
            int a = Corner(pa), b = Corner(pb), c = Corner(pc);
            if (a == b || b == c || c == a) return;         // its neighbours meet there
            if (b < a && b < c) (a, b, c) = (b, c, a); else if (c < a && c < b) (a, b, c) = (c, a, b);
            if (!_has.Add((a, b, c))) return;
            var normal = (_corners[b] - _corners[a]).Cross(_corners[c] - _corners[a]);
            double twice = normal.Length();
            if (twice < 1e-9) return;
            int i = _all.Count;
            _all.Add((a, b, c, normal / twice));
            foreach (var side in new[] { (a, b), (b, c), (c, a) }) (CollectionsMarshal.GetValueRefOrAddDefault(_sides, side, out _) ??= []).Add(i);
            foreach (int k in new[] { a, b, c }) (CollectionsMarshal.GetValueRefOrAddDefault(_of, k, out _) ??= []).Add(i);
        }

        /// <summary>Does this triangle come into the box?</summary>
        public bool Touches(int i, in Vector3D min, in Vector3D max)
        {
            var t = _all[i];
            Vector3D a = _corners[t.A], b = _corners[t.B], c = _corners[t.C], low = Vector3D.Min(a, Vector3D.Min(b, c)), high = Vector3D.Max(a, Vector3D.Max(b, c));
            return low.X <= max.X && low.Y <= max.Y && low.Z <= max.Z && high.X >= min.X && high.Y >= min.Y && high.Z >= min.Z;
        }

        /// <summary>The same for the same triangle among the same neighbours, whatever order they came in.</summary>
        public ulong Id(int i)
        {
            var t = _all[i];
            ulong sum = Mark(i) * 0x9E3779B97F4A7C15;
            foreach (int corner in (ReadOnlySpan<int>)[t.A, t.B, t.C]) foreach (int j in _of[corner]) sum += Mark(j);
            return sum;
        }
        private ulong Mark(int i)
        {
            var t = _all[i];
            ulong h = _marks[t.A] + _marks[t.B] + _marks[t.C];
            h = (h ^ h >> 31) * 0xBF58476D1CE4E5B9;
            return h ^ h >> 29;
        }

        /// <summary>Two triangles have a ridge together: one of them keeps it for both.</summary>
        private static bool First(in Vector3D a, in Vector3D b) => a.X != b.X ? a.X < b.X : a.Y != b.Y ? a.Y < b.Y : a.Z < b.Z;

        /// <summary>One triangle, with all that is around it. Only right if all its neighbours have been added.</summary>
        public Hull? Make(int i)
        {
            var (ia, ib, ic, n) = _all[i];
            int[] at = [ia, ib, ic];
            Vector3D a = _corners[ia], b = _corners[ib], c = _corners[ic];
            Vector3D[] corners = [a, b, c];
            var faces = new Face[5];
            faces[0] = new(n, Vector3D.Dot(n, a));
            faces[4] = new(-n, Crust - faces[0].Far);
            var edges = new List<Edge>();
            int[] ridges = [-1, -1, -1];
            var hollow = new bool[3];
            Vector3D[] beyond = new Vector3D[3], beside = new Vector3D[3];
            var walls = new Face[3];
            for (int s = 0; s < 3; s++)
            {
                Vector3D from = corners[s], along = corners[(s + 1) % 3] - from;
                double length = along.Length();
                along /= length;
                var inwards = n.Cross(along);       // along this triangle, away from the side
                walls[s] = new(-inwards, -Vector3D.Dot(inwards, from));
                // Of several triangles at one side the next one counts, looked at from the open air: it leaves the least room above this one.
                double room = double.MaxValue;
                int next = -1;
                if (_sides.TryGetValue((at[(s + 1) % 3], at[s]), out var others))
                    foreach (int j in others)
                    {
                        var other = along.Cross(_all[j].Normal);        // along the neighbour, away from the side
                        double angle = Math.Atan2(Vector3D.Dot(other, n), Vector3D.Dot(other, inwards));      // from this triangle through the open air
                        if (angle <= 1e-9) angle += 2 * Math.PI;
                        if (angle < room) (room, next, beyond[s]) = (angle, j, other);
                    }
                Vector3D side;
                if (next < 0)
                {   // the ground ends here
                    beyond[s] = -n;
                    side = -inwards;
                    room = 1.5 * Math.PI;
                }
                else
                {
                    beside[s] = _all[next].Normal;
                    var middle = n + beside[s];
                    side = middle.Length() > 1e-3 ? Vector3D.Normalize(along.Cross(middle)) : -inwards;
                    if (Vector3D.Dot(side, inwards) > 0) side = -side;
                }
                faces[s + 1] = new(side, Vector3D.Dot(side, from));
                hollow[s] = room < Math.PI - 1e-7;
                if (room > Math.PI + Even)
                {
                    ridges[s] = 1;
                    if (next < 0 || First(from, corners[(s + 1) % 3])) edges.Add(new(from, along, inwards, beyond[s]) { Length = length });
                }
            }
            var peaks = new List<int>();
            var around = new Vector3D[3][];
            var outwards = new Vector3D[3];
            for (int k = 0; k < 3; k++)
            {
                var to = new List<Vector3D>();
                bool keeps = true;
                foreach (int j in _of[at[k]])
                {
                    var o = _all[j];
                    keeps &= Mark(i) <= Mark(j);
                    var (p, q) = o.A == at[k] ? (o.B, o.C) : o.B == at[k] ? (o.C, o.A) : (o.A, o.B);
                    Vector3D u = Vector3D.Normalize(_corners[p] - corners[k]), v = Vector3D.Normalize(_corners[q] - corners[k]);
                    to.Add(u);
                    to.Add(v);
                    outwards[k] += o.Normal * Math.Acos(Math.Clamp(Vector3D.Dot(u, v), -1, 1));
                }
                around[k] = [.. to];
                // If the ground comes up as high as the corner somewhere around it, opposite of where it falls, no straight piece can lie on it alone: then it is no peak.
                if (!keeps) continue;
                var up = Vector3D.Normalize(outwards[k]);
                double highest = double.MinValue;
                foreach (var v in to) highest = Math.Max(highest, Vector3D.Dot(v, up));
                if (highest < -Even / 2) peaks.Add(k);
            }
            var down = n * -Crust;
            Vector3D low = Vector3D.Min(a, Vector3D.Min(b, c)), high = Vector3D.Max(a, Vector3D.Max(b, c));
            return new Hull(faces, [.. edges], [new(a, b, c, 0)], Vector3D.Min(low, low + down), Vector3D.Max(high, high + down), 0, Crust)
            { Ground = true, _ridges = ridges, _walls = walls, _beyond = beyond, _beside = beside, _hollow = hollow, _around = around, _outwards = outwards, _peaks = [.. peaks] };
        }
    }
}
