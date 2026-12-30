using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// One convex shape of something solid, in the coordinates of the body it belongs to. The game builds all blocks from such shapes. Unlike a surface it knows
/// what is inside, so a cable that is in it can be told from one that is behind it.
/// </summary>
internal sealed partial class Hull
{
    internal readonly record struct Face(Vector3D Normal, double Far);
    /// <summary>Between two faces. "In1", "In2": along each face, away from the edge. A direction that leans to neither of them is one in which this edge sticks out furthest.</summary>
    internal readonly record struct Edge(Vector3D A, Vector3D Along, Vector3D In1, Vector3D In2) { /** <summary>Of a ridge of the ground, m; 0 for others: there the faces say where it ends.</summary> */ public double Length { get; init; } }
    private readonly record struct Triangle(Vector3D A, Vector3D B, Vector3D C, int Face);

    public readonly Face[] Faces;
    public readonly Edge[] Edges;
    private readonly Triangle[] _triangles;
    public readonly Vector3D Min, Max;
    /// <summary>The real surface is this far outside the faces, m: the engine rounds the edges of its shapes.</summary>
    public readonly double Round;
    /// <summary>Its smallest width, m.</summary>
    public readonly double Thin;
    /// <summary>The same as the engine has it, with its edges rounded, if this one was made sharp (<see cref="Sharp"/>).</summary>
    public Hull? Rounded { get; private set; }
    /// <summary>The block it belongs to, if the caller knows.</summary>
    public object? Owner;
    /// <summary>It closes a slot this wide, m, and only for cables that do not fit in there; 0: it is there for all.</summary>
    public double Slit;
    /// <summary>The corners of its surface, some of them more than once.</summary>
    internal IEnumerable<Vector3D> Corners { get { foreach (var t in _triangles) { yield return t.A; yield return t.B; yield return t.C; } } }
    /// <summary>For who collects shapes from several places: so that none comes twice.</summary>
    internal long Seen;

    private Hull(Face[] faces, Edge[] edges, Triangle[] triangles, Vector3D min, Vector3D max, double round, double thin) =>
        (Faces, Edges, _triangles, Min, Max, Round, Thin) = (faces, edges, triangles, min, max, round, thin);

    /// <summary>Two directions are the same face if they differ by less, and a corner lies in a face if it is off by less, m. The engine's numbers have seven digits.</summary>
    private const double SameWay = 1e-6, SamePlace = 2e-3;

    /// <summary>
    /// From the triangles of its surface, their corners in the order that has the outside where (B - A) x (C - A) points. Null if it is not convex and closed:
    /// then every triangle has to be taken as a <see cref="Plate"/>.
    /// </summary>
    public static Hull? Build(ReadOnlySpan<Vector3D> corners, ReadOnlySpan<(int A, int B, int C)> surface, double round)
    {
        if (corners.Length < 4 || surface.Length < 4) return null;
        var faces = new List<Face>();
        var triangles = new List<Triangle>();
        Vector3D min = corners[0], max = min;
        foreach (var c in corners) { min = Vector3D.Min(min, c); max = Vector3D.Max(max, c); }
        double thin = double.MaxValue;
        var sides = new Dictionary<(int, int), int>();      // which triangle has this side, in this direction
        foreach (var (a, b, c) in surface)
        {
            var normal = (corners[b] - corners[a]).Cross(corners[c] - corners[a]);
            double twice = normal.Length();
            int face = -1;
            if (twice > 1e-10)
            {
                normal /= twice;
                for (int i = 0; i < faces.Count && face < 0; i++)
                    if (1 - Vector3D.Dot(faces[i].Normal, normal) < SameWay) face = i;
                if (face < 0)
                {
                    double far = double.MinValue, near = double.MaxValue;
                    foreach (var p in corners) { double d = Vector3D.Dot(p, normal); far = Math.Max(far, d); near = Math.Min(near, d); }
                    if (far - Vector3D.Dot(corners[a], normal) > SamePlace) return null;
                    face = faces.Count;
                    faces.Add(new(normal, far));
                    thin = Math.Min(thin, far - near);
                }
            }
            foreach (var side in new[] { (a, b), (b, c), (c, a) })
                if (!sides.TryAdd(side, triangles.Count)) return null;
            triangles.Add(new(corners[a], corners[b], corners[c], face));
        }
        if (faces.Count < 4 || thin < 1e-4) return null;
        var edges = new List<Edge>();
        foreach (var ((a, b), one) in sides)
        {
            if (!sides.TryGetValue((b, a), out int other)) return null;       // open
            int f1 = triangles[one].Face, f2 = triangles[other].Face;
            if (a > b || f1 == f2 || f1 < 0 || f2 < 0) continue;
            var along = corners[b] - corners[a];
            double length = along.Length();
            if (length < 1e-6) continue;
            along /= length;
            // the outside is on the left of a side for who walks along it with the normal up
            edges.Add(new(corners[a], along, faces[f1].Normal.Cross(along), along.Cross(faces[f2].Normal)));
        }
        triangles.RemoveAll(t => t.Face < 0);
        return new Hull([.. faces], [.. edges], [.. triangles], min, max, round, thin);
    }

    /// <summary>
    /// The engine makes every shape a little smaller and puts a round skin of a centimetre on it. Two blocks side by side touch with their skins, but what is
    /// under them leaves a slot of two centimetres, wide enough for a thin cable to be caught in. So the faces go back out to where the block has them: then
    /// blocks are flush again. Only the rounding of the edges is lost by it, 4 mm at a square one. A shape this does not work for stays as it is.
    /// </summary>
    public static Hull? Sharp(ReadOnlySpan<Vector3D> corners, ReadOnlySpan<(int A, int B, int C)> surface, double round)
    {
        var core = Build(corners, surface, round);
        if (core == null || round <= 0 || round > .5 * core.Thin) return core;
        var moved = new Vector3D[corners.Length];
        for (int i = 0; i < corners.Length; i++)
        {   // where the faces that meet in this corner meet once they are all moved out
            var c = corners[i];
            Matrix3 sum = default;
            Vector3D right = default;
            int meet = 0;
            foreach (ref readonly var f in core.Faces.AsSpan())
            {
                if (Vector3D.Dot(c, f.Normal) - f.Far < -1e-4) continue;
                sum += Matrix3.Along(f.Normal, 1);
                right += f.Normal * round;
                meet++;
            }
            if (meet < 3) return core;
            var way = sum.Inverse() * right;
            if (!(way.Length() < 10 * round)) return core;
            moved[i] = c + way;
        }
        if (Build(moved, surface, 0) is not { } sharp || sharp.Faces.Length != core.Faces.Length) return core;
        for (int i = 0; i < sharp.Faces.Length; i++) if (Math.Abs(sharp.Faces[i].Far - core.Faces[i].Far - round) > 1e-4 || Vector3D.Dot(sharp.Faces[i].Normal, core.Faces[i].Normal) < 1 - 1e-5) return core;
        sharp.Rounded = core;
        return sharp;
    }

    /// <summary>A single triangle of a surface that is not convex: solid for a little way behind it.</summary>
    public static Hull? Plate(Vector3D a, Vector3D b, Vector3D c, double thick, double round)
    {
        var normal = (b - a).Cross(c - a);
        if (normal.Length() < 1e-9) return null;
        var down = Vector3D.Normalize(normal) * -thick;
        return Build([a, b, c, a + down, b + down, c + down], [(0, 1, 2), (3, 5, 4), (0, 3, 4), (0, 4, 1), (1, 4, 5), (1, 5, 2), (2, 5, 3), (2, 3, 0)], round);
    }

    /// <summary>From a point outside to the nearest place on the faces: how far, and the way from there to the point. False if it is inside, or further than "reach".</summary>
    public bool Nearest(in Vector3D p, double reach, out double far, out Vector3D normal) => Nearest(p, reach, out far, out normal, out _);

    /// <param name="edge">That place is on an edge or a corner, not within a face.</param>
    public bool Nearest(in Vector3D p, double reach, out double far, out Vector3D normal, out bool edge)
    {
        if (Ground) return NearestOnGround(p, reach, out far, out normal, out edge);
        (far, normal, edge) = (0, default, false);
        bool outside = false;
        foreach (ref readonly var f in Faces.AsSpan())
        {
            double s = Vector3D.Dot(p, f.Normal) - f.Far;
            if (s > reach) return false;
            outside |= s > 0;
        }
        if (!outside) return false;
        double best = reach * reach;
        bool found = false;
        Vector3D at = default;
        foreach (ref readonly var t in _triangles.AsSpan())
        {
            ref readonly var f = ref Faces[t.Face];
            double s = Vector3D.Dot(p, f.Normal) - f.Far;
            if (s <= 0 || s * s > best) continue;
            var q = Closest(p, t.A, t.B, t.C);
            double d = (p - q).LengthSquared();
            if (d > best) continue;
            (best, at, found) = (d, q, true);
            if (d <= s * s * (1 + 1e-9)) normal = f.Normal; else normal = default;
        }
        if (!found) return false;
        far = Math.Sqrt(best);
        edge = normal == default;
        if (edge) normal = far > 1e-9 ? (p - at) / far : default;
        return normal != default;
    }

    public bool Holds(in Vector3D p)
    {
        foreach (ref readonly var f in Faces.AsSpan()) if (Vector3D.Dot(p, f.Normal) > f.Far) return false;
        return true;
    }

    internal static Vector3D Closest(in Vector3D p, in Vector3D a, in Vector3D b, in Vector3D c)
    {
        Vector3D ab = b - a, ac = c - a, ap = p - a;
        double d1 = Vector3D.Dot(ab, ap), d2 = Vector3D.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return a;
        var bp = p - b;
        double d3 = Vector3D.Dot(ab, bp), d4 = Vector3D.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) return b;
        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
        var cp = p - c;
        double d5 = Vector3D.Dot(ab, cp), d6 = Vector3D.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) return c;
        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return b + (c - b) * ((d4 - d3) / (d4 - d3 + (d5 - d6)));
        double s = 1 / (va + vb + vc);
        return a + ab * (vb * s) + ac * (vc * s);
    }
}
