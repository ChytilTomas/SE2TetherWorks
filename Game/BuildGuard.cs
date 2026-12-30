using Keen.VRage.Core;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Physics.Colliders;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// Does a cable run through something that is about to be built? By the shape it is given: the game hands out the cells that the blocks take up, as boxes. Beside,
/// under or around a cable there may be blocks as close as they like. Only engine types: the bench compiles this file too.
/// </summary>
internal static class BuildGuard
{
    /// <summary>A block may press this far into a cable, m, but never further than half way to its middle: one that lies on a floor is a little in it.</summary>
    private const double Slight = 5e-3;
    /// <summary>So much of a cable is looked at at once, m.</summary>
    private const double Stretch = 4;

    /// <param name="collider">All the blocks that shall be built, as one.</param>
    /// <param name="nodes">The cable from one end to the other; one point twice for a ball.</param>
    public static bool Through(IPhysicsCollider collider, in WorldTransform place, ReadOnlySpan<Vector3D> nodes, double radius)
    {
        if (nodes.Length < 2) return false;
        var around = collider.GetBoundingBox(Quaternion.Identity);
        double thick = radius - Math.Min(radius / 2, Slight);
        Vector3D low = (Vector3D)around.Min - new Vector3D(thick), high = (Vector3D)around.Max + new Vector3D(thick);
        var pieces = new List<(Vector3D A, Vector3D B)>();
        var shapes = new List<Hull>();
        Vector3D min = default, max = default;
        var a = WorldTransform.TransformInv(nodes[0], place);
        for (int i = 1; i <= nodes.Length; i++)
        {
            bool near = false;
            Vector3D b = default, small = default, large = default;
            if (i < nodes.Length)
            {
                b = WorldTransform.TransformInv(nodes[i], place);
                if (!double.IsFinite(b.X + b.Y + b.Z)) return false;
                // only what of it is in the box: a piece can be much longer than a block
                near = Inside(a, b, low, high, out double from, out double to);
                Vector3D p = a + (b - a) * from, q = a + (b - a) * to;
                (small, large) = (Vector3D.Min(p, q), Vector3D.Max(p, q));
            }
            if (pieces.Count > 0 && (!near || (Vector3D.Max(max, large) - Vector3D.Min(min, small)).Length() > Stretch))
            {
                if (Any()) return true;
                pieces.Clear();
            }
            if (near)
            {
                (min, max) = pieces.Count == 0 ? (small, large) : (Vector3D.Min(min, small), Vector3D.Max(max, large));
                pieces.Add((a, b));
            }
            a = b;
        }
        return false;

        bool Any()
        {
            shapes.Clear();
            Solids.Read(collider, new BoundingBox((Vector3)(min - new Vector3D(radius + .01)), (Vector3)(max + new Vector3D(radius + .01))), shapes);
            foreach (var hull in shapes)
                foreach (var (from, to) in pieces)
                    if (Runs(hull, from, to, hull.Round + thick)) return true;
            return false;
        }
    }

    /// <summary>The part of a piece that is in a box.</summary>
    private static bool Inside(in Vector3D a, in Vector3D b, in Vector3D low, in Vector3D high, out double from, out double to)
    {
        (from, to) = (0, 1);
        var way = b - a;
        return Cut(a.X, way.X, low.X, high.X, ref from, ref to) && Cut(a.Y, way.Y, low.Y, high.Y, ref from, ref to) && Cut(a.Z, way.Z, low.Z, high.Z, ref from, ref to);

        static bool Cut(double at, double way, double low, double high, ref double from, ref double to)
        {
            if (Math.Abs(way) < 1e-12) return at > low && at < high;
            double s = (low - at) / way, e = (high - at) / way;
            from = Math.Max(from, Math.Min(s, e));
            to = Math.Min(to, Math.Max(s, e));
            return from < to;
        }
    }

    /// <summary>Does any of the piece come closer to a shape than "wider"?</summary>
    private static bool Runs(Hull hull, in Vector3D a, in Vector3D b, double wider)
    {
        double from = 0, to = 1;
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double sa = Vector3D.Dot(a, f.Normal) - f.Far - wider, sb = Vector3D.Dot(b, f.Normal) - f.Far - wider;
            if (sa >= 0 && sb >= 0) return false;
            if (sa > 0) from = Math.Max(from, sa / (sa - sb));
            else if (sb > 0) to = Math.Min(to, sa / (sa - sb));
        }
        if (from > to) return false;
        // Near its edges and corners that was too much: there the distance itself decides. As far as it is to the shape, no other place can be too close.
        double length = (b - a).Length();
        for (double s = from; ;)
        {
            var p = a + (b - a) * s;
            if (hull.Holds(p)) return true;
            double far = hull.Nearest(p, 4 * wider + 1, out double d, out _) ? d : double.MaxValue;
            if (far < wider) return true;
            if (s >= to || length == 0) return false;
            s = Math.Min(to, s + Math.Max(far - wider, 1e-3) / length);
        }
    }
}
