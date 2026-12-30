using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Ground made of triangles near a head: where the head is or will be in its way. A triangle alone does not know what lies beside it. Taken one by one, the
/// edges inside a flat field would stop a head that slides over it. So a point counts only if the ground does not come closer to the head right beside it.
/// </summary>
internal sealed class Soil
{
    internal struct Near
    {
        public Vector3D Point, Normal;
        /// <summary>m; negative = the head is that deep inside.</summary>
        public double Gap;
        /// <summary>Which triangle.</summary>
        public int Of;
    }
    private struct Triangle { public Vector3D A, B, C, Normal, Nearest; public double Far; }

    /// <summary>Two points closer than this are the same, m. The engine's corners are single precision, and pieces of terrain that meet are placed one by one.</summary>
    private const double Same = 1e-3;
    /// <summary>And a distance is less only if it is less by this, m.</summary>
    private const double Less = 1e-6;
    private readonly List<Triangle> _all = [];
    public readonly List<Near> Found = [];

    public int Count => _all.Count;
    public void Clear() { _all.Clear(); Found.Clear(); }

    /// <summary>The corners in the order that has the open air where the normal points: (B - A) x (C - A).</summary>
    public void Add(Vector3D a, Vector3D b, Vector3D c)
    {
        var normal = (b - a).Cross(c - a);
        double twice = normal.Length();
        if (twice > 1e-9)       // else a line or a point: its neighbours cover it
            _all.Add(new() { A = a, B = b, C = c, Normal = normal / twice });
    }

    /// <summary>The surfaces for a ball at this place, the nearest first. "way": how far it moves in this tick.</summary>
    public void Look(Vector3D at, Vector3D way, double radius)
    {
        Found.Clear();
        if (Measure(at) is not { } inside) return;
        for (int i = 0; i < _all.Count; i++)
        {
            var t = _all[i];
            if (!Closest(t) || Side(at, t.Nearest, out var normal) < 0 != inside) continue;       // or it is the back of something, like the far side of a thin wall
            double far = inside ? -t.Far : t.Far;
            if (t.Far > Same) normal = (at - t.Nearest) / far;
            if (!Known(t.Nearest)) Found.Add(new() { Point = t.Nearest, Normal = normal, Gap = far - radius, Of = i });
        }
        if (!inside && way.Length() > Same)
        {
            Ahead(at, way, radius);
            Beside(at, at + way, radius);
            // What it has found turns it aside, into what comes next: from one facet of a hollow into the other.
            for (int turn = 0; turn < 2; turn++)
            {
                var aside = way;
                foreach (var n in Found) aside -= n.Normal * Math.Min(0, Vector3D.Dot(aside, n.Normal) + n.Gap);
                if ((aside - way).Length() < Same) break;
                Beside(at, at + aside, radius);
            }
        }
        Found.Sort((a, b) => a.Gap.CompareTo(b.Gap));
    }

    /// <summary>The nearest point of every triangle, and whether this place is in the ground. Null without any ground.</summary>
    private bool? Measure(Vector3D at)
    {
        int least = -1;
        for (int i = 0; i < _all.Count; i++)
        {
            var t = _all[i];
            t.Nearest = On(t, at);
            t.Far = (at - t.Nearest).Length();
            _all[i] = t;
            if (least < 0 || t.Far < _all[least].Far) least = i;
        }
        return least < 0 ? null : Side(at, _all[least].Nearest, out _) < 0;
    }

    /// <summary>The nearest place of the ground, for a head that is outside of it. Asked for a magnet, which reaches further than <see cref="Look"/> is needed for.</summary>
    public bool Nearest(Vector3D at, double radius, out Near near)
    {
        near = default;
        if (Measure(at) != false) return false;
        int least = 0;
        for (int i = 1; i < _all.Count; i++) if (_all[i].Far < _all[least].Far) least = i;
        var t = _all[least];
        near = new() { Point = t.Nearest, Normal = t.Far > Same ? (at - t.Nearest) / t.Far : t.Normal, Gap = t.Far - radius, Of = least };
        return true;
    }

    /// <summary>The places where a head is held by ground: its middle and six at its rim.</summary>
    public const int Places = 7;
    /// <summary>So many of them need ground for the head to take hold, and so many to keep it.</summary>
    private const int Takes = 5, Keeps = 4;
    /// <summary>The ground under a place may have come or gone by so much since the head took hold, m.</summary>
    private const double Moved = 0.05;

    /// <summary>
    /// May a head take hold here? One triangle does not tell: they are about a metre wide, and in a hollow the head touches two. So the way out is the mean of what lies under it,
    /// and the ground has to be within half a radius of a flat face at most of the places.
    /// </summary>
    /// <param name="far">How far it is from the plane through the head's middle to the ground at each place, m; NaN: none, or not near enough to hold.</param>
    public bool Fits(Vector3D at, double radius, in Near near, out Vector3D normal, Span<double> far)
    {
        double to = near.Gap + radius;
        var sum = Vector3D.Zero;
        for (int i = 0; i < Places; i++) { Under(Place(at, near.Normal, radius, i), near.Normal, to, out var way); sum += way; }
        normal = sum.LengthSquared() > 1e-6 ? Vector3D.Normalize(sum) : near.Normal;
        int fit = 0;
        for (int i = 0; i < Places; i++)
        {
            far[i] = Under(Place(at, normal, radius, i), normal, to, out _);
            if (Math.Abs(far[i] - to) <= radius / 2) fit++; else far[i] = double.NaN;
        }
        return fit >= Takes;
    }

    /// <summary>Is the ground that a head took hold of still there? Always measured against what was there then: many small changes add up.</summary>
    public bool Holds(Vector3D at, Vector3D normal, double radius, ReadOnlySpan<double> far)
    {
        int left = 0;
        for (int i = 0; i < Places; i++)
            if (Math.Abs(Under(Place(at, normal, radius, i), normal, far[i], out _) - far[i]) <= Moved) left++;       // NaN never is
        return left >= Keeps;
    }

    private static Vector3D Place(Vector3D at, Vector3D normal, double radius, int i)
    {
        if (i == 0) return at;
        var side = Vector3D.Normalize(normal.Cross(Math.Abs(normal.X) < .7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
        double turn = i * Math.PI / 3;
        return at + (side * Math.Cos(turn) + normal.Cross(side) * Math.Sin(turn)) * radius;
    }

    /// <summary>How far under this place the ground is, against "normal"; of several surfaces the one nearest to that depth. NaN and no direction without any that faces it.</summary>
    private double Under(Vector3D place, Vector3D normal, double to, out Vector3D way)
    {
        double best = double.NaN;
        way = default;
        foreach (var t in _all)
        {
            double faces = Vector3D.Dot(t.Normal, normal);
            if (faces < .1) continue;
            double far = Vector3D.Dot(place - t.A, t.Normal) / faces;
            if (!double.IsNaN(best) && Math.Abs(far - to) >= Math.Abs(best - to)) continue;
            var hit = place - normal * far;
            if ((On(t, hit) - hit).LengthSquared() < Same * Same) (best, way) = (far, t.Normal);
        }
        return best;
    }

    /// <summary>What the ball would be in at the end of its way, though its middle does not get there: a slope that begins beside or right in front of it.</summary>
    private void Beside(Vector3D at, Vector3D end, double radius)
    {
        if (Measure(end) != false) return;      // through the ground: that is what Ahead has found
        for (int i = 0; i < _all.Count; i++)
        {
            var t = _all[i];
            if (t.Far >= radius || t.Far < Same || !Closest(t) || Side(end, t.Nearest, out _) < 0) continue;
            Plane(at, t.Nearest, (end - t.Nearest) / t.Far, radius, i);
        }
    }

    /// <summary>A surface that is not the nearest now, but will be in the way. One that is known already does not count twice.</summary>
    private void Plane(Vector3D at, Vector3D point, Vector3D normal, double radius, int of)
    {
        foreach (var n in Found)
            if (Vector3D.Dot(n.Normal, normal) > 1 - 1e-6 && Math.Abs(Vector3D.Dot(n.Point - point, normal)) < Same) return;
        Found.Add(new() { Point = point, Normal = normal, Gap = Math.Max(0, Vector3D.Dot(at - point, normal) - radius), Of = of });
    }

    /// <summary>What it would fly into in this tick, further along than what is nearest now: a slope that begins in front of a head that is dragged quickly.</summary>
    private void Ahead(Vector3D at, Vector3D way, double radius)
    {
        double first = double.MaxValue;
        var line = way * (1 + radius / way.Length());
        int hit = -1;
        for (int i = 0; i < _all.Count; i++)
        {
            var t = _all[i];
            double into = Vector3D.Dot(line, t.Normal);
            if (into >= 0) continue;
            double share = Vector3D.Dot(t.A - at, t.Normal) / into;
            if (share < 0 || share > 1 || share >= first) continue;
            var p = at + line * share;
            if ((On(t, p) - p).LengthSquared() < Same * Same) (first, hit) = (share, i);
        }
        if (hit >= 0) Plane(at, at + line * first, _all[hit].Normal, radius, hit);
    }

    private bool Known(Vector3D point)
    {
        foreach (var n in Found) if ((n.Point - point).LengthSquared() < Same * Same) return true;
        return false;
    }

    /// <summary>Does no other triangle that this point also belongs to come closer?</summary>
    private bool Closest(in Triangle t)
    {
        foreach (var o in _all)
            if (o.Far < t.Far - Less && (On(o, t.Nearest) - t.Nearest).LengthSquared() < Same * Same) return false;
        return true;
    }

    /// <summary>In the open (1) or in the ground (-1), seen from this point of the surface. At an edge the triangle that faces the head most decides.</summary>
    private int Side(Vector3D at, Vector3D point, out Vector3D normal)
    {
        double most = -1, side = 1;
        normal = Vector3D.Up;
        foreach (var o in _all)
        {
            if ((On(o, point) - point).LengthSquared() >= Same * Same) continue;
            double faces = Vector3D.Dot(at - point, o.Normal);
            if (Math.Abs(faces) > most) (most, side, normal) = (Math.Abs(faces), faces, o.Normal);
        }
        return side < 0 ? -1 : 1;
    }

    /// <summary>The point of the triangle that is nearest to p.</summary>
    private static Vector3D On(in Triangle t, Vector3D p)
    {
        Vector3D ab = t.B - t.A, ac = t.C - t.A, ap = p - t.A;
        double d1 = Vector3D.Dot(ab, ap), d2 = Vector3D.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return t.A;
        var bp = p - t.B;
        double d3 = Vector3D.Dot(ab, bp), d4 = Vector3D.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) return t.B;
        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) return t.A + ab * (d1 / (d1 - d3));
        var cp = p - t.C;
        double d5 = Vector3D.Dot(ab, cp), d6 = Vector3D.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) return t.C;
        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) return t.A + ac * (d2 / (d2 - d6));
        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 >= d3 && d5 >= d6) return t.B + (t.C - t.B) * ((d4 - d3) / (d4 - d3 + (d5 - d6)));
        double sum = 1 / (va + vb + vc);
        return t.A + ab * (vb * sum) + ac * (vc * sum);
    }
}
