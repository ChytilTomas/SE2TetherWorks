using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// The tube that a cable is drawn with, along the smooth curve through its points. Only a picture: nothing here goes back into the simulation.
/// The strands are in the texture (tools/rope/texture.py), whose place on the rope is counted from the head, so it goes with the steel: when the winch pulls in, rope vanishes in the outlet and
/// the rest keeps its pattern. How fine it is differs along the cable, by the distance to the eye of each place, so that no edge is seen and a far end costs next to nothing.
/// One instance is used again for every cable; it only grows. No game types but vectors: tests/LooksCheck runs it.
/// </summary>
internal sealed class RopeMesh
{
    public struct Vertex { public Vector3 At, Normal, Along; public Vector2 Uv; }
    private struct Ring { public Vector3D At; public Vector3 Way, Side; public double S; public float Radius; public int Sides; }

    /// <summary>Length of one turn of the strands, in diameters; one width of the texture.</summary>
    public const double Lay = 6.5;
    /// <summary>The game keeps places in the texture as half-precision numbers, too coarse for a long cable: they start again after this many turns.</summary>
    private const int Turns = 8;
    /// <summary>One pixel, as a share of the distance: by the field of view and the resolution.</summary>
    public double Pixel = .00117;
    /// <summary>
    /// Half the width that a cable keeps on the screen, in pixels, from flat side to flat side. DLSS leaves copies of a thin dark line beside it when the camera turns (docs/phase7-findings.md): near, where that
    /// is seen best, 4.5 pixels keep nearly all of them away. Far away that would be a beam of a metre and more, so it gets thinner there, down to one pixel: clean at rest, with copies in a turn.
    /// </summary>
    internal static double Thinnest(double sight) => 2.25 - 1.75 * Math.Clamp(Math.Log(Math.Max(1, sight) / FarFrom) / Math.Log(FarTo / FarFrom), 0, 1);
    private const double FarFrom = 12, FarTo = 100;      // m
    private static readonly double Corner = 1 / Math.Cos(Math.PI / 8);      // of eight sides
    private const int Finest = 8;

    public Vertex[] Vertices = new Vertex[4096];
    public int[] Indices = new int[24576];
    public int VertexCount, IndexCount, RingCount;
    public Vector3 Min, Max;
    /// <summary>From the eye to the cable, m.</summary>
    public double Nearest;
    private Ring[] _rings = new Ring[256];
    /// <summary>Where a stretch of the tube is in the vertices and indices; <see cref="From"/> and <see cref="To"/>: how much steel is between its two ends and the head.</summary>
    public readonly record struct Stretch(int FirstVertex, int Vertices, int FirstIndex, int Indices, double From, double To) { public double Steel => (From + To) / 2; }
    /// <summary>The tube in stretches, counted from the winch, as long as asked for in <see cref="Cuts"/>; only with <c>cut</c>. Neighbours share the ring between them.</summary>
    public readonly List<Stretch> Stretches = [];
    /// <summary>The stretches end so far from the winch, m, the last one at the head: short where the cable goes in, for a stretch is moved as if it was straight.</summary>
    public static readonly double[] Cuts = [.4, .8, 1.6, 3.2, 6.4, 12.8, 25.6];
    private (int Vertex, int VertexEnd, int Index, int IndexEnd)[] _joins = new (int, int, int, int)[256];
    private static readonly Vector2[] Round24 = [.. Enumerable.Range(0, 25).Select(k => new Vector2((float)Math.Cos(k % 24 * Math.PI / 12), (float)Math.Sin(k % 24 * Math.PI / 12)))];

    /// <param name="points">From the winch to the head.</param>
    /// <param name="nearer">For each point the share of its way to the eye that it is drawn nearer (Bumps), or empty.</param>
    /// <param name="origin">The vertices are counted from here.</param>
    /// <param name="side">Across the rope at the head: where the texture begins. Turned square to the rope and given back.</param>
    /// <param name="steel">For each point how much steel is between it and the head, m: there the strands are. Empty: by the way along the line. That is not the same where a cable is loose: while the winch pulled in
    /// folds, the strands stood still in the nozzle or ran out of it a quarter of the time (recording of 2026-12-31, 18:48).</param>
    /// <param name="real">As thin as the cable is, however far: for its shadow.</param>
    public void Build(ReadOnlySpan<Vector3D> points, ReadOnlySpan<double> nearer, double radius, Vector3D eye, Vector3D origin, ref Vector3 side, bool real = false, ReadOnlySpan<double> steel = default, bool cut = false)
    {
        VertexCount = IndexCount = RingCount = 0;
        Stretches.Clear();
        Nearest = double.MaxValue;
        (Min, Max) = (new Vector3(float.MaxValue), new Vector3(float.MinValue));
        Sample(points, nearer, radius, eye, origin, real, steel);
        if (RingCount < 2)
            return;
        Turn(ref side);
        double turn = Lay * 2 * radius, from = Math.Floor(_rings[0].S / turn) + Turns / 2;
        int last = Write(_rings[0], (float)(_rings[0].S / turn - from));
        Close(0, last, front: true);
        if (_joins.Length < RingCount) _joins = new (int, int, int, int)[_rings.Length];
        for (int i = 1; i < RingCount; i++)
        {
            if (_rings[i].S / turn - from > Turns / 2)
            {
                from = Math.Floor(_rings[i - 1].S / turn) + Turns / 2;      // the ring before once more, whole turns further back
                last = Write(_rings[i - 1], (float)(_rings[i - 1].S / turn - from));
            }
            int next = Write(_rings[i], (float)(_rings[i].S / turn - from));
            int index = IndexCount;
            Join(last, _rings[i - 1].Sides, next, _rings[i].Sides);
            _joins[i] = (last, VertexCount, index, IndexCount);
            last = next;
        }
        Close(RingCount - 1, last, front: false);
        if (cut) Cut();
    }

    private void Cut()
    {
        int end = RingCount - 1; double way = 0;
        for (int i = RingCount - 1, k = 0; i >= 1; i--)
        {
            way += (_rings[i].At - _rings[i - 1].At).Length();
            if (i > 1 && (k == Cuts.Length || way < Cuts[k])) continue;
            var (vertex, index) = i == 1 ? (0, 0) : (_joins[i].Vertex, _joins[i].Index);        // the closed ends belong to the first and the last one
            var (vertexEnd, indexEnd) = end == RingCount - 1 ? (VertexCount, IndexCount) : (_joins[end].VertexEnd, _joins[end].IndexEnd);
            Stretches.Add(new(vertex, vertexEnd - vertex, index, indexEnd - index, _rings[end].S, _rings[i - 1].S));
            end = i - 1;
            while (k < Cuts.Length && Cuts[k] <= way) k++;
        }
    }

    // for the tests
    internal Vector3 Middle(int ring) => (Vector3)_rings[ring].At;
    internal Vector3 Across(int ring) => _rings[ring].Side;
    internal double Thick(int ring) => _rings[ring].Radius;

    /// <summary>Rings along the curve, from the head to the winch.</summary>
    private void Sample(ReadOnlySpan<Vector3D> points, ReadOnlySpan<double> nearer, double radius, Vector3D eye, Vector3D origin, bool real, ReadOnlySpan<double> steel)
    {
        double length = 0; Vector3D before = points[^1];
        for (int i = points.Length - 2; i >= 0; i--)
        {
            var step = points[i + 1] - points[i];
            double straight = step.Length();
            if (straight < 1e-4)
                continue;
            var (_, _, slopeA, slopeB) = CableEnd.Piece(points, i);
            double far = Math.Max(.2, Away(points[i], points[i + 1], eye));
            Nearest = Math.Min(Nearest, far);
            double corner = Math.Max((slopeA - step).Length(), (slopeB - step).Length()) / 4;       // how far the curve leaves the straight piece, at most
            bool known = steel.Length == points.Length; double longest = Lay * 2 * radius * (Turns - 1) / Math.Max(1.3 * straight, known ? 1.3 * (steel[i] - steel[i + 1]) : 0);
            double nearB = nearer.Length > 0 ? nearer[i + 1] : 0, nearA = nearer.Length > 0 ? nearer[i] : 0;
            // in halves of halves, each as long as its own distance to the eye allows: 1024 steps make a piece
            int k = 1024;
            for (bool begin = RingCount == 0; k > 0; begin = false)
            {
                if (!begin)
                {
                    int part = k & -k;
                    for (; part > Finest; part /= 2)
                    {
                        double share = part / 1024.0, half = share * straight * .65;
                        double away = Math.Max(far, (CableEnd.Hermite(points[i], slopeA, points[i + 1], slopeB, k / 1024.0 - share / 2) - eye).Length() - half);
                        if (share <= longest && corner * share * share <= .25 * Pixel * away)
                            break;
                    }
                    k -= part;
                }
                double u = k / 1024.0;
                var at = k == 0 ? points[i] : k == 1024 ? points[i + 1] : CableEnd.Hermite(points[i], slopeA, points[i + 1], slopeB, u);
                double u2 = u * u;
                var way = (points[i + 1] - points[i]) * (6 * u - 6 * u2) + slopeA * (3 * u2 - 4 * u + 1) + slopeB * (3 * u2 - 2 * u);
                length += (at - before).Length();
                before = at;
                if (way.LengthSquared() < 1e-12)
                    way = step;
                double near = nearA + (nearB - nearA) * u, sight = (eye - at).Length() * (1 - near), wide = Math.Max(radius * (1 - near), real ? 0 : Thinnest(sight) * Corner * Pixel * sight);
                if (RingCount == _rings.Length)
                    Array.Resize(ref _rings, 2 * _rings.Length);
                _rings[RingCount++] = new() { At = at + (eye - at) * near - origin, Way = (Vector3)(-Vector3D.Normalize(way)), S = known ? steel[i] + (steel[i + 1] - steel[i]) * u : length, Radius = (float)wide, Sides = Sides(wide / (Pixel * Math.Max(.05, sight))) };
            }
        }
    }

    /// <summary>So many that a flat side leaves the round by less than half a pixel.</summary>
    private static int Sides(double pixels) => pixels > 13 ? 24 : pixels > 3.5 ? 12 : 8;

    private static double Away(Vector3D a, Vector3D b, Vector3D eye)
    {
        var way = b - a;
        double u = Math.Clamp(Vector3D.Dot(eye - a, way) / Math.Max(1e-12, way.LengthSquared()), 0, 1);
        return (a + way * u - eye).Length();
    }

    /// <summary>Carries the side along the rope without turning it about the rope: the texture does not wring in a bend.</summary>
    private void Turn(ref Vector3 side)
    {
        var way = _rings[0].Way;
        side -= way * Vector3.Dot(side, way);
        if (!(side.LengthSquared() > 1e-4f))
            side = Vector3.Cross(way, Math.Abs(way.X) < .6f ? new Vector3(1, 0, 0) : new Vector3(0, 1, 0));
        side = _rings[0].Side = Vector3.Normalize(side);
        for (int i = 1; i < RingCount; i++)
        {
            ref var a = ref _rings[i - 1]; ref var b = ref _rings[i];
            var step = (Vector3)(b.At - a.At);
            float c = step.LengthSquared();
            Vector3 carried = a.Side, was = a.Way;
            if (c > 1e-12f)     // two mirrors, one between the rings and one between their ways
            {
                carried -= step * (2 / c * Vector3.Dot(step, carried));
                was -= step * (2 / c * Vector3.Dot(step, was));
                var turn = b.Way - was;
                float d = turn.LengthSquared();
                if (d > 1e-12f) carried -= turn * (2 / d * Vector3.Dot(turn, carried));
            }
            carried -= b.Way * Vector3.Dot(carried, b.Way);
            b.Side = carried.LengthSquared() > 1e-8f ? Vector3.Normalize(carried) : a.Side;
        }
    }

    private int Write(in Ring ring, float u)
    {
        int first = VertexCount, step = 24 / ring.Sides;
        Room(ring.Sides + 1, 0);
        var at = (Vector3)ring.At; var other = Vector3.Cross(ring.Way, ring.Side);
        for (int k = 0; k <= ring.Sides; k++)
        {
            var c = Round24[k * step]; var normal = ring.Side * c.X + other * c.Y; var place = at + normal * ring.Radius;
            Vertices[VertexCount++] = new() { At = place, Normal = normal, Along = ring.Way, Uv = new(u, 1 - (float)k / ring.Sides) };       // up in the texture is right-handed round the way from the head
            Min = Vector3.Min(Min, place);
            Max = Vector3.Max(Max, place);
        }
        return first;
    }

    /// <summary>Closed also between rings of different numbers of sides.</summary>
    private void Join(int a, int sidesA, int b, int sidesB)
    {
        Room(0, 3 * (sidesA + sidesB));
        for (int i = 0, k = 0; i < sidesA || k < sidesB;)
            if (k >= sidesB || i < sidesA && (i + 1) * sidesB <= (k + 1) * sidesA) { Triangle(a + i, a + i + 1, b + k); i++; }
            else { Triangle(a + i, b + k + 1, b + k); k++; }
    }

    private void Close(int ring, int first, bool front)
    {
        ref var r = ref _rings[ring];
        Room(r.Sides + 1, 3 * r.Sides);
        int middle = VertexCount;
        var normal = front ? -r.Way : r.Way;
        Vertices[VertexCount++] = new() { At = (Vector3)r.At, Normal = normal, Along = r.Side, Uv = Vertices[first].Uv };
        for (int k = 0; k < r.Sides; k++)
            Vertices[VertexCount++] = Vertices[first + k] with { Normal = normal, Along = r.Side };
        for (int k = 0; k < r.Sides; k++)
        {
            int one = middle + 1 + k, two = middle + 1 + (k + 1) % r.Sides;
            if (front) Triangle(middle, two, one); else Triangle(middle, one, two);
        }
    }

    private void Triangle(int a, int b, int c) => (Indices[IndexCount++], Indices[IndexCount++], Indices[IndexCount++]) = (a, c, b);      // the game shows the side from which a triangle runs clockwise

    private void Room(int vertices, int indices)
    {
        if (VertexCount + vertices > Vertices.Length) Array.Resize(ref Vertices, 2 * Vertices.Length);
        if (IndexCount + indices > Indices.Length) Array.Resize(ref Indices, 2 * Indices.Length);
    }
}
