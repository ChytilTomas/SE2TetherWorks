using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// The drawn end of a cable. The solver's cable ends in the middle of the head; the head that is drawn has a stiff neck there, and a loose cable from the side would come
/// through its wall. So the last piece is drawn as a bend that goes into the neck from above, as the sleeve on it makes a real rope do. Only a picture: the solver's nodes stay.
/// </summary>
internal static class CableEnd
{
    /// <summary>
    /// In lengths of the neck. A rope that is pulled bends one way only where it leaves a stiff neck: so it aims at a place <c>Above</c> the rim, not at the head's middle, or it would swerve before the neck.
    /// Its last nodes are drawn shifted for that, over <c>Shift</c>, but never beyond the first place where the cable touches something: there it is drawn where the solver has it. The bend itself begins
    /// <c>Bend</c> before that place. A short cable, or one that touches something close by, has less of all. tests/looks.sh: none goes through the head, none leaves what it touches.
    /// </summary>
    private const double Above = 1.3, Bend = 2, Shift = 14, Least = 3;
    private const int Steps = 10;
    /// <summary>What the cable touches farther from the head than this does not matter here, m.</summary>
    public static double Reach(double neck) => Shift * neck;

    /// <param name="middle">Of the head, as it is drawn.</param>
    /// <param name="up">Out of the neck, length 1.</param>
    /// <param name="neck">From the middle to the neck's rim, m.</param>
    /// <param name="free">So much of the cable before the head touches nothing, m.</param>
    /// <returns>The line, and for each of its points the node next to it: what is known of a node holds there too.</returns>
    public static (Vector3D[] Line, int[] Node) Into(Vector3D[] nodes, Vector3D middle, Vector3D up, double neck, double free = double.PositiveInfinity)
    {
        int last = nodes.Length - 1;
        double whole = 0;
        for (int i = 0; i < last; i++) whole += (nodes[i + 1] - nodes[i]).Length();
        Vector3D rim = middle + up * neck, foot = middle + up * (neck * .4);
        double reach = Math.Min(whole, Math.Max(free, Least * neck)), share = Math.Min(1, reach / (4 * neck)), above = Above * neck * share, left = Bend * neck * share, over = Math.Min(Shift * neck, reach);
        if (last < 1 || !(neck > 0) || left < 1e-3) return (nodes, [.. Enumerable.Range(0, nodes.Length)]);
        var aim = rim + up * above;
        var solved = nodes;
        // the shift ends at a point of its own: pieces are up to 8 m long, and it would fade out over the whole of one
        var points = new List<Vector3D>(solved); var of = Enumerable.Range(0, solved.Length).ToList();
        double behind = 0; int pin = 0;
        for (int i = last; i >= 0; i--)
        {
            double step = i < last ? (solved[i + 1] - solved[i]).Length() : 0;
            if (behind + step >= over)
            {
                double at = 1 - (over - behind) / Math.Max(step, 1e-9);
                pin = at < .98 ? i : i + 1;
                if (at > .02 && at < .98) { pin = i + 1; points.Insert(i + 1, Smooth(solved, i, at).At); of.Insert(i + 1, at < .5 ? i : i + 1); }
                break;
            }
            behind += step;
            points[i] += (aim - solved[last]) * Math.Pow(1 - behind / over, 1.5);
        }
        nodes = [.. points]; last = nodes.Length - 1;
        // the bend itself stays on this side of it: the shift may have brought the two close together
        double room = 0; for (int i = last - 1; i >= pin; i--) room += (nodes[i + 1] - nodes[i]).Length();
        left = Math.Min(left, .8 * room);

        // back along the cable to where the bend begins
        int piece = last - 1; double length = (nodes[last] - nodes[piece]).Length();
        while (piece > 0 && length < left) { left -= length; piece--; length = (nodes[piece + 1] - nodes[piece]).Length(); }
        double u = 1 - Math.Clamp(left / Math.Max(length, 1e-9), 0, 1);
        var (from, way) = Smooth(nodes, piece, u);
        way = way.Length() > 1e-9 ? Vector3D.Normalize(way) : -up;

        var line = new List<Vector3D>(nodes[..(piece + 1)]); var near = of[..(piece + 1)];
        if ((from - nodes[piece]).Length() < .02 * length && piece > 0) { line.RemoveAt(piece); near.RemoveAt(piece); }
        double pull = 2 * (aim - from).Length();
        for (int k = 0; k <= Steps; k++)
        {
            line.Add(Hermite(from, way * pull, rim, up * (-2 * above), (double)k / Steps));
            near.Add(of[Math.Min(last, piece + 1 + (int)((last - piece - 1) * (double)k / Steps))]);
        }
        line.Add(foot); near.Add(of[last]);
        return ([.. line], [.. near]);
    }

    /// <summary>In lengths of the nozzle: so far from the winch's pivot the cable is drawn beside the solver's at most.</summary>
    private const double Out = 6;
    public static double Leave(double nozzle) => Out * nozzle;
    /// <summary>
    /// The other end: out of the winch's nozzle. That turns 60 degrees to each side at most and a little late, the cable may lean further; drawn straight from the pivot it came through the nozzle's wall.
    /// So it goes through the nozzle as that is drawn, and bends after its tip to where the solver has it, before the first place where it touches something.
    /// </summary>
    /// <param name="node">For each point the node next to it; null when the points are the nodes, empty when there are none.</param>
    /// <param name="way">Where the nozzle points, length 1.</param>
    /// <param name="nozzle">From the pivot to the nozzle's tip, m.</param>
    /// <param name="keep">So much at the other end stays as it is: the head's neck, m.</param>
    /// <param name="free">So much of the cable after the winch touches nothing, m.</param>
    public static (Vector3D[] Line, int[] Node) From(Vector3D[] points, int[]? node, Vector3D way, double nozzle, double keep, double free)
    {
        bool some = node is not { Length: 0 };
        if (node == null || !some) node = [.. Enumerable.Range(0, points.Length)];
        double whole = 0;
        for (int i = 0; i + 1 < points.Length; i++) whole += (points[i + 1] - points[i]).Length();
        double bend = Math.Min(Out * nozzle, Math.Min(Math.Max(free, 1.5 * nozzle), .85 * (whole - keep)));
        if (points.Length < 2 || !(bend > .01)) return (points, some ? node : []);
        int piece = 0; double left = bend, length = (points[1] - points[0]).Length();
        while (left > length && piece + 2 < points.Length) { left -= length; piece++; length = (points[piece + 1] - points[piece]).Length(); }
        var (to, on) = Smooth(points, piece, Math.Clamp(left / Math.Max(length, 1e-9), 0, 1));
        on = on.Length() > 1e-9 ? Vector3D.Normalize(on) : way;
        double straight = Math.Min(nozzle, .8 * bend); var tip = points[0] + way * straight;
        double pull = (to - tip).Length();
        var line = new List<Vector3D> { points[0], points[0] + way * (.5 * straight), points[0] + way * (.85 * straight) }; var near = new List<int> { node[0], node[0], node[0] };
        for (int k = 0; k <= Steps; k++) { line.Add(Hermite(tip, way * pull, to, on * pull, (double)k / Steps)); near.Add(node[k < Steps / 2 ? 0 : piece]); }
        int next = piece + 1;
        if (next < points.Length - 1 && (points[next] - to).Length() < .3 * nozzle) next++;
        for (int i = next; i < points.Length; i++) { line.Add(points[i]); near.Add(node[i]); }
        return ([.. line], some ? [.. near] : []);
    }

    /// <summary>
    /// How much steel is between each point and the head, for a line whose ends <see cref="Into"/> and <see cref="From"/> have led through neck and nozzle: where a point stayed it is known, between two of those it goes by the way.
    /// </summary>
    /// <param name="was">The line before that, and <paramref name="steel"/> at its points.</param>
    public static double[]? Steel(Vector3D[] was, double[]? steel, Vector3D[] points)
    {
        if (steel == null || steel.Length != was.Length || was.Length < 2 || points.Length < 2) return null;
        var of = new double[points.Length]; int known = 0; of[0] = steel[0];
        for (int i = 1, k = 1; i < points.Length; i++)
        {
            double at = 0; bool stayed = i == points.Length - 1;
            if (!stayed)
                for (int j = k; j + 1 < was.Length && !stayed; j++)
                    if (stayed = (was[j] - points[i]).LengthSquared() < 1e-12) (at, k) = (steel[j], j + 1);
            if (!stayed) continue;
            double way = 0, gone = 0; for (int j = known; j < i; j++) way += (points[j + 1] - points[j]).Length();
            for (int j = known + 1; j < i; j++) { gone += (points[j] - points[j - 1]).Length(); of[j] = of[known] + (at - of[known]) * (gone / Math.Max(1e-9, way)); }
            (of[i], known) = (at, i);
        }
        return of;
    }

    /// <summary>From a drawn part on until a cable on the ground may be drawn nearer to the eye in full, m.</summary>
    private const double Grows = 1;
    /// <summary>
    /// A cable on the ground is drawn nearer to the eye than it is (Bumps); inside the nozzle and the head's neck it is not, or it is drawn over them although its place on the screen is right (seen by the user, recording of
    /// 2026-12-31, 18:33). How much of that is allowed at each point: none within the part, all of it <see cref="Grows"/> behind it.
    /// </summary>
    /// <param name="first">So much of the cable at its beginning is inside a drawn part, m; 0: there is none.</param>
    /// <param name="last">The same at its end.</param>
    public static void Nearer(ReadOnlySpan<Vector3D> points, Span<double> nearer, double first, double last)
    {
        double from = 0;
        if (first > 0)
            for (int i = 0; i < points.Length && from < first + Grows; i++)
            {
                if (i > 0) from += (points[i] - points[i - 1]).Length();
                nearer[i] *= Share((from - first) / Grows);
            }
        from = 0;
        if (last > 0)
            for (int i = points.Length - 1; i >= 0 && from < last + Grows; i--)
            {
                if (i < points.Length - 1) from += (points[i + 1] - points[i]).Length();
                nearer[i] *= Share((from - last) / Grows);
            }
        static double Share(double x) { x = Math.Clamp(x, 0, 1); return x * x * (3 - 2 * x); }
    }

    /// <summary>The smooth curve through the nodes that the cable is drawn with, and its direction, in the piece after node <paramref name="i"/>.</summary>
    public static (Vector3D At, Vector3D Way) Smooth(Vector3D[] nodes, int i, double u)
    {
        var (a, b, slopeA, slopeB) = Piece(nodes, i);
        double u2 = u * u;
        return (Hermite(a, slopeA, b, slopeB, u), a * (6 * u2 - 6 * u) + slopeA * (3 * u2 - 4 * u + 1) + b * (6 * u - 6 * u2) + slopeB * (3 * u2 - 2 * u));
    }
    /// <summary>One piece of that curve. The slopes heed how long the pieces beside it are: with the plain mean of both, the curve ran back on itself where a long piece meets a short one.</summary>
    public static (Vector3D A, Vector3D B, Vector3D SlopeA, Vector3D SlopeB) Piece(ReadOnlySpan<Vector3D> nodes, int i)
    {
        Vector3D a = nodes[i], b = nodes[i + 1], step = b - a;
        double long_ = step.Length();
        return (a, b, i > 0 ? Slope(a - nodes[i - 1], step, long_) : step, i + 2 < nodes.Length ? Slope(step, nodes[i + 2] - b, long_) : step);
    }
    private const double Swing = 3;
    /// <summary>The curve's way where the pieces <paramref name="before"/> and <paramref name="after"/> meet, for a piece of that length.</summary>
    private static Vector3D Slope(Vector3D before, Vector3D after, double length)
    {
        double h1 = before.Length(), h2 = after.Length();
        if (h1 < 1e-9 || h2 < 1e-9) return (before + after) / 2;
        var way = (before * (h2 / h1) + after * (h1 / h2)) * (length / (h1 + h2));
        // beside a short piece across it a long one would swing out by up to a sixth of its length: through a block that the cable only passes
        double most = Swing * Math.Min(h1, h2), long_ = way.Length();
        return long_ > most ? way * (most / long_) : way;
    }
    public static Vector3D Hermite(Vector3D a, Vector3D slopeA, Vector3D b, Vector3D slopeB, double u)
    {
        double u2 = u * u, u3 = u2 * u;
        return a * (2 * u3 - 3 * u2 + 1) + slopeA * (u3 - 2 * u2 + u) + b * (3 * u2 - 2 * u3) + slopeB * (u3 - u2);
    }
}
