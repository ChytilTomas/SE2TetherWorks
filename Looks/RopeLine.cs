using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// From the solver's nodes to the line a cable is drawn along. Between two ticks, because the game draws at a moment of its own; and round at each edge in the same way wherever the nodes beside it are:
/// those ride along with the steel, and a smooth curve through them alone stood off the edge by up to a hand's breadth and fell back whenever one had passed. Only a picture: the solver's nodes stay.
/// </summary>
internal static class RopeLine
{
    /// <summary>So far before and behind an edge the bend over it reaches, in radii of the cable.</summary>
    private const double Reach = 4;
    /// <summary>Two edges in following ticks are the same one if it moved by less than this against the cable's ends, m.</summary>
    private const double Same = .3;

    /// <param name="was">The nodes a tick before; as many as there were then.</param>
    /// <param name="wasEdge">Which of them stand on an edge, where the steel runs through. The others ride with the steel.</param>
    /// <param name="u">0: then, 1: now; a little more goes on in the same way.</param>
    /// <param name="moved">How far each went in the tick.</param>
    /// <param name="wasSteel">How much steel is in each piece, if known: then each node comes from where its steel was. By the way along the pieces, all of them slid along the cable when one at a fold went.</param>
    /// <returns>For each node of now its place at that moment.</returns>
    public static Vector3D[] Between(Vector3D[] was, bool[] wasEdge, Vector3D[] now, bool[] nowEdge, double u, out Vector3D[] moved, double[]? wasSteel = null, double[]? nowSteel = null)
    {
        moved = new Vector3D[now.Length];
        if (was.Length < 2 || now.Length < 2) return now;
        int last = now.Length - 1, end = was.Length - 1;
        double[] s = Along(was), t = Along(now);
        var line = new Vector3D[now.Length];
        double[]? then0 = Steel(was, wasSteel), now0 = Steel(now, nowSteel); bool[]? known = then0 != null && now0 != null ? new bool[now.Length] : null;
        Vector3D moved0 = now[0] - was[0], moved1 = now[last] - was[end];
        for (int from = 0, old = 0; from < last;)
        {
            // the next edge that was there before as well, or the end
            int to = from + 1, then = -1;
            for (; to < last; to++)
            {
                if (!nowEdge[to]) continue;
                double best = Same * Same; var place = now[to] - moved0 - (moved1 - moved0) * (t[to] / Math.Max(1e-9, t[last]));
                for (int k = old + 1; k < end; k++)
                    if (wasEdge[k] && (was[k] - place).LengthSquared() is var off && off < best) (best, then) = (off, k);
                if (then >= 0) break;
            }
            if (then < 0) then = end;
            double part = Math.Max(1e-9, t[to] - t[from]);
            if (known != null) (known[from], known[to]) = (true, true);
            for (int i = from; i <= to; i++)
            {
                if (known != null && i > from && i < to) known[i] = Known(then0!, now0![i]);
                var before = i == from ? was[old] : i == to ? was[then] : then0 != null && now0 != null ? OfSteel(was, then0, now0[i]) : At(was, wasEdge, s, s[old] + (s[then] - s[old]) * ((t[i] - t[from]) / part));
                moved[i] = now[i] - before;
                line[i] = before + moved[i] * u;
            }
            (from, old) = (to, then);
        }
        // A node that was not there before did not come from anywhere: the solver put it on a piece of now, and where one at a fold went in the same tick that is a metre from where the cable was. It goes as the steel on both
        // sides of it does; taken for a movement, half of that metre was drawn in one picture and half in the next.
        for (int i = 1, kept = 0; known != null && i < last; i++)
        {
            if (known[i]) { kept = i; continue; }
            int next = i + 1; while (!known[next]) next++;
            moved[i] = moved[kept] + (moved[next] - moved[kept]) * Math.Clamp((now0![kept] - now0[i]) / Math.Max(1e-9, now0[kept] - now0[next]), 0, 1);
            line[i] = now[i] - moved[i] * (1 - u);
        }
        return line;
    }

    /// <summary>
    /// How much of the winch's way a place on the cable goes along with it: all of it when it hangs from the flying ship, none when it lies on the ground. The game shows the ship at another moment than the cable
    /// is drawn for; what flies along is moved by what the ship is ahead, and what lies stays.
    /// </summary>
    /// <param name="moved">How far it went in a tick.</param>
    /// <param name="ship">How far the winch did.</param>
    public static double Along(Vector3D moved, Vector3D ship)
    {
        double own = moved.LengthSquared(), against = (moved - ship).LengthSquared();
        return own + against < 1e-12 ? 1 : own * own / (own * own + against * against);
    }

    /// <summary>A place where the cable touches something: on this piece, so far along it (0..1), and the way out of the surface, length 1.</summary>
    public readonly record struct Rest(int Piece, double U, Vector3D Out);

    /// <param name="rests">By piece. The line does not go into what is touched there.</param>
    /// <returns>The line, and for each of its points the node next to it.</returns>
    public static (Vector3D[] Line, int[] Node) Round(Vector3D[] nodes, bool[] edge, double radius, Rest[]? rests = null)
    {
        double[] s = Along(nodes);
        var (line, node, at) = Bent(nodes, edge, s, radius);
        if (rests is { Length: > 0 }) (line, node, _) = Lifted(nodes, s, line, node, at, rests);
        return (line, node);
    }

    /// <summary>The same for a cable that was drawn before: what the curve adds to the nodes does not jump.</summary>
    /// <param name="seconds">Since the last picture.</param>
    /// <param name="steel">How much steel is in each piece.</param>
    /// <returns>With each point where it is in nodes: 2.25 is a quarter of the way from node 2 to node 3.</returns>
    public static (Vector3D[] Line, double[] Node) Round(Vector3D[] nodes, bool[] edge, double radius, Rest[]? rests, CalmLine before, double seconds, double[]? steel)
    {
        double[] s = Along(nodes);
        var (line, _, at) = Bent(nodes, edge, s, radius);
        var from = Steel(nodes, steel) ?? [.. s.Select(x => s[^1] - x)];
        (line, at) = Close(line, at, s, from, 4 * CalmLine.Step(radius));
        if (rests is { Length: > 0 }) Lift(nodes, s, line, at, rests);
        return before.Next(nodes, edge, s, from, line, at, radius, seconds);
    }

    /// <summary>How much steel is between each point of the line and the head.</summary>
    /// <param name="node">Where each point is in nodes, or null when the points are the nodes.</param>
    /// <param name="more">So much more is in the first piece at the moment that is drawn, m: the winch turns between two ticks as well.</param>
    public static double[]? SteelAt(double[]? node, double[]? pieces, double more)
    {
        if (pieces is not { Length: > 0 }) return null;
        var from = new double[pieces.Length + 1];
        for (int i = pieces.Length - 1; i >= 0; i--) from[i] = from[i + 1] + pieces[i];
        from[0] = Math.Max(from[1], from[0] + more);
        if (node == null) return from;
        var at = new double[node.Length];
        for (int i = 0; i < at.Length; i++) { int k = Math.Min((int)node[i], pieces.Length - 1); at[i] = from[k] + (from[k + 1] - from[k]) * (node[i] - k); }
        return at;
    }

    /// <summary>How much steel is between each node and the last one; null when it is not known.</summary>
    private static double[]? Steel(Vector3D[] nodes, double[]? pieces)
    {
        if (pieces == null || pieces.Length != nodes.Length - 1) return null;
        var from = new double[nodes.Length];
        for (int i = pieces.Length - 1; i >= 0; i--) from[i] = from[i + 1] + pieces[i];
        return from;
    }
    /// <summary>Whether a node was at this place of the steel.</summary>
    private static bool Known(double[] steel, double from)
    {
        foreach (double x in steel) if (Math.Abs(x - from) < .01) return true;
        return false;
    }
    private static Vector3D OfSteel(Vector3D[] nodes, double[] steel, double from)
    {
        int i = 0; while (i + 2 < nodes.Length && steel[i + 1] >= from) i++;
        return nodes[i] + (nodes[i + 1] - nodes[i]) * Math.Clamp((steel[i] - from) / Math.Max(1e-9, steel[i] - steel[i + 1]), 0, 1);
    }

    /// <summary>
    /// The same curve in points close together, so that what moves one of them does not swing the pieces beside it. In every picture alike: when points came and went with what was seen of the bend, the line twitched by 3 cm at rest.
    /// Only a cable without any bend keeps its few points.
    /// </summary>
    private static (Vector3D[] Line, double[] At) Close(Vector3D[] line, double[] at, double[] s, double[] steel, double apart)
    {
        bool bent = false;
        for (int i = 0; i + 1 < line.Length && !bent; i++) { var (a, b, slopeA, slopeB) = CableEnd.Piece(line, i); bent = Math.Max((slopeA - (b - a)).Length(), (slopeB - (b - a)).Length()) / 4 > Unseen; }
        if (!bent) return ([.. line], at);
        var points = new List<Vector3D>(line.Length * 3); var way = new List<double>(line.Length * 3);
        for (int i = 0, on = 0; i < line.Length; i++)
        {
            points.Add(line[i]); way.Add(at[i]);
            if (i + 1 == line.Length) break;
            // by the steel in it: where two pieces at a fold have just become one, four metres of it are between two nodes that are close
            while (on + 2 < s.Length && s[on + 1] <= at[i]) on++;
            double length = at[i + 1] - at[i], holds = length * Math.Max(1, (steel[on] - steel[on + 1]) / Math.Max(1e-9, s[on + 1] - s[on])); int parts = Math.Min((int)Math.Ceiling(holds / apart), Parts);
            if (parts < 2) continue;
            var (a, b, slopeA, slopeB) = CableEnd.Piece(line, i);
            for (int k = 1; k < parts; k++) { points.Add(CableEnd.Hermite(a, slopeA, b, slopeB, (double)k / parts)); way.Add(at[i] + length * k / parts); }
        }
        return ([.. points], [.. way]);
    }

    /// <summary>As <see cref="Lifted"/>, for points that are close together already.</summary>
    private static void Lift(Vector3D[] nodes, double[] s, Vector3D[] line, double[] at, Rest[] rests)
    {
        int first = 0, piece = 0;
        for (int i = 0; i < line.Length; i++) line[i] = Up(nodes, s, rests, line[i], at[i], ref first, ref piece);
    }
    private static Vector3D Up(Vector3D[] nodes, double[] s, Rest[] rests, Vector3D p, double along, ref int first, ref int piece)
    {
        while (piece + 2 < nodes.Length && s[piece + 1] < along) piece++;
        while (first < rests.Length && rests[first].Piece < piece - 1) first++;
        var chain = nodes[piece] + (nodes[piece + 1] - nodes[piece]) * Math.Clamp((along - s[piece]) / Math.Max(1e-9, s[piece + 1] - s[piece]), 0, 1);
        for (int k = first; k < rests.Length && rests[k].Piece <= piece + 1; k++)
        {
            var r = rests[k];
            if (r.Piece + 1 >= nodes.Length) continue;
            var touch = nodes[r.Piece] + (nodes[r.Piece + 1] - nodes[r.Piece]) * r.U;
            double own = Vector3D.Dot(chain - touch, r.Out), sunk = Math.Min(0, 2 * own) - Vector3D.Dot(p - touch, r.Out);
            if (sunk > 0) p += r.Out * sunk;
        }
        return p;
    }

    /// <summary>Less than this into a surface nobody sees, m.</summary>
    private const double Unseen = .0003;
    private const int Parts = 8;
    /// <summary>
    /// The solver's straight pieces stay out of what they touch, the smooth curve through their nodes does not: beside a node that lies on a plate it swung up to a hand's breadth under it, where the next piece
    /// rises (recording of 2026-12-30, 17:29). So beside a touch the line stays above that surface. Where the cable itself goes on below it, over the end of the plate, the line is soon free again.
    /// </summary>
    private static (Vector3D[] Line, int[] Node, double[] At) Lifted(Vector3D[] nodes, double[] s, Vector3D[] line, int[] node, double[] at, Rest[] rests)
    {
        var points = new List<Vector3D>(line.Length + 32); var near = new List<int>(line.Length + 32); var way = new List<double>(line.Length + 32);
        int first = 0, piece = 0;
        for (int i = 0; i < line.Length; i++)
        {
            points.Add(Up(nodes, s, rests, line[i], at[i], ref first, ref piece)); near.Add(node[i]); way.Add(at[i]);
            if (i + 1 == line.Length) break;
            var (a, b, slopeA, slopeB) = CableEnd.Piece(line, i);
            if (Math.Max((slopeA - (b - a)).Length(), (slopeB - (b - a)).Length()) / 4 < Unseen) continue;
            int from = points.Count; bool any = false;
            for (int k = 1; k < Parts; k++)
            {
                double u = (double)k / Parts; var p = CableEnd.Hermite(a, slopeA, b, slopeB, u); var up = Up(nodes, s, rests, p, at[i] + (at[i + 1] - at[i]) * u, ref first, ref piece);
                any |= (up - p).LengthSquared() > Unseen * Unseen;
                points.Add(up); near.Add(node[u < .5 ? i : i + 1]); way.Add(at[i] + (at[i + 1] - at[i]) * u);
            }
            if (!any) { points.RemoveRange(from, Parts - 1); near.RemoveRange(from, Parts - 1); way.RemoveRange(from, Parts - 1); }
        }
        return ([.. points], [.. near], [.. way]);
    }

    /// <returns>With each point also how far along the nodes it is.</returns>
    private static (Vector3D[] Line, int[] Node, double[] At) Bent(Vector3D[] nodes, bool[] edge, double[] s, double radius)
    {
        int last = nodes.Length - 1;
        bool any = false;
        for (int i = 1; i < last; i++) any |= edge[i];
        if (!any) return (nodes, [.. Enumerable.Range(0, nodes.Length)], s);
        var line = new List<Vector3D>(nodes.Length + 16) { nodes[0] }; var node = new List<int>(nodes.Length + 16) { 0 }; var along = new List<double>(nodes.Length + 16) { 0 };
        double done = 0;        // so far along the cable nothing more may be added
        int before = 0;         // the edge before, or the end
        for (int i = 1; i <= last; i++)
        {
            if (i < last && !edge[i]) continue;
            int next = i; if (i < last) for (next = i + 1; next < last && !edge[next];) next++;
            // half the way to the next edge at most, so two that are close make one bend
            double reach = i == last ? 0 : Math.Min(Reach * radius, Math.Min(s[i] - s[before], s[next] - s[i]) / 2);
            for (int k = before + 1; k < i; k++)
                if (s[k] > done && s[k] < s[i] - 1.6 * reach) { line.Add(nodes[k]); node.Add(k); along.Add(s[k]); }
            if (reach > 1e-4)
            {
                if (s[i] - reach > s[before] + (done - s[before]) / 1.6 + 1e-4) { line.Add(At(nodes, edge, s, s[i] - reach)); node.Add(i); along.Add(s[i] - reach); }
                line.Add(nodes[i]); node.Add(i); along.Add(s[i]);
                line.Add(At(nodes, edge, s, s[i] + reach)); node.Add(i); along.Add(s[i] + reach);
            }
            else { line.Add(nodes[i]); node.Add(i); along.Add(s[i]); }
            done = s[i] + 1.6 * reach;
            before = i;
        }
        return ([.. line], [.. node], [.. along]);
    }

    private static double[] Along(Vector3D[] nodes)
    {
        var s = new double[nodes.Length];
        for (int i = 1; i < nodes.Length; i++) s[i] = s[i - 1] + (nodes[i] - nodes[i - 1]).Length();
        return s;
    }

    /// <summary>The place so far along the cable: straight beside an edge, else on the smooth curve.</summary>
    private static Vector3D At(Vector3D[] nodes, bool[] edge, double[] s, double at)
    {
        int i = Array.BinarySearch(s, at);
        if (i < 0) i = ~i - 1;
        i = Math.Clamp(i, 0, nodes.Length - 2);
        double u = Math.Clamp((at - s[i]) / Math.Max(1e-9, s[i + 1] - s[i]), 0, 1);
        return edge[i] || edge[i + 1] ? nodes[i] + (nodes[i + 1] - nodes[i]) * u : CableEnd.Smooth(nodes, i, u).At;
    }
}
