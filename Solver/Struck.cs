using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>Something went through a cable: it parts there at the end of the tick, whatever it pulls.</summary>
/// <param name="FromB">Where, m of cable without load from end B: at the other end the drum lets out and takes in meanwhile.</param>
/// <param name="By">What it was, for the winch to say.</param>
internal sealed record Struck(double FromB, Vector3D At, string By)
{
    /// <summary>Where a cable comes nearest to the way of a shot, or to the middle of a blast (then <paramref name="a"/> is <paramref name="b"/>).</summary>
    /// <param name="line">The cable from one end to the other.</param>
    /// <returns>The distance, the piece of the line and the share of it, and how far from <paramref name="a"/> on the way that is.</returns>
    public static (double Gap, int Piece, double U, double Way) Nearest(ReadOnlySpan<Vector3D> line, Vector3D a, Vector3D b)
    {
        var way = b - a;
        double ww = way.LengthSquared();
        (double Gap, int Piece, double U, double Way) best = (double.PositiveInfinity, -1, 0, 0);
        for (int i = 0; i + 1 < line.Length; i++)
        {
            Vector3D piece = line[i + 1] - line[i], from = a - line[i];
            double pp = piece.LengthSquared(), pw = Vector3D.Dot(piece, way), pf = Vector3D.Dot(piece, from), wf = Vector3D.Dot(way, from);
            double cross = pp * ww - pw * pw;
            double t = cross > 1e-12 * pp * ww ? Math.Clamp((pw * pf - pp * wf) / cross, 0, 1) : 0;     // side by side: any place will do, the ends are looked at below
            double u = pp > 0 ? Math.Clamp((pf + t * pw) / pp, 0, 1) : 0;
            if (ww > 0) t = Math.Clamp((u * pw - wf) / ww, 0, 1);
            if (pp > 0) u = Math.Clamp((pf + t * pw) / pp, 0, 1);
            double gap = (from + way * t - piece * u).Length();
            if (gap < best.Gap) best = (gap, i, u, t * Math.Sqrt(ww));
        }
        return best;
    }
}
