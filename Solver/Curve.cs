using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>How sharply a cable is bent at one moment: the smallest radius anywhere, m (infinite if it is straight), and how much of it is bent more sharply than its make should be, m.</summary>
public readonly record struct Curve(double RadiusM, double BelowM);

/// <summary>
/// Reads how sharply the cable is bent. Only a reading: nothing in the solver goes by it, and nothing pushes a cable off an edge that is sharper than its make should go round.
/// Between free nodes the bend is the angle over the length it belongs to. Over an edge the cable is bent far more sharply than its pieces show, and there it is the shape of a stiff rod under tension:
/// with s = sqrt(stiffness / pull) its curvature is 2/s / cosh((x + x0) / s), at the edge itself 2 sin(angle / 4) / s. So the reading does not depend on how long the pieces are (test BendRadius).
/// </summary>
internal sealed partial class Chain
{
    /// <param name="stiffness">N·m².</param>
    /// <param name="rope">Radius of the cable itself, m: no bend is read sharper than that.</param>
    /// <param name="least">The smallest radius its make should be bent to, m.</param>
    public Curve Read(double stiffness, double rope, double least)
    {
        double most = 0, below = 0, limit = least > 0 ? 1 / least : double.PositiveInfinity;
        // the length each bend belongs to in the solver, which beside an edge is not half of its two pieces
        double Over(int i) => _bends ? Math.Max(Bends(i) + _keeps[i], Least * Unit(i)) : (Rest[i - 1] + Rest[i]) / 2;
        bool ByEdge(int i, double within)
        {
            if (Slides[i - 1] || Slides[i + 1]) return true;
            double way = 0;
            for (int k = i; k > 0 && (way += Rest[k - 1]) < within; k--) if (Slides[k - 1]) return true;
            way = 0;
            for (int k = i; k < Pieces && (way += Rest[k]) < within; k++) if (Slides[k + 1]) return true;
            return false;
        }
        for (int i = 1; i < Pieces; i++)
        {
            double angle = Bend(i), length = Over(i);
            if (angle < 1e-6) continue;
            double pull = Math.Max(Tension[i - 1], Tension[i]);
            if (!Slides[i] || !(pull > 0) || !(stiffness > 0))
            {
                double curved = angle / length;
                most = Math.Max(most, curved);
                if (curved > limit && !ByEdge(i, pull > 0 ? 2 * Math.Sqrt(stiffness / pull) : 0)) below += length;       // that is counted at the edge
                continue;
            }
            // Right beside the edge a part of the pull goes through the bend: the formula wants the one a little further on.
            double reach = 3 * Math.Sqrt(stiffness / pull), way = 0;
            for (int k = i - 1; k >= 0 && way < reach; way += Rest[k--]) pull = Math.Max(pull, Tension[k]);
            way = 0;
            for (int k = i; k < Pieces && way < reach; way += Rest[k++]) pull = Math.Max(pull, Tension[k]);
            double s = Math.Sqrt(stiffness / pull);
            // two edges closer to each other than the bend is long are one bend
            while (i + 1 < Pieces && Slides[i + 1] && Rest[i] < s) { i++; angle += Bend(i); length = Math.Max(length, Over(i)); }
            // With short pieces the free nodes beside the edge have a part of the turn: hence the tanh.
            double edge = Math.Min(1, Math.Sin(Math.Min(angle, Math.PI) / 4) / Math.Tanh(length / (2 * s)));
            most = Math.Max(most, 2 * edge / s);
            double there = limit * s / 2;
            if (there < edge) below += 2 * s * (Math.Acosh(1 / there) - Math.Acosh(1 / edge));
        }
        return new(most > 0 ? Math.Max(rope, 1 / most) : double.PositiveInfinity, below);
    }
}
