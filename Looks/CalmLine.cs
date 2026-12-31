using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// The smooth curve of <see cref="RopeLine"/> stands off the solver's straight pieces, by half a metre where long pieces meet at an angle. How far depends on which places are touched and where the nodes are,
/// and on rough ground both change from tick to tick although the cable itself hardly moves; and where the winch takes in a loose cable, a node goes every few metres, and the corner that it stood at with it.
/// Each time the line jumped, by up to 0.8 m (recording of 2026-12-31, 18:00). So a jump is taken up at places that are fixed to the steel, counted from the head's end, and fades from there.
/// How the cable itself moves is never late: only what is no movement of it. One for each cable. A picture only.
/// </summary>
internal sealed class CalmLine
{
    /// <summary>How soon a jump is gone: after 0.4 s a tenth is left. It begins and ends gently, as a weight on a damped spring does; fading at once would be a jerk of its own. 1/s.</summary>
    private const double Fades = 10;
    /// <summary>More than this beyond its movement in one picture, where a node came or went, is no movement, m.</summary>
    private const double Moves = .005;
    /// <summary>Farther than this it is another cable, or the same in another place, m.</summary>
    private const double Elsewhere = 8;
    private struct Place { public Vector3D Chain, Off, Speed, Back; public double Before, Behind; }       // on the solver's pieces; how far off them it is drawn; how fast that place on the steel went; how fast what is late of it fades; the nodes on both sides of it
    private Place[] _places = []; private Vector3D[] _late = [];
    private int _count;
    private double _step;

    /// <param name="nodes">The solver's straight pieces, <paramref name="s"/> how far along each node is.</param>
    /// <param name="steel">How much steel is between each node and the head's end. Not the way along the pieces: that is metres shorter at once when a node at a fold goes, and each place up to the winch was
    /// taken for another one then (recording of 2026-12-31, 18:20: leaps of up to 3.5 m).</param>
    /// <param name="line">The curve's points, close together, <paramref name="at"/> so far along the nodes.</param>
    /// <param name="seconds">Since the last picture.</param>
    /// <returns>With each point where it is in nodes: 2.25 is a quarter of the way from node 2 to node 3.</returns>
    public (Vector3D[] Line, double[] Node) Next(Vector3D[] nodes, bool[] edge, double[] s, double[] steel, Vector3D[] line, double[] at, double radius, double seconds)
    {
        double step = Step(radius);
        int count = (int)(steel[0] / step) + 1;
        if (step != _step) (_step, _count) = (step, 0);
        if (_places.Length < count) { Array.Resize(ref _places, count + 64); Array.Resize(ref _late, count + 64); }
        seconds = Math.Max(0, seconds); double keeps = Math.Exp(-Fades * seconds);
        bool elsewhere = false;
        for (int j = count - 1, piece = 0, bend = 0; j >= 0; j--)
        {
            double from = j * step;
            while (piece + 2 < nodes.Length && steel[piece + 1] >= from) piece++;
            double part = Math.Clamp((steel[piece] - from) / Math.Max(1e-9, steel[piece] - steel[piece + 1]), 0, 1), along = s[piece] + (s[piece + 1] - s[piece]) * part;
            while (bend + 2 < line.Length && at[bend + 1] <= along) bend++;
            var chain = nodes[piece] + (nodes[piece + 1] - nodes[piece]) * part;
            var off = Curve(line, bend, (along - at[bend]) / Math.Max(1e-9, at[bend + 1] - at[bend])) - chain;
            ref var p = ref _places[j];
            // The nodes beside it ride on the steel, so each stays at its place there. Others than in the last picture: one came or went here, and what the piece did beyond its movement is none. How many there are in all
            // does not say it, one can go and another come in the same tick. An edge and the ends do not count, the steel runs through them.
            double before = piece == 0 || edge[piece] ? -1 : steel[piece], behind = piece + 2 == nodes.Length || edge[piece + 1] ? -1 : steel[piece + 1];
            bool others = Math.Abs(before - p.Before) > .01 || Math.Abs(behind - p.Behind) > .01;
            var late = default(Vector3D);
            if (j < _count)
            {
                var went = chain - p.Chain; var stood = p.Off; var leap = went - p.Speed * seconds;
                if (others && leap.LengthSquared() > Moves * Moves) stood -= leap;
                else if (seconds > 1e-4) p.Speed = went / seconds;
                late = stood - off;
                elsewhere |= late.LengthSquared() > Elsewhere * Elsewhere;
                var pull = (p.Back + late * Fades) * seconds;
                (late, p.Back) = ((late + pull) * keeps, (p.Back - pull * Fades) * keeps);
            }
            else p.Speed = p.Back = default;
            (p.Chain, p.Off, _late[j], p.Before, p.Behind) = (chain, off + late, late, before, behind);
        }
        if (elsewhere)      // all of it, or the line would be torn where one place is late and the next is not
            for (int j = 0; j < count; j++) { ref var p = ref _places[j]; p.Off -= _late[j]; p.Speed = p.Back = _late[j] = default; }
        _count = count;

        var points = new Vector3D[line.Length]; var node = new double[line.Length];
        for (int i = 0, on = 0; i < line.Length; i++)
        {
            while (on + 2 < nodes.Length && s[on + 1] <= at[i]) on++;
            double part = Math.Clamp((at[i] - s[on]) / Math.Max(1e-9, s[on + 1] - s[on]), 0, 1);
            (points[i], node[i]) = (i > 0 && i + 1 < line.Length ? line[i] + Late(steel[on] + (steel[on + 1] - steel[on]) * part) : line[i], on + part);        // the ends are where winch and head are
        }
        return (points, node);
    }

    /// <summary>From one place on the steel to the next, m.</summary>
    public static double Step(double radius) => Math.Clamp(8 * radius, .08, .4);

    private static Vector3D Curve(Vector3D[] line, int i, double u) { var (a, b, slopeA, slopeB) = CableEnd.Piece(line, i); return CableEnd.Hermite(a, slopeA, b, slopeB, Math.Clamp(u, 0, 1)); }

    private Vector3D Late(double from)
    {
        double q = Math.Clamp(from / _step, 0, _count - 1); int j = Math.Min((int)q, Math.Max(0, _count - 2));
        return _count < 2 ? _late[0] : _late[j] + (_late[j + 1] - _late[j]) * (q - j);
    }
}
