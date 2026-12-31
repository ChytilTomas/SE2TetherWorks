using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// Tells the game that steel runs along a cable whose line stands still. The game knows motion only from how a model is moved, and DLSS puts each picture over the ones before by it: strands that went into the winch at
/// 1 m/s were wiped away within a third of a second (recording of 2026-12-31, 18:57). So each stretch of the tube is a model of its own that is moved as its steel has moved, and its vertices are written back by as much:
/// it is drawn where it was, and the game knows the way. No game types but vectors.
/// </summary>
internal sealed class RopeSlide
{
    /// <summary>More than this from one picture to the next is no motion but another place, m.</summary>
    private const double Leaps = 1;
    /// <summary>Further than this it starts again: one picture without the motion, but the vertices stay exact, m.</summary>
    private const double Far = 500;
    private readonly Vector3D[] _by = new Vector3D[RopeMesh.Cuts.Length + 1];

    /// <summary>What the model of a stretch is moved by; its vertices are written back by the same.</summary>
    public Vector3 By(int stretch) => (Vector3)_by[stretch];

    /// <param name="was">The points in the picture before and <paramref name="wasSteel"/> the steel between each and the head; both like now in the frame of the cable.</param>
    public void Move(IReadOnlyList<RopeMesh.Stretch> stretches, ReadOnlySpan<Vector3D> was, ReadOnlySpan<double> wasSteel, ReadOnlySpan<Vector3D> now, ReadOnlySpan<double> steel)
    {
        for (int i = 0; i < stretches.Count && i < _by.Length; i++)
        {
            var step = At(now, steel, stretches[i].Steel) - At(was, wasSteel, stretches[i].Steel);
            if (step.LengthSquared() < Leaps * Leaps) _by[i] += step;
            if (_by[i].LengthSquared() > Far * Far) _by[i] = default;
        }
    }

    /// <summary>Where the steel is that has so much between it and the head; what is still on the drum, straight behind the outlet.</summary>
    internal static Vector3D At(ReadOnlySpan<Vector3D> points, ReadOnlySpan<double> steel, double at)
    {
        int last = points.Length - 1;
        if (at >= steel[0])
        {
            int k = 1; while (k < last && (points[k] - points[0]).LengthSquared() < 1e-4) k++;
            var way = points[0] - points[k]; double length = way.Length();
            return length < 1e-6 ? points[0] : points[0] + way * ((at - steel[0]) / length);
        }
        int low = 0, high = last;       // the steel gets less from the winch to the head
        while (high - low > 1) { int middle = (low + high) / 2; if (steel[middle] > at) low = middle; else high = middle; }
        double piece = steel[low] - steel[high];
        return piece < 1e-9 ? points[high] : points[high] + (points[low] - points[high]) * Math.Clamp((at - steel[high]) / piece, 0, 1);
    }
}
