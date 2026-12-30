using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Looks;

/// <summary>
/// The place and turn that a cable's model is moved with: it hangs on the head's end and its x axis points to the winch's end. The game (and DLSS with it) knows how a model moves only from this, not from
/// new vertices: with a cable that swings but keeps its shape, all of the movement is in here, and its vertices stay as they are.
/// </summary>
internal struct RopeFrame
{
    private static readonly Vector3 Axis = new(1, 0, 0);
    public Vector3D Origin; public Quaternion Turn; private bool _begun;

    /// <summary>Goes along with the cable, by the shortest way, so it does not spin about the cable.</summary>
    public void Follow(ReadOnlySpan<Vector3D> points)
    {
        Origin = points[^1];
        if (!_begun) (Turn, _begun) = (Quaternion.Identity, true);
        var chord = points[0] - Origin;
        double length = chord.Length();
        if (length < 1e-3)
            return;
        Vector3 to = (Vector3)(chord / length), from = Vector3.Transform(Axis, Turn);
        float along = Vector3.Dot(from, to);
        var half = Vector3.Cross(from, to);
        var step = along > -.99f ? new Quaternion(half.X, half.Y, half.Z, 1 + along) : new Quaternion(Vector3.Normalize(Vector3.CalculatePerpendicularVector(from)), 0);
        Turn = Quaternion.Normalize(Quaternion.Normalize(step) * Turn);
    }

    public readonly Vector3D Into(Vector3D at) => Vector3D.Transform(at - Origin, Quaternion.Conjugate(Turn));
    public readonly Vector3 Into(Vector3 way) => Vector3.Transform(way, Quaternion.Conjugate(Turn));
    public readonly Vector3D Out(Vector3D at) => Origin + Vector3D.Transform(at, Turn);
}
