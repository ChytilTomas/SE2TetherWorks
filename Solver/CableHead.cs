using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// The free end of a cable: a heavy head that belongs to the cable and to no grid. The cable is fixed to it with a swivel, so it is a point with mass.
///
/// While it hangs free it is a body like any other for the solver: <see cref="Body"/> goes into the list of bodies and its result comes back through
/// <see cref="Take"/>. Once it holds on to a grid, that grid's body takes its place at the end of the cable, with the head as a mass fixed to it
/// (<see cref="Ride"/>, <see cref="Rode"/>). Nothing in the solver changes for either.
///
/// Three things are kept apart, so that a head that can turn may come later: its motion, the way it faces, and what is drawn of it.
/// </summary>
internal sealed class CableHead(double mass, Vector3D at, Vector3D velocity)
{
    public double Mass { get; set; } = mass;
    public Vector3D X = at;
    /// <summary>Over the last tick.</summary>
    public Vector3D V = velocity;
    /// <summary>Where the magnet's face looks. Worked out, not simulated: it has no effect on any force, only on whether it may lock.</summary>
    public Vector3D Facing = Vector3D.Zero;

    private Vector3D _alone;

    /// <summary>The head before this tick is solved. "outside": everything else that acts on it, as an impulse, N·s.</summary>
    public BodyState Body(Vector3D gravity, double h, Vector3D outside = default) => new() { Com = X, V = V + gravity * h + outside / Mass, InvMass = 1 / Mass };

    /// <summary>After the solver: the head moves. "besides": out of what it is inside of, which is no motion (<see cref="HeadTouch.Out"/>).</summary>
    public void Take(in BodyState solved, double h, Vector3D besides = default) { V = solved.V; X += V * h + besides; }

    /// <summary>
    /// Before the solver, for a head that is fixed to a body at this point: from now on body and head move as one. The head comes with the speed it had and
    /// with its own fall, the body with whatever the game did to it since: thrust, gravity, a blow. What is between the two is evened out, without a bounce.
    /// </summary>
    public void Ride(ref BodyState body, Vector3D at, Vector3D gravity, double h)
    {
        X = at;
        _alone = V + gravity * h;
        body.Carry(at, _alone, Mass);
    }

    /// <summary>After the solver: what the body has to get at that point for having the head on it, N·s. What the solver found for the cable goes to the body besides.</summary>
    public Vector3D Rode(in BodyState solved, double h)
    {
        V = solved.VelocityAt(X);
        var onBody = (_alone - V) * Mass;
        X += V * h;
        return onBody;
    }

    /// <summary>Turns the face towards "to", at most by this angle.</summary>
    public void Face(Vector3D to, double most)
    {
        if (!(to.LengthSquared() > 1e-12)) return;
        to = Vector3D.Normalize(to);
        if (Facing == Vector3D.Zero) { Facing = to; return; }
        double cos = Math.Clamp(Vector3D.Dot(Facing, to), -1, 1), angle = Math.Acos(cos);
        if (angle <= most) { Facing = to; return; }
        var side = to - Facing * cos;
        if (side.LengthSquared() < 1e-12) side = Facing.Cross(Math.Abs(Facing.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0));       // right behind: any way round
        Facing = Vector3D.Normalize(Facing * Math.Cos(most) + Vector3D.Normalize(side) * Math.Sin(most));
    }
}
