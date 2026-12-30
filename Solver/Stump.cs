using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// What is left of a cable that broke, for a few seconds: one part on the winch, one on the head, each with a loose end. Both are cables like any other for
/// the solver, with the nodes, speeds and stretch they had. So the recoil is nothing but the stretch let loose: no impulse is made up, and none is lost.
/// The loose end is a small body of its own: half of the last piece.
/// </summary>
internal sealed class Stump
{
    /// <summary>The part on the winch: end A there, end B loose.</summary>
    public Tether? Near { get; private set; }
    /// <summary>The part with the head, or with what the cable was fixed to: end A loose, end B there. A winch without a drum, which no control reaches. Its magnet keeps hold without electricity, as ever.</summary>
    public Winch? Far { get; private set; }
    private readonly CableHead _near, _far;
    /// <summary>What the cable pulled with in the tick in which it broke, N.</summary>
    public double Pull { get; }
    /// <summary>Seconds since it broke.</summary>
    public double Age { get; private set; }

    /// <param name="cable">Broke in the tick that was just solved.</param>
    /// <param name="far">Makes the bearer of the far part from its cable.</param>
    internal Stump(Tether cable, double h, TetherSettings s, Func<Tether, Winch> far)
    {
        s = cable.Own ?? s;
        Pull = cable.Tension;
        var chain = cable.Chain!;
        var (first, second) = chain.Cut(cable.BrokeAt, h, s, cable.Struck?.FromB);
        Tether Part(Chain of) => new(cable.Id, of.Length) { Own = cable.Own, Chain = of, GravityA = cable.GravityA, GravityB = cable.GravityB };
        _near = new CableHead(first.HalfPiece(first.Pieces), first.X[first.Pieces], first.V[first.Pieces]);
        _far = new CableHead(second.HalfPiece(0), second.X[0], second.V[0]);
        Near = Part(first);
        Far = far(Part(second));
    }

    /// <summary>Before the solver: the loose ends become bodies. The caller sets the other two ends, on the winch and at the head.</summary>
    /// <param name="add">Puts a body on the solver's list and says its number.</param>
    public void Before(Func<BodyState, int> add, double h)
    {
        // their weight comes with the cable's, like that of the half pieces at the grids
        if (Near is { } near) { (near.BodyB, near.PointB) = (add(_near.Body(default, h)), _near.X); near.FallsB = default; }
        if (Far?.Cable is { } far) { (far.BodyA, far.PointA) = (add(_far.Body(default, h)), _far.X); far.FallsA = default; }
    }

    public void After(ReadOnlySpan<BodyState> bodies, double h)
    {
        Age += h;
        if (Near is { } near) { if (near.State == TetherState.Released) Near = null; else _near.Take(bodies[near.BodyB], h); }
        if (Far?.Cable is { } far) { if (far.State == TetherState.Released) Far = null; else _far.Take(bodies[far.BodyA], h); }
    }

    /// <summary>The loose ends that are still there: place, speed, mass. For the accounts of the bench.</summary>
    internal IEnumerable<(Vector3D X, Vector3D V, double Mass)> Ends
    {
        get
        {
            if (Near != null) yield return (_near.X, _near.V, _near.Mass);
            if (Far != null) yield return (_far.X, _far.V, _far.Mass);
        }
    }

    /// <summary>The grid it was fixed to is gone.</summary>
    public void DropNear() => Near = null;
    public void DropFar() => Far = null;
}
