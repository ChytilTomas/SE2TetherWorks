using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Two bodies the engine holds together at a pivot, free to turn about one axis (hinge, rotor), or to slide along it (piston). "B" may be a body that cannot move.
/// "Driven": a piston whose motor is on. It holds its way along the axis as well; that a cable may be stronger than the motor is left to the engine.
/// "Most": a hinge with its motor on, N·m. It turns A against B at "Speed", rad/s about the axis, as long as that takes no more; beyond it, it gives its most.
/// </summary>
public readonly record struct Joint(int A, int B, Vector3D Pivot, Vector3D Axis, bool Slides = false, bool Driven = false, double Speed = 0, double Most = 0);

/// <summary>
/// What joints do to the bodies that cables push. The engine holds them, not we: nothing of this reaches the game. But without it the solver takes a wheel on a hinge for a loose one,
/// which gives way under the cable by 2 T h²/m in every tick, and the engine then puts it back into the cable.
/// What it holds does not move there. A tiny speed that is left across it at the start of a tick is what the engine's last correction left behind, not a way the body goes. It counted as one: the arm
/// of a rotor over a cable was stopped against its own hinge, which pushed the arm harder, which left more of that speed, 2.3 times as much in every tick, up to 28 MN on a loose cable (test RotorLoose).
/// </summary>
internal sealed class Joints
{
    internal const int Rows = 6;
    internal readonly List<Joint> All = [];
    private (Vector3D Way, bool Turns)[] _rows = [];
    private double[] _start = [];
    private double _h;
    /// <summary>What the motor of a joint has given in this tick so far, N·m·s, and if it gives its most: 1 forwards, -1 backwards.</summary>
    internal double[] Gave = [];
    internal int[] Full = [];
    internal const int Motor = 5;
    internal double Limit(int j) => All[j].Most * _h;

    internal void Begin(ReadOnlySpan<BodyState> bodies, double h)
    {
        _h = h;
        if (Gave.Length < All.Count) { Gave = new double[All.Count]; Full = new int[All.Count]; }
        Again(null);
        int n = All.Count * Rows;
        if (_rows.Length < n) { _rows = new (Vector3D, bool)[n]; _start = new double[n]; }
        for (int j = 0; j < All.Count; j++)
        {
            var axis = All[j].Axis / All[j].Axis.Length();
            var side = axis.Cross(Math.Abs(axis.X) < .7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0));
            side /= side.Length();
            var up = axis.Cross(side);
            int r = j * Rows;
            // what is free is a row of nothing, and falls out by its length
            (_rows[r], _rows[r + 1], _rows[r + 2], _rows[r + 3], _rows[r + 4]) = ((All[j].Slides && !All[j].Driven ? default : axis, false), (side, false), (up, false), (side, true), (up, true));
            _rows[r + Motor] = (All[j].Slides || All[j].Most > 0 ? axis : default, true);
            for (int k = 0; k < Rows; k++) _start[r + k] = 0;
            if (All[j].Slides && All[j].Driven) _start[r] = Speed(bodies, j, 0);     // the way its motor goes
            if (All[j].Most > 0) _start[r + Motor] = All[j].Speed;
        }
    }

    /// <summary>
    /// The bodies as they go on their joints, for this tick's numbers only. An arm that is struck has up to 23 m/s across its own hinge left when the engine's step ends, and the hinge takes that away again. The solution never
    /// let it move there, but the first look for what the cable touches went by it: 40 cm of way that is none, the cable deep in shapes, up to 350 GN at a contact, an arm thrown and a slack cable broken (the sixth
    /// test in the game, 2026-12-29; test RotorStruck). Only that look goes by these numbers. Given to the whole tick they let a cable get into a turning arm (MoveMotor, RotorWinch). The motor has a limit, and is left to the solution.
    /// </summary>
    /// <returns>A copy for the first look; null if there are no joints.</returns>
    internal BodyState[]? Goes(ReadOnlySpan<BodyState> bodies)
    {
        if (All.Count == 0) return null;
        if (_goes.Length < bodies.Length) _goes = new BodyState[2 * bodies.Length];
        bodies.CopyTo(_goes);
        Settle(_goes.AsSpan(0, bodies.Length));
        return _goes;
    }
    private BodyState[] _goes = [];
    internal void Settle(Span<BodyState> bodies)
    {
        // joints that hang on each other by a body that can move are found together: one after the other they need thousands of rounds where a heavy part hangs on a light one
        Span<int> group = All.Count <= 64 ? stackalloc int[All.Count] : new int[All.Count];
        for (int j = 0; j < All.Count; j++) group[j] = j;
        for (bool more = true; more; )
        {
            more = false;
            for (int j = 0; j < All.Count; j++)
                for (int k = 0; k < j; k++)
                    if (group[j] != group[k] && (Meets(bodies, All[j].A, All[k]) || Meets(bodies, All[j].B, All[k]))) { group[j] = group[k] = Math.Min(group[j], group[k]); more = true; }
        }
        for (int g = 0; g < All.Count; g++)
        {
            _own.Clear();
            for (int j = 0; j < All.Count; j++) if (group[j] == g && All[j].A != All[j].B && (bodies[All[j].A].InvMass > 0 || bodies[All[j].B].InvMass > 0)) _own.Add(j);
            if (_own.Count > 0) Settle(bodies, _own);
        }
        static bool Meets(ReadOnlySpan<BodyState> bodies, int body, in Joint other) => bodies[body].InvMass > 0 && (other.A == body || other.B == body);
    }
    private readonly List<int> _own = [];
    private double[] _a = [], _gives = [];

    private void Settle(Span<BodyState> bodies, List<int> own)
    {
        const int per = Motor;
        int n = own.Count * per, w = n + 1;
        if (_a.Length < n * w) { _a = new double[n * w]; _gives = new double[n]; }
        var a = _a.AsSpan(0, n * w);
        var gives = _gives.AsSpan(0, n);
        for (int again = 0; again < 2; again++)      // the second time for what was rounded
        {
            for (int c = 0; c < n; c++)
            {
                // what a push of 1 along this row does to all of them
                var (joint, k) = (All[own[c / per]], c % per);
                BodyState one = bodies[joint.A], two = bodies[joint.B], x = one, y = two;
                Give(ref x, ref y, own[c / per], k, 1);
                (one.V, one.W, two.V, two.W) = (x.V - one.V, x.W - one.W, y.V - two.V, y.W - two.W);
                for (int r = 0; r < n; r++)
                {
                    var other = All[own[r / per]];
                    var (way, turns) = _rows[own[r / per] * Rows + r % per];
                    Vector3D goes = default;
                    if (other.A == joint.A) goes += turns ? one.W : one.VelocityAt(other.Pivot);
                    if (other.A == joint.B) goes += turns ? two.W : two.VelocityAt(other.Pivot);
                    if (other.B == joint.A) goes -= turns ? one.W : one.VelocityAt(other.Pivot);
                    if (other.B == joint.B) goes -= turns ? two.W : two.VelocityAt(other.Pivot);
                    a[r * w + c] = Vector3D.Dot(way, goes);
                }
            }
            for (int r = 0; r < n; r++) a[r * w + n] = -Off(bodies, own[r / per], r % per);
            Eliminate(a, gives);
            for (int r = 0; r < n; r++) Give(ref bodies[All[own[r / per]].A], ref bodies[All[own[r / per]].B], own[r / per], r % per, gives[r]);
        }
    }
    private void Give(ref BodyState a, ref BodyState b, int j, int k, double much)
    {
        if (much == 0) return;
        var (way, turns) = _rows[j * Rows + k];
        if (!turns) { a.Push(All[j].Pivot, way * much); b.Push(All[j].Pivot, way * -much); return; }
        if (a.InvMass > 0) a.W += a.SpinFrom(way * much);
        if (b.InvMass > 0) b.W -= b.SpinFrom(way * much);
    }
    /// <summary>A small symmetric system, each row with its right side at its end. A row that nothing can move (a free way, a body that cannot turn) gives nothing.</summary>
    private static void Eliminate(Span<double> a, Span<double> x)
    {
        int n = x.Length, w = n + 1;
        Span<double> size = n <= 128 ? stackalloc double[n] : new double[n];
        for (int k = 0; k < n; k++) size[k] = a[k * w + k];
        for (int k = 0; k < n; k++)
        {
            if (!(a[k * w + k] > 1e-10 * size[k])) { size[k] = 0; continue; }
            for (int r = k + 1; r < n; r++)
            {
                double f = a[r * w + k] / a[k * w + k];
                if (f != 0) for (int c = k; c <= n; c++) a[r * w + c] -= f * a[k * w + c];
            }
        }
        for (int k = n - 1; k >= 0; k--)
        {
            if (size[k] <= 0) { x[k] = 0; continue; }
            double v = a[k * w + n];
            for (int c = k + 1; c < n; c++) v -= a[k * w + c] * x[c];
            x[k] = v / a[k * w + k];
        }
    }

    /// <summary>These bodies are as they were at the start of the tick; null: all.</summary>
    internal void Again(List<int>? own)
    {
        for (int j = 0; j < All.Count; j++) if (own == null || own.Contains(All[j].A) || own.Contains(All[j].B)) (Gave[j], Full[j]) = (0, 0);
    }

    private double Speed(ReadOnlySpan<BodyState> bodies, int j, int k)
    {
        var joint = All[j];
        var (way, turns) = _rows[j * Rows + k];
        ref readonly var a = ref bodies[joint.A]; ref readonly var b = ref bodies[joint.B];
        return Vector3D.Dot(way, turns ? a.W - b.W : a.VelocityAt(joint.Pivot) - b.VelocityAt(joint.Pivot));
    }
    /// <summary>How far this row is from what the joint keeps it at.</summary>
    internal double Off(ReadOnlySpan<BodyState> bodies, int j, int k) => Speed(bodies, j, k) - _start[j * Rows + k];

    /// <summary>What the row says of one of its bodies, in the numbers <see cref="Agreement"/> looks for.</summary>
    internal void Way(in BodyState body, int j, int k, bool second, Span<double> into)
    {
        var (way, turns) = _rows[j * Rows + k];
        if (second) way = -way;
        double l = turns ? 0 : Math.Sqrt(body.InvMass);
        var turn = turns ? way : (All[j].Pivot - body.Com).Cross(way);
        (into[0], into[1], into[2]) = (way.X * l, way.Y * l, way.Z * l);
        (into[3], into[4], into[5]) = (Vector3D.Dot(body.I1, turn), Vector3D.Dot(body.I2, turn), Vector3D.Dot(body.I3, turn));
    }
}
