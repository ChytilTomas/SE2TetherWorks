using System.Buffers;
using System.Diagnostics;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>A rigid body as the solver sees it: one grid, or several that the game moves as one. World space, SI units.</summary>
internal struct BodyState
{
    /// <summary>Centre of mass, its velocity, and the spin in rad/s.</summary>
    public Vector3D Com, V, W;
    /// <summary>0 = does not give way (static), but may still have a velocity.</summary>
    public double InvMass;
    /// <summary>Inverse inertia: its three main axes, each multiplied by the root of its value.</summary>
    public Vector3D I1, I2, I3;
    /// <summary>How fast it can turn at most, rad/s; 0: as fast as it likes. Engines take away what is more, and then it is not where its speed says.</summary>
    public double SpinMost;

    public readonly Vector3D VelocityAt(Vector3D point) => V + W.Cross(point - Com);
    public readonly Vector3D SpinFrom(Vector3D torque) => I1 * Vector3D.Dot(I1, torque) + I2 * Vector3D.Dot(I2, torque) + I3 * Vector3D.Dot(I3, torque);
    /// <summary>How much the point gives way along n to a unit impulse along n.</summary>
    public readonly double Mobility(Vector3D point, Vector3D n)
    {
        if (InvMass <= 0) return 0;
        var t = (point - Com).Cross(n);
        return InvMass + Vector3D.Dot(t, SpinFrom(t));
    }
    public void Push(Vector3D point, Vector3D impulse)
    {
        if (InvMass <= 0) return;
        V += impulse * InvMass;
        W += SpinFrom((point - Com).Cross(impulse));
    }
    /// <summary>An impulse at its centre, and a turning one.</summary>
    public void Turn(Vector3D impulse, Vector3D turn)
    {
        V += impulse * InvMass;
        W += SpinFrom(turn);
    }
    /// <summary>A mass is fixed to the body at this point, and brings its own speed: from now on both move as one. Momentum and angular momentum stay.</summary>
    public void Carry(Vector3D at, Vector3D v, double mass)
    {
        if (InvMass <= 0 || !(mass > 0)) return;
        double own = 1 / InvMass, all = own + mass, pair = own * mass / all;
        var r = at - Com;
        var easy = Matrix3.Along(I1, 1) + Matrix3.Along(I2, 1) + Matrix3.Along(I3, 1);      // inverse inertia
        var inertia = easy.Inverse() + Matrix3.Diagonal(pair * r.LengthSquared()) - Matrix3.Along(r, pair);
        var spin = easy.Inverse() * W + r.Cross(v - V) * pair;
        easy = inertia.Inverse();
        var w = easy * spin;
        // the same inverse inertia as three axes again: its triangular root
        double a = Math.Sqrt(easy.Xx), b = easy.Yx / a, c = easy.Zx / a, d = Math.Sqrt(easy.Yy - b * b), e = (easy.Zy - c * b) / d, f = Math.Sqrt(easy.Zz - c * c - e * e);
        var whole = new BodyState { Com = Com + r * (mass / all), V = (V * own + v * mass) / all, W = w, InvMass = 1 / all, SpinMost = SpinMost, I1 = new(a, b, c), I2 = new(0, d, e), I3 = new(0, 0, f) };
        if (whole.Valid) this = whole;      // else a body that cannot turn: too odd to carry anything
    }
    /// <summary>
    /// Would it turn faster than it can? "free": the same body before the cables, "before": what it was solved from last, held about an axis perhaps. The engine takes away what is too much, so it is the same as if something held it at its limit about this axis. That is what
    /// "before" becomes, and it has to be solved again. Without it a light plate that a heavy cable set spinning was 4 cm from where the cable was laid, in every tick, and got through it (test MoveHits).
    /// </summary>
    public readonly bool Overspins(in BodyState free, ref BodyState before)
    {
        if (SpinMost <= 0 || InvMass <= 0 || W.LengthSquared() < 1.002 * SpinMost * SpinMost) return false;
        var n = W / W.Length();
        // Always from the free body, about the new axis alone: held about two axes that are nearly one, it would have to turn like mad about the third.
        before = free;
        Vector3D u = new(Vector3D.Dot(before.I1, n), Vector3D.Dot(before.I2, n), Vector3D.Dot(before.I3, n));
        double eases = u.LengthSquared();
        if (!(eases > 1e-12 * (before.I1.LengthSquared() + before.I2.LengthSquared() + before.I3.LengthSquared()))) return false;     // cannot be turned about it
        var one = before.I1 * u.X + before.I2 * u.Y + before.I3 * u.Z;      // what a unit torque about n turns
        before.W += one * ((SpinMost - Vector3D.Dot(before.W, n)) / eases);
        one /= eases;
        before.I1 -= one * u.X; before.I2 -= one * u.Y; before.I3 -= one * u.Z;
        return true;
    }
    public readonly bool Valid => Ok(Com) && Ok(V) && Ok(W) && Ok(I1) && Ok(I2) && Ok(I3) && double.IsFinite(InvMass) && InvMass >= 0;
    internal static bool Ok(Vector3D v) => double.IsFinite(v.X + v.Y + v.Z);
}

internal enum TetherState { Slack, Taut, SameBody, Released }

/// <summary>
/// One cable between two points. The caller sets the ends every tick; the solver writes the readings.
/// With a mass per metre it is flexible (<see cref="Chain"/>); without, a straight line that weighs nothing.
///
/// An end does not have to be a grid: a <see cref="CableHead"/> that hangs free on the cable is one more body for the solver.
/// </summary>
internal sealed class Tether(int id, double restLength)
{
    public int Id => id;
    public double RestLength = restLength;
    /// <summary>How fast the length is being changed right now by <see cref="Drive"/>, m/s, positive = longer. The damping works against the rest only.</summary>
    public double LengthRate { get; internal set; }
    /// <summary>The pull was too strong for making it shorter, or nothing can give way. Stays until something else is asked.</summary>
    public bool Stalled { get; private set; }

    // set by the caller every tick: index of the body and the point in the world
    public int BodyA, BodyB;
    public Vector3D PointA, PointB;
    /// <summary>How the cable itself falls at both ends, m/s²; in between it is evenly mixed. The caller knows the game's gravity, the solver does not.</summary>
    public Vector3D GravityA, GravityB;

    /// <summary>
    /// What the grids at both ends still get to move in this tick besides their speed, m/s: their own fall, which the engine adds after the solver. The cable's
    /// own nodes have theirs already. Only the bending asks for it: a thick rope of a metre pushes sideways with hundreds of newtons per millimetre, and with its
    /// end 5 mm away from where it would be, it fed a swing. The caller knows it; nothing is estimated. Zero for a free head.
    /// </summary>
    public Vector3D FallsA, FallsB;

    /// <summary>What this cable is made of, if it differs from the settings given to the solver: stiffness, weight, strength, friction.</summary>
    public TetherSettings? Own { get; set; }
    /// <summary>
    /// The node at which it broke in this tick, 0 = it did not. The caller cuts it there (<see cref="Chain.Cut"/>), or lets it go. Within that tick it still
    /// carried its strength and no more.
    /// </summary>
    public int BrokeAt { get; internal set; }
    /// <summary>What it would have had to carry when it broke, as a share of its strength.</summary>
    public double BrokeWith { get; internal set; }
    /// <summary>Set by the caller before the tick: something goes through the cable there, and it breaks in this tick. Null again if it broke of its pull instead.</summary>
    public Struck? Struck { get; set; }
    private int _over;
    /// <summary>Clearly too much breaks it at once, a little too much only if it lasts: a last digit or a single odd tick does not.</summary>
    internal const double Clearly = 1.1;
    internal const int Lasts = 3;
    /// <summary>With this pull, found for this tick: does it break?</summary>
    internal bool Breaks(double load) => load >= Clearly || load > 1 && _over + 1 >= Lasts;
    internal void Judge(double load) => _over = load > 1 ? _over + 1 : 0;

    /// <summary>What the cable is wound on at end A. Null: its length changes as asked, whatever the pull (<see cref="Drive"/>).</summary>
    public Drum? Drum { get; set; }
    /// <summary>For a free head at end B: the surfaces around it and the magnet's pull. Only for a flexible cable.</summary>
    public HeadTouch? Touch { get; set; }
    /// <summary>What the cable itself may touch between its ends. Only for a flexible cable; null: it passes through everything.</summary>
    public CableTouch? Rub { get; set; }
    /// <summary>The wind where it is. Null: none has blown there yet.</summary>
    public Wind? Wind { get; set; }

    /// <summary>The cable's own shape. Null while it has none (straight cable, or not solved yet).</summary>
    public Chain? Chain { get; internal set; }

    // readings
    public TetherState State { get; internal set; } = TetherState.Slack;
    /// <summary>Why it let go.</summary>
    public string? Fault { get; internal set; }
    public double Distance { get; internal set; }
    /// <summary>Along the cable, positive = the ends move apart. Before this tick's impulse.</summary>
    public double RelativeSpeed { get; internal set; }
    /// <summary>The strongest pull anywhere in the cable, N.</summary>
    public double Tension { get; internal set; }
    /// <summary>The pull at each end, N. They differ by what the cable itself weighs, and by what it takes to move it.</summary>
    public double TensionA { get; internal set; }
    public double TensionB { get; internal set; }
    public double PeakTension { get; internal set; }
    /// <summary>What each end gets this tick, in N·s. Opposite to each other only if the cable has no mass.</summary>
    public Vector3D ImpulseOnA { get; internal set; }
    public Vector3D ImpulseOnB { get; internal set; }
    /// <summary>Friction at the two fixings, this tick: sideways on end A in N·s (end B the opposite), and what turns each grid, in N·m·s.</summary>
    public Vector3D SideOnA { get; internal set; }
    public Vector3D TurnOnA { get; internal set; }
    public Vector3D TurnOnB { get; internal set; }
    /// <summary>All the energy that friction, at the fixings and inside the cable, has taken out so far, J.</summary>
    public double FrictionLoss { get; internal set; }
    /// <summary>Sum of the impulses since the cable last became taut.</summary>
    public double TautImpulse { get; internal set; }
    public int Catches { get; internal set; }
    /// <summary>How sharply it is bent now; and for how long, s, any of it was bent more sharply than its make should be. "Overbent" also counts by how much: 1 for every second at half that radius. Readings only.</summary>
    public Curve Curve { get; internal set; } = new(double.PositiveInfinity, 0);
    public double OverbentS { get; internal set; }
    public double Overbent { get; internal set; }
    public double Slack => RestLength - Distance;

    /// <summary>
    /// Ticks in which the solver ran out of passes before every piece was right, and by how much at worst (as a length, and as a pull). Harmless as long as
    /// the length is off by next to nothing. Off by more than <see cref="GraveMissM"/> it is a fault, even for one tick: called harmless as well, 1.5 m of it went by in the game unseen (2026-12-28).
    /// </summary>
    public int Misses { get; private set; }
    /// <summary>So many of them were off by more than <see cref="GraveMissM"/>.</summary>
    public int GraveMisses { get; private set; }
    public double WorstMissM { get; private set; }
    public double WorstMissN { get; private set; }
    /// <summary>So many ticks in a row were off by more than <see cref="GraveMissM"/>.</summary>
    public int GraveInRow { get; private set; }
    /// <summary>Not harmless: the solver does not find its way back.</summary>
    public bool Unstable => GraveInRow >= 5;
    /// <summary>1 mm within one tick is a speed of 6 cm/s.</summary>
    public const double GraveMissM = 1e-3;
    internal void Count(double metres, double newtons)
    {
        GraveInRow = metres > GraveMissM ? GraveInRow + 1 : 0;
        if (metres > GraveMissM) GraveMisses++;
        if (metres <= 0) return;
        Misses++; WorstMissM = Math.Max(WorstMissM, metres); WorstMissN = Math.Max(WorstMissN, newtons);
    }

    /// <summary>It lies still, and its last solution is given out again (see <see cref="Solver.Rest"/>); null: it is solved. And for so many ticks it has been still.</summary>
    internal Rest? Rest;
    internal int Calm;

    // solver
    internal Vector3D N;
    internal double Mobility, Softness, Push, Pull, Lambda;

    public void Release(string why) { State = TetherState.Released; Fault = why; Tension = TensionA = TensionB = 0; ImpulseOnA = ImpulseOnB = SideOnA = TurnOnA = TurnOnB = Vector3D.Zero; Lambda = LengthRate = 0; }

    /// <summary>
    /// Makes the cable longer (+1), shorter (-1) or stops it (0). Call it once per physics tick, before the solver, also with 0: the speed changes
    /// evenly, so that starting, stopping and turning round are no blow, and it slows down in time before the shortest and the longest length.
    /// </summary>
    public void Drive(int direction, double h, TetherSettings s)
    {
        if (direction >= 0) Stalled = false;
        // both ends on grids that are docked together: nothing gives way, and no tension would show it
        else if (Tension >= s.MaxShortenTensionN || State == TetherState.SameBody && Distance >= RestLength) Stalled = true;
        if (Stalled) { LengthRate = 0; return; }        // at once: every further centimetre would pull harder
        double step = s.LengthAcceleration * h, rate = LengthRate + Math.Clamp(direction * s.LengthSpeed - LengthRate, -step, step);
        double room = Math.Max(0, rate > 0 ? s.MaxLengthM - RestLength : RestLength - s.MinLengthM);
        double most = Math.Min(Math.Sqrt(2 * s.LengthAcceleration * room), room / h);
        LengthRate = Math.Clamp(rate, -most, most);
        RestLength += LengthRate * h;
    }
}

/// <param name="Missed">Cables that ran out of passes in this tick, and how far the worst was off, m.</param>
/// <param name="Contacts">Places where cables push at something, and what it took to look for them, which is part of the whole time.</param>
/// <param name="AroundMicroseconds">What it took to ask the game what is near the cables; set by the caller, not part of the whole time.</param>
/// <param name="Unagreed">Cables on a common grid ran out of rounds: the last change was still this share of the largest impulse. 0 = they agreed.</param>
internal readonly record struct SolverStats(int Tethers, int Taut, int Iterations, double Microseconds, int Missed = 0, double MissedM = 0, double Unagreed = 0, double SurfaceMicroseconds = 0, int Contacts = 0, double ContactMicroseconds = 0, double AroundMicroseconds = 0);

/// <summary>
/// Cables that can only pull, solved once per physics tick for all of them together.
///
/// Each cable is a spring and damper, calculated for the END of the tick (implicit): it can take speed out but not put any in, however stiff
/// the cable or light the body. It uses how much both points really give way, mass, inertia and lever arm included. Cables that share a body
/// see each other's impulses; that is repeated until nothing changes.
///
/// The solver knows nothing of gravity, thrusters, contacts or joints, and does not guess: whatever they did shows in the next tick's speed and
/// distance. A hanging load gets the right tension; the cable is only softer by 1 + h(c + hk) / m, a few percent, much more only for a light part
/// that is held by a joint. (An estimate from past ticks was tried in Phase 1: it lags,
/// and with a light part on a joint in front of a heavy ship the lag feeds energy into the swing.)
///
/// A flexible cable (<see cref="Chain"/>) follows the same rules piece by piece, and has weight and inertia of its own.
///
/// Friction (see <see cref="Friction"/>) comes last, when the tension is known.
///
/// No game types, only the game's vectors. The bench in tests\HavokBench compiles this same file.
/// </summary>
internal static class TetherSolver
{
    /// <param name="speedLimit">The game's speed limit (m/s). The engine cuts off what is above it, so a pull that kicks a body harder would not arrive in full.</param>
    public static SolverStats Solve(Span<BodyState> bodies, IReadOnlyList<Tether> tethers, double h, TetherSettings settings, double speedLimit, Joints? joints = null)
    {
        if (!settings.CablesRest)
        {
            foreach (var t in tethers) (t.Rest, t.Calm) = (null, 0);
            return Awake(bodies, tethers, h, settings, speedLimit, joints);
        }
        long start = Stopwatch.GetTimestamp();
        BodyState[] before = ArrayPool<BodyState>.Shared.Rent(bodies.Length);
        bodies.CopyTo(before);
        var others = Rest.Sleep(tethers, bodies, h, joints);
        var all = others.Count > 0 || tethers.Count == 0 ? Awake(bodies, others, h, settings, speedLimit, joints) : default;
        if (others.Count > 0) Rest.After(others, tethers, before.AsSpan(0, bodies.Length), bodies, h, joints);
        ArrayPool<BodyState>.Shared.Return(before);
        if (others.Count < tethers.Count) foreach (var t in tethers) if (!others.Contains(t)) all = all with { Tethers = all.Tethers + 1, Contacts = all.Contacts + (t.Rub?.Count ?? 0) };
        return all with { Microseconds = Stopwatch.GetElapsedTime(start).TotalMicroseconds };
    }

    /// <summary>All but those that rest.</summary>
    private static SolverStats Awake(Span<BodyState> bodies, IReadOnlyList<Tether> tethers, double h, TetherSettings settings, double speedLimit, Joints? joints)
    {
        joints?.Begin(bodies, h);
        var goes = joints?.Goes(bodies);
        foreach (var t in tethers) if (t.Rub is { } rub) (rub.Goes, rub.Joined) = (goes, joints);
        long start = Stopwatch.GetTimestamp();
        var groups = tethers.Count > 1 ? Groups(bodies, tethers, joints) : null;
        if (groups is not { Count: > 1 }) return Together(bodies, tethers, h, settings, speedLimit, null, joints);
        var all = new SolverStats();
        foreach (var (group, own) in groups)
        {
            var s = Together(bodies, group, h, settings, speedLimit, own, joints);
            all = new(all.Tethers + s.Tethers, all.Taut + s.Taut, Math.Max(all.Iterations, s.Iterations), 0, all.Missed + s.Missed, Math.Max(all.MissedM, s.MissedM), Math.Max(all.Unagreed, s.Unagreed), 0, all.Contacts + s.Contacts, all.ContactMicroseconds + s.ContactMicroseconds);
        }
        return all with { Microseconds = Stopwatch.GetElapsedTime(start).TotalMicroseconds };
    }

    /// <summary>
    /// Cables that have nothing to do with each other: no body that can move is at an end, or touched, by two groups. Solved together, one cable that has to
    /// search for long made all others in the world search as long as it did.
    /// </summary>
    private static List<(List<Tether> Cables, List<int> Bodies)> Groups(ReadOnlySpan<BodyState> bodies, IReadOnlyList<Tether> tethers, Joints? joints)
    {
        var first = new Dictionary<int, int>();      // of each body the first cable
        var to = new int[tethers.Count];
        int Root(int i) { while (to[i] != i) i = to[i] = to[to[i]]; return i; }
        for (int i = 0; i < to.Length; i++) to[i] = i;
        for (int i = 0; i < to.Length; i++)
        {
            var t = tethers[i];
            Meets(bodies, t.BodyA); Meets(bodies, t.BodyB);
            if (t.Touch is { } head)
            {
                if (head.PulledBody >= 0) Meets(bodies, head.PulledBody);
                for (int k = 0; k < head.Count; k++) Meets(bodies, head.Contacts[k].Body);
            }
            if (t.Rub is { } rub) foreach (var o in rub.Obstacles) Meets(bodies, o.Body);
            void Meets(ReadOnlySpan<BodyState> all, int body)
            {
                if ((uint)body >= (uint)all.Length || all[body].InvMass <= 0 /* nothing pushes it */) return;
                if (first.TryGetValue(body, out int other)) to[Root(i)] = Root(other); else first[body] = i;
            }
        }
        for (bool more = joints != null; more; )
        {
            more = false;
            foreach (var j in joints!.All)
            {
                if (bodies[j.A].InvMass <= 0 || bodies[j.B].InvMass <= 0) continue;
                bool a = first.TryGetValue(j.A, out int one), b = first.TryGetValue(j.B, out int two);
                if (a && b) { if (Root(one) != Root(two)) { to[Root(one)] = Root(two); more = true; } }
                else if (a) { first[j.B] = one; more = true; }
                else if (b) { first[j.A] = two; more = true; }
            }
        }
        var groups = new List<(List<Tether> Cables, List<int> Bodies)>();
        var at = new Dictionary<int, int>();
        for (int i = 0; i < to.Length; i++)
        {
            if (!at.TryGetValue(Root(i), out int group)) { at[Root(i)] = group = groups.Count; groups.Add(([], [])); }
            groups[group].Cables.Add(tethers[i]);
        }
        foreach (var (body, cable) in first) groups[at[Root(cable)]].Bodies.Add(body);
        return groups;
    }

    /// <param name="own">The bodies that these cables can push; null: any.</param>
    private static SolverStats Together(Span<BodyState> bodies, IReadOnlyList<Tether> tethers, double h, TetherSettings settings, double speedLimit, List<int>? own, Joints? joints)
    {
        foreach (var t in tethers) if (t.Rub is { } rub) rub.Farthest = 2 * speedLimit * h;
        long start = Stopwatch.GetTimestamp();
        int rounds = 0;
        double unagreed = 0;
        // A cable that lets go changes what its neighbours carry: solve again without it, from the untouched bodies.
        foreach (var t in tethers)
            Shape(t, bodies, h, settings);
        int count = own?.Count ?? bodies.Length;
        BodyState[] untouched = ArrayPool<BodyState>.Shared.Rent(count), free = ArrayPool<BodyState>.Shared.Rent(count);
        if (own == null) bodies.CopyTo(untouched); else for (int i = 0; i < own.Count; i++) untouched[i] = bodies[own[i]];
        untouched.AsSpan(0, count).CopyTo(free);
        int held = 0;
        for (int attempt = 0; ; attempt++)
        {
            joints?.Again(own);
            foreach (var t in tethers)
                Prepare(t, bodies, h, settings);
            // The pieces of a flexible cable are taken as taut or slack, solved, and solved again where that was wrong.
            bool again;
            do
            {
                rounds += Iterate(bodies, tethers, h, settings, out unagreed, joints);
                again = false;
                foreach (var t in tethers)
                    if (t.Softness > 0 && t.Chain is { } chain)
                        again |= chain.Settle(t, bodies);
            }
            while (again);
            bool spins = false;
            if (held < 4)
                for (int i = 0; i < count; i++) spins |= bodies[own?[i] ?? i].Overspins(free[i], ref untouched[i]);
            if (spins) { held++; attempt--; }
            else if (!LetGo(bodies, tethers, h, settings, speedLimit, all: attempt > 2 * tethers.Count))
                break;
            if (own == null) untouched.AsSpan(0, bodies.Length).CopyTo(bodies); else for (int i = 0; i < own.Count; i++) bodies[own[i]] = untouched[i];
        }
        ArrayPool<BodyState>.Shared.Return(untouched);
        ArrayPool<BodyState>.Shared.Return(free);
        bool ran = false;
        foreach (var t in tethers) if (t.State != TetherState.Released && t.Softness > 0 && t.Chain is { OffM: > 0 } chain) { chain.StepBack(t, bodies); ran = true; }
        // Friction goes through the same equations again, and would bring back the solution that was no good. So there is none in such a tick: it only ever takes energy.
        if (ran) foreach (var t in tethers) { if (t.State != TetherState.Released && t.Softness > 0) t.Chain?.SeeEnds(t, bodies); }
        else foreach (var t in tethers)
            { if (t.Softness > 0) t.Chain?.Mark(); Friction(t, bodies, h, settings); }
        if (!ran && Flexible(tethers))
        {   // friction is one more impulse for the flexible cables: what they carry follows it. And it has to fit as well as before: taken as it came, it threw a slide from 5 to 60 m/s, with a hundred times the energy
            foreach (var t in tethers) if (t.Softness > 0 && t.State != TetherState.Released) t.Chain?.Rubbed(t, bodies);
            bool again;
            do
            {
                rounds += Iterate(bodies, tethers, h, settings, out double last, joints);
                unagreed = Math.Max(unagreed, last);
                again = false;
                foreach (var t in tethers)
                    if (t.Softness > 0 && t.State != TetherState.Released && t.Chain is { } chain)
                        again |= chain.Settle(t, bodies);
            }
            while (again);
            foreach (var t in tethers) if (t.State != TetherState.Released && t.Softness > 0 && t.Chain is { OffM: > 0 } chain) { chain.StepBack(t, bodies); ran = true; }
            if (ran) foreach (var t in tethers) if (t.State != TetherState.Released && t.Softness > 0) t.Chain?.SeeEnds(t, bodies);
        }
        int taut = 0, missed = 0, contacts = 0;
        double missedM = 0, looking = 0;
        foreach (var t in tethers)
        {
            if (t.State == TetherState.Released)
                continue;
            Finish(t, bodies, h, t.Own ?? settings);
            if (t.State == TetherState.Taut) taut++;
            if (t.Chain is not { } c) continue;
            t.Count(c.OffM, c.Off);
            if (t.Rub is { } rub) { contacts += rub.Count; looking += rub.Microseconds; }
            if (c.OffM > 0) { missed++; missedM = Math.Max(missedM, c.OffM); }
        }
        return new SolverStats(tethers.Count, taut, rounds, Stopwatch.GetElapsedTime(start).TotalMicroseconds, missed, missedM, unagreed, 0, contacts, looking);
    }

    private static bool Flexible(IReadOnlyList<Tether> tethers) { foreach (var t in tethers) if (t.Chain != null) return true; return false; }

    private static bool Known(Tether t, ReadOnlySpan<BodyState> bodies, double h) =>
        h > 0 && double.IsFinite(h) && bodies[t.BodyA].Valid && bodies[t.BodyB].Valid && BodyState.Ok(t.PointA) && BodyState.Ok(t.PointB) && BodyState.Ok(t.GravityA) && BodyState.Ok(t.GravityB) && BodyState.Ok(t.FallsA + t.FallsB)
        && double.IsFinite(t.RestLength) && t.RestLength > 0 && (t.Touch?.Known(bodies) ?? true) && Near(t, bodies);
    private static bool Near(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        if (t.Rub is { } rub) foreach (var o in rub.Obstacles) if (!CableTouch.Known(o, bodies)) return false;
        return true;
    }

    /// <summary>Lays a new flexible cable, and fits one that is there to its length. Once per tick, before anything is tried.</summary>
    internal static void Shape(Tether t, ReadOnlySpan<BodyState> bodies, double h, TetherSettings s)
    {
        if (t.State == TetherState.Released || (uint)t.BodyA >= (uint)bodies.Length || (uint)t.BodyB >= (uint)bodies.Length || !Known(t, bodies, h))
            return;     // Prepare says why
        t.Rub?.Arrange(t, bodies);
        s = t.Own ?? s;
        if (s.MassPerMetreKg <= 0) { t.Chain = null; return; }
        Vector3D va = bodies[t.BodyA].VelocityAt(t.PointA), vb = bodies[t.BodyB].VelocityAt(t.PointB);
        if (t.Chain == null)
        {
            t.Chain = new Chain();
            t.Chain.Lay(t.PointA, t.PointB, va, vb, t.RestLength, (t.GravityA + t.GravityB) / 2, h, s);
        }
        (t.Chain.X[0], t.Chain.X[t.Chain.Pieces], t.Chain.V[0], t.Chain.V[t.Chain.Pieces]) = (t.PointA, t.PointB, va, vb);
        t.Chain.Fit(t.RestLength, s.MassPerMetreKg, h, s, t.Rub, (t.GravityA + t.GravityB).Length() / 2);
    }

    private static void Prepare(Tether t, Span<BodyState> bodies, double h, TetherSettings s)
    {
        t.Lambda = 0;
        t.SideOnA = t.TurnOnA = t.TurnOnB = Vector3D.Zero;
        t.Softness = 0;     // 0 = takes no part
        if (t.State == TetherState.Released)
            return;
        s = t.Own ?? s;
        if ((uint)t.BodyA >= (uint)bodies.Length || (uint)t.BodyB >= (uint)bodies.Length) { t.Release("an end has no body"); return; }
        ref readonly var a = ref bodies[t.BodyA]; ref readonly var b = ref bodies[t.BodyB];
        if (!Known(t, bodies, h))
        {
            t.Release("invalid number from the game");
            return;
        }
        var d = t.PointB - t.PointA;
        t.Distance = d.Length();
        t.N = t.Distance > 1e-4 ? d / t.Distance : Vector3D.Zero;
        var v = b.VelocityAt(t.PointB) - a.VelocityAt(t.PointA);
        t.RelativeSpeed = Vector3D.Dot(v, t.N);
        if (t.Chain is { } chain)
        {
            t.Softness = 1;
            t.Touch?.Begin(bodies, t.BodyB, h);
            chain.Prepare(t, bodies, h, t.BodyA == t.BodyB ? 0 : a.Mobility(t.PointA, t.N) + b.Mobility(t.PointB, t.N), s);
            return;
        }
        if (t.BodyA == t.BodyB || t.Distance <= 1e-4) return;

        t.Mobility = a.Mobility(t.PointA, t.N) + b.Mobility(t.PointB, t.N);
        double k = s.StiffnessN / t.RestLength, c = t.Mobility > 0 ? 2 * s.DampingRatio * Math.Sqrt(k / t.Mobility) : 0;
        double stretch = t.Distance - t.RestLength;
        t.Softness = 1 / (h * (c + h * k));
        t.Push = (k * stretch - c * t.LengthRate) / (c + h * k);      // pull = (speed apart + Push) / (Mobility + Softness)
        t.Pull = -stretch / h;                          // taut at the end of the tick if the speed apart is above this
    }

    private static int Iterate(Span<BodyState> bodies, IReadOnlyList<Tether> tethers, double h, TetherSettings s, out double unagreed, Joints? joints)
    {
        int round = 0;
        unagreed = 0;
        bool pushes = false, stiff = false;
        foreach (var t in tethers) if (t.Softness > 0) { pushes |= t.Chain?.Pushes ?? false; stiff |= t.Chain == null; }
        bool all = pushes && !stiff && Agreement.Fits(tethers, bodies);
        while (round < s.MaxIterations)
        {
            round++;
            double change = 0, most = 0;
            if (all)
            {   // cables that push bodies they touch, and all these bodies: in one go
                Agreement.Find(tethers, 0, tethers.Count, bodies, out _, joints);
                break;
            }
            // forwards and backwards in turn, so that no cable is always the last to have its way
            for (int i = 0; i < tethers.Count; i++)
            {
                var t = tethers[(round & 1) == 1 ? i : tethers.Count - 1 - i];
                if (t.Softness <= 0)
                    continue;
                if (t.Chain is { } chain)
                {
                    change = Math.Max(change, pushes ? Agreement.Find(tethers, (round & 1) == 1 ? i : tethers.Count - 1 - i, 1, bodies, out double size, joints) : chain.Relax(t, bodies, out size));
                    most = Math.Max(most, size);
                    continue;
                }
                ref var a = ref bodies[t.BodyA]; ref var b = ref bodies[t.BodyB];
                double apart = Vector3D.Dot(b.VelocityAt(t.PointB) - a.VelocityAt(t.PointA), t.N) + t.Mobility * t.Lambda;     // as if this cable were not there
                double pull = apart > t.Pull ? Math.Max(0, (apart + t.Push) / (t.Mobility + t.Softness)) : 0;
                double more = pull - t.Lambda;
                if (more != 0)
                {
                    a.Push(t.PointA, t.N * more);
                    b.Push(t.PointB, t.N * -more);
                    t.Lambda = pull;
                }
                change = Math.Max(change, Math.Abs(more));
                most = Math.Max(most, pull);
            }
            unagreed = tethers.Count == 1 && tethers[0].Touch is not { Shared: true } || change <= s.Tolerance * most ? 0 : change / most;
            if (unagreed == 0)
                break;
        }
        return round;
    }

    /// <summary>True if a cable was released and the rest has to be solved again. Nothing of this attempt has reached the game yet.</summary>
    private static bool LetGo(ReadOnlySpan<BodyState> bodies, IReadOnlyList<Tether> tethers, double h, TetherSettings s, double speedLimit, bool all)
    {
        bool found = false;
        Tether? worst = null, lightest = null;
        string tooLight = "";
        double hardest = speedLimit / 2, most = 0;
        foreach (var t in tethers)
        {
            if (t.Softness <= 0 || t.State == TetherState.Released)
                continue;
            double atA = t.Lambda, atB = t.Lambda;
            if (t.Chain is { } chain)
            {
                if (!chain.Valid || t.Touch is { Valid: false }) t.Lambda = double.NaN;
                else (t.Lambda, atA, atB) = (chain.Highest * h, chain.ImpulseOnA.Length(), (chain.ImpulseOnB + (t.Touch?.Sum ?? default)).Length());
            }
            if (all || !double.IsFinite(t.Lambda) || !bodies[t.BodyA].Valid || !bodies[t.BodyB].Valid) { t.Release("the solver found no valid result"); found = true; }
            // Happens only with a light part on a joint, or held by something: a free light body gives way long before.
            else if (Math.Max(atA * bodies[t.BodyA].InvMass, atB * bodies[t.BodyB].InvMass) is var kick && kick > speedLimit / 2)
            {
                if (kick > hardest) (hardest, lightest, tooLight) = (kick, t, Why(bodies[t.BodyA].InvMass, bodies[t.BodyB].InvMass));
                string Why(double lightA, double lightB) => FormattableString.Invariant($"the part it is fixed to is too light ({1 / (atA * lightA > atB * lightB ? lightA : lightB):0} kg) for {(atA * lightA > atB * lightB ? atA : atB) / h / 1000:0} kN");
            }
            // what the solver may be off by never breaks anything
            else if ((t.Lambda / h - (t.Chain?.Off ?? 0)) / (t.Own ?? s).MaxTensionN is var load && load > most && (t.Chain == null ? load > 1 : t.Chain.BreaksAt == 0 && t.Breaks(load))) (worst, most) = (t, load);
        }
        // one at a time: without it the others may be strong enough, or not
        if (!found && lightest != null) { lightest.Release(tooLight); return true; }
        if (!found && worst is { Chain: { } breaking })
        {   // it still pulls in this tick, with its strength; the caller cuts it afterwards
            worst.BrokeWith = most;
            breaking.Break();
            return true;
        }
        if (!found && worst != null)
        {
            worst.Release(FormattableString.Invariant($"overload: {worst.Lambda / h / 1000:0} kN, limit {(worst.Own ?? s).MaxTensionN / 1000:0} kN"));
            found = true;
        }
        return found;
    }

    /// <summary>Friction is never more than this share of the damping that just stops a swing without overshoot. So it fades out with the tension.</summary>
    private const double MostFriction = 0.2;

    /// <summary>
    /// Friction where the cable is fixed: a loaded cable bends there when it swings against the grid, and it resists being twisted.
    ///
    /// Only turning of the cable against a grid, and of the two grids against each other about the cable, is slowed. What moves or turns as a whole
    /// is not touched: there is no friction then, in space or anywhere. This is no air drag, and needs no air.
    /// A grid gets the turning reaction of its own fixing; the cable, which has no mass here, passes its share on as two opposite sideways
    /// forces on its ends. So momentum and angular momentum stay what they were. Each step slows one relative speed and never turns it round: energy can only go out.
    /// </summary>
    private static void Friction(Tether t, Span<BodyState> bodies, double h, TetherSettings s)
    {
        if (t.State == TetherState.Released)
            return;
        s = t.Own ?? s;
        double cable = 0;
        if (t.Chain is { } chain)
        {
            t.FrictionLoss += chain.Friction(t, bodies, MostFriction, s);
            if (t.BodyA == t.BodyB) return;
            // a load on a flexible cable swings about the line between the two fixings: what pulls along that line at both of them
            t.Lambda = Math.Min(Vector3D.Dot(chain.ImpulseOnA, t.N), -Vector3D.Dot(chain.ImpulseOnB, t.N));
            cable = s.MassPerMetreKg * t.RestLength;
        }
        if (s.SwingHalfLifeS <= 0 || t.Lambda <= 0)
            return;
        // The width of a swing fades half as fast as friction alone would eat its speed: twice the rate gives the wanted half-life.
        double wanted = 2 * Math.Log(2) / s.SwingHalfLifeS, tension = t.Lambda / h, length = t.Distance;
        ref var a = ref bodies[t.BodyA]; ref var b = ref bodies[t.BodyB];
        var n = t.N;
        var e1 = Vector3D.Normalize(n.Cross(Math.Abs(n.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
        var e2 = n.Cross(e1);
        Vector3D armA = t.PointA - a.Com, armB = t.PointB - b.Com;
        double give = a.InvMass + b.InvMass;
        // the swinging mass hangs from its centre, not from the fixing
        // the cable swings along: a rod that turns about the point between the two that stays where it is
        double pivot = give > 0 ? a.InvMass / give : 0, rod = cable * length * length * (1.0 / 3 - pivot + pivot * pivot);
        double radius = give > 0 ? length + (a.InvMass * Math.Max(0, Vector3D.Dot(armA, n)) + b.InvMass * Math.Max(0, -Vector3D.Dot(armB, n))) / give : length;

        // The impulse against a relative speed of turning. "easy": 1 / inertia of the slow swing, "stiffness": how the tension drives it back per newton.
        // "mobility": how far the parts really give way within this tick. It is much more, because a load first turns under its fixing; the
        // implicit form keeps the impulse below the one that would stop the turning, whatever the numbers are.
        double Against(double speed, double easy, double stiffness, double mobility)
        {
            double q = h * Math.Min(wanted, 2 * MostFriction * Math.Sqrt(tension * stiffness)) / easy;
            double turn = -speed * q / (1 + q * mobility);
            t.FrictionLoss -= turn * (speed + turn * mobility / 2);
            return turn;
        }

        for (int i = 0; i < 4; i++)
        {
            var e = i < 2 ? e1 : e2;
            bool atA = (i & 1) == 0;
            ref var own = ref atA ? ref a : ref b;
            var side = e.Cross(n);      // the cable turns about e when B moves this way against A
            double swing = Vector3D.Dot(side, b.VelocityAt(t.PointB) - a.VelocityAt(t.PointA)) / length - Vector3D.Dot(e, own.W);
            Vector3D turnA = armA.Cross(side) / -length, turnB = armB.Cross(side) / length;
            if (atA) turnA -= e; else turnB -= e;
            double mobility = give / (length * length) + Vector3D.Dot(turnA, a.SpinFrom(turnA)) + Vector3D.Dot(turnB, b.SpinFrom(turnB));
            double spin = Vector3D.Dot(e, own.SpinFrom(e)), easy = give / (radius * radius) + spin;
            if (easy <= 0)
                continue;
            easy /= 1 + rod * easy;
            double turn = Against(swing, easy, give / radius + (atA ? armA : armB).Length() * spin, mobility);
            a.Push(t.PointA, side * (-turn / length));
            b.Push(t.PointB, side * (turn / length));
            own.W -= own.SpinFrom(e * turn);
            t.SideOnA -= side * (turn / length);
            if (atA) t.TurnOnA -= e * turn; else t.TurnOnB -= e * turn;
        }

        double ta = Vector3D.Dot(n, a.SpinFrom(n)), tb = Vector3D.Dot(n, b.SpinFrom(n));
        if (ta + tb > 0)
        {
            double turn = Against(Vector3D.Dot(n, b.W - a.W), ta + tb, armA.Length() * ta + armB.Length() * tb, ta + tb);
            a.W -= a.SpinFrom(n * turn);
            b.W += b.SpinFrom(n * turn);
            t.TurnOnA -= n * turn;
            t.TurnOnB += n * turn;
        }
    }

    private static void Finish(Tether t, Span<BodyState> bodies, double h, TetherSettings own)
    {
        double strength = own.MaxTensionN;
        bool wasTaut = t.State == TetherState.Taut, taut = t.Lambda > 0;
        if (t.Chain is { } chain)
        {
            t.Tension = chain.Highest;
            (t.TensionA, t.TensionB) = (chain.Tension[0], chain.Tension[chain.Pieces - 1]);
            t.ImpulseOnA = chain.ImpulseOnA;
            t.ImpulseOnB = chain.ImpulseOnB;
            if (t.BodyA == t.BodyB)
            {   // Both ends on what the game moves as one: what they pull at each other has no effect there and is not worth a rounding error of the engine.
                var inner = t.N * Math.Max(0, Math.Min(Vector3D.Dot(t.ImpulseOnA, t.N), -Vector3D.Dot(t.ImpulseOnB, t.N)));
                t.ImpulseOnA -= inner;
                t.ImpulseOnB += inner;
                t.TurnOnA -= chain.Twist();     // and no cable turns a body by pulling at itself (test AnchorOwn)
            }
            t.BrokeAt = chain.BreaksAt;
            if (t.BrokeAt > 0) t.Struck = null;
            else if (t.Struck is { } struck) (t.BrokeAt, t.BrokeWith) = (chain.NodeAt(struck.FromB), chain.Highest / strength);
            t.Judge(chain.Highest / strength);
            chain.Move(bodies);
            t.Curve = chain.Read(own.BendingNm2, own.DiameterM / 2, own.MinBendRadiusM);
            if (t.Curve.RadiusM < own.MinBendRadiusM) { t.OverbentS += h; t.Overbent += (own.MinBendRadiusM / t.Curve.RadiusM - 1) * h; }
            t.ImpulseOnA += chain.LateOnA;
            t.ImpulseOnB += chain.LateOnB;
            if (t.Drum is { } drum) { t.RestLength += chain.Slipped; t.LengthRate = drum.Rate; }
            // It sags whenever it weighs something. "Taut" says that it is stretched out and carries: then there is no length left to give.
            // Around something the distance says nothing; there it is taut if every part of it carries a good share of the pull.
            taut = taut && (t.Distance > t.RestLength * (wasTaut ? 0.99 : 0.995) || t.Rub is { Count: > 0 } && chain.Lowest > (wasTaut ? 0.25 : 0.35) * chain.Highest && chain.Lowest > (t.Own?.MassPerMetreKg ?? 0) * t.RestLength * t.GravityA.Length());
        }
        else
        {
            t.Tension = t.TensionA = t.TensionB = t.Lambda / h;
            t.ImpulseOnA = t.N * t.Lambda;
            t.ImpulseOnB = -t.ImpulseOnA;
        }
        t.PeakTension = Math.Max(t.PeakTension, t.Tension);
        if (t.BodyA == t.BodyB) { t.State = TetherState.SameBody; return; }
        t.State = taut ? TetherState.Taut : TetherState.Slack;
        if (t.State == TetherState.Taut)
        {
            if (!wasTaut) { t.Catches++; t.TautImpulse = 0; }
            t.TautImpulse += t.Lambda;
        }
    }
}
