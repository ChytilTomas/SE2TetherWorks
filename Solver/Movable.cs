using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Contacts with bodies that can move. A contact with something that stands still knows how fast the surface moves. Here that is unknown, and part of the solution: the body's speed and spin
/// stand behind those of the nodes in every list of speeds (<see cref="Chain"/>, Borders.cs), and a contact goes by the speed of the cable against the body.
///
/// It gets what it gives at the same place, a point of the cable's middle line: at the surface, a radius away, the two would be a pair of forces that turns something, and nothing would take that up.
///
/// A body that turns is somewhere else at the end of the tick, and its surfaces look another way. What counts is where they are then: at 6 rad/s the rim of a bar of 40 m is 0.1 m off its
/// tangent after one tick.
/// </summary>
internal sealed partial class CableTouch
{
    private struct Mover
    {
        public int Obstacle, Body;
        /// <summary>As the tick began, before any cable pulled at it.</summary>
        public Vector3D Before;
        /// <summary>The part of its fall that cables carry in this tick, 0..1, and what it therefore still moves besides its speed, m/s.</summary>
        public double Carried;
        public Vector3D Falls;
        /// <summary>How much faster it goes and turns than the solver took it to a tick ago, m/s and rad/s: thrust, gyros, blows, the engine's limits, all that only the engine knows.</summary>
        public Vector3D Unseen, UnseenTurn;
        // about the speeds looked at last
        public Vector3D Com;
        public Matrix3 Arc;
        public double Reach;
        /// <summary>No joint holds it: what lies under it can lift it.</summary>
        public bool Free;
    }
    private Mover[] _movers = new Mover[4];
    private int[] _moverOf = [];            // of each obstacle; -1: it stands still, or goes its way whatever the cable does
    private Obstacle[] _then = [];          // each obstacle where it is at the end of the tick
    private readonly List<(IShapes Shapes, double Carried, Vector3D V, Vector3D W)> _carried = [];
    private Vector3D _moreA, _moreB;        // what the two fixings move besides their speed, turning included
    private int _bodyA, _bodyB;

    /// <summary>How many of the bodies near it can move.</summary>
    internal int Slots { get; private set; }
    internal int SlotBody(int slot) => _movers[slot].Body;

    /// <summary>Once per tick, before any cable has pulled at anything.</summary>
    internal void Arrange(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        (Slots, _bodyA, _bodyB) = (0, t.BodyA, t.BodyB);
        Reactions.Clear();
        if (_moverOf.Length < Obstacles.Count) { _moverOf = new int[2 * Obstacles.Count]; _then = new Obstacle[2 * Obstacles.Count]; }
        for (int k = 0; k < Obstacles.Count; k++)
        {
            var o = Obstacles[k];
            _moverOf[k] = -1;
            if (bodies[o.Body].InvMass <= 0) continue;
            if (Slots == _movers.Length) Array.Resize(ref _movers, 2 * Slots);
            double carried = 0; Vector3D unseen = default, turn = default;
            foreach (var (shapes, was, v, w) in _carried) if (ReferenceEquals(shapes, o.Shapes)) (carried, unseen, turn) = (was, bodies[o.Body].V - v, bodies[o.Body].W - w);
            _moverOf[k] = Slots;
            _movers[Slots++] = new() { Obstacle = k, Body = o.Body, Before = bodies[o.Body].V, Carried = carried, Unseen = unseen, UnseenTurn = turn, Free = !Joined?.All.Exists(j => j.A == o.Body || j.B == o.Body) ?? true, Falls = o.Gains * Math.Min(carried, o.Share) };
        }
    }

    internal static bool Known(in Obstacle o, ReadOnlySpan<BodyState> bodies) =>
        (uint)o.Body < (uint)bodies.Length && bodies[o.Body].Valid && BodyState.Ok(o.Origin) && BodyState.Ok(o.X) && BodyState.Ok(o.Y) && BodyState.Ok(o.Z) && BodyState.Ok(o.Gains) && double.IsFinite(o.Share);

    /// <summary>Turning by this much, rad about the axis.</summary>
    private static Matrix3 Turning(in Vector3D by)
    {
        double angle = by.Length();
        if (angle < 1e-12) return Matrix3.Diagonal(1) + Matrix3.Cross(by, 1);
        var n = by / angle;
        double c = Math.Cos(angle), half = Math.Sin(angle / 2);
        return Matrix3.Diagonal(c) + Matrix3.Along(n, 2 * half * half) + Matrix3.Cross(n, Math.Sin(angle));
    }
    /// <summary>
    /// What a point of a body that turns like this does within the tick besides its speed at the start of it, m/s: times the arm.
    /// </summary>
    private Matrix3 Arc(in Vector3D spin) => spin == default ? default : (Turning(spin * _h) - Matrix3.Diagonal(1)) * (1 / _h) - Matrix3.Cross(spin, 1);

    /// <summary>Where everything is at the end of the tick, with these speeds.</summary>
    private void Later(Chain c, Vector3D[] speed, ReadOnlySpan<BodyState> bodies)
    {
        (_moreA, _moreB) = (FallsA, FallsB);
        for (int k = 0; k < Obstacles.Count; k++) _then[k] = Obstacles[k];
        if (Slots == 0) return;
        ref readonly var a = ref bodies[_bodyA]; ref readonly var b = ref bodies[_bodyB];
        _moreA += Arc(a.W) * (c.X[0] - a.Com);
        _moreB += Arc(b.W) * (c.X[c.Pieces] - b.Com);
        for (int s = 0; s < Slots; s++)
        {
            ref var m = ref _movers[s];
            ref var then = ref _then[m.Obstacle];
            Vector3D v = speed[_pieces + 1 + 2 * s], w = speed[_pieces + 2 + 2 * s];
            m.Com = bodies[m.Body].Com;
            m.Arc = Arc(w);
            var turned = Turning(w * _h);
            then.Origin = m.Com + (v + m.Falls) * _h + turned * (then.Origin - m.Com);
            (then.X, then.Y, then.Z) = (turned * then.X, turned * then.Y, turned * then.Z);
            m.Reach = 0;
            for (int i = 0; i <= c.Pieces; i++) m.Reach = Math.Max(m.Reach, (c.X[i] - m.Com).LengthSquared());
            m.Reach = Math.Sqrt(m.Reach);
        }
    }

    /// <summary>How fast this place on the cable moves; against the body, if that can move.</summary>
    private Vector3D At(in Contact c, Vector3D[] v)
    {
        var on = v[c.Piece] * (1 - c.U) + v[c.Piece + 1] * c.U;
        if (c.Slot < 0) return on;
        int s = _pieces + 1 + 2 * c.Slot;
        return on - v[s] - v[s + 1].Cross(c.Arm);
    }

    /// <summary>
    /// Bodies fall after the solver. One that stands on something does not, and only the engine knows. But what the cables carry of a body's weight in this tick would else move it up, so that much of
    /// its fall is certain. Never more than the part that is moved within the same tick.
    /// </summary>
    private bool Carry(ReadOnlySpan<BodyState> bodies)
    {
        bool moved = false;
        for (int s = 0; s < Slots; s++)
        {
            ref var m = ref _movers[s];
            var o = Obstacles[m.Obstacle];
            double fast = o.Gains.LengthSquared();
            if (fast <= 0) continue;
            double carried = Math.Clamp(-Vector3D.Dot(bodies[m.Body].V - m.Before, o.Gains) / fast, 0, 1);
            var more = o.Gains * Math.Min(carried, o.Share) - m.Falls;
            m.Carried = carried;
            if (more.LengthSquared() * _h * _h < Fine * Fine / 16) continue;
            m.Falls += more;
            for (int i = 0; i < _count; i++) if (_now[i].Slot == s) _now[i].Moves += more;
            _isClean = false;
            moved = true;
        }
        return moved;
    }

    /// <summary>
    /// The part of <see cref="Stop"/> for bodies that can move: the cable is stopped at the surface like something soft that hits it, and the body gets the opposite. "all": it stays where it is on the
    /// body, seen from there.
    /// </summary>
    private void Block(Chain c, in Contact f, Vector3D[] speed, Span<BodyState> bodies, double lacks, bool all)
    {
        var x = bodies[SlotBody(f.Slot)].Com + f.Arm;
        if (all)
        {
            for (int node = f.Piece; node <= f.Piece + 1; node++)
            {
                if (node == 0 || node == c.Pieces) continue;
                ref var body = ref bodies[SlotBody(f.Slot)];
                double mass = c.Mass(node);
                var gives = Chain.Mobility(body, c.X[node], c.X[node]) + Matrix3.Diagonal(1 / mass);
                var j = gives.Inverse() * (body.VelocityAt(c.X[node]) + f.Moves - speed[node]);
                speed[node] += j / mass;
                c.Hand(f.Slot, body, c.X[node], -j);
                body.Push(c.X[node], -j);
            }
            c.Follow(speed, bodies);
            return;
        }
        // what an impulse of one there does, all that hangs on it included: the fixing may be on the same body
        double Gives(Span<BodyState> all_, in Contact at, double much)
        {
            var before = At(at, speed);
            c.Hit(at.Piece, at.U, at.Slot, x, at.Normal * much, speed, all_);
            return Vector3D.Dot(At(at, speed) - before, at.Normal);
        }
        double one = Gives(bodies, f, 1e-3) / 1e-3;     // a grain, taken along
        if (one > 0) Gives(bodies, f, (lacks - one * 1e-3) / one);
    }

    /// <summary>What the bodies got, for the caller and for the next tick.</summary>
    internal void Tell(Vector3D[] given, ReadOnlySpan<BodyState> bodies)
    {
        _carried.Clear();
        for (int s = 0; s < Slots; s++)
        {
            ref readonly var m = ref _movers[s];
            _carried.Add((Obstacles[m.Obstacle].Shapes, m.Carried, bodies[m.Body].V + m.Falls, bodies[m.Body].W));
            if (given[2 * s] != default || given[2 * s + 1] != default) Reactions.Add(new() { Obstacle = m.Obstacle, At = bodies[m.Body].Com, Impulse = given[2 * s], Turn = given[2 * s + 1] });
        }
    }
}
