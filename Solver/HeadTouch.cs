using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>A surface near the free head. Set by the caller: the body it belongs to, the point on it nearest to the head, the way out of it, and how much air is between.</summary>
internal struct Contact
{
    public int Body;
    public Vector3D Point, Normal;
    /// <summary>m; negative = the head is that deep inside.</summary>
    public double Gap;
    /// <summary>
    /// What the body still gets to move in this tick besides its speed, m/s: its own fall, which the engine adds after the solver. The head's fall is in its
    /// speed already. Without it a head under a falling grid was always one tick late and lay 17 mm deep in it. The caller knows it; nothing is estimated.
    /// </summary>
    public Vector3D Falls;

    // the solver's
    /// <summary>What the head gets from this surface in this tick, N·s. The surface gets the opposite.</summary>
    public Vector3D Impulse { get; internal set; }
    internal bool On, Left;             // touches; has let go once in this tick
    internal double Rub;                // impulse per sliding speed
    internal double TooMuch;            // with this much rubbing it seemed to pull
    internal double Pulled;             // so much, when that was last taken back, N·s; 0: never in this tick
    internal Vector3D Wanted;           // speed against the body at which they just touch, its fall included
}

/// <summary>
/// What acts on the free head besides its cable: surfaces that push it away and rub, and the magnet's pull. They are solved together with the cable, not
/// after it: a surface is a push and a resistance on the head, so for the cable a head that lies against something is just an end that gives way less.
///
/// A surface only pushes, and only as much as it takes for the head not to get into it within this tick; there is no bounce. Friction is never more than
/// its share of that push and always against the sliding. So a surface takes energy and gives none. The pull of the magnet is a force that is set before,
/// the same backwards on what it pulls at, along the line between the two. Both keep momentum and angular momentum exactly.
///
/// All surfaces it touches are solved in one go, for the impulses and not for the speed. A surface is some ten million times stiffer than the head is heavy:
/// from a speed that is off in its last digits it got thousands of N·s too much, and the next pass took that for motion the head had. And blocks of the same
/// loose grid move together: taken one by one, a head stuck between them never came to an end. Both threw cables off in the first test in the game.
/// </summary>
internal sealed class HeadTouch
{
    public const int Most = 6;
    /// <summary>A surface gives way by this little, N·s per m/s: at 5 MN a tenth of a millimetre per second.</summary>
    private const double Rigid = 1e9;
    /// <summary>
    /// A head that is already inside something is brought out gently: this share per tick, at most so fast (m/s). By its place, not by its speed: a surface
    /// only stops it. In a gap too narrow for the head, surfaces that each gave it a little speed contradicted each other and shot it out at 20 m/s.
    /// </summary>
    private const double Recovers = 0.2, RecoverSpeed = 0.5;
    private const int MostFlips = 10, MostRubs = 10;

    public readonly Contact[] Contacts = new Contact[Most];
    public int Count;
    /// <summary>It lies on something, or as good as.</summary>
    internal bool Near { get { for (int i = 0; i < Count; i++) if (Contacts[i].Gap < .02) return true; return false; } }
    public double Friction = 0.5;
    /// <summary>The magnet's pull on the head in this tick, N·s, and where the same acts backwards: a point on the line of the pull.</summary>
    public Vector3D Pull, PulledPoint;
    public int PulledBody = -1;

    /// <summary>How the head gives way to the cable.</summary>
    internal Matrix3 Give;
    private int _head, _flips, _rubs;
    private double _mass;

    // One row for every direction in which a surface acts now: against its normal, and the two along it if it rubs.
    private int _rows;
    private readonly int[] _of = new int[3 * Most];
    private readonly Vector3D[] _way = new Vector3D[3 * Most];
    private readonly double[] _soft = new double[3 * Most], _x = new double[3 * Most], _root = new double[9 * Most * Most];

    /// <summary>
    /// Where head and surfaces push each other: at the head's centre, both. The push against a surface goes through it anyway. What rubs would act on the grid
    /// at the surface, a head's radius away, and turn it; but the head is a point that cannot turn, and nothing would take that turning up: a ship that wound
    /// its own head in against its own hull began to spin.
    /// </summary>
    public Vector3D At { get; private set; }
    /// <summary>So far the head is to be moved out of what it is inside of, besides its motion in this tick, m.</summary>
    public Vector3D Out { get; private set; }

    public void Clear() { Count = 0; Pull = Out = default; PulledBody = -1; }

    /// <summary>Everything on the head that is not the cable, N·s.</summary>
    public Vector3D Sum { get { var sum = Pull; for (int i = 0; i < Count; i++) sum += Contacts[i].Impulse; return sum; } }
    /// <summary>A surface pushes at something that gives way, and that may hang on another cable.</summary>
    internal bool Shared { get; private set; }
    public bool Touching { get { for (int i = 0; i < Count; i++) if (Contacts[i].On) return true; return false; } }
    public bool Valid => BodyState.Ok(Sum);

    /// <summary>All as it was solved before, for a head that lies still (<see cref="Rest"/>).</summary>
    internal void Again(ReadOnlySpan<Contact> was, in Vector3D at)
    {
        (At, Out) = (at, default);
        for (int i = 0; i < Count; i++) (Contacts[i].Impulse, Contacts[i].On) = (was[i].Impulse, was[i].On);
    }

    internal bool Known(ReadOnlySpan<BodyState> bodies)
    {
        var sum = Pull;
        if (PulledBody >= 0) { sum += PulledPoint; if (PulledBody >= bodies.Length || !bodies[PulledBody].Valid) return false; }
        for (int i = 0; i < Count; i++)
        {
            ref var c = ref Contacts[i];
            if ((uint)c.Body >= (uint)bodies.Length || !bodies[c.Body].Valid) return false;
            sum += c.Point + c.Normal * c.Gap + c.Falls;
        }
        return BodyState.Ok(sum);
    }

    internal void Begin(Span<BodyState> bodies, int head, double h)
    {
        (_head, _mass, _flips, _rubs, At) = (head, 1 / bodies[head].InvMass, 0, 0, bodies[head].Com);
        if (PulledBody >= 0)
        {
            bodies[head].Push(bodies[head].Com, Pull);
            bodies[PulledBody].Push(PulledPoint, -Pull);
        }
        for (int i = 0; i < Count; i++)
        {
            ref var c = ref Contacts[i];
            ref var body = ref bodies[c.Body];
            c.Impulse = default;
            c.Wanted = c.Falls - c.Normal * (Math.Max(c.Gap, 0) / h);
            c.On = Math.Abs(c.Gap) < 1e-4 || Vector3D.Dot(bodies[head].V - body.VelocityAt(At) - c.Wanted, c.Normal) < 0;
            (c.Rub, c.TooMuch, c.Left, c.Pulled) = (Rigid, 2 * Rigid, false, 0);
        }
        Firm(bodies);
        var way = Vector3D.Zero;
        for (int round = 0; round < 4; round++)
            for (int i = 0; i < Count; i++)
                way += Contacts[i].Normal * Math.Max(0, -Contacts[i].Gap * Recovers - Vector3D.Dot(way, Contacts[i].Normal));
        double far = way.Length();
        Out = far > RecoverSpeed * h ? way * (RecoverSpeed * h / far) : way;
    }

    /// <summary>
    /// What each row gives way to an impulse in each other: the head, the surface's own softness, and the body if both belong to the same. Taken apart once
    /// (Cholesky); it stays exact however different the rows are. What the surfaces cannot agree on among themselves is a stress between them and moves nothing.
    /// </summary>
    private void Firm(ReadOnlySpan<BodyState> bodies)
    {
        _rows = 0;
        Shared = false;
        for (int i = 0; i < Count; i++)
        {
            ref var c = ref Contacts[i];
            if (!c.On) continue;
            Shared |= bodies[c.Body].InvMass > 0;
            Row(i, c.Normal, 1 / Rigid);
            if (c.Rub <= 0) continue;
            var side = Vector3D.Normalize(c.Normal.Cross(Math.Abs(c.Normal.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)));
            Row(i, side, 1 / c.Rub);
            Row(i, c.Normal.Cross(side), 1 / c.Rub);
        }
        int n = _rows;
        var a = _root;
        for (int r = 0; r < n; r++)
        {
            ref readonly var c = ref Contacts[_of[r]];
            ref readonly var body = ref bodies[c.Body];
            Vector3D moves = _way[r] * body.InvMass, turns = body.InvMass > 0 ? body.SpinFrom((At - body.Com).Cross(_way[r])) : default;
            for (int q = 0; q <= r; q++)
            {
                ref readonly var other = ref Contacts[_of[q]];
                double both = Vector3D.Dot(_way[r], _way[q]) / _mass + (q == r ? _soft[r] : 0);
                if (other.Body == c.Body) both += Vector3D.Dot(moves + turns.Cross(At - body.Com), _way[q]);
                for (int k = 0; k < q; k++) both -= a[r * n + k] * a[q * n + k];
                a[r * n + q] = q == r ? 1 / Math.Sqrt(both) : both * a[q * n + q];
            }
        }
        // a pull of the cable, less what the surfaces put against it
        Vector3D Gives(Vector3D pull)
        {
            for (int r = 0; r < _rows; r++) _x[r] = -Vector3D.Dot(_way[r], pull) / _mass;
            Solve();
            for (int r = 0; r < _rows; r++) pull += _way[r] * _x[r];
            return pull / _mass;
        }
        Give = Matrix3.Columns(Gives(new(1, 0, 0)), Gives(new(0, 1, 0)), Gives(new(0, 0, 1)));
    }

    private void Row(int contact, Vector3D way, double soft) => (_of[_rows], _way[_rows], _soft[_rows++]) = (contact, way, soft);

    private void Solve()
    {
        int n = _rows;
        var a = _root;
        for (int r = 0; r < n; r++) { double x = _x[r]; for (int k = 0; k < r; k++) x -= a[r * n + k] * _x[k]; _x[r] = x * a[r * n + r]; }
        for (int r = n - 1; r >= 0; r--) { double x = _x[r]; for (int k = r + 1; k < n; k++) x -= a[k * n + r] * _x[k]; _x[r] = x * a[r * n + r]; }
    }

    /// <summary>
    /// What the surfaces have to change if the head's momentum became this much more: the rows' impulses, in _x. "now" is the head's speed as it stands.
    /// It starts from what they do already, and so also corrects what an earlier pass left over.
    /// </summary>
    private void Answer(ReadOnlySpan<BodyState> bodies, Vector3D more)
    {
        var now = bodies[_head].V + more / _mass;
        // surfaces that act no longer give back what they did
        for (int i = 0; i < Count; i++) now -= Dropped(i) / _mass;
        for (int r = 0; r < _rows; r++)
        {
            ref readonly var c = ref Contacts[_of[r]];
            ref readonly var body = ref bodies[c.Body];
            var at = body.VelocityAt(At);
            for (int i = 0; i < Count && body.InvMass > 0; i++)
                if (Contacts[i].Body == c.Body && Dropped(i) is var back && back != default)
                    at += back * body.InvMass + body.SpinFrom((At - body.Com).Cross(back)).Cross(At - body.Com);
            _x[r] = Vector3D.Dot(c.Wanted + at - now, _way[r]) - _soft[r] * Vector3D.Dot(c.Impulse, _way[r]);
        }
        Solve();
    }

    /// <summary>The part of a surface's impulse that has no row any more: all of it if it let go, what it rubbed if it slides freely now.</summary>
    private Vector3D Dropped(int i)
    {
        ref readonly var c = ref Contacts[i];
        return !c.On ? c.Impulse : c.Rub <= 0 ? Across(c.Impulse, c.Normal) : default;
    }

    /// <summary>The head's speed without the cable's pull, which was "cable" so far: what is left for <see cref="Chain"/> to work with.</summary>
    internal Vector3D Alone(ReadOnlySpan<BodyState> bodies, Vector3D cable)
    {
        Answer(bodies, -cable);
        var sum = -cable;
        for (int i = 0; i < Count; i++) sum -= Dropped(i);
        for (int r = 0; r < _rows; r++) sum += _way[r] * _x[r];
        return bodies[_head].V + sum / _mass;
    }

    /// <summary>The cable now pulls so much more: the head and all surfaces follow. Returns by how much a surface changed its mind.</summary>
    internal double Take(Span<BodyState> bodies, Vector3D more)
    {
        Answer(bodies, more);
        double change = 0;
        int r = 0;
        for (int i = 0; i < Count; i++)
        {
            ref var c = ref Contacts[i];
            var by = -Dropped(i);
            for (; r < _rows && _of[r] == i; r++) by += _way[r] * _x[r];
            if (by == default) continue;
            c.Impulse = c.On ? c.Impulse + by : default;
            bodies[c.Body].Push(At, -by);
            more += by;
            change = Math.Max(change, by.Length());
        }
        bodies[_head].V += more / _mass;
        return change;
    }

    // ---- the same for a cable that is solved in one go with the bodies it touches (Chain.OpenPorts): the head is taken out, and here its surfaces

    private readonly int[] _port = new int[3 * Most];
    private readonly double[] _foldRoot = new double[9 * Most * Most], _answer = new double[3 * Most];
    private double[] _folded = [];

    /// <summary>
    /// With "give" the head gives way to an impulse, the cable's resistance included; "tied": what the cable does to the head for the speed of each port. Adds what the surfaces answer to "s", the
    /// relation of all ports.
    /// </summary>
    internal void Fold(in Matrix3 give, Matrix3[] tied, int ports, Func<int, int> portOf, double[] s)
    {
        int n = _rows, m = 3 * ports;
        if (_folded.Length < n * m) _folded = new double[n * m];
        for (int r = 0; r < n; r++)
        {
            _port[r] = portOf(_of[r]);
            var moved = give * _way[r];
            for (int q = 0; q <= r; q++) _foldRoot[r * n + q] = Vector3D.Dot(moved, _way[q]) + (q == r ? _soft[r] : 0);
            for (int i = 0; i < ports; i++)
            {
                var f = Matrix3.TurnedTimes(tied[i], moved) * -1;
                if (i == _port[r]) f += _way[r];
                (_folded[r * m + 3 * i], _folded[r * m + 3 * i + 1], _folded[r * m + 3 * i + 2]) = (f.X, f.Y, f.Z);
            }
        }
        for (int r = 0; r < n; r++)
            for (int q = 0; q <= r; q++)
            {
                double both = _foldRoot[r * n + q];
                for (int k = 0; k < q; k++) both -= _foldRoot[r * n + k] * _foldRoot[q * n + k];
                _foldRoot[r * n + q] = q == r ? 1 / Math.Sqrt(both) : both * _foldRoot[q * n + q];
            }
        for (int c = 0; c < m; c++)
            for (int r = 0; r < n; r++)
            {
                double x = _folded[r * m + c];
                for (int k = 0; k < r; k++) x -= _foldRoot[r * n + k] * _folded[k * m + c];
                _folded[r * m + c] = x * _foldRoot[r * n + r];
            }
        for (int i = 0; i < m; i++) for (int j = 0; j < m; j++) for (int r = 0; r < n; r++) s[i * m + j] += _folded[r * m + i] * _folded[r * m + j];
    }

    /// <summary>What the surfaces give the head that would go on at "free" without them; the opposite is added to their ports.</summary>
    internal Vector3D Ask(in Vector3D free, Span<Chain.Port> ports, int first)
    {
        int n = _rows;
        var a = _foldRoot;
        for (int r = 0; r < n; r++)
        {
            double x = Vector3D.Dot(Contacts[_of[r]].Wanted + ports[_port[r]].V - free, _way[r]);
            for (int k = 0; k < r; k++) x -= a[r * n + k] * _answer[k];
            _answer[r] = x * a[r * n + r];
        }
        Vector3D sum = default;
        for (int r = n - 1; r >= 0; r--)
        {
            double x = _answer[r];
            for (int k = r + 1; k < n; k++) x -= a[k * n + r] * _answer[k];
            _answer[r] = x * a[r * n + r];
            sum += _way[r] * _answer[r];
            ports[_port[r]].J -= _way[r] * _answer[r];
        }
        return sum;
    }

    /// <summary>It is so.</summary>
    internal void Told()
    {
        for (int i = 0; i < Count; i++) Contacts[i].Impulse = default;
        for (int r = 0; r < _rows; r++) Contacts[_of[r]].Impulse += _way[r] * _answer[r];
    }

    private static Vector3D Across(Vector3D v, Vector3D n) => v - n * Vector3D.Dot(v, n);

    /// <summary>
    /// True if a surface was taken for touching and pulls, or the other way round, or if it rubs too much or too little: solve again.
    /// "settled": the pieces of the cable are right for what the surfaces do now. Until then only a surface in the way counts: what a half-solved cable
    /// pulls says nothing about letting go, and surfaces that came and went with it let the head through a wall.
    ///
    /// A surface that rubs and seems to pull is not let go: it was taken to rub too much, and that is what is taken back first. Let go at once, two facets of
    /// terrain a few degrees apart went round in circles until the switches ran out, by chance with both let go, and the head sank in (13 mm in a tick).
    /// For the same reason a surface in the way always counts, however often it was switched before; only letting go is limited, so it still comes to an end.
    /// </summary>
    internal bool Settle(ReadOnlySpan<BodyState> bodies, bool settled)
    {
        bool changed = false;
        for (int i = 0; i < Count; i++)
        {
            ref var c = ref Contacts[i];
            var rel = bodies[_head].V - bodies[c.Body].VelocityAt(At);
            if (!c.On)
            {
                if (Vector3D.Dot(rel - c.Wanted, c.Normal) > -1e-9) continue;
                // It let go because sticking would have had to pull, and without it the head goes in: so it slides. Sticking again would go round in circles.
                (c.On, c.Rub) = (true, c.Left ? 0 : Rigid); changed = true;
                continue;
            }
            if (!settled) continue;
            double push = Vector3D.Dot(c.Impulse, c.Normal);
            if (push < 0)
            {
                if (c.Rub > 0)
                {
                    // If it pulls as before with a quarter of it, then rubbing is not why. It was quartered ten times all the same, each time a pass for the whole cable.
                    bool idle = c.Pulled < 0 && push < c.Pulled * .99;
                    c.Pulled = push;
                    (c.TooMuch, c.Rub) = !idle && _rubs < MostRubs && c.Rub < Rigid / 4 ? (c.Rub, c.Rub / 4) : (_rubs < MostRubs ? c.Rub : 0, 0);
                    changed = true;
                    continue;
                }
                if (_flips >= MostFlips) continue;
                (c.On, c.Left) = (false, true); _flips++; changed = true;
                continue;
            }
            double most = Friction * push, rubs = (c.Impulse - c.Normal * push).Length(), slides = Across(rel - c.Falls, c.Normal).Length();
            if (_rubs >= MostRubs || (c.Rub >= Rigid ? rubs <= most * 1.01 + 1e-6 : Math.Abs(rubs - most) <= 0.02 * most + 1e-6)) continue;
            double rub = Math.Min(c.Rub >= Rigid ? most * _mass / (rubs - most) : slides > 0 ? Math.Min(Rigid, most / slides) : Rigid, c.TooMuch / 2);
            if (Math.Abs(rub - c.Rub) <= 0.02 * rub) continue;
            c.Rub = rub;
            changed = true;
        }
        if (!changed) return false;
        _rubs++;
        Firm(bodies);
        return true;
    }
}
