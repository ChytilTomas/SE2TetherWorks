using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// What the cable touches and can push away. The two fixings are not eliminated with the nodes between them but kept as unknowns to the end; a body that is touched in the middle of
/// the cable is the same thing once more. It has two unknowns of three numbers each: its speed and its spin. Every contact ties them to the two nodes of its piece, and the
/// elimination carries that along to the other nodes as it does for end A. What is left says exactly what the whole cable does to every body for any speeds of all of them, however
/// many places touch; <see cref="Agreement"/> then finds the speeds.
/// </summary>
internal sealed partial class Chain
{
    /// <summary>Two for each body that can move and is near: 2k its speed, 2k + 1 its spin. Their speeds stand behind those of the nodes, in every list of speeds.</summary>
    private int _cols;
    private Matrix3[][] _z = [];           // how each node is tied to them, after the elimination; [0] and [n]: the two fixings
    private int[] _firstTied = [];         // the first inner node that is
    private Matrix3[] _wk = [], _kk = [], _zGive = [];
    private Vector3D[] _rk = [], _rkOwn = [], _slideK = [], _slideOn = [];
    /// <summary>What the bodies have got so far in this tick, N·s and N·m·s, and what belongs to the speeds looked at last.</summary>
    private Vector3D[] _qk = [], _atQ = [];

    private void BeginBorders()
    {
        int cols = 2 * (_rub?.Slots ?? 0), n = Pieces;
        Room(n + cols + 1);
        if (_wk.Length < cols)
        {
            Array.Resize(ref _z, cols); Array.Resize(ref _firstTied, cols); Array.Resize(ref _wk, cols); Array.Resize(ref _zGive, cols); Array.Resize(ref _rk, cols); Array.Resize(ref _rkOwn, cols);
            Array.Resize(ref _qk, cols); Array.Resize(ref _atQ, cols); Array.Resize(ref _slideK, MostSlides * cols); Array.Resize(ref _slideOn, cols); Array.Resize(ref _kk, cols * cols);
        }
        for (int c = 0; c < cols; c++) { if ((_z[c]?.Length ?? 0) <= n) _z[c] = new Matrix3[2 * n + 1]; _qk[c] = _atQ[c] = default; }
        _cols = cols;
    }

    /// <summary>The speeds of the bodies, behind those of the nodes.</summary>
    internal void Follow(Vector3D[] speed, ReadOnlySpan<BodyState> bodies)
    {
        for (int k = 0; k < _cols; k += 2)
        {
            ref readonly var body = ref bodies[_rub!.SlotBody(k / 2)];
            (speed[Pieces + 1 + k], speed[Pieces + 2 + k]) = (body.V, body.W);
        }
    }

    /// <summary>After the solution (<see cref="CableTouch.Stop"/>): the body of this slot gets so much more at this place. Only written down here.</summary>
    internal void Hand(int slot, in BodyState body, in Vector3D at, in Vector3D impulse)
    {
        _qk[2 * slot] += impulse;
        _qk[2 * slot + 1] += (at - body.Com).Cross(impulse);
    }

    /// <summary>An impulse on the cable at this place, and its opposite on the body there; what falls to a fixing goes to the grid.</summary>
    internal void Hit(int piece, double u, int slot, in Vector3D at, in Vector3D impulse, Vector3D[] speed, Span<BodyState> bodies)
    {
        ref var body = ref bodies[_rub!.SlotBody(slot)];
        Hand(slot, body, at, -impulse);
        body.Push(at, -impulse);
        Hit(piece, u, impulse, speed, bodies);
    }

    /// <summary>The same from something that does not give way.</summary>
    internal void Hit(int piece, double u, in Vector3D impulse, Vector3D[] speed, Span<BodyState> bodies)
    {
        int n = Pieces;
        for (int node = piece; node <= piece + 1; node++)
        {
            var part = impulse * (node == piece ? 1 - u : u);
            if (node == 0) { bodies[_endA].Push(X[0], part); LateOnA += part; }
            else if (node == n) { bodies[_endB].Push(X[n], part); LateOnB += part; }
            else speed[node] += part / Mass(node);
        }
        if (piece == 0 || piece + 1 == n) (speed[0], speed[n]) = (bodies[_endA].VelocityAt(X[0]), bodies[_endB].VelocityAt(X[n]));
        Follow(speed, bodies);
    }
    private int _endA, _endB;
    /// <summary>What the fixings got after the solution, N·s.</summary>
    internal Vector3D LateOnA { get; private set; }
    internal Vector3D LateOnB { get; private set; }

    /// <summary>Is there a body that the cable pushes, or has pushed in this tick?</summary>
    internal bool Pushes { get { for (int k = 0; k < _cols; k += 2) if (Tied(k)) return true; return false; } }
    private bool Tied(int c) { c &= ~1; return _firstTied[c] < int.MaxValue || _qk[c] != default || _qk[c + 1] != default; }

    private void ClearBorders()
    {
        for (int c = 0; c < _cols; c++) { Array.Clear(_z[c], 0, Pieces + 1); (_firstTied[c], _wk[c], _rkOwn[c]) = (int.MaxValue, default, default); }
        Array.Clear(_kk, 0, _cols * _cols);
    }

    /// <summary>One contact: impulse on the cable = P - G x (speed of the place on the cable - speed of the body there). "arm": from the body's centre to the place.</summary>
    internal void Tie(int piece, double u, in Matrix3 g, in Vector3D p, int slot, in Vector3D arm)
    {
        if (p == default && g.Trace == 0) return;
        int c = 2 * slot;
        var turned = g * Matrix3.Cross(arm, -1);
        double a = 1 - u;
        _z[c][piece] += g * a; _z[c][piece + 1] += g * u;
        _z[c + 1][piece] += turned * a; _z[c + 1][piece + 1] += turned * u;
        int first = Math.Max(1, piece);
        _firstTied[c] = Math.Min(_firstTied[c], first); _firstTied[c + 1] = _firstTied[c];
        var lever = Matrix3.Cross(arm, 1);          // the other way round: arm x
        _kk[c * _cols + c] += g; _kk[c * _cols + c + 1] += turned; _kk[(c + 1) * _cols + c + 1] += lever * turned;
        _rkOwn[c] -= p; _rkOwn[c + 1] -= arm.Cross(p);
    }

    /// <summary>What the nodes before this one, already eliminated, pass on to it.</summary>
    private void PassOn(int i, in Matrix3 q, bool skips, in Matrix3 reach)
    {
        for (int c = 0; c < _cols; c++)
        {
            if (_firstTied[c] >= i) continue;
            var z = _z[c];
            z[i] += Matrix3.TurnedTimes(q, z[i - 1]);
            if (skips && _firstTied[c] < i - 1) z[i] += reach * z[i - 2];
        }
    }

    /// <summary>This node is eliminated. "to", "turn": how it is tied to end A and to the turning of the whole.</summary>
    private void Eliminate(int i, in Matrix3 to, in Matrix3 turn)
    {
        for (int c = 0; c < _cols; c++)
        {
            if (_firstTied[c] > i) continue;
            var give = _zGive[c] = _inverse[i] * _z[c][i];
            _z[c][0] += Matrix3.TurnedTimes(to, give);
            if (_turns) _wk[c] += Matrix3.TurnedTimes(turn, give);
            for (int d = 0; d <= c; d++) if (_firstTied[d] <= i) _kk[d * _cols + c] -= Matrix3.TurnedTimes(_z[d][i], give);
        }
    }

    /// <summary>After the nodes the turning of the whole.</summary>
    private void EliminateTurning(in Matrix3 turn)
    {
        for (int c = 0; c < _cols; c++)
        {
            if (_firstTied[c] == int.MaxValue) continue;
            var give = _zGive[c] = _ww * _wk[c];
            _z[c][0] += Matrix3.TurnedTimes(_wa, give);
            _z[c][Pieces] += turn * give;
            for (int d = 0; d <= c; d++) if (_firstTied[d] < int.MaxValue) _kk[d * _cols + c] -= Matrix3.TurnedTimes(_wk[d], give);
        }
    }

    /// <summary>And last the slides.</summary>
    private void EliminateSlides()
    {
        for (int c = 0; c < _cols; c++)
        {
            if (_firstTied[c] == int.MaxValue) continue;
            for (int s = 0; s < _slid; s++)
            {
                Vector3D sum = default;
                for (int k = 0; k < _slid; k++) sum += _slideK[k * _cols + c] * _soften[s * _slid + k];
                _z[c][0] += Outer(_slideA[s], sum);
                _z[c][Pieces] += Outer(_slideB[s], sum);
                for (int d = 0; d <= c; d++) if (_firstTied[d] < int.MaxValue) _kk[d * _cols + c] -= Outer(_slideK[s * _cols + d], sum);
            }
        }
    }

    private void EndBorders()
    {
        for (int c = 0; c < _cols; c++) for (int d = 0; d < c; d++) _kk[c * _cols + d] = _kk[d * _cols + c].Turned;
    }

    // ------------------------------------------------------------------------------------------------ what the cable does to all it is tied to

    // Its ports: end A, end B unless a free head hangs there, the bodies it touches, and with a free head whatever that lies on. A port is three numbers of one body: the speed of a point, or its
    // speed or its spin as a whole.
    internal enum Kind { Point, Speed, Spin }
    internal struct Port { public int Body, Col; public Kind Kind; public Vector3D Arm; public Vector3D V, J, Had; }
    private Port[] _ports = new Port[8];
    private int _portCount;
    private double[] _s = [];               // impulses = something - _s x speeds
    // a free head, as one more point with a mass that is taken out: see Fold
    private Matrix3 _headGive;
    private Matrix3[] _headTied = [];
    private double _headMass;
    private Vector3D _headAlone, _headNow;

    internal int PortCount => _portCount;
    internal int PortBody(int i) => _ports[i].Body;
    /// <summary>A port's speed = first x (speed of the body) + second x (its spin), with the root of the inverse mass and inertia already in it.</summary>
    internal void PortWay(int i, in BodyState body, out double linear, out Matrix3 angular)
    {
        ref readonly var p = ref _ports[i];
        linear = p.Kind == Kind.Spin ? 0 : Math.Sqrt(body.InvMass);
        var axes = Matrix3.Columns(body.I1, body.I2, body.I3);
        angular = p.Kind == Kind.Spin ? axes : p.Kind == Kind.Speed ? default : Matrix3.Cross(p.Arm, -1) * axes;
    }
    internal Matrix3 PortStiff(int i, int j)
    {
        int m = 3 * _portCount, r = 3 * i * m + 3 * j;
        var s = _s;
        return new() { Xx = s[r], Xy = s[r + 1], Xz = s[r + 2], Yx = s[r + m], Yy = s[r + m + 1], Yz = s[r + m + 2], Zx = s[r + 2 * m], Zy = s[r + 2 * m + 1], Zz = s[r + 2 * m + 2] };
    }
    /// <summary>What this port would get now, against what its body has got.</summary>
    internal Vector3D PortLacks(int i) => _ports[i].J - _ports[i].Had;

    private int AddPort(int body, Kind kind, in Vector3D arm, in Vector3D had, int col = -1)
    {
        if (_portCount == _ports.Length) Array.Resize(ref _ports, 2 * _portCount);
        _ports[_portCount] = new Port { Body = body, Kind = kind, Arm = arm, Had = had, Col = col };
        return _portCount++;
    }

    /// <summary>
    /// The relation between the speeds of all ports and what the cable gives them. For a cable with a free head that lies on something, head and surfaces are taken out as well: a head on the same
    /// loose grid as its cable would else be solved in turns with it, and nothing says that such turns come to an end.
    /// </summary>
    internal void OpenPorts(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        _portCount = 0;
        AddPort(t.BodyA, Kind.Point, t.PointA - bodies[t.BodyA].Com, _ja);
        if (_touch == null) AddPort(t.BodyB, Kind.Point, t.PointB - bodies[t.BodyB].Com, _jb);
        int first = _portCount;
        for (int c = 0; c < _cols; c++) if (Tied(c)) AddPort(_rub!.SlotBody(c / 2), (c & 1) == 0 ? Kind.Speed : Kind.Spin, default, _qk[c], c);
        int heads = _portCount;
        if (_touch != null)
            for (int i = 0; i < _touch.Count; i++)
            {
                ref readonly var c = ref _touch.Contacts[i];
                if (!c.On && c.Impulse == default) continue;
                int at = heads;
                while (at < _portCount && _ports[at].Body != c.Body) at++;
                if (at == _portCount) AddPort(c.Body, Kind.Point, _touch.At - bodies[c.Body].Com, default);
                _ports[at].Had -= c.Impulse;
            }
        int n = _portCount, m = 3 * n;
        if (_s.Length < m * m) _s = new double[m * m];
        Array.Clear(_s, 0, m * m);
        Set(0, 0, _aa);
        if (_touch == null) { Set(1, 1, _bb); Set(0, 1, _ab * -1); Set(1, 0, _ab.Turned * -1); }
        for (int i = first; i < heads; i++)
        {
            int c = _ports[i].Col;
            Set(0, i, _z[c][0] * -1); Set(i, 0, _z[c][0].Turned * -1);
            if (_touch == null) { Set(1, i, _z[c][Pieces] * -1); Set(i, 1, _z[c][Pieces].Turned * -1); }
            for (int j = first; j < heads; j++) Set(i, j, _kk[c * _cols + _ports[j].Col]);
        }
        if (_touch != null) Fold(bodies[t.BodyB].InvMass, first, heads);

        void Set(int i, int j, in Matrix3 b) { int r = 3 * i * m + 3 * j; (_s[r], _s[r + 1], _s[r + 2], _s[r + m], _s[r + m + 1], _s[r + m + 2], _s[r + 2 * m], _s[r + 2 * m + 1], _s[r + 2 * m + 2]) = (b.Xx, b.Xy, b.Xz, b.Yx, b.Yy, b.Yz, b.Zx, b.Zy, b.Zz); }
    }

    private void Fold(double inverseMass, int first, int heads)
    {
        int n = _portCount, m = 3 * n;
        _headMass = 1 / inverseMass;
        _headGive = (_bb + Matrix3.Diagonal(_headMass)).Inverse();
        if (_headTied.Length < n) _headTied = new Matrix3[2 * n];
        for (int i = 0; i < n; i++) _headTied[i] = i == 0 ? _ab.Turned : i >= first && i < heads ? _z[_ports[i].Col][Pieces] : default;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                if (i >= heads || j >= heads) continue;
                var b = Matrix3.TurnedTimes(_headTied[i], _headGive * _headTied[j]);
                int r = 3 * i * m + 3 * j;
                _s[r] -= b.Xx; _s[r + 1] -= b.Xy; _s[r + 2] -= b.Xz; _s[r + m] -= b.Yx; _s[r + m + 1] -= b.Yy; _s[r + m + 2] -= b.Yz; _s[r + 2 * m] -= b.Zx; _s[r + 2 * m + 1] -= b.Zy; _s[r + 2 * m + 2] -= b.Zz;
            }
        _touch!.Fold(_headGive, _headTied, n, i => HeadPort(i, heads), _s);
    }
    private int HeadPort(int contact, int heads)
    {
        for (int i = heads; i < _portCount; i++) if (_ports[i].Body == _touch!.Contacts[contact].Body) return i;
        return -1;
    }

    /// <summary>What every port would get from the cable if all bodies went on as they do now.</summary>
    internal void AskPorts(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        for (int i = 0; i < _portCount; i++)
        {
            ref var p = ref _ports[i];
            ref readonly var body = ref bodies[p.Body];
            p.V = p.Kind == Kind.Point ? body.V + body.W.Cross(p.Arm) : p.Kind == Kind.Speed ? body.V : body.W;
        }
        int n = Pieces, first = _touch == null ? 2 : 1;
        Vector3D v0 = _ports[0].V, vn, fromAll = _rb + _ab.Turned * v0;
        for (int i = first; i < _portCount; i++) if (_ports[i].Col >= 0) fromAll += _z[_ports[i].Col][n] * _ports[i].V;
        if (_touch == null) vn = _ports[1].V;
        else
        {
            ref readonly var head = ref bodies[t.BodyB];
            _headAlone = head.V - (_jb + _touch.Sum - _touch.Pull) * head.InvMass;
            var free = _headGive * (_headAlone * _headMass + fromAll);
            for (int i = first; i < _portCount; i++) if (_ports[i].Col < 0) _ports[i].J = default;
            vn = free + _headGive * _touch.Ask(free, _ports.AsSpan(0, _portCount), first);
        }
        _headNow = vn;
        var jb = fromAll - _bb * vn;
        var ja = _ra - _aa * v0 + _ab * vn;
        for (int i = first; i < _portCount; i++) if (_ports[i].Col >= 0) ja += _z[_ports[i].Col][0] * _ports[i].V;
        _ports[0].J = ja;
        if (_touch == null) _ports[1].J = jb; else _headPull = jb;
        for (int i = first; i < _portCount; i++)
        {
            int c = _ports[i].Col;
            if (c < 0) continue;
            var j = _rk[c] + Matrix3.TurnedTimes(_z[c][0], v0) + Matrix3.TurnedTimes(_z[c][n], vn);
            for (int k = first; k < _portCount; k++) if (_ports[k].Col >= 0) j -= _kk[c * _cols + _ports[k].Col] * _ports[k].V;
            _ports[i].J = j;
        }
    }
    private Vector3D _headPull;

    /// <summary>It is so: the bodies get it. Returns by how much it changed.</summary>
    internal double GivePorts(Tether t, Span<BodyState> bodies, out double size)
    {
        double change = 0;
        size = 0;
        for (int i = 0; i < _portCount; i++)
        {
            ref var p = ref _ports[i];
            var more = p.J - p.Had;
            ref var body = ref bodies[p.Body];
            if (p.Kind == Kind.Point) body.Push(body.Com + p.Arm, more); else if (p.Kind == Kind.Speed) body.V += more * body.InvMass; else body.W += body.SpinFrom(more);
            p.Had = p.J;
            if (p.Col >= 0) _qk[p.Col] = p.J;
            if (p.Kind == Kind.Spin) continue;      // a lever arm is no measure for an impulse
            change = Math.Max(change, more.Length());
            size = Math.Max(size, p.J.Length());
        }
        _ja = _ports[0].J;
        if (_touch == null) _jb = _ports[1].J;
        else
        {
            change = Math.Max(change, (_headPull - _jb).Length());
            _jb = _headPull;
            _touch.Told();
            ref var head = ref bodies[t.BodyB];
            head.V = _headAlone + (_jb + _touch.Sum - _touch.Pull) * head.InvMass;
        }
        size = Math.Max(size, _jb.Length());
        return change;
    }
}
