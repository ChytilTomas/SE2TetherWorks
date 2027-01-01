using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// The body of a flexible cable: pieces of rope between nodes that have the cable's mass. What is drawn is this and nothing else.
///
/// Nodes 0 and <see cref="Pieces"/> are the two fixings and belong to the grids. The nodes between them are fixed to the material: only the piece at end A
/// gets longer or shorter when the length is changed, as if the drum were there, and is divided or joined with the next one in time.
///
/// All nodes and both grids are solved for the END of the tick, directly, not by corrections that wander along the chain: the inner nodes are
/// eliminated, which leaves one exact relation between the speeds of the two fixings and the impulses there (6 x 6). <see cref="TetherSolver"/>
/// then only has to agree the cables that share a grid.
///
/// What it touches (<see cref="CableTouch"/>) is part of that same solution: a contact is a push and a resistance on the two nodes of the piece it sits on.
/// <see cref="Push"/> and <see cref="Grip"/> do the same from outside, for single nodes.
/// </summary>
internal sealed partial class Chain
{
    /// <summary>Friction between neighbouring pieces, 1/s: ends quick vibration long before the slow sway of the whole cable.</summary>
    private const double Neighbours = 3;
    /// <summary>
    /// A piece that turns by this much within a tick against the cable as a whole, rad, resists turning altogether. Below, by the square of it: that far
    /// the direction at the start of the tick is good enough; beyond, a stiff piece would be longer at the end than anything had paid for.
    /// Never a fixed share: turning that is resisted without a reaction on the grids is a small motor (a light load began to sway by itself).
    /// </summary>
    private const double WildTurn = 0.1;
    /// <summary>How much the frame of the bends follows the directions of the pieces, against the bends.</summary>
    private const double Hold = 0.01;
    /// <summary>Bends that would brake the turning of the cable more slowly than this, 1/s, need no frame.</summary>
    private const double Unfelt = 1e-4;
    /// <summary>The pull of each piece is right when it is off by less than this share of the strongest pull in the cable, or by a newton.</summary>
    private const double Exact = 0.01;

    /// <summary>What goes on the drum takes the first node with it at the latest when only this share of a piece is left in front of it. The corner that is cut then is small.</summary>
    private const double Shortest = 0.05;
    /// <summary>Below this share of its strength a cable counts as loose for <see cref="Tightens"/>.</summary>
    private const double Loose = 0.001;

    public int Pieces { get; private set; }
    /// <summary>How often the last tick had to be solved.</summary>
    public int Passes => _pass;
    /// <summary>0 = the last tick was solved to the wanted accuracy. Else the passes ran out, and the pull of a piece was still wrong by up to this much, N.</summary>
    public double Off { get; private set; }
    /// <summary>The same as a length, m: by so much a piece is longer or shorter than its pull makes it. This is what the error does; a cable is so stiff that a micrometre already makes hundreds of newtons.</summary>
    public double OffM { get; private set; }
    /// <summary>Length of a whole piece now; it doubles and halves with the length of the cable.</summary>
    public double PieceLength { get; private set; }
    /// <summary>
    /// The length of the pieces beside an edge, m. A long cable has pieces of up to 8 m, and round a beam that was no longer a bend; so there it gets the pieces of a short one, and from the edge outwards they
    /// double until they are as long as elsewhere (<see cref="Grade"/>). Only edges of blocks, and only those it is drawn over. On the ground it would cost much and show nothing, and there
    /// 8 of 600 cables dragged over it at random had up to 1.2 % more energy than they should, for a reason that was not found (test DragHunt). In a cable up to 32 m long both are the same.
    /// </summary>
    public double Short { get; private set; }
    /// <summary>Its stiffness against bending, N·m².</summary>
    internal double Stiffness => _soft / (Math.PI * Math.PI);
    /// <summary>Places at the start of the tick for the ends, at its end for the nodes between them (after the solver ran).</summary>
    public Vector3D[] X = [];
    /// <summary>How fast each node moves, over the tick.</summary>
    public Vector3D[] V = [];
    /// <summary>Length of each piece without load.</summary>
    public double[] Rest = [];
    /// <summary>Pull in each piece, N. Slightly negative where a slack cable resists being pushed together (<see cref="TetherSettings.BendingNm2"/>).</summary>
    public double[] Tension = [];

    /// <summary>From outside on single nodes, this tick: an impulse (N·s), and a resistance (impulse per speed, symmetric) against moving. Cleared after each tick.</summary>
    public Vector3D[] Push = [];
    public Matrix3[] Grip = [];

    // this tick
    private Vector3D[] _free = [], _next = [], _frame = [], _p = [], _a = [], _start = [], _n = [], _rel = [], _before = [], _nextN = [], _nextRel = [];
    private Matrix3[] _k = [], _inverse = [], _b = [];
    /// <summary>So much shorter a piece is for now than the cable it is made of, m: two pieces joined over a corner. It gives that back within a second, there where it was taken.</summary>
    private Vector3D[] _sways = [];       // how fast the nodes move against the two grids, for the friction in the cable
    private double[] _short = [], _lateral = [], _ends = [];      // and how long a piece is at the end of the tick, as last found, m
    private double[] _len = [], _pull = [], _nextPull = [], _axial = [];
    // Bending, at every node between two pieces: energy = stiff / 2 x (change of direction)^2, and the change of direction is before x left - (before + after) x node + after x right.
    // What a bend with the material on both sides of it (0: at the start of the piece, 1: at its end) has to gain from more of it: half its firmness times its bend squared, the metres that bend, and the share of the piece.
    private Vector3D[] _pushes = [];        // what each bend pushes with, N·s
    private double[] _gain0 = [], _gain1 = [], _bent0 = [], _bent1 = [], _part0 = [], _part1 = [];

    /// <summary>
    /// How much of the cable bends at this node, m. A slide always has one piece length, whatever runs through. Of a piece beside a slide, the free node has what is left: nothing at the place where nodes are
    /// taken out in front of a slide and put in behind it, so that no energy comes or goes with a node (test WrapWork).
    /// </summary>
    private double Bends(int i)
    {
        if (Slides[i]) return Size(i);
        double Has(int piece, int next) => Slides[next] ? Rest[piece] - (Reaches + .5) * Size(next) : Rest[piece] / 2;
        return Has(i - 1, i - 1) + Has(i, i + 1);
    }
    /// <summary>
    /// The same as it counts in this tick. What runs through at a slide changes it, and that is paid for (<see cref="Gains"/>). But a slide that is made beside a bend leaves it less at once, and a bend that
    /// gets stiffer while it is bent has energy from nothing: a cable thrown at hills got faster with every touch (tests LandSpace, LandRough). So it keeps what it had until it is as good as straight.
    /// </summary>
    private double Bends(int i, in Vector3D bend, out double before, out double after)
    {
        double all = Bends(i);
        bool left = Slides[i - 1], right = Slides[i + 1];
        _keeps[i] = bend.LengthSquared() > Flat * Flat ? Math.Max(0, _loose[i] - all) : 0;
        all += _keeps[i];
        (before, after) = Slides[i] || all < Least * Unit(i) ? (0, 0) : (left ? 1 : .5, right ? 1 : .5);
        return Math.Max(all, Least * Unit(i));
    }
    private double[] _keeps = [], _loose = [];       // what a bend has more than its share, and what it had before slides were made, lifted, or nodes put in and taken out
    private const double Least = 0.1 /* of a piece, at the least: with .05 a bend beside an edge was so stiff that passes ran out (test WrapHeavy) */, Spare = 0.02;
    private double[] _stiff = [], _before1 = [], _after1 = [], _far = [];      // _far: how a node is tied to the next but one
    private Vector3D[] _along = [], _lean = [];    // the frame: the direction of each piece at the start of the tick, and how the turning ties to each node
    private double[] _hold = [];
    private Vector3D[] _curve = [], _bend = [];    // the change of direction at the start of the tick, and the impulse on each node that belongs to it, the fixings included
    private Matrix3[] _to = [], _w = [];           // how a node is tied to the next one, and to the turning of the whole cable, after the elimination
    private Matrix3 _turnStiff, _ww, _wa, _wb;     // the turning: what it costs, what is left of that after the elimination (inverted), and how the speeds of the fixings drive it
    private Vector3D _rw, _turn, _atTurn, _turned, _driven;
    private bool _bends, _turns;
    private bool[] _taut = [];
    private int _weak = -1;                        // the piece that breaks in this tick: it pulls with the strength of the cable, whatever its length
    private double _h, _mu, _ea, _strength, _time, _soft, _grown;
    private Vector3D _feed;                       // speed of the material at end A against the fixing there
    private Matrix3 _aa, _ab, _bb;                 // how the impulses at the ends follow the speeds there
    private Vector3D _ra, _rb;
    private Matrix3 _yaa, _yab, _yba, _ybb;        // how far the fixings give way to impulses there
    private readonly double[] _m = new double[36];  // (1 + S Y) inverted
    private Vector3D _ja, _jb, _loadA, _loadB, _kickA, _kickB;
    private int _pass;
    private Vector3D[] _at = [];                   // the speeds of all nodes that the pieces were last looked at with, and the impulses at the ends that belong to them
    private Vector3D _atA, _atB;
    private bool _looked;
    private int _since;                            // passes since something new was found
    /// <summary>Solved as well as this, m, it is worth looking what is in the way.</summary>
    private const double NearlyM = .01;
    /// <summary>
    /// From this pass on a tick is a hard one, and is looked for contacts before all is solved to the last digit. Not sooner: what is found from a half-finished solution may be a contact that the finished one
    /// does not have. From the first pass on, ten tests of cables with few contacts got worse (to and fro at rings, a false pull on wound cables). 20 did best of 0, 10, 15, 20 and 30 (DrapeHunt, 18 flights).
    /// </summary>
    private const int Late = 20;
    /// <summary>
    /// Friction goes by pushes that it changes itself, so all is solved anew until both fit (<see cref="CableTouch.Reload"/>). Each time to the last digit first, that took some 10 passes, up to six times a tick, on a cable
    /// over 20 to 30 edges: they ran out, and then the places were off as well, by up to 23 mm (the game, 2026-12-29; test HomeWinds). So after <see cref="Early"/> passes the pushes are taken over as soon as what
    /// is left is no more than this share of the strongest force. Only the way there is shorter: a tick counts as solved by the same measure as before.
    /// Only once there is a solution to go back to (<see cref="Keep"/>). Without that, from 20 edges on, 42 % of all ticks ran out of passes with nothing solved, and what was given out threw a rotor's arm at 99 m/s and tore a slack cable.
    /// </summary>
    private const double Nearly = .1;
    private const int Early = 10;
    /// <summary>
    /// So many times its share of the passes a tick gets that never had a solution to go back to: with 4, 120 of 140,000 ticks of a cable that hangs down past a turning rotor were left unsolved while they still came closer, with 8 nine
    /// (the fifth test in the game, 2026-12-29, 12:17; test RotorHung).
    /// </summary>
    private const int Last = 8;
    /// <summary>Only over so many edges: below that the passes do not run out, and it does harm: with 0, four tests failed (OutletLoose, MoveTurns, MoveSeveral, LandRough), with 8 none.</summary>
    private const int Many = 20;
    /// <summary>
    /// A cable wound over so many edges carries its pull round by friction from edge to edge, and each round of it moves all of them a little: 5 rounds and 75 passes a tick, for the last percent of a friction that is
    /// itself known to a tenth at best. There friction goes by pushes to 5 % and gets two rounds. All else is solved as exactly as ever, and the friction still only takes energy (tight coils, 2026-12-29).
    /// </summary>
    private double FrictionFine => Tangled ? .05 : Exact;
    private int FrictionRounds => Tangled ? 2 : CableTouch.MostReloads;
    /// <summary>Only in a tick that has turned out to be a hard one. A cable that lies well over 22 corners needs 5 passes, and gets nothing of this: it jerked with it (test WrapTurns).</summary>
    private bool Tangled => SlideCount >= Many && _pass >= Late;
    private int _passes;
    private int _most;
    private Drum? _drum;
    private HeadTouch? _touch;                     // what else acts on a free head at end B
    private CableTouch? _rub;                      // what the cable itself touches; null: nothing is near
    private Matrix3[] _rubAt = [], _rubBetween = [];   // its resistance at each node, and between the two nodes of a piece
    private Vector3D[] _rubPush = [];
    private double _firm = 1;                      // how much of the first piece's stiffness is felt while the drum gives way
    private double _extra, _seen;                  // how much faster than wanted the drum then runs; the same for the state looked at last

    /// <summary>How fast the material runs off the drum at end A, against the fixing there.</summary>
    internal Vector3D Feed => _feed;
    /// <summary>What the cable's own weight and stiffness put on the fixings, besides the solved pull. N·s.</summary>
    public Vector3D ImpulseOnA => _ja + _loadA;
    public Vector3D ImpulseOnB => _jb + _loadB;

    /// <summary>A fixing at the end of the tick, like the nodes between them: the grid gets there in the game's own step. At 100 m/s that is 1.7 m further.</summary>
    private Vector3D EndNow(int node) => X[node] + V[node] * _h;

    /// <summary>How far the cable leaves the straight line between its ends, m, where it is furthest.</summary>
    public double Sag
    {
        get
        {
            Vector3D first = EndNow(0), way = EndNow(Pieces) - first;
            double most = 0, square = way.LengthSquared();
            for (int i = 1; i < Pieces; i++)
            {
                var off = X[i] - first;
                most = Math.Max(most, (off - way * (square > 1e-6 ? Math.Clamp(Vector3D.Dot(off, way) / square, 0, 1) : 0)).LengthSquared());
            }
            return Math.Sqrt(most);
        }
    }

    /// <summary>All nodes where they are at the end of the tick, the two fixings included; the array is the caller's.</summary>
    public Vector3D[] Shape()
    {
        var nodes = X.AsSpan(0, Pieces + 1).ToArray();
        (nodes[0], nodes[Pieces]) = (EndNow(0), EndNow(Pieces));
        return nodes;
    }

    public double PerMetre => _mu;
    public double Mass(int node) => _mu * (Rest[node - 1] + Rest[node]) / 2;
    public double Lowest { get { double t = double.MaxValue; for (int s = 0; s < Pieces; s++) t = Math.Min(t, Tension[s]); return t; } }
    public double Highest { get { double t = 0; for (int s = 0; s < Pieces; s++) t = Math.Max(t, Tension[s]); return t; } }

    /// <summary>So long a piece is without load, m: a corner that was cut is still missing.</summary>
    internal double Unloaded(int piece) => Rest[piece] - _short[piece];

    /// <summary>Energy in the bends, J; it is the part a slack cable can give back. For the energy accounts of the bench.</summary>
    public double Bent()
    {
        double e = 0;
        for (int i = 0; i < Pieces; i++)
        {
            double l = Rest[i], more = (X[i + 1] - X[i]).Length() - l;
            if (more < 0) e += more * more / 2 * Rod(l);
            if (i > 0 && _bends) e += _stiff[i] / 2 * ((X[i + 1] - X[i]) / l - (X[i] - X[i - 1]) / Rest[i - 1]).LengthSquared();
        }
        return e;
    }

    /// <summary>The same for a cable that was only laid yet, when no tick has told it how stiff it is.</summary>
    internal double Bent(double stiffness)
    {
        double e = 0;
        for (int i = 0; i < Pieces; i++)
        {
            double l = Rest[i], less = Math.Min(0, (X[i + 1] - X[i]).Length() - l);
            e += less * less / 2 * Math.PI * Math.PI * stiffness / (l * l * l);
            if (i > 0) e += stiffness / (l + Rest[i - 1]) * ((X[i + 1] - X[i]) / l - (X[i] - X[i - 1]) / Rest[i - 1]).LengthSquared();
        }
        return e;
    }

    // ------------------------------------------------------------------------------------------------ pieces

    private void Room(int pieces)
    {
        if (X.Length > pieces) return;
        int n = Math.Max(16, pieces * 2) + 1;
        Array.Resize(ref X, n); Array.Resize(ref V, n); Array.Resize(ref Rest, n); Array.Resize(ref Tension, n); Array.Resize(ref Push, n); Array.Resize(ref Grip, n);
        Array.Resize(ref _free, n); Array.Resize(ref _sways, n); Array.Resize(ref _next, n); Array.Resize(ref _frame, n); Array.Resize(ref _p, n); Array.Resize(ref _a, n); Array.Resize(ref _n, n); Array.Resize(ref _start, n); Array.Resize(ref _rel, n); Array.Resize(ref _before, n); Array.Resize(ref _nextN, n); Array.Resize(ref _nextRel, n); Array.Resize(ref _at, n); Array.Resize(ref _nextPull, n); Array.Resize(ref _stiff, n);
        Array.Resize(ref _k, n); Array.Resize(ref _inverse, n); Array.Resize(ref _b, n); Array.Resize(ref _len, n); Array.Resize(ref _pull, n); Array.Resize(ref _axial, n); Array.Resize(ref _taut, n);
        Array.Resize(ref _before1, n); Array.Resize(ref _after1, n); Array.Resize(ref _far, n); Array.Resize(ref _bend, n); Array.Resize(ref _pushes, n); Array.Resize(ref _keeps, n); Array.Resize(ref _loose, n); Array.Resize(ref _coarse, n); Array.Resize(ref _gain0, n); Array.Resize(ref _gain1, n); Array.Resize(ref _bent0, n); Array.Resize(ref _bent1, n); Array.Resize(ref _part0, n); Array.Resize(ref _part1, n); Array.Resize(ref _to, n); Array.Resize(ref _curve, n); Array.Resize(ref _w, n); Array.Resize(ref _along, n); Array.Resize(ref _lean, n); Array.Resize(ref _hold, n); Array.Resize(ref _short, n); Array.Resize(ref _lateral, n); Array.Resize(ref _ends, n);
        Array.Resize(ref _rubAt, n); Array.Resize(ref _rubBetween, n); Array.Resize(ref _rubPush, n);
        RoomForSlides(n);
    }

    private static double Suited(double length, double piece, TetherSettings s)
    {
        if (!(piece > 0)) piece = s.PieceLengthM;
        while (length / piece > s.MaxPieces || piece < s.PieceLengthM * .999 && length / piece >= s.MinPieces * 2.5) piece *= 2;       // a cable that started short is not left in tiny pieces
        while (length / piece < s.MinPieces || piece > s.PieceLengthM * 1.001 && length / piece < s.MaxPieces * 0.4) piece /= 2;
        return piece;
    }

    /// <summary>Lays the cable between the two points. If it is longer than the way, it hangs through in an arc of the right length.</summary>
    public void Lay(Vector3D a, Vector3D b, Vector3D va, Vector3D vb, double length, Vector3D gravity, double h, TetherSettings s)
    {
        PieceLength = Suited(length, 0, s); Short = Math.Min(PieceLength, s.PieceLengthM);
        int n = Pieces = Math.Max(s.MinPieces, (int)Math.Round(length / PieceLength));
        Room(n);
        var d = b - a;
        double way = d.Length();
        var along = way > 1e-6 ? d / way : new Vector3D(1, 0, 0);
        var down = gravity - along * Vector3D.Dot(gravity, along);
        if (down.Length() < 1e-3 * gravity.Length() || down.Length() < 1e-9) down = along.Cross(Math.Abs(along.Y) < .9 ? new Vector3D(0, 1, 0) : new Vector3D(1, 0, 0));
        down = Vector3D.Normalize(down);
        // the depth of the arc, by halving; at least a trace of a bend, because no real cable is perfectly straight and one that is could not buckle
        const int fine = 512;
        double Arc(double depth, double until, out double share)
        {
            double sum = 0, y0 = 0; share = 1;
            for (int i = 1; i <= fine; i++)
            {
                double u = (double)i / fine, y = 4 * depth * u * (1 - u), step = Math.Sqrt(way * way / fine / fine + (y - y0) * (y - y0));
                if (sum + step >= until) { share = (i - 1 + (until - sum) / step) / fine; return until; }
                sum += step; y0 = y;
            }
            return sum;
        }
        double low = 1e-4 * length, high = length;
        for (int i = 0; i < 50 && Arc(low, 1e300, out _) < length; i++) { double mid = (low + high) / 2; if (Arc(mid, 1e300, out _) > length) high = mid; else low = mid; }
        double all = Arc(low, 1e300, out _);
        for (int i = 0; i <= n; i++)
        {
            double u = i == n ? 1 : 0;
            if (i > 0 && i < n) Arc(low, all * i / n, out u);       // evenly along the cable
            X[i] = a + d * u + down * (4 * low * u * (1 - u));
            V[i] = va + (vb - va) * ((double)i / n) - gravity * (h / 2);      // the speed over the last tick, not the one at its end
            Rest[i] = length / n; Tension[i] = 0; _taut[i] = true; _short[i] = 0; Push[i] = default; Grip[i] = default; Slides[i] = _coarse[i] = false; Flow[i] = 0; _keeps[i] = 0;
        }
        _kickA = _kickB = default;
        _graded = false;
    }

    /// <summary>Gives the cable its new length. What comes out or goes in does so at end A; the pieces are divided or joined so that their size suits the length.</summary>
    /// <param name="touch">What may be in the way: two pieces around an edge are not joined, or the cable would cut through it. They wait, short as they are.</param>
    public void Fit(double length, double mu, double h, TetherSettings s, CableTouch? touch = null, double gravity = 0)
    {
        bool Drawn(int node) => Math.Max(Tension[node - 1], Tension[node]) > Math.Max(Lies * mu * PieceLength * gravity, 5e-4 * s.MaxTensionN);
        bool Free(int node)
        {
            if (touch is not { Obstacles.Count: > 0 }) return true;
            // Where it is drawn tight the pull presses out at once what little it sinks, and a node that waits instead is a knot that jerks (tests TouchHaul, TouchWinch). So there it may sink by a quarter of its radius.
            bool drawn = Drawn(node);      // without gravity: about as much as its weight would ask for elsewhere
            return !touch.Between(X[node - 1], X[node + 1], drawn: drawn);
        }
        // A node this close to a slide: can it be taken out? One corner is one slide: a thick cable touches the edge with the node beside it as well, and would bend twice there, each time as sharply (test WrapWork).
        // Asked for two slides that come together as for a node that comes to one: with two answers one was lifted and made again in every tick, and now and then a node was left between them as a knot (test WrapThin).
        bool Needless(int node, double rest) => rest < Same || Free(node) || touch != null && rest < 2 * touch.Radius && Drawn(node) && !touch.Between(X[node - 1], X[node + 1], touch.Radius, touch.Radius * .75 /* there is one ridge after the other, and each would let it sink a little deeper: test LandRough */);
        _weak = -1;
        for (int i = 1; i < Pieces; i++) _loose[i] = Bends(i) + _keeps[i];
        if (touch != null) touch.Weighs = gravity;
        _mu = mu;
        _h = h;
        _grown = 0;     // nothing has come out in this tick yet
        if (touch == null) Lift();
        else Bends(touch, mu * PieceLength * gravity * h, Needless);
        double sum = 0;
        for (int i = 0; i < Pieces; i++) { sum += Rest[i]; _short[i] -= Math.Min(_short[i], _short[i] * h / .5 + 1e-6); }
        _grown = length - sum;
        Rest[0] += _grown;
        if (_grown < 0) _short[0] = Math.Min(_short[0], Math.Max(0, Rest[0] - Same));      // no more can be missing than is there: the rest of it went onto the drum
        // What comes off the drum moves with the material there, what goes on it hands its momentum to the grid. (The drum's own load is not counted anywhere.)
        double mass = _mu * _grown / 2;
        _feed = Vector3D.Zero;
        var way = X[1] - X[0];
        if (way.LengthSquared() > 1e-12) _feed = Vector3D.Normalize(way) * (_grown / h);
        if (mass > 0) { Mix(1, 0, V[0] + _feed, mass, Slides[1] ? _mu * Rest[0] / 2 : Mass(1)); _kickA -= _feed * mass; }
        else _kickA -= (Material(1, 0) - V[0]) * mass;
        PieceLength = Suited(length, PieceLength, s); Short = Math.Min(PieceLength, s.PieceLengthM);
        double least = .51 * PieceLength, most = 1.75 * PieceLength;
        while (Rest[0] < .51 * Wants(0, Lasts) && Pieces > 2 && (Rest[0] < Shortest * Size(1) && !Stays(touch) || !Slides[1] && Free(1))) Join(0);
        while (Wants(0) is var wants && Rest[0] > 1.75 * wants) Divide(0, Rest[0] - wants);
        (_foldPiece, _foldPull) = (s.BendingNm2 > 0 && Folds * s.MinBendRadiusM >= Short ? Folds * s.MinBendRadiusM : double.PositiveInfinity, s.BendingNm2 / Math.Max(1e-9, s.MinBendRadiusM * s.MinBendRadiusM));
        bool Clear(int piece) => touch is not { Obstacles.Count: > 0 } || !touch.Between(X[piece], X[piece + 1], touch.Radius / 4, touch.Radius / 4);
        Look(true);
        if (_graded || Fine()) Grade(touch == null && _justCut ? null : Free, s.MaxPieces * 3 / 2, s.MaxPieces * 3, Clear);
        else for (int i = 1; i < Pieces; i++)        // the others only when the size of the pieces has changed
        {
            while (Rest[i] > most) Divide(i, Rest[i] / 2);
            if (Rest[i] >= least || Pieces <= 2) continue;
            int node = i < Pieces - 1 ? i + 1 : i;      // the one to take out; beside a slide that has other limits (Reached)
            if (!Slides[i] && !Slides[i + 1] && Free(node)) Join(node - 1);
        }
        Reached(Needless);
        for (int i = 0; i < Pieces; i++)       // behind a slide as in front of it: a node comes in where the others are taken out
        {
            if (i > 0 && Slides[i] && Rest[i] > (1 + Reaches + Spare) * Size(i)) Divide(i, (Reaches + Spare) * Size(i));
            else if (i + 1 < Pieces && Slides[i + 1] && Rest[i] > (1 + Reaches + Spare) * Size(i + 1)) Divide(i, Rest[i] - (Reaches + Spare) * Size(i + 1));
        }
        if (_grown < -1e-5 /* wound in, no rounding */ && touch is { Obstacles.Count: > 0 }) Tightens(touch, Loose * s.MaxTensionN);
    }

    /// <summary>
    /// The first node is close to the drum, and an edge lies between its neighbours: then the material runs through it from here on, and it stays. A long cable has pieces of 4 m and more, so that what is left in
    /// front of the node is up to 20 cm: taken out all the same, the cable was drawn through the edge of a block by up to 53 mm, and took 4 ticks to come out (test HomeWinds).
    /// </summary>
    private bool Stays(CableTouch? touch)
    {
        if (touch is not { Obstacles.Count: > 0 } || Slides[1] || Rest[0] < Shortest * Short || !Turns(1, Flat) || !touch.Between(X[0], X[2], drawn: true) || touch.Blocks is { Ground: true }) return false;
        int slides = 0;
        for (int i = 1; i < Pieces; i++) if (Slides[i]) slides++;
        if (slides >= MostSlides) return false;
        _coarse[1] = false;
        Slide(1, V[0]);
        return true;
    }

    /// <summary>How long this piece should be: as long as it is far from the next edge, in halves of the normal length. "Lasts": pieces are joined only this much further out than they are divided, or a cable that
    /// goes back and forth would do both in turns.</summary>
    private double Wants(int piece, double lasts = 1)
    {
        if (!_graded) return PieceLength;
        double way = 0, near = PieceLength * lasts;
        for (int k = piece; k > 0 && way < near; way += Rest[--k]) if (Slides[k] && !_coarse[k]) near = way;
        way = 0;
        for (int k = piece + 1; k < Pieces && way < near; way += Rest[k++]) if (Slides[k] && !_coarse[k]) near = way;
        double wants = PieceLength;
        while (wants > Short * 1.001 && wants * lasts > near * 1.001) wants /= 2;
        if (!_folded) return wants;
        near = PieceLength * lasts; way = 0;
        for (int k = piece; k >= 0 && way < near; way += k > 0 ? Rest[k - 1] : 0, k--) if (k > 0 ? _folds[k] : _fresh) near = way;
        way = 0;
        for (int k = piece + 1; k < Pieces && way < near; way += Rest[k++]) if (_folds[k]) near = way;
        double fold = PieceLength;
        while (fold > _foldPiece * 1.001 && fold * lasts > near * 1.001) fold /= 2;
        return Math.Min(wants, fold);
    }

    /// <summary>Long pieces that come near an edge are halved, short ones that leave it are joined again, one in a tick. The piece at the drum and those beside a slide have rules of their own.</summary>
    /// <param name="free">Can this node be taken out? Null: none can, nobody knows what is in the way.</param>
    private void Grade(Func<int, bool>? free, int room, int roomForFolds, Func<int, bool> clear)
    {
        for (int i = 1; i < Pieces; i++)
        {
            if (Slides[i] || Slides[i + 1]) continue;
            // At the edge itself they come in at their right length, or each would be cut anew as soon as it is joined to the one before it.
            double wants = Wants(i), most = wants >= PieceLength ? 1.75 : wants <= Short ? 1.02 : 1.5;
            if (Rest[i] <= most * wants || Pieces >= (_folded ? roomForFolds : room)) continue;
            if (_folded && Rest[i] <= 1.75 * PieceLength && !Edges(i) && (Crammed(i) || !clear(i))) continue;      // what is still in the ground comes out of it first
            Divide(i, Rest[i] / 2);
            Look();
            i--;
        }
        if (free == null) return;
        for (int i = 1; i + 1 < Pieces && Pieces > 2; i++)
        {
            if (Slides[i] || Slides[i + 1] || Slides[i + 2]) continue;
            double wants = Math.Min(Wants(i, Lasts), Wants(i + 1, Lasts)), both = Rest[i] + Rest[i + 1];
            if (both > 1.02 * wants && (Math.Min(Rest[i], Rest[i + 1]) > .5 * wants || both > 1.5 * wants) || !free(i + 1)) continue;
            Join(i);
            return;
        }
        _graded = Fine();
    }

    /// <summary>
    /// Finds the places where a slack cable is folded. Pieces as long as a long cable has them, 4 m, cannot lie in a curve: slack, the cable stood in corners of up to 180 degrees, that no steel makes, and each was taken in
    /// with a leap (in the game on 2026-12-31, and test SlackFolds). There it gets short pieces, as beside an edge, and its stiffness opens the fold to a curve. A cable under more pull than bends it to the smallest radius
    /// of its make goes by the pull, and keeps its long pieces.
    /// </summary>
    private void Look(bool tick = false)
    {
        _folded = false;
        bool waits = false;
        if (_foldPiece >= PieceLength) return;
        if (_folds.Length < Pieces + 1) (_folds, _angles) = (new bool[Pieces + 32], new double[Pieces + 32]);
        double most = 0;
        for (int i = 0; i < Pieces; i++) most = Math.Max(most, Tension[i]);
        _tight = most > 2 * Draws * _strength;
        if (_tight) _opened = false;
        for (int i = 1; i < Pieces; i++)
        {
            Vector3D a = X[i] - X[i - 1], b = X[i + 1] - X[i];
            _angles[i] = Slides[i] || Math.Max(Math.Max(Tension[i - 1], Tension[i]), _ea * Math.Max(a.Length() / Rest[i - 1], b.Length() / Rest[i]) - _ea) > _foldPull ? 0 : Math.Atan2(a.Cross(b).Length(), Vector3D.Dot(a, b));
        }
        for (int i = 1; i < Pieces; i++)
        {
            double turn = _angles[i], way = 0;
            if (turn > 0)
            {
                for (int k = i - 1; k > 0 && (way += Rest[k]) <= PieceLength / 2; k--) turn += _angles[k];
                way = 0;
                for (int k = i + 1; k < Pieces && (way += Rest[k - 1]) <= PieceLength / 2; k++) turn += _angles[k];
            }
            bool open = _opened && Math.Min(Rest[i - 1], Rest[i]) < .75 * PieceLength;
            if (turn > 0 && ByEdge(i)) { _folds[i] = false; continue; }     // that has a rule of its own
            _folds[i] = turn > (open ? Opens : Folded) && (open || (V[i] - V[i - 1]).LengthSquared() < Calm * Calm && (V[i + 1] - V[i]).LengthSquared() < Calm * Calm);
            if (!_folds[i]) continue;
            if (open) _folded = true; else waits = true;
        }
        if (tick) _waited = waits && most < Draws * _strength ? _waited + 1 : 0;
        // slack cable comes off the drum in short pieces: long ones were squeezed into corners before they lay
        _fresh = _grown > 1e-3 && !_tight && Tension[0] < _foldPull || _fresh && !_tight && _opened;
        if (_fresh) _folded = true;
        if (_waited > Waits) _folded = true;
        else for (int i = 1; i < Pieces; i++) _folds[i] &= _opened && Math.Min(Rest[i - 1], Rest[i]) < .75 * PieceLength;
        _opened = _folded;
    }
    /// <summary>
    /// A loose piece that is squeezed pushes back like a rod, and half of it is eight times as stiff: cut in two it would push four times the energy out, from nothing, and the cable leapt (test LandBuried).
    /// So it is cut only where what comes in is next to nothing, and waits otherwise until it has room.
    /// </summary>
    private bool Crammed(int piece)
    {
        double less = Rest[piece] - (X[piece + 1] - X[piece]).Length();
        return less > 0 && 3 * Rod(Rest[piece]) * less * less > _mu * Rest[piece] * Stirs * Stirs;
    }
    private const double Stirs = .3;       // m/s
    private bool Edges(int piece) => ByEdge(piece) || ByEdge(piece + 1);
    private bool ByEdge(int node)
    {
        double way = 0;
        for (int k = node; k > 0 && way <= PieceLength; way += Rest[--k]) if (Slides[k] && !_coarse[k]) return true;
        way = 0;
        for (int k = node; k < Pieces && way <= PieceLength; way += Rest[k++]) if (Slides[k] && !_coarse[k]) return true;
        return false;
    }
    private bool[] _folds = [];
    private double[] _angles = [];
    private bool _folded;
    private int _waited;
    private bool _fresh, _tight;        // slack cable is coming out; the cable draws something
    private bool _opened;       // there are short pieces because of a fold
    /// <summary>A fold gets short pieces when its parts move by less than this against each other, m/s, and have done so for so many ticks: not in a cable that is flying, falling, or has just been laid.</summary>
    private const double Calm = 1; private const int Waits = 30;
    /// <summary>Nor in one that draws something: more pull than this anywhere, as a share of what breaks it.</summary>
    private const double Draws = 5e-3;
    private double _foldPiece = double.PositiveInfinity, _foldPull;
    /// <summary>Pieces at a fold are at most so many smallest radii long. A turn within one normal piece of more than Folded is a fold, and stays one until it is less than Opens.</summary>
    private const double Folds = 3.5, Folded = 50 * Math.PI / 180, Opens = 35 * Math.PI / 180;
    /// <summary>Is there an edge that wants short pieces?</summary>
    private bool Fine()
    {
        if (_folded) return _graded = true;
        if (Short < PieceLength) for (int i = 1; i < Pieces; i++) if (Slides[i] && !_coarse[i]) return _graded = true;
        return false;
    }
    /// <summary>The length of the pieces that go with a slide.</summary>
    private double Size(int node) => Slides[node] && !_coarse[node] ? Short : PieceLength;
    /// <summary>The same for a node with its two neighbours, and for a piece.</summary>
    private double Unit(int node) => Math.Min(Size(node), Math.Min(Size(node - 1), Size(node + 1)));
    private bool[] _coarse = [];        // a slide on the ground
    private bool _graded;       // some pieces are short because of an edge, or were
    private const double Lasts = 1.5;
    private bool _justCut;       // it has just been cut

    /// <summary>A new node within a piece, moving with the material there: same pull on both sides, same momentum.</summary>
    private void Divide(int piece, double first)
    {
        Room(Pieces + 1);
        // what comes out or goes in within this tick has not done so yet: it all belongs to the piece at the drum, and the rest is stretched evenly
        double fresh = piece == 0 ? Math.Min(_grown, first) : 0, share = (first - fresh) / (Rest[piece] - fresh);
        Vector3D start = Material(piece, piece), end = piece + 1 < Pieces ? Material(piece + 1, piece) : V[piece + 1];
        for (int i = Pieces; i > piece; i--) { (_loose[i + 1], _keeps[i + 1], _coarse[i + 1]) = (_loose[i], _keeps[i], _coarse[i]); X[i + 1] = X[i]; V[i + 1] = V[i]; Push[i + 1] = Push[i]; Grip[i + 1] = Grip[i]; (Slides[i + 1], Flow[i + 1], _idle[i + 1], Comes[i + 1], Goes[i + 1]) = (Slides[i], Flow[i], _idle[i], Comes[i], Goes[i]); if (i < Pieces) { Rest[i + 1] = Rest[i]; _short[i + 1] = _short[i]; Tension[i + 1] = Tension[i]; _taut[i + 1] = _taut[i]; } }
        double less = _short[piece];
        (_short[piece], _short[piece + 1]) = (less * share, less * (1 - share));
        Rest[piece + 1] = Rest[piece] - first; Tension[piece + 1] = Tension[piece]; _taut[piece + 1] = _taut[piece];
        Rest[piece] = first;
        X[piece + 1] = X[piece] + (X[piece + 2] - X[piece]) * share;
        V[piece + 1] = start + (end - start) * share;
        // At the drum the material already runs out while the half piece there still counted with the grid. Now a node has it, so the grid must have pushed it off:
        // without this half of the recoil was missing, and a ship that let its cable out and in again and again was driven along by it (test AnchorOwn).
        if (piece == 0) _kickA -= (V[1] * (first + Rest[1]) - V[0] * Rest[1] - end * first) * (_mu / 2);
        (_loose[piece + 1], _keeps[piece + 1], _coarse[piece + 1]) = (0, 0, false); Push[piece + 1] = default; Grip[piece + 1] = default; (Slides[piece + 1], Flow[piece + 1], _idle[piece + 1]) = (false, 0, 0);
        Pieces++;
    }

    /// <summary>Takes out the node between this piece and the next. Its momentum goes to its two neighbours, a grid included.</summary>
    private void Join(int piece)
    {
        int node = piece + 1;
        double both = Rest[piece] + Rest[node], right = Math.Clamp(Rest[piece] / both, 0, 1), mass = Math.Max(0, _mu * both / 2);
        var speed = Material(node);
        void Give(int to, double m)
        {
            int side = Math.Min(to, node);
            if (to == 0) _kickA += (speed - V[0]) * m;
            else if (to == Pieces) _kickB += (speed - V[Pieces]) * m;
            else Mix(to, side, speed, m, Math.Max(0, Slides[to] ? _mu * Rest[side] / 2 : Mass(to)) + m);
        }
        Give(node + 1, mass * right);
        Give(piece, mass * (1 - right));
        // Two joined pieces cut the corner between them. That little is missing at first and comes back within a second; at once, the cable would drop and catch. One that is loose anyway has nothing to drop:
        // counted there too, a crumpled cable wound in fast lacked more than it had in the end, and a loose piece pulled with 300 kN (test OutletHome).
        double way = (X[node] - X[piece]).Length() + (X[node + 1] - X[node]).Length(), loose = Math.Max(Tension[piece], Tension[node]) > 1e-4 * _strength ? 0 : Math.Max(0, both - _short[piece] - _short[node] - way);
        double corner = Math.Clamp(way - (X[node + 1] - X[piece]).Length() - loose, 0, both / 4);
        _short[piece] += _short[node] + corner;
        Rest[piece] = both; Tension[piece] = Math.Min(Tension[piece], Tension[node]); _taut[piece] &= _taut[node];
        for (int i = node; i < Pieces; i++) { (_loose[i], _keeps[i], _coarse[i]) = (_loose[i + 1], _keeps[i + 1], _coarse[i + 1]); X[i] = X[i + 1]; V[i] = V[i + 1]; Push[i] = Push[i + 1]; Grip[i] = Grip[i + 1]; (Slides[i], Flow[i], _idle[i], Comes[i], Goes[i]) = (Slides[i + 1], Flow[i + 1], _idle[i + 1], Comes[i + 1], Goes[i + 1]); if (i + 1 < Pieces) { Rest[i] = Rest[i + 1]; _short[i] = _short[i + 1]; Tension[i] = Tension[i + 1]; _taut[i] = _taut[i + 1]; } }
        Pieces--;
    }

    // ------------------------------------------------------------------------------------------------ one tick

    /// <summary>Everything that is known before the pull: where the pieces are, weight, stiffness against bending, how far the grids give way. Pushes the grids by the cable's load on them.</summary>
    public void Prepare(Tether t, Span<BodyState> bodies, double h, double mobility, TetherSettings s)
    {
        ref var a = ref bodies[t.BodyA]; ref var b = ref bodies[t.BodyB];
        int n = Pieces;
        double length = t.RestLength;
        (_h, _ea, _strength, _pass, _drum, _firm, _touch, _rub) = (h, s.StiffnessN, s.MaxTensionN, 0, t.Drum, 1, t.Touch, t.Rub is { Obstacles.Count: > 0 } rub ? rub : null);
        if (_rub == null) t.Rub?.Clear();
        BeginBorders();
        (_endA, _endB, LateOnA, LateOnB) = (t.BodyA, t.BodyB, default, default);
        _looked = _kept = _back = false; _since = 0; _most = s.MaxPasses; _passes = Math.Max(1, _most / 3);
        if (_drum != null) _drum.Slips = false;
        Follow(V, bodies);
        X[0] = t.PointA; X[n] = t.PointB;
        V[0] = a.VelocityAt(t.PointA); V[n] = b.VelocityAt(t.PointB);
        _yaa = Mobility(a, t.PointA, t.PointA); _ybb = _touch?.Give ?? Mobility(b, t.PointB, t.PointB);
        bool same = t.BodyA == t.BodyB;
        _yab = same ? Mobility(a, t.PointA, t.PointB) : default; _yba = same ? Mobility(a, t.PointB, t.PointA) : default;
        double k = _ea / length;
        // Friction inside the rope when it stretches, set by the grids that bounce on it as for a straight cable; without any that can, by the cable itself.
        double bounces = mobility > 0 ? 1 / (1 / mobility + _mu * length / 3) : 1 / (_mu * length);
        _time = 2 * s.DampingRatio / Math.Sqrt(k * bounces);      // damping = stiffness times this

        double along = 0;
        for (int i = 0; i <= n; i++)
        {
            double u = along / length;
            var offset = X[i] - (t.PointA + (t.PointB - t.PointA) * u);
            _frame[i] = V[0] + (V[n] - V[0]) * u + (a.W + (b.W - a.W) * u).Cross(offset);
            if (i > 0 && i < n) _free[i] = V[i] + (t.GravityA + (t.GravityB - t.GravityA) * u) * h + Push[i] / Mass(i);
            if (i < n) along += Rest[i];
        }
        // half of the outermost pieces has no node of its own: the grid carries its weight
        _loadA = t.GravityA * (_mu * Rest[0] / 2 * h) + _kickA;
        _loadB = t.GravityB * (_mu * Rest[n - 1] / 2 * h) + _kickB;
        if (t.Wind is { } wind && wind.Blows != default) Blow(wind, b.V);

        for (int i = 0; i < n; i++)
        {
            var d = X[i + 1] - X[i];
            _len[i] = d.Length();
            _start[i] = _n[i] = _len[i] > 1e-9 ? d / _len[i] : new Vector3D(1, 0, 0);
            // Which way a piece already turns does not count as turning it: its pull follows only what this tick changes. Else every swing would fade.
            Vector3D turning = V[i + 1] - V[i], whole = _frame[i + 1] - _frame[i], own = turning - whole;
            own -= _start[i] * Vector3D.Dot(own, _start[i]);
            double wild = own.Length() * h / Math.Max(_len[i], 1e-3 * Rest[i]) / WildTurn;
            var before = turning * (1 - Math.Min(wild * wild, 1));
            _rel[i] = _before[i] = before - _start[i] * Vector3D.Dot(before, _start[i]);
        }
        Bend(s.BendingNm2, t.FallsA, t.FallsB);
        BeginSlides(_rub?.Friction ?? 0);
        _soft = Math.PI * Math.PI * s.BendingNm2;      // a piece that is pushed together resists like a bent rod: soft, and long before the rope would
        if (_rub != null) { (_rub.FallsA, _rub.FallsB) = (t.FallsA, t.FallsB); if (_rub.Goes is { } goes) Follow(V, goes); _rub.Begin(this, _rub.Goes is { } settled ? settled.AsSpan(0, bodies.Length) : bodies, h, _ea / PieceLength); _rub.Straighten(V); if (_rub.Goes != null) Follow(V, bodies); }
        // Dug out of ground that came over it, all that holds it is new at once: that took up to 50 passes in the first tick, and what 20 of them had found threw a node at 39 m/s.
        if (_rub is { Inside: > 0 }) _most = 3 * _passes;
        a.Push(t.PointA, _loadA);
        b.Push(t.PointB, _loadB);
        _ja = _jb = _atA = _atB = default;
        // The first solution is measured against this: all goes on as it did, and nothing pulls. Without that it was taken as it came, and in a cable that is thrown about the springs are far from straight
        // lines right in the first pass: the others then had to find their way back from a state with a hundred times the energy.
        for (int i = 1; i < n; i++) _at[i] = V[i];
        (_at[0], _at[n]) = (a.VelocityAt(t.PointA), b.VelocityAt(t.PointB));
        Follow(_at, bodies);
        _atTurn = _turned;
        for (int i = 0; i < n; i++)
        {
            double expected = Math.Max(0, Tension[i]);
            _pull[i] = Pull(i, _len[i], _taut[i], out double firm);
            if (i == 0) (_firm, _extra) = (firm, _seen);
            _ends[i] = _len[i];
            Tension[i] = _lateral[i] = Math.Max(expected, _pull[i]);       // the pull of the last tick is the best guess for how stiff the piece is sideways
        }
        Factor();
        for (int i = 0; i < n; i++) Tension[i] = 0;
    }

    /// <summary>
    /// How firmly a piece this long resists being pushed together, N/m: like a rod that gives way sideways. A stub is no slender rod, and beside an edge its length is another one in every tick: by the third
    /// power of that, 2 cm of Heavy cable pushed together by 4 mm held 94 kJ that nobody had put in (DragHunt 80). Below this share of a piece it gets no firmer.
    /// </summary>
    private double Rod(double length) { double l = Math.Max(length, Stub * PieceLength); return _soft / (l * l * l); }
    private const double Stub = 0.125;

    /// <summary>
    /// The pull in a piece that is this long at the end of the tick, N. Its inner friction follows only the change of its stretch: on the way from slack to
    /// taut there is none, so the pull begins at nothing and without a jump.
    /// </summary>
    private double Pull(int i, double length, bool taut, out double firm)
    {
        double l = Rest[i], stretch = length - (l - _short[i]) - _give[i];
        firm = 1;
        if (i == 0) _seen = 0;
        if (i == _weak)
        {
            firm = 0;
            return i == 0 && _drum != null ? _drum.Pull(_strength, 0, _h, out _seen, out _) : _strength;
        }
        if (!taut) return Math.Min(0, stretch) * Rod(l);
        double before = Math.Max(0, _len[i] - (l - _short[i] - (i == 0 ? _grown : 0)));
        double pull = _ea / l * (stretch + _time / _h * (stretch - before));
        return i == 0 && _drum != null ? _drum.Pull(pull, _ea / l * (_h + _time), _h, out _seen, out firm) : pull;
    }

    /// <summary>How the point gives way to an impulse at another point of the same body.</summary>
    internal static Matrix3 Mobility(in BodyState body, Vector3D at, Vector3D from)
    {
        if (body.InvMass <= 0) return default;
        Vector3D r = at - body.Com, q = from - body.Com;
        Vector3D Give(in BodyState o, Vector3D j) => j * o.InvMass + o.SpinFrom(q.Cross(j)).Cross(r);
        return Matrix3.Columns(Give(body, new(1, 0, 0)), Give(body, new(0, 1, 0)), Give(body, new(0, 0, 1)));
    }

    /// <summary>
    /// Stiffness against bending, as in a real wire rope: small against pull, but it is what makes a slack cable lie in curves. The force follows from the bend
    /// at the END of the tick, like everything else here: the energy of all bends is a sum of squares of the nodes' places, so whatever the stiffness, the tick
    /// can only lose energy to it. Each bend pushes three nodes with forces that add up to nothing, the fixings included.
    ///
    /// A bent cable that turns as a whole does not bend any further. So the bends are measured in a frame that turns with the cable: the one in which they
    /// change least. How fast it turns is one more unknown of the same solution. Without it the force would lag behind the turning and brake every spin; with
    /// the turning of the last tick instead, a curved cable would resist every change of its turning as if it were heavier than it is.
    ///
    /// The frame follows the directions of the pieces too, by a hundredth (<see cref="Hold"/>). In an almost straight cable the bends are only noise and point
    /// anywhere: a frame that followed them alone spun at will, their force came a tick late, and a light load on a short stiff cable never came to rest.
    /// </summary>
    /// <param name="fallsA">What the fixings still get to move in this tick besides their speed (<see cref="Tether.FallsA"/>).</param>
    private void Bend(double stiffness, Vector3D fallsA, Vector3D fallsB)
    {
        int n = Pieces;
        Array.Clear(_gain0); Array.Clear(_gain1);
        _bends = stiffness > 0;
        _turns = false;
        _turn = _turned = default;
        if (!_bends) return;
        Matrix3 all = default;
        Vector3D turning = default, driven = default;
        for (int i = 0; i <= n; i++) _bend[i] = default;
        for (int i = 1; i < n; i++)
        {
            double before = _before1[i] = 1 / Rest[i - 1], after = _after1[i] = 1 / Rest[i];
            Vector3D bend = _curve[i] = (X[i + 1] - X[i]) * after - (X[i] - X[i - 1]) * before, speed = (V[i + 1] - V[i]) * after - (V[i] - V[i - 1]) * before;
            double bends = Bends(i, bend, out double part1, out double part2), stiff = _stiff[i] = stiffness / bends;
            Vector3D falls = (i == 1 ? fallsA * before : default) + (i == n - 1 ? fallsB * after : default), push = _pushes[i] = (bend + falls * _h) * (stiff * _h);
            driven += bend.Cross(falls) * stiff;
            _bend[i - 1] += push * before; _bend[i] -= push * (before + after); _bend[i + 1] += push * after;
            all += Matrix3.Diagonal(stiff * bend.LengthSquared()) - Matrix3.Along(bend, stiff);
double own = stiffness * bend.LengthSquared() / 2; (_gain1[i - 1], _bent1[i - 1], _part1[i - 1], _gain0[i], _bent0[i], _part0[i]) = (part1 > 0 ? own : 0, bends, part1, part2 > 0 ? own : 0, bends, part2);
            turning += bend.Cross(speed) * stiff;
        }
        // How fast this would brake the turning of the cable without the frame, 1/s. A cable that is as good as straight does not need one.
        Vector3D middle = default;
        for (int i = 0; i <= n; i++) middle += X[i];
        middle /= n + 1;
        double inertia = 0;
        for (int i = 1; i < n; i++) inertia += Mass(i) * (X[i] - middle).LengthSquared();
        if (!(all.Trace / 2 * _h > Unfelt * inertia)) return;
        _turns = true;
        for (int i = 0; i <= n; i++) _lean[i] = default;
        for (int i = 1; i < n; i++)
        {
            var push = _curve[i] * (_stiff[i] * _h * _h);
            _lean[i - 1] += push * _before1[i]; _lean[i] -= push * (_before1[i] + _after1[i]); _lean[i + 1] += push * _after1[i];
        }
        for (int i = 0; i < n; i++)
        {
            double one = 1 / Rest[i], hold = _hold[i] = Hold * stiffness * one;
            Vector3D way = _along[i] = (X[i + 1] - X[i]) * one, push = way * (hold * one * _h * _h);
            _lean[i] -= push; _lean[i + 1] += push;
            all += Matrix3.Diagonal(hold * way.LengthSquared()) - Matrix3.Along(way, hold);
            turning += way.Cross(V[i + 1] - V[i]) * (hold * one);
            var falls = (i == n - 1 ? fallsB : default) - (i == 0 ? fallsA : default);
            var against = falls * (hold * one * one * _h * _h);
            _bend[i] -= against; _bend[i + 1] += against;
            driven += way.Cross(falls) * (hold * one);
        }
        _driven = driven * (_h * _h);
        all += Matrix3.Diagonal(1e-6 * all.Trace);      // a straight cable cannot tell how it turns about itself
        _turned = all.Inverse() * turning;
        double wild = _turned.Length() * _h / WildTurn;
        _turnStiff = all * (_h * _h / Math.Max(1 - wild * wild, 1e-3));      // turning so fast that a tick is too long for it: there the plain, braked solution is the safe one
    }

    /// <summary>
    /// Eliminates the inner nodes, with every piece as a spring about the state it was last found in (Newton's method). Pull ties each node to the next,
    /// bending also to the next but one. The far end goes through the same steps as one more node, only without being eliminated.
    /// </summary>
    private void Factor()
    {
        int n = Pieces;
        double h = _h;
        for (int i = 0; i < n; i++)
        {
            double l = Rest[i], k = _taut[i] ? _ea / l : Rod(l), side = h * h * Math.Max(0, Tension[i]) / Math.Max(_ends[i], 1e-3 * l);      // by the length at the end: where the material runs off, only a stub is left of it, and a small step turns that a lot
            _axial[i] = h * (h * k + (_taut[i] ? k * _time : 0)) * (i == _weak ? 0 : i == 0 && _taut[i] ? _firm : 1);
            _k[i] = Matrix3.Along(_n[i], _axial[i] - side) + Matrix3.Diagonal(side);
            _p[i] = _n[i] * (h * _pull[i] + _axial[i] * _give[i] / h) - _k[i] * _rel[i];
            if (_turns) _k[i] += Matrix3.Diagonal(_hold[i] * h * h / (l * l));
        }
        if (_rub != null)
        {
            Array.Clear(_rubAt, 0, n + 1); Array.Clear(_rubBetween, 0, n); Array.Clear(_rubPush, 0, n + 1);
            ClearBorders();
            _rub.Share(_rubAt, _rubBetween, _rubPush, this);
        }
        _aa = _k[0];
        // of the bends at the last node, this one and the next: how stiff within a tick
        double b0 = 0, b1 = _bends ? _stiff[1] * h * h : 0, sum1 = _bends ? _before1[1] + _after1[1] : 0;
        Matrix3 to = _k[0], a1 = default, a2 = default;       // to end A, from the last node and the one before
        if (_rub != null) { _aa += _rubAt[0]; to -= _rubBetween[0]; }
        Matrix3 turn = default, w1 = default, w2 = default;       // to the turning of the whole, from this node, the last one and the one before
        _ww = _turnStiff;
        if (_turns) _wa = Matrix3.Cross(_lean[0], 1);              // turned: what the turning does to end A
        if (_bends) { _aa += Matrix3.Diagonal(b1 * _before1[1] * _before1[1]); to += Matrix3.Diagonal(b1 * _before1[1] * sum1); }
        for (int i = 1; i <= n; i++)
        {
            // the node itself: its mass, its two pieces, the bends at it and at its neighbours
            var d = i < n ? _k[i - 1] + _k[i] + Grip[i] : _k[n - 1];
            double own = i < n ? Mass(i) : 0, far = 0;
            var next = i < n ? _k[i] : default;
            if (_rub != null) { d += _rubAt[i]; if (i < n) next -= _rubBetween[i]; }
            if (_bends)
            {
                double b2 = i + 1 < n ? _stiff[i + 1] * h * h : 0;
                if (i > 1) own += b0 * _after1[i - 1] * _after1[i - 1];
                if (i < n)
                {
                    own += b1 * sum1 * sum1;
                    double tie = b1 * _after1[i] * sum1;
                    if (b2 > 0)
                    {
                        double sum2 = _before1[i + 1] + _after1[i + 1];
                        own += b2 * _before1[i + 1] * _before1[i + 1];
                        tie += b2 * _before1[i + 1] * sum2;
                        far = -b2 * _before1[i + 1] * _after1[i + 1];
                        sum1 = sum2;
                    }
                    next.Xx += tie; next.Yy += tie; next.Zz += tie;
                }
                if (i == 2) { double skip = -b0 * _before1[1] * _after1[1]; to.Xx += skip; to.Yy += skip; to.Zz += skip; }        // the first bend ties end A to the second node as well
                (b0, b1) = (b1, b2);
            }
            d.Xx += own; d.Yy += own; d.Zz += own;
            if (_turns) turn = Matrix3.Cross(_lean[i], -1);
            if (i > 1)
            {
                // what the last node, already eliminated, passes on
                ref readonly var tied = ref _to[i - 1];
                var q = _inverse[i - 1] * tied;
                d -= Matrix3.TurnedTimes(tied, q);
                to += Matrix3.TurnedTimes(q, a1);
                if (_bends)
                {
                    if (_far[i - 1] != 0) next += q.Turned * _far[i - 1];
                    bool skips = i > 2 && _far[i - 2] != 0;
                    var reach = skips ? _inverse[i - 2] * _far[i - 2] : default;
                    if (skips) { d -= reach * _far[i - 2]; to += reach * a2; }
                    if (_turns)
                    {
                        turn += Matrix3.TurnedTimes(q, w1);
                        if (skips) turn += reach * w2;
                    }
                }
            }
            if (_cols > 0) PassOn(i, i > 1 ? _inverse[i - 1] * _to[i - 1] : default, i > 2 && _bends && _far[i - 2] != 0, i > 2 ? _inverse[i - 2] * _far[i - 2] : default);
            if (i == n) { _bb = d; break; }
            _far[i] = far; _to[i] = next; _b[i] = to;
            _inverse[i] = d.Inverse();
            var give = _inverse[i] * to;
            _aa -= Matrix3.TurnedTimes(to, give);
            if (_turns)
            {
                _w[i] = turn;
                _wa += Matrix3.TurnedTimes(turn, give);
                _ww -= Matrix3.TurnedTimes(turn, _inverse[i] * turn);
                (w2, w1) = (w1, turn);
            }
            if (_cols > 0) Eliminate(i, to, turn);
            (a2, a1, to) = (a1, to, default);
        }
        var ba = to;
        if (_turns)
        {
            _wb = turn.Turned;
            _ww = _ww.Inverse();
            if (_cols > 0) EliminateTurning(turn);
            var give = _ww * _wa;
            _aa -= Matrix3.TurnedTimes(_wa, give);
            ba += turn * give;
            _bb -= turn * (_ww * _wb);
        }
        if (_slid > 0) FactorSlides(ref ba);
        if (_cols > 0) { if (_slid > 0) EliminateSlides(); EndBorders(); }
        _ab = ba.Turned;

        // impulses = r - S (w + Y impulses)  =>  (1 + S Y) impulses = r - S w,   S = [aa, -ab; -ba, bb]
        Span<double> f = stackalloc double[36];
        Put(f, 0, 0, _aa * _yaa - _ab * _yba); Put(f, 0, 3, _aa * _yab - _ab * _ybb);
        Put(f, 3, 0, _bb * _yba - ba * _yaa); Put(f, 3, 3, _bb * _ybb - ba * _yab);
        for (int i = 0; i < 6; i++) f[i * 7] += 1;
        Invert(f, _m);
        Fill();
    }

    /// <summary>The impulses on the nodes, carried through the elimination that <see cref="Factor"/> prepared.</summary>
    private void Fill()
    {
        int n = Pieces;
        _ra = _p[0];
        if (_bends) _ra -= _bend[0];
        if (_rub != null) _ra += _rubPush[0];
        _rw = _turns ? _driven : default;
        for (int c = 0; c < _slid; c++) _c0[c] = 0;
        for (int c = 0; c < _cols; c++) _rk[c] = _rkOwn[c];
        Vector3D last = default, before = default;       // of the last two nodes: their impulse times how they give way
        for (int i = 1; i <= n; i++)
        {
            var right = i < n ? _free[i] * Mass(i) + _p[i] - _p[i - 1] : -_p[n - 1];
            if (_rub != null) right += _rubPush[i];
            if (_bends) right -= _bend[i];
            if (i < n && _slid > 0) Less(_c0.AsSpan(0, _wide), Of(_replies, i), -right);
            if (_bends && i > 2) right += before * _far[i - 2];
            if (i > 1) right += Matrix3.TurnedTimes(_to[i - 1], last);
            if (i == n) { _rb = right; break; }
            _a[i] = right;
            (before, last) = (last, _inverse[i] * right);
            _ra += Matrix3.TurnedTimes(_b[i], last);
            if (_turns) _rw += Matrix3.TurnedTimes(_w[i], last);
            for (int c = 0; c < _cols; c++) if (_firstTied[c] <= i) _rk[c] += Matrix3.TurnedTimes(_z[c][i], last);
        }
        if (_turns)
        {
            var turn = _ww * _rw;
            for (int c = 0; c < _cols; c++) _rk[c] += Matrix3.TurnedTimes(_wk[c], turn);
            _ra += Matrix3.TurnedTimes(_wa, turn);
            _rb += Matrix3.TurnedTimes(_wb, turn);
        }
        if (_slid > 0) FillSlides();
    }

    private static void Put(Span<double> f, int row, int column, in Matrix3 m)
    {
        int i = row * 6 + column;
        (f[i], f[i + 1], f[i + 2], f[i + 6], f[i + 7], f[i + 8], f[i + 12], f[i + 13], f[i + 14]) = (m.Xx, m.Xy, m.Xz, m.Yx, m.Yy, m.Yz, m.Zx, m.Zy, m.Zz);
    }

    private static void Invert(Span<double> f, double[] result)
    {
        Array.Clear(result);
        for (int i = 0; i < 6; i++) result[i * 7] = 1;
        for (int c = 0; c < 6; c++)
        {
            int p = c;
            for (int i = c + 1; i < 6; i++) if (Math.Abs(f[i * 6 + c]) > Math.Abs(f[p * 6 + c])) p = i;
            if (p != c) for (int j = 0; j < 6; j++) { (f[p * 6 + j], f[c * 6 + j]) = (f[c * 6 + j], f[p * 6 + j]); (result[p * 6 + j], result[c * 6 + j]) = (result[c * 6 + j], result[p * 6 + j]); }
            double s = 1 / f[c * 7];
            for (int j = 0; j < 6; j++) { f[c * 6 + j] *= s; result[c * 6 + j] *= s; }
            for (int i = 0; i < 6; i++)
            {
                double q = f[i * 6 + c];
                if (i == c || q == 0) continue;
                for (int j = 0; j < 6; j++) { f[i * 6 + j] -= q * f[c * 6 + j]; result[i * 6 + j] -= q * result[c * 6 + j]; }
            }
        }
    }

    /// <summary>One step of agreeing with the other cables: the exact impulses at both ends for what the others do now. Returns by how much they changed.</summary>
    public double Relax(Tether t, Span<BodyState> bodies, out double size)
    {
        ref var a = ref bodies[t.BodyA]; ref var b = ref bodies[t.BodyB];
        Vector3D wa = a.VelocityAt(t.PointA) - _yaa * _ja - _yab * _jb, wb = _touch?.Alone(bodies, _jb) ?? b.VelocityAt(t.PointB) - _yba * _ja - _ybb * _jb;     // as if this cable were not there
        Vector3D ra = _ra - _aa * wa + _ab * wb, rb = _rb + _ab.Turned * wa - _bb * wb;
        var m = _m;
        Vector3D Row(int i) => new(
            m[i] * ra.X + m[i + 1] * ra.Y + m[i + 2] * ra.Z + m[i + 3] * rb.X + m[i + 4] * rb.Y + m[i + 5] * rb.Z,
            m[i + 6] * ra.X + m[i + 7] * ra.Y + m[i + 8] * ra.Z + m[i + 9] * rb.X + m[i + 10] * rb.Y + m[i + 11] * rb.Z,
            m[i + 12] * ra.X + m[i + 13] * ra.Y + m[i + 14] * ra.Z + m[i + 15] * rb.X + m[i + 16] * rb.Y + m[i + 17] * rb.Z);
        Vector3D ja = Row(0), jb = Row(18), da = ja - _ja, db = jb - _jb;
        a.Push(t.PointA, da);
        double touch = 0;
        if (_touch != null) touch = _touch.Take(bodies, db); else b.Push(t.PointB, db);
        (_ja, _jb) = (ja, jb);
        size = Math.Max(ja.Length(), jb.Length());
        return Math.Max(touch, Math.Max(da.Length(), db.Length()));
    }

    /// <summary>
    /// The speeds of the inner nodes and the pull in every piece. True if that pull does not fit the length the piece really gets, or if a piece became
    /// slack or taut: then all has to be solved again from there. Needed most when a cable snaps straight: a small way of the ends is a long one for the middle.
    /// </summary>
    public bool Settle(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        int n = Pieces;
        Recover(t, bodies);
        _pass++; _since++;
        Give(_sig.AsSpan(0, _slid));
        bool changed = false;
        double most = 0, off = 0, offM = 0, first = 0, any = 0;
        for (int i = 0; i < n; i++)
        {
            Look(i, _next[i + 1] - _next[i], out _, out bool taut, out double pull, out _);
            if (taut != _taut[i]) changed = true;
            if (i == 0) first = pull;
            double wrong = Math.Abs(pull - Tension[i]);
            any = Math.Max(any, wrong);
            offM = Math.Max(offM, wrong / (_ea / Rest[i] * (1 + _time / _h)));
            if (taut) { most = Math.Max(most, pull); off = Math.Max(off, wrong); }
        }
        double rubbed = 0, slid = 0, through = 0;
        if (_rub != null) { rubbed = _rub.Wrong(_next, Tension, n, Exact, out double push, out through) / _h; most = Math.Max(most, push / _h); }
        if (_slid > 0) slid = WrongSlides() / _h;
        // A piece that hangs with no pull at all can be called taut and slack in turns for ever, while all is solved to the newton, every second time (test TouchHeavy, 100 t on a limp cable). Before the passes run out
        // over that, what counts is whether each piece, the slack ones too, was solved with what it really pulls.
        if (changed && _pass >= 3 * _passes - 1 && any <= Exact * most + 1) changed = false;
        bool settled = !changed && off <= Exact * most + 1 && rubbed <= 1 && slid <= Exact * most + 1;
        offM = Math.Max(offM, through);
        // The head first: it begins as if it stuck to what it lies on. The cable's friction would only adapt to that, and back again once the head has found out.
        if (_touch != null && _pass < _most && _touch.Settle(bodies, settled))
        {
            _ybb = _touch.Give;
            settled = _looked = _kept = false;       // another end from here on
            _most = Math.Max(_most, Math.Min(_pass + _passes, 4 * _passes));     // and a new task: it gets its own passes, not what the last one left
        }
        else if (settled && _rub != null && _pass < _most && (Runs(bodies) || !_back && Keep() && _rub.Reload(_next, (FrictionFine * most + 1) * _h, bodies, FrictionRounds) | ReloadSlides((FrictionFine * most + 1) * _h)))
        {
            settled = _looked = false; _since = 0;
            _most = Math.Max(_most, Math.Min(_pass + _passes, 4 * _passes));
        }
        else if (!settled && _rub != null && _since >= 3 && _pass >= Late && _pass < _most && offM < NearlyM && _rub.Rounds < CableTouch.MostRounds && Runs(bodies))
        {   // What it runs into on the way to there is needed anyway. Asked only when all was solved to the last digit, a cable that comes down on many small blocks spent 14 passes for each of them, one after
            // the other, and ran out of passes (the combined test in the game, 2026-12-28, 22:01 to 22:06; test DrapeShip).
            _looked = false; _since = 0;
            _most = Math.Max(_most, Math.Min(_pass + _passes, 4 * _passes));
        }
        else if (!settled && !_back && _kept && _rub != null && !changed && SlideCount >= Many && _pass >= Early && _pass < _most && Math.Max(off, Math.Max(rubbed, slid)) <= Nearly * most && (_rub.Reload(_next, (FrictionFine * most + 1) * _h, bodies, FrictionRounds) | ReloadSlides((FrictionFine * most + 1) * _h)))
        {
            _looked = false; _since = 0;
            _most = Math.Max(_most, Math.Min(_pass + _passes, 4 * _passes));
        }
        if (settled && _drum is { Slips: false, Wanted: < 0 } && _taut[0] && first > _drum.Clutch && _pass < _most)
        {
            _drum.Slips = true;
            settled = _looked = _kept = false;       // another law from here on
        }
        (Off, OffM) = settled ? (0, 0) : (off, offM);
        if (!settled && _pass >= _most && !_back)
        {
            if (_kept) { GoBack(); return true; }
            if (_rub != null) _most = Math.Max(_most, Last * _passes);      // it ran into something late, and there is nothing to go back to: all passes there may be, before a state on the way is given out
        }
        if (settled || _pass >= _most || double.IsNaN(off)) return false;
        if (_pass == 1) { _looked = true; for (int c = 0; c < _slid; c++) _sigAt[c] = Flow[_slot[c]]; }
        double part = _looked ? Step(n, false) : 1;
        // Where a whole step is far too much, a short piece mostly turns by more than it is long: along an arc one gets much further (see Arc.cs).
        bool bow = _looked && part < TooShort && Bow(t, bodies);
        if (bow && Step(n, true) is var further && further > part) part = further; else bow = false;
        _looked = true;
        for (int i = 0; i <= n + _cols; i++) _at[i] = part < 1 ? _at[i] + (_next[i] - _at[i]) * part : _next[i];
        if (bow) for (int i = 1; i < n; i++) _at[i] += _bow[i] * (part * part);
        for (int c = 0; c < _cols; c++) _atQ[c] += (_qk[c] - _atQ[c]) * part;
        _atTurn += (_turn - _atTurn) * part;
        if (bow) _atTurn += _bowTurn * (part * part);
        for (int c = 0; c < _slid; c++) _sigLin[c] = _sigAt[c] += (_sig[c] - _sigAt[c]) * part + (bow ? _bowSig[c] * part * part : 0);
        Give(_sigAt.AsSpan(0, _slid));
        (_atA, _atB) = (_atA + (_ja - _atA) * part, _atB + (_jb - _atB) * part);
        SeePieces();
        // Sideways a piece is as stiff as it pulls: by the pull that was solved, not by the one it would have at the place found on the way. A step sideways makes a piece longer than the solution knows,
        // by little, but a steel cable then pulls with many times the real force, or with nothing: taken from there, the next step was far too stiff or had no hold at all, and passes ran out.
        for (int i = 0; i < n; i++) Tension[i] = _lateral[i] += (Math.Max(0, Tension[i]) - _lateral[i]) * part;
        _rub?.Straighten(_at);
        Factor();
        return true;
    }

    /// <summary>What each piece does with the speeds it is looked at with.</summary>
    private void SeePieces()
    {
        int n = Pieces;
        for (int i = 0; i < n; i++)
        {
            _nextRel[i] = _at[i + 1] - _at[i];
            double length = Look(i, _nextRel[i], out var piece, out _taut[i], out _nextPull[i], out double firm);
            if (i == 0) (_firm, _extra) = (firm, _seen);
            _nextN[i] = length > 1e-9 ? piece / length : _n[i];
            _ends[i] = length;
        }
        (_rel, _nextRel) = (_nextRel, _rel); (_pull, _nextPull) = (_nextPull, _pull); (_n, _nextN) = (_nextN, _n);
    }

    /// <summary>Does it run into something that was not known? Then a solution from before is none any more.</summary>
    private bool Runs(ReadOnlySpan<BodyState> bodies)
    {
        if (!_rub!.Again(this, _next, bodies)) return false;
        _kept = false;
        return true;
    }

    private Vector3D[] _wayOld = [], _wayTo = [], _waySolved = [];
    private bool _kept, _back;       // there is a solution to go back to; it was gone back to in this tick
    private Vector3D[] _keptAt = [], _keptQ = [];
    private double[] _keptPull = [], _keptSig = [];
    private Vector3D _keptA, _keptB, _keptTurn;

    /// <summary>
    /// All is solved, and only friction may go by other pushes now. That is one more round, and it may run out of passes: a coil on a rotor that goes loose has pieces go slack and taut by the dozen with each. What was given
    /// out then was a state on the way, with up to 8 GN at a contact (the third combined test in the game, 2026-12-29, 04:37; test RotorCoil). So the solution there is stays known until there is a better one.
    /// </summary>
    private bool Keep()
    {
        int n = Pieces, all = n + 1 + _cols;
        if (_keptAt.Length < all) _keptAt = new Vector3D[2 * all];
        if (_keptQ.Length < _cols) _keptQ = new Vector3D[2 * _cols];
        if (_keptPull.Length < n) _keptPull = new double[2 * n];
        if (_keptSig.Length < _slid) _keptSig = new double[MostSlides];
        Array.Copy(_next, _keptAt, all); Array.Copy(_qk, _keptQ, _cols); Array.Copy(Tension, _keptPull, n); Array.Copy(_sig, _keptSig, _slid);
        (_keptA, _keptB, _keptTurn) = (_ja, _jb, _turn);
        _rub!.KeepLoads(); KeepSlides();
        return _kept = true;
    }

    /// <summary>The round of friction ran out of passes. Back to the solution before it: friction goes by the pushes that one was solved with, as it does after the last round there may be. It is solved again from there, for the other cables may have moved on.</summary>
    private void GoBack()
    {
        int n = Pieces;
        Array.Copy(_keptAt, _at, n + 1 + _cols); Array.Copy(_keptQ, _atQ, _cols); Array.Copy(_keptSig, _sigAt, _slid); Array.Copy(_keptSig, _sigLin, _slid);
        (_atA, _atB, _atTurn) = (_keptA, _keptB, _keptTurn);
        _rub!.KeptLoads(); KeptSlides();
        Give(_sigAt.AsSpan(0, _slid));
        SeePieces();
        for (int i = 0; i < n; i++) Tension[i] = _lateral[i] = Math.Max(0, _keptPull[i]);
        _rub.Straighten(_at);
        (_back, _looked, _since) = (true, true, 0);
        _most = _pass + _passes / 2;
        Factor();
    }

    /// <summary>A piece whose ends move apart like this: how long it is at the end of the tick, and what it then really pulls.</summary>
    private double Look(int i, Vector3D rel, out Vector3D piece, out bool taut, out double pull, out double firm)
    {
        piece = _start[i] * _len[i] + (rel - _before[i]) * _h;
        double length = piece.Length();
        pull = Pull(i, length, true, out firm);
        taut = pull > 0;
        if (!taut) pull = Pull(i, length, false, out firm);
        return length;
    }

    /// <summary>
    /// How much of the way from the last speeds to the newly solved ones to go, 0..1. The pull of a piece is nothing, then steep, then nearly flat where the
    /// drum gives way: whole steps can jump to and fro over the steep part for ever. But it never falls when the piece gets longer. So the energy of the tick
    /// has one lowest point, every step leads down towards it, and going to the lowest point on the way always gets closer.
    /// </summary>
    /// <param name="bow">Not straight but along the arc that <see cref="Bow"/> has found.</param>
    private double Step(int n, bool bow)
    {
        // what is moved resists the change with its mass, the grids included
        double heavy = Vector3D.Dot(_next[0] - _at[0], _ja - _atA) + Vector3D.Dot(_next[n] - _at[n], _jb - _atB);
        for (int c = 0; c < _cols; c++) if (Tied(c)) heavy += Vector3D.Dot(_next[n + 1 + c] - _at[n + 1 + c], _qk[c] - _atQ[c]);
        heavy = Math.Max(0, heavy);
        for (int c = 0; c < _slid; c++) { double more = _sig[c] - _sigAt[c]; heavy += more * (2 * Vector3D.Dot(_along2[c], _next[_slot[c]] - _at[_slot[c]]) + _runsWith[c] * more); }
        for (int i = 1; i < n; i++) { var d = _next[i] - _at[i]; heavy += Mass(i) * d.LengthSquared() + Vector3D.Dot(d, Grip[i] * d); }
        if (_bends)      // and so do the bends, whose energy is a square as well
        {
            var turn = _turn - _atTurn;
            for (int i = 1; i < n; i++)
                heavy += _stiff[i] * _h * _h * ((_next[i + 1] - _at[i + 1] - _next[i] + _at[i]) * _after1[i] - (_next[i] - _at[i] - _next[i - 1] + _at[i - 1]) * _before1[i] - turn.Cross(_curve[i]) + (_slid > 0 ? OnlyRuns(i, _sig, _sigAt) : default)).LengthSquared();
            for (int i = 0; i < n && _turns; i++)
                heavy += _hold[i] * _h * _h * ((_next[i + 1] - _at[i + 1] - _next[i] + _at[i]) / Rest[i] - turn.Cross(_along[i])).LengthSquared();
        }
        for (int c = 0; c < _slid; c++) _ways[c] = _sig[c] - _sigAt[c];
        double across = 0, own = 0;
        if (bow) (across, own) = Resists(n);
        // what does not hang on how far it goes
        if (_wayOld.Length < n) (_wayOld, _wayTo, _waySolved) = (new Vector3D[2 * n], new Vector3D[2 * n], new Vector3D[2 * n]);
        for (int i = 0; i < n; i++)
        {
            Vector3D old = _at[i + 1] - _at[i], way = _next[i + 1] - _next[i] - old, solved = _p[i] + _k[i] * (old + way);
            if (_turns) solved -= (old + way) * (_hold[i] * _h * _h / (Rest[i] * Rest[i]));
            if (_slid > 0) solved -= _n[i] * (_axial[i] * Into(i, _sig));
            (_wayOld[i], _wayTo[i], _waySolved[i]) = (old, way, solved);
        }
        _rub?.Steps(_at, _next);
        double Slope(double part)
        {
            double sum = -(1 - part) * heavy, twice = 2 * part;
            if (bow) sum += part * part * across - twice * (1 - part) * across + twice * part * part * own;
            for (int c = 0; c < _slid; c++)
            {
                _runs[c] = _sigAt[c] + _ways[c] * part + (bow ? _bowSig[c] * part * part : 0);
                sum += (_ways[c] + (bow ? _bowSig[c] * twice : 0)) * (Holds(c, _runs[c], out _) - _f0[c] - _f1[c] * _sig[c]);
            }
            Give(_runs.AsSpan(0, _slid));
            for (int i = 0; i < n; i++)
            {
                Vector3D way = _wayTo[i], solved = _waySolved[i], there = _wayOld[i] + way * part;
                double more = _slid > 0 ? Into(i, _ways) : 0;
                if (bow) { var bent = _bow[i + 1] - _bow[i]; there += bent * (part * part); way += bent * twice; if (_slid > 0) more += Into(i, _bowSig) * twice; }
                double length = Look(i, there, out var piece, out _, out double pull, out _);
                sum += Vector3D.Dot(way, (length > 1e-9 ? piece * (pull * _h / length) : default) - solved);
                if (more != 0) sum -= more * (_h * (pull - Tension[i]) + Refused(i, _runs));      // the more runs into a piece, the less it pulls
            }
            return _rub == null ? sum : sum + _rub.Slope(part, bow ? _bow : null);
        }
        double low = 0, high = 1, atLow = Slope(0), atHigh = Slope(1), enough = (Tangled ? .1 : .02) * Math.Abs(atLow);     // over many edges a look at one place costs as much as a third of a pass
        if (!(atLow < 0) || !(atHigh > 5 * enough)) return 1;
        double part = 1;
        for (int i = 0, side = 0; i < 24; i++)
        {
            part = Math.Clamp((low * atHigh - high * atLow) / (atHigh - atLow), low + .02 * (high - low), high - .02 * (high - low));
            double at = Slope(part);
            if (Math.Abs(at) <= enough) break;
            if (at < 0) { (low, atLow) = (part, at); if (side < 0) atHigh /= 2; side = -1; }
            else { (high, atHigh) = (part, at); if (side > 0) atLow /= 2; side = 1; }
        }
        return part;
    }

    /// <summary>
    /// The passes ran out. The last solution is one of springs that are straight lines: a piece that turns as well gets longer than it knows, and a steel cable stretched by a finger's width holds the energy
    /// of a car. So the tick ends where the energy is lowest on the way to it, as every pass before did. All on that way is a mixture of two solutions, each with all its momentum, and so has it too.
    /// </summary>
    public void StepBack(Tether t, Span<BodyState> bodies)
    {
        if (Off + OffM <= 0 || !_looked) return;
        double part = Step(Pieces, false), less = part - 1;
        if (part >= 1) return;
        Vector3D da = (_ja - _atA) * less, db = (_jb - _atB) * less;
        bodies[t.BodyA].Push(t.PointA, da);
        if (_touch != null) _touch.Take(bodies, db); else bodies[t.BodyB].Push(t.PointB, db);
        _ja += da; _jb += db;
        for (int c = 0; c < _cols; c += 2)
        {
            Vector3D push = (_qk[c] - _atQ[c]) * less, turn = (_qk[c + 1] - _atQ[c + 1]) * less;
            _qk[c] += push; _qk[c + 1] += turn;
            bodies[_rub!.SlotBody(c / 2)].Turn(push, turn);
        }
        for (int i = 1; i < Pieces; i++) _next[i] = _at[i] + (_next[i] - _at[i]) * part;
        for (int c = 0; c < _slid; c++) _sig[c] = _sigAt[c] + (_sig[c] - _sigAt[c]) * part;
        for (int i = 0; i < Pieces; i++) Tension[i] = _pull[i] + (Tension[i] - _pull[i]) * part;
    }

    /// <summary>What the bodies do now, at the fixings and where it lies on them.</summary>
    public void SeeEnds(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        (_next[0], _next[Pieces]) = (bodies[t.BodyA].VelocityAt(t.PointA), bodies[t.BodyB].VelocityAt(t.PointB));
        Follow(_next, bodies);
    }

    /// <summary>What was found is where the search goes on from, once friction is there as well.</summary>
    public void Mark()
    {
        Array.Copy(_next, _at, Pieces + 1 + _cols);
        Array.Copy(_qk, _atQ, _cols);
        Array.Copy(_sig, _sigAt, _slid);
        (_atA, _atB, _atTurn, _looked, _kept, _back) = (_ja, _jb, _turn, true, false, false);
        _most = Math.Max(_most, _pass + _passes);
    }

    /// <summary>All friction of the tick is on the grids now: how fast they are with it.</summary>
    public void Rubbed(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        (_at[0], _at[Pieces]) = (bodies[t.BodyA].VelocityAt(t.PointA), bodies[t.BodyB].VelocityAt(t.PointB));
        Follow(_at, bodies);
    }

    /// <summary>The speeds of the inner nodes and the pull in every piece, from what the grids do.</summary>
    public void Recover(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        int n = Pieces;
        _next[0] = bodies[t.BodyA].VelocityAt(t.PointA); _next[n] = bodies[t.BodyB].VelocityAt(t.PointB);
        Follow(_next, bodies);
        if (_turns)
        {
            var drives = _rw + _wa * _next[0] + _wb * _next[n];
            for (int c = 0; c < _cols; c++) if (_firstTied[c] < int.MaxValue) drives += _wk[c] * _next[n + 1 + c];
            _turn = _ww * drives;
        }
        for (int i = n - 1; i > 0; i--)
        {
            var from = _a[i] + _b[i] * _next[0] + _to[i] * _next[i + 1];
            if (_bends && i + 2 <= n) from += _next[i + 2] * _far[i];
            if (_turns) from += _w[i] * _turn;
            for (int c = 0; c < _cols; c++) if (_firstTied[c] <= i) from += _z[c][i] * _next[n + 1 + c];
            _next[i] = _inverse[i] * from;
        }
        if (_slid > 0) RecoverSlides();
        for (int i = 0; i < n; i++)
            Tension[i] = _pull[i] + _axial[i] / _h * Vector3D.Dot(_next[i + 1] - _next[i] - _rel[i], _n[i]);
        if (_slid > 0) PullSlides();
    }

    public bool Valid
    {
        get
        {
            var sum = _ja + _jb + (_rub?.Sum ?? default);
            for (int i = 0; i <= Pieces; i++) sum += _next[i];
            for (int c = 0; c < _slid; c++) sum.X += _sig[c];
            for (int c = 0; c < _cols; c++) sum += _qk[c];
            return BodyState.Ok(sum);
        }
    }

    /// <summary>
    /// Friction inside the cable while it sways, bends and trembles. It works between the cable and the two grids that hold it: only motion against them is
    /// slowed, they get the reaction, and momentum and angular momentum stay what they were. Moving or turning as a whole is free. And as at the
    /// fixings, it is never more than a share of what would just stop the sway: a cable without tension, drifting in space, is not braked by anything.
    ///
    /// These are impulses like weight and thrust, and go through the same solution: all has to be agreed once more afterwards (<see cref="Recover"/>).
    /// Put on top of the finished speeds, they missed how much heavier a tight, light cable is to move sideways within a tick, and could feed a swing.
    /// </summary>
    public double Friction(Tether t, Span<BodyState> bodies, double share, TetherSettings s)
    {
        if (s.CableHalfLifeS <= 0) return 0;
        ref var a = ref bodies[t.BodyA]; ref var b = ref bodies[t.BodyB];
        int n = Pieces;
        double length = t.RestLength, pull = 0, mass = 0, far = 0;
        for (int i = 0; i < n; i++) pull += Math.Max(0, Tension[i]) * Rest[i] / length;
        double rate = Math.Min(2 * Math.Log(2) / s.CableHalfLifeS, 2 * share * Math.PI / length * Math.Sqrt(pull / _mu));
        if (rate <= 0) return 0;
        double along = 0, least = double.MaxValue;
        for (int i = 1; i < n; i++)
        {
            along += Rest[i - 1];
            mass += Mass(i);
            least = Math.Min(least, Mass(i));
            far = Math.Max(far, (X[i] - (X[0] + (X[n] - X[0]) * (along / length))).LengthSquared());
        }
        double turns(in BodyState o) => o.I1.LengthSquared() + o.I2.LengthSquared() + o.I3.LengthSquared();
        // between neighbours it is a dashpot, a share of what would swallow a wave in this string
        // In a cable with short pieces at an edge each two go by the lighter of them: by the lightest of all, those few took the friction from the whole cable.
        double q = rate * _h, most = share * Math.Sqrt(pull * _mu) * _h, both = q + 4 * Math.Min(Neighbours * _h, most / least);
        double soften = 1 / (1 + both * (1 + mass * (_yaa.Trace + _ybb.Trace + far * (turns(a) + turns(b)))));        // implicit: never turns a motion round, however light the grid
        Vector3D va = a.VelocityAt(t.PointA), vb = b.VelocityAt(t.PointB), wa = a.W, wb = b.W, onA = default, onB = default, turnA = default, turnB = default;
        q *= soften;
        double Pair(int i) => Math.Min(Neighbours * _h * (!_graded ? least : i == 1 ? Mass(1) : i == n ? Mass(n - 1) : Math.Min(Mass(i - 1), Mass(i))), most) * soften;       // between node i and the one before it
        double loss = 0;
        along = 0;
        for (int i = 1; i < n; i++)
        {
            along += Rest[i - 1];
            double u = along / length;
            _sways[i] = _next[i] - (va + (vb - va) * u + (wa + (wb - wa) * u).Cross(X[i] - (X[0] + (X[n] - X[0]) * u)));
        }
        _sways[0] = _sways[n] = Vector3D.Zero;
        along = 0;
        for (int i = 1; i < n; i++)
        {
            along += Rest[i - 1];
            double u = along / length, m = Mass(i);
            var offset = X[i] - (X[0] + (X[n] - X[0]) * u);
            var j = _sways[i] * (m * q) + (_sways[i] - _sways[i - 1]) * Pair(i) + (_sways[i] - _sways[i + 1]) * Pair(i + 1);
            _free[i] -= j / m;
            _at[i] -= j / m;
            onA += j * (1 - u); onB += j * u;
            var turn = offset.Cross(j);
            turnA += turn * (1 - u); turnB += turn * u;
            loss += Vector3D.Dot(j, _sways[i]);
        }
        a.Push(t.PointA, onA); a.W += a.SpinFrom(turnA);
        b.Push(t.PointB, onB); b.W += b.SpinFrom(turnB);
        _loadA += onA; _loadB += onB;
        t.TurnOnA += turnA; t.TurnOnB += turnB;
        Fill();
        return loss;
    }

    private void StopAtSurface(Span<BodyState> bodies)
    {
        Array.Copy(_next, _at, Pieces + 1);
        _rub!.Stop(this, _next, bodies);
        for (int i = 1; i < Pieces; i++) if (Slides[i]) { var more = _next[i] - _at[i]; Comes[i] += more; Goes[i] += more; }     // a node on an edge takes along what runs over it
    }

    /// <summary>What ran past a fixing's node in the last tick and still has to pass its momentum on to the grid there, N·s. For the accounts of the bench.</summary>
    internal (Vector3D A, Vector3D B) Kicks => (_kickA, _kickB);
    /// <summary>
    /// What the pulls of the pieces turn altogether in this tick, N·m·s. It ought to be nothing: a piece pulls its two ends along itself. But the pull acts from where the
    /// ends are and points along where they will be, and while a loose cable snaps straight the two differ. Between two grids that is over at once; one grid that
    /// holds both ends was turned by it, a little further each time. Before <see cref="Move"/>.
    /// </summary>
    public Vector3D Twist()
    {
        var sum = Vector3D.Zero;
        for (int i = 0; i < Pieces; i++) sum += (X[i] - X[i + 1]).Cross(_n[i] * (Tension[i] * _h));
        return sum;
    }
    /// <summary>Everything is decided: the nodes move on.</summary>
    public void Move(Span<BodyState> bodies)
    {
        // What the contacts did belongs to the speeds that were solved. Worked out from those that Stop leaves, a push of 100 N read as 1,200 kN, and the friction of
        // the next tick began with that.
        _rub?.Finish(_next);
        _kickA = _kickB = default;      // they are in the solution; what now runs past a fixing's node is for the next tick
        FinishSlides();
        // The very last: what runs over an edge gives the next node a little push of its own, and at 300 m/s that was enough to get a cable into the ground.
        if (_rub != null && (Off + OffM > 0 || !_rub.Clean(this, _next))) StopAtSurface(bodies);
        _rub?.Tell(_qk, bodies);
        for (int i = 1; i < Pieces; i++) { V[i] = _next[i]; X[i] += V[i] * _h; Push[i] = default; Grip[i] = default; }
        if (_drum != null) Unwind(_drum);
        V[0] = _next[0]; V[Pieces] = _next[Pieces];
    }

    /// <summary>What the drum did in this tick, now that the pull is known. Cable that was dragged off it hands over momentum like any that is let out.</summary>
    private void Unwind(Drum drum)
    {
        double pull = Math.Max(0, Tension[0]), extra;
        // From the same equations as the pull, not from the length that comes out: while a head whirls round quickly the two are millimetres apart (friction comes
        // after the last look at the pieces), and at this stiffness a millimetre is all the force there is. The motor seemed to push cable out with 200 kN.
        if (_taut[0]) extra = Math.Clamp(_extra + (1 - _firm) * (Vector3D.Dot(_next[1] - _next[0] - _rel[0], _n[0]) - _ranIn), 0, Math.Max(0, drum.Left / _h - Math.Min(0, drum.Wanted)));
        else drum.Pull(0, 0, _h, out extra, out _);
        double rate = drum.Wanted + extra;
        drum.Dragged = extra > 1e-9;
        drum.Stretch = pull / _ea;
        drum.Force = pull - drum.Felt * (rate - drum.Rate) / _h;
        drum.Burnt = drum.Felt / 2 * (rate - drum.Rate) * (rate - drum.Rate) + (drum.Mass - drum.Felt) / 2 * Math.Max(0, drum.Rate * drum.Rate - rate * rate);
        drum.Rate = rate;
        Slipped = extra * _h;
        if (Slipped == 0) return;
        double mass = _mu * Slipped / 2;
        var way = _len[0] > 1e-9 ? _start[0] * extra : default;
        Rest[0] += Slipped;
        Mix(1, 0, _next[0] + way, mass, Slides[1] ? _mu * Rest[0] / 2 : Mass(1));
        _kickA -= way * mass;
    }

    /// <summary>So much more cable than asked for has come off the drum this tick, m.</summary>
    public double Slipped { get; private set; }

    // ------------------------------------------------------------------------------------------------ breaking

    /// <summary>
    /// It breaks in this tick, at the piece that pulls the most: solve the tick again, and there it pulls with the strength and no more. Never while the solver
    /// still looks for the right pull: a limit in every piece kept it from finding any, and what it then had looked like far too much.
    /// </summary>
    public void Break()
    {
        _weak = 0;
        for (int i = 1; i < Pieces; i++) if (Tension[i] > Tension[_weak]) _weak = i;
    }
    /// <summary>The node to cut at, 0 = it does not break: at the end of that piece which is nearer to the middle, so that both parts keep some cable if there is any.</summary>
    public int BreaksAt => _weak < 0 ? 0 : Math.Clamp(_weak + 1 <= Pieces / 2 ? _weak + 1 : _weak, 1, Pieces - 1);

    /// <summary>The inner node next to a place so many metres of cable from end B, to break at.</summary>
    public int NodeAt(double fromB)
    {
        var (piece, first) = PieceAt(fromB);
        return Math.Clamp(first > Rest[piece] / 2 ? piece + 1 : piece, 1, Pieces - 1);
    }
    private (int Piece, double First) PieceAt(double fromB)
    {
        int piece = Pieces - 1;
        while (piece > 0 && fromB > Rest[piece]) fromB -= Rest[piece--];
        return (piece, Math.Clamp(Rest[piece] - fromB, 0, Rest[piece]));
    }
    /// <summary>A node just there: one that is next to it, or a new one, for pieces are up to 8 m long. No loose end gets shorter than this, m.</summary>
    private int NodeMadeAt(double fromB)
    {
        const double least = .2;
        var (piece, first) = PieceAt(fromB);
        if (piece > 0 && first < least || piece < Pieces - 1 && Rest[piece] - first < least || Rest[piece] < 2 * least) return NodeAt(fromB);
        Divide(piece, Math.Clamp(first, least, Rest[piece] - least));
        return piece + 1;
    }

    /// <summary>
    /// Cuts the cable at an inner node. Each part keeps its nodes with their places, speeds and stretch, so nothing is lost and nothing added: the node itself
    /// is shared out between the two loose ends by the mass on either side of it. The recoil is what the stretched parts then do by themselves.
    /// This one keeps end A; returned are both. After <see cref="Move"/>.
    /// </summary>
    /// <param name="fromB">Something went through it there, m of cable from end B: just there instead of at the node.</param>
    public (Chain A, Chain B) Cut(int node, double h, TetherSettings s, double? fromB = null)
    {
        Lift();         // the parts make their own again
        (X[0], X[Pieces]) = (EndNow(0), EndNow(Pieces));        // like the nodes between them: a piece may be divided below
        if (_weak < 0 && fromB is { } place) node = NodeMadeAt(place);
        // The piece that gave way was drawn out while it did. That is no stretch that could pull anything back: its loose end is where its strength leaves it.
        if (_weak >= 0)
        {
            int held = _weak < node ? _weak : _weak + 1, loose = _weak < node ? node : _weak;
            double longest = Rest[_weak] * (1 + _strength / _ea);
            var drawn = X[loose] - X[held];
            if (drawn.Length() is var l && l > longest) X[loose] = X[held] + drawn * (longest / l);
            _weak = -1;
        }
        var far = new Chain { _mu = _mu, PieceLength = PieceLength, Short = Short, _graded = _graded, _opened = _opened, Pieces = Pieces - node };
        far.Room(far.Pieces);
        for (int i = node; i <= Pieces; i++)
        {
            (far.X[i - node], far.V[i - node]) = (X[i], V[i]);
            if (i < Pieces) (far._short[i - node], far.Rest[i - node], far.Tension[i - node], far._taut[i - node]) = (_short[i], Rest[i], Tension[i], _taut[i]);
        }
        (far._kickB, _kickB) = (_kickB, default);
        Pieces = node;
        (Slides[node], Flow[node]) = (false, 0);
        (_drum, _touch, _rub) = (null, null, null);
        foreach (var part in new[] { this, far })
        {   // now, not in the next tick: then the loose end's mass would no longer be that of its half piece
            (part._grown, part._feed) = (0, default);
            if (part.Pieces < 2) part.Divide(0, part.Rest[0] / 2);      // a chain has at least one node of its own
            part._justCut = true;
            part.Fit(part.Length, _mu, h, s);
            part._justCut = false;
        }
        return (this, far);
    }

    /// <summary>The mass of the half piece at one of the two ends, which no node has.</summary>
    public double HalfPiece(int end) => _mu * Rest[end == 0 ? 0 : Pieces - 1] / 2;

    private Vector3D[] _stood = [];
    /// <summary>What the wind does to every piece, half of it at each of its nodes; at the ends the grids have it, like the weight there. A head that hangs free has its own besides.</summary>
    private void Blow(Wind wind, Vector3D head)
    {
        int n = Pieces;
        double along = 0, length = Length;
        for (int i = 0; i < n; i++)
        {
            var half = wind.On((along + Rest[i] / 2) / length, X[i + 1] - X[i], (V[i] + V[i + 1]) / 2, _rub?.Near(i) == true) * (_h / 2);
            if (i > 0) _free[i] += half / Mass(i); else _loadA += half;
            if (i + 1 < n) _free[i + 1] += half / Mass(i + 1); else _loadB += half;
            along += Rest[i];
        }
        if (_touch != null) _loadB += wind.OnHead(head, _touch.Near) * _h;
    }

    private int _stoodPieces;
    private double _stoodLength;
    /// <summary>Has nothing of it moved further than this, m, since it was first asked? Once it has, it counts from there.</summary>
    internal bool Stays(double length, double far)
    {
        bool still = OffM <= 0 && _stoodPieces == Pieces && _stoodLength == length;
        for (int i = 0; i <= Pieces && still; i++) still = (X[i] - _stood[i]).LengthSquared() < far * far;
        if (still) return true;
        if (_stood.Length <= Pieces) _stood = new Vector3D[2 * Pieces + 1];
        Array.Copy(X, _stood, Pieces + 1);
        (_stoodPieces, _stoodLength) = (Pieces, length);
        return false;
    }
    /// <summary>Does nothing of it move faster than this, m/s? Not the ends: the speed of a body that lies on something still has in it what it would fall in this tick.</summary>
    internal bool Slower(double fast)
    {
        for (int i = 1; i < Pieces; i++) if (V[i].LengthSquared() >= fast * fast || Slides[i] && Math.Abs(Flow[i]) >= fast) return false;
        return true;
    }
    /// <summary>It only trembles where it is: that is taken from it.</summary>
    internal void Calms() { for (int i = 1; i < Pieces; i++) (V[i], Flow[i]) = (default, 0); }
    /// <summary>It lies where it lies in this tick (<see cref="Rest"/>).</summary>
    internal void Rests() { Array.Clear(V, 0, Pieces + 1); _pass = 0; }

    /// <summary>Without load, m.</summary>
    public double Length { get { double sum = 0; for (int i = 0; i < Pieces; i++) sum += Rest[i]; return sum; } }

    /// <summary>The speed of a node as solved for this tick, before <see cref="Move"/>; for the reaction on what it touches.</summary>
    public Vector3D Solved(int node) => _next[node];
}
