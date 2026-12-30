using System.Numerics;
using System.Runtime.InteropServices;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Bends over an edge. A cable of pieces and nodes cannot be drawn over a sharp edge: the node that gets there is a knot, however short the pieces are, and
/// holds with many times the load (test TouchHaul: a tenth of the strength as load broke the cable). So where the cable is pressed onto an edge it gets a node
/// that stays there, and the material runs through that node: a "slide". What comes in on one side goes out on the other, only the lengths of its two
/// pieces change. The nodes of the material that reach it are taken out, and new ones made behind it, as at the drum.
///
/// How fast the material runs is one more unknown of the same solution, for each slide. It is driven by the difference of the pulls on both sides, and held by
/// the friction of a rope on what it goes round: the lower pull is at least exp(-friction x angle) of the higher one. In the tick's energy both are bowl-shaped
/// like all the rest, so the same search finds them. The unknowns are taken out like the turning of the whole cable is, which leaves the relation between the
/// two fixings as it was: nobody else has to know.
/// </summary>
internal sealed partial class Chain
{
    private const int MostSlides = 32;
    /// <summary>Pulled with less than so many times what a piece weighs, the cable only lies there: it is laid over the edge, not drawn. Once it is a slide, half of that will do.</summary>
    private const double Lies = 5;
    /// <summary>Bends less than this over it, rad, and it is no edge.</summary>
    private const double Flat = 0.05;
    /// <summary>Slides are not made closer to each other than this, m; the contacts between them hold as well.</summary>
    private const double Apart = 0.1;
    /// <summary>A node of the material is taken out when it is this close to a slide, as a share of a piece.</summary>
    private const double Reaches = 0.25;
    /// <summary>So many ticks without being pressed, and it is a node like any other again.</summary>
    private const int Lifted = 5;
    /// <summary>What is left of a piece at least, m.</summary>
    private const double Shut = 0.02;
    /// <summary>Two nodes closer than this, m, are at the same place: one corner, not two. Less than any cable is thick, so nothing is cut by making one of them.</summary>
    private const double Same = Shut / 4;

    /// <summary>At which nodes the material runs through, and how fast it did last, towards end B, m/s.</summary>
    public bool[] Slides = [];
    public double[] Flow = [];
    /// <summary>
    /// How fast the cable's material moves in the two half pieces at a slide, before it and behind it. The node stands on the edge, but what runs over it has a momentum, and each half another
    /// one: the direction changes there. Only with both of them kept is nothing lost when a slide is made, runs or is lifted. On something loose that would be a push from nowhere.
    /// </summary>
    internal Vector3D[] Comes = [], Goes = [];
    private int[] _idle = [];
    /// <summary>What friction at the edges has taken out so far, J.</summary>
    public double SlideLoss { get; private set; }
    public int SlideCount => _slid;

    private int _slid, _shares;
    private readonly int[] _slot = new int[MostSlides];
    // the speed solved last, the one the pieces were last looked at with, and the one friction is taken as a straight line about
    private readonly double[] _sig = new double[MostSlides], _sigAt = new double[MostSlides], _sigLin = new double[MostSlides];
    private readonly double[] _holds = new double[MostSlides], _load = new double[MostSlides], _f0 = new double[MostSlides], _f1 = new double[MostSlides], _drive = new double[MostSlides], _ways = new double[MostSlides], _runs = new double[MostSlides], _c0 = new double[MostSlides], _runsWith = new double[MostSlides];
    private readonly Vector3D[] _along2 = new Vector3D[MostSlides];      // mass times direction of both halves: how the running and the node share one momentum
    /// <summary>So much heavier is cable that runs over an edge than its mass, as a share: see <see cref="BeginSlides"/>.</summary>
    private const double Own = 0.1;
    private readonly double[] _brings = new double[MostSlides];
    private double[] _back0 = [], _back1 = [];     // what holds it back in a piece: _back0 - _back1 x what it gets
    private readonly double[] _soften = new double[MostSlides * MostSlides];      // how all of them answer, inverted
    private readonly Vector3D[] _slideA = new Vector3D[MostSlides], _slideB = new Vector3D[MostSlides], _slideTurn = new Vector3D[MostSlides];
    // How every node answers to each slide, for all slides side by side: of node i the X of each slide, then the Y, then the Z, "_wide" numbers each. Several of them are worked out at once.
    private double[] _replies = [], _carried = [];
    private readonly double[] _turnsOf = new double[3 * MostSlides];
    private int _wide;
    private double[] _give = [];        // how much longer a piece has become within the tick by what ran into it, m
    private double _ranIn;              // the same for the first piece as a speed, against the state it was looked at with; for the drum

    private int[] _which = [];      // 1 + the number of the slide at this node, 0 if there is none
    private void RoomForSlides(int n)
    {
        Array.Resize(ref Slides, n); Array.Resize(ref Flow, n); Array.Resize(ref Comes, n); Array.Resize(ref Goes, n); Array.Resize(ref _idle, n); Array.Resize(ref _which, n); Array.Resize(ref _give, n); Array.Resize(ref _back0, n); Array.Resize(ref _back1, n);
    }

    /// <summary>The speed of the material at a node, for one of its two pieces.</summary>
    private Vector3D Material(int node, int piece) => node == 0 ? V[0] + _feed : !Slides[node] ? V[node] : piece < node ? Comes[node] : Goes[node];
    /// <summary>The same of all that belongs to a node.</summary>
    internal Vector3D Material(int node) => Slides[node] ? (Comes[node] * Rest[node - 1] + Goes[node] * Rest[node]) / (Rest[node - 1] + Rest[node]) : V[node];
    /// <summary>Material of this speed joins the node, on the side of this piece. "with": the mass that is there, the new one included.</summary>
    private void Mix(int node, int piece, in Vector3D speed, double mass, double with)
    {
        if (!(with > 0)) return;
        ref var to = ref Slides[node] ? ref piece < node ? ref Comes[node] : ref Goes[node] : ref V[node];
        to += (speed - to) * Math.Min(1, mass / with);
    }

    /// <summary>The speed at which it runs past there, along the piece as it lies now.</summary>
    private Vector3D Running(int node, int piece)
    {
        if (node == 0) return V[0] + _feed;
        if (!Slides[node] || Flow[node] == 0) return V[node];
        var way = X[piece + 1] - X[piece];
        double l = way.Length();
        return l > 1e-9 ? V[node] + way * (Flow[node] / l) : V[node];
    }

    /// <summary>How fast the material runs along a piece at this share of it, against the nodes. Not at a slide itself ("near", m): what rubs there is the slide's own friction, and its node stays.</summary>
    internal Vector3D Runs(int piece, double u, double near)
    {
        if (Slides[piece] && u * Rest[piece] < near || Slides[piece + 1] && (1 - u) * Rest[piece] < near) return default;
        var start = Slides[piece] || piece == 0 ? Running(piece, piece) - V[piece] : default;
        var end = Slides[piece + 1] ? Running(piece + 1, piece) - V[piece + 1] : default;
        // between a slide and the next one, or the drum, all of it runs; towards a free node it is that node that moves
        return start * (1 - u) + end * u;
    }

    /// <summary>After what the contacts did in the last tick: where does the cable need a slide, and where no longer?</summary>
    private void Bends(CableTouch touch, double weight, Func<int, double, bool> needless)
    {
        Span<bool> pressed = stackalloc bool[Pieces + 1];
        Span<double> along = stackalloc double[Pieces + 1], taken = stackalloc double[MostSlides];
        Span<(int Piece, double U, Vector3D Moves, bool Coarse)> wanted = stackalloc (int, double, Vector3D, bool)[MostSlides];
        int make = 0, all = 0;
        along[0] = 0;
        for (int i = 0; i < Pieces; i++) along[i + 1] = along[i] + Rest[i];
        for (int i = 1; i < Pieces && all < MostSlides; i++) if (Slides[i]) taken[all++] = along[i];
        foreach (ref readonly var c in touch.Contacts)
        {
            if (c.Load <= 0 || c.Piece >= Pieces) continue;
            double before = c.U * Rest[c.Piece], after = (1 - c.U) * Rest[c.Piece], near = Math.Max(touch.Nearby(c.Hull), Math.Min(Apart, Reaches * PieceLength)), pull = Drawn(c, touch, weight) * _h, place = along[c.Piece] + before;
            for (int i = 1; i < Pieces; i++) if (Slides[i] && Math.Abs(along[i] - place) < near) pressed[i] |= pull > Lies / 2 * weight && Turns(i, Flat / 2);
            if (all >= MostSlides || pull <= Lies * weight || c.Load < Flat * pull + 2 * weight) continue;       // more than its own weight presses it there
            if (!c.Edge) continue;
            // One for each corner: two would share it and work against each other. And none at the fixings, which hold the cable themselves.
            bool free = place > Apart && along[Pieces] - place > Apart;
            // But one that nothing draws gives way to one that is needed: under the edge of a block a cable was held for 8 ticks, with a third of what breaks it, by a slide on the ground 9 cm behind it (test LandWound).
            for (int i = 1; i < Pieces && free; i++)
                if (Slides[i] && Math.Abs(along[i] - place) < Math.Max(Apart, near) && Math.Max(Tension[i - 1], Tension[i]) * _h < Lies / 2 * weight)
                {
                    Lift(i);
                    for (int k = 0; k < all; k++) if (taken[k] == along[i]) taken[k] = double.NegativeInfinity;
                }
            for (int i = 0; i < all && free; i++) free = Math.Abs(taken[i] - place) >= Math.Max(Apart, near);
            if (!free) continue;
            if (Math.Min(before, after) < 1e-3 * PieceLength)
            {   // a node that is on the edge already
                int node = before < after ? c.Piece : c.Piece + 1;
                if (!Turns(node, Flat)) continue;
                _coarse[node] = c.Hull.Ground;
                Slide(node, c.Surface);
                pressed[node] = true;
            }
            else wanted[make++] = (c.Piece, c.U, c.Surface, c.Hull.Ground);
            taken[all++] = place;
        }
        for (int i = 1; i < Pieces; i++)
            if (Slides[i] && (_idle[i] = pressed[i] ? 0 : _idle[i] + 1) > Lifted) Lift(i);
        // On ground ridges meet: two slides, each on its own, run together at the corner. From there on it is one. The piece between them ran empty, and the cable flew
        // apart at 300 m/s and more. What bends less gives in.
        for (int i = 1; i < Pieces - 1; i++)
            if (Slides[i] && Slides[i + 1] && Rest[i] < Reaches * Math.Min(Size(i), Size(i + 1)))
            {   // but only one that is not needed: where the straight line past it cuts through the edge, both stay
                int less = Bend(i) < Bend(i + 1) ? i : i + 1, other = 2 * i + 1 - less;
                if (needless(less, Rest[i])) Lift(less); else if (needless(other, Rest[i])) Lift(other);
            }
        // from the far end, so that the numbers of the others stay right
        wanted[..make].Sort((x, y) => (y.Piece + y.U).CompareTo(x.Piece + x.U));
        foreach (var (piece, u, moves, coarse) in wanted[..make])
        {
            Divide(piece, u * Rest[piece]);
            _coarse[piece + 1] = coarse;
            Slide(piece + 1, moves);
        }
    }

    /// <summary>
    /// The pull that draws the cable over this contact. A slack piece under an edge, with a pulled one behind its node, is not drawn itself; but jammed there against something on the other side
    /// it is a stiff lever, and a cable with 3 m of slack broke (test LandWound). So where it is held from two sides, the pull of the pieces next to it counts as well. What it is tied to holds it as well as
    /// a second contact: with a head jammed under a ridge its last piece, slack itself, was levered through that ridge within a second or two (test DragHunt).
    /// What presses there is the measure then, not the pull: a lever presses with many times what draws at its end. Only there: a cable
    /// that drops on open ground would get slides it has no use for.
    /// </summary>
    private double Drawn(in CableTouch.Contact c, CableTouch touch, double weight)
    {
        double most = Tension[c.Piece], beside = most;
        if (c.Piece > 0 && !Slides[c.Piece]) beside = Math.Max(beside, Tension[c.Piece - 1]);
        if (c.Piece + 1 < Pieces && !Slides[c.Piece + 1]) beside = Math.Max(beside, Tension[c.Piece + 1]);
        // Nothing draws at all: then it lies there, and a bend made for what presses now would be gone as soon as it was made, for ever (test LandLies).
        if (beside * _h < weight) return most;
        if (beside > most && c.Load > 0 && (c.Piece == 0 || c.Piece == Pieces - 1)) return Math.Max(beside, c.Load / _h);
        if (beside > most && c.Load > 0)
            foreach (ref readonly var other in touch.Contacts)
                if (other.Load > 0 && Math.Abs(other.Piece - c.Piece) <= 1 && Vector3D.Dot(other.Normal, c.Normal) < -.5) return Math.Max(beside, c.Load / _h);
        return most;
    }

    /// <summary>
    /// The drum winds in a cable that lay loose. In the tick in which it becomes tight nothing has pressed on an edge yet, so there is no slide (<see cref="Bends"/>), and a node that lies at the rim of something would
    /// be drawn sideways into it: a knot, which stopped the motor with all its pull and broke a light cable (test OutletHome). So the slack is followed from the drum outwards, as far as the cable is tight after
    /// what the drum takes in this tick, and nodes that would be drawn across an edge by that are slides beforehand.
    /// </summary>
    private void Tightens(CableTouch touch, double loose)
    {
        if (Tension[0] > loose) return;        // drawn already: what presses tells it
        int slides = 0;
        for (int i = 1; i < Pieces; i++) if (Slides[i]) slides++;
        double takes = -_grown, drawn = takes;     // and one tick more: Rest has this one already
        for (int i = 1; i < Pieces && slides < MostSlides; i++)
        {
            var back = X[i - 1] - X[i];
            double way = back.Length();
            drawn += way - Rest[i - 1];
            if (drawn <= 0) return;
            if (Slides[i] || way < 1e-6 || !Turns(i, Flat)) continue;
            // one for each corner: a second one only if the little between them runs through at once, or if there are two (test WrapThin)
            bool Beside(int node, int piece) => Slides[node] && Rest[piece] < Apart && Rest[piece] > drawn + Shut;
            if ((Beside(i - 1, i - 1) || Beside(i + 1, i)) && !touch.Between(X[i - 1], X[i + 1], drawn: true)) continue;
            if (!touch.Between(X[i] + back * Math.Min(1, Math.Min(drawn, takes) / way), X[i + 1], drawn: true)) continue;
            if (touch.Blocks is { Ground: true }) continue;      // ridges of the ground are blunt: a node gets over them
            _coarse[i] = false;
            Slide(i, V[i]);
            slides++;
        }
    }

    /// <summary>From here on the node moves with the material again.</summary>
    private void Lift(int node) => (V[node], Slides[node], Flow[node]) = (Material(node), false, 0);
    /// <summary>Contacts were switched off.</summary>
    private void Lift() { for (int i = 1; i < Pieces; i++) if (Slides[i]) Lift(i); }

    /// <summary>
    /// From here on the node stays on the edge, and what it did along the cable the material does. "moves": the speed of the edge, and only that. With what friction goes by (<see cref="CableTouch.Contact.Moves"/>)
    /// the material that ran there already was counted once more, and thrown the other way with it: beside a slide where the cable runs a new one began at up to that speed, tick after tick, up to 32 m/s
    /// for a light cable whose head came close to an edge (test LandRough).
    /// </summary>
    private void Slide(int node, in Vector3D moves)
    {
        var way = X[node + 1] - X[node - 1];
        way = way.LengthSquared() > 1e-12 ? Vector3D.Normalize(way) : default;
        double runs = Vector3D.Dot(V[node] - moves, way);
        (Slides[node], Flow[node], _idle[node], Comes[node], Goes[node]) = (true, runs, 0, V[node], V[node]);
        V[node] -= way * runs;
    }

    private double Bend(int node)
    {
        Vector3D one = X[node] - X[node - 1], two = X[node + 1] - X[node];
        return Math.Atan2(one.Cross(two).Length(), Vector3D.Dot(one, two));
    }
    private bool Turns(int node, double least)
    {
        Vector3D one = X[node] - X[node - 1], two = X[node + 1] - X[node];
        return Vector3D.Dot(one, two) < Math.Cos(least) * one.Length() * two.Length();
    }

    /// <summary>Takes out the nodes that have come close to a slide.</summary>
    private void Reached(Func<int, double, bool> needless)
    {
        for (int i = 1; i < Pieces && Pieces > 2; i++)
        {
            if (Slides[i]) continue;
            bool left = i > 1 && Slides[i - 1] && Rest[i - 1] < Reaches * Size(i - 1), right = i < Pieces - 1 && Slides[i + 1] && Rest[i] < Reaches * Size(i + 1);
            if (!left && !right) continue;
            double rest = Math.Min(left ? Rest[i - 1] : PieceLength, right ? Rest[i] : PieceLength);
            if (needless(i, rest)) { Join(--i); continue; }
            if (rest >= Shortest * Unit(i)) continue;
            // Two corners close to each other, and it lies on the second: taken out, the cable would cut through the ground there. The material runs on through both.
            int slides = 0;
            for (int k = 1; k < Pieces; k++) if (Slides[k]) slides++;
            if (slides < MostSlides) { _coarse[i] = _coarse[left ? i - 1 : i + 1]; Slide(i, V[left ? i - 1 : i + 1]); }
            // None left: then the node waits as it is. Taken out all the same, a cable thrown at a hill was cut 6 mm into it, and went through (test LandFast).
        }
    }

    // ------------------------------------------------------------------------------------------------ in the solution

    private void BeginSlides(double friction)
    {
        _slid = _shares = 0;
        Array.Clear(_give, 0, Pieces);
        Array.Clear(_which);
        for (int e = 1; e < Pieces && _slid < MostSlides; e++)
        {
            if (!Slides[e]) continue;
            int c = _slid++;
            _slot[c] = e;
            _which[e] = c + 1;
            _holds[c] = 1 - Math.Exp(-friction * Math.Acos(Math.Clamp(Vector3D.Dot(_start[e - 1], _start[e]), -1, 1)));
            _load[c] = Math.Max(0, Math.Max(Tension[e - 1], Tension[e])) * _h;
            // The material before the edge moves with u + s t1, behind it with u + s t2: u the node, s the running, t the directions of the two pieces. What it brought along is shared out between u and s so
            // that all momentum along both is kept, as if it had gone round the corner without a jerk of its own.
            double one = _mu * Rest[e - 1] / 2, two = _mu * Rest[e] / 2;
            (_runsWith[c], _along2[c]) = (one + two, _start[e - 1] * one + _start[e] * two);
            var falls = _free[e] - V[e];        // weight and whatever pushed at the node in this tick
            // Where the cable is as good as straight, its node can move along it while the material stands still, and then nothing at all has any mass: it was thrown along at 485 m/s, or the equations had no
            // solution. So the running itself has a little of its own. What the nodes hand on to each other does not go through this equation: all momentum stays exact.
            double own = Own * (one + two);
            _runsWith[c] += own;
            _brings[c] = own * Flow[e] + Vector3D.Dot(_start[e - 1], Comes[e]) * one + Vector3D.Dot(_start[e], Goes[e]) * two + Vector3D.Dot(_along2[c], falls);
            _free[e] = Material(e) + falls;
            // Where the first pass takes friction from, no more: the solution is the same. One that held in the last tick ends with some 1E-6 m/s, and what the cable moved since makes 2E-5 of it: just more than
            // a slide that holds can have. Begun as one that runs, it took two passes to find out that it holds, in every other tick of a load that only hung over an edge.
            (_sig[c], _sigAt[c], _sigLin[c]) = (0, 0, Math.Abs(Flow[e]) < 30 * CableTouch.Creeps ? 0 : Flow[e]);
        }
    }

    /// <summary>What friction holds the material back with at a slide, N·s, if it runs this fast.</summary>
    private double Holds(int c, double speed, out double slope)
    {
        int e = _slot[c];
        double most = _holds[c] * _load[c], steep = Math.Min(most / CableTouch.Creeps, 1e3 * (_axial[e - 1] + _axial[e]) + 1), sum = 0, q = speed * steep;
        slope = 0;
        if (Math.Abs(q) <= most) { sum += q; slope += steep; } else { sum += q > 0 ? most : -most; slope += (1 - CableTouch.Exact) * most / Math.Abs(speed); }
        return sum;
    }

    /// <summary>
    /// A piece cannot run empty: what holds the material back in it, N·s, if it gets more at this speed (less, if below 0). It belongs to the piece and not to a
    /// slide: between two slides close to each other, much can come in on one side and go out on the other.
    /// </summary>
    private double Holds(double gets, int piece, out double hard)
    {
        // Measured from what is there now, it gave way by a hair in every tick, and that ended at nothing: a piece of 1E-9 m is so stiff that rounding alone broke the cable, or
        // divided by zero (test LandInside). So below "Same" the place it is held at stays: a spring with an end that does not move, which gives back what it took and no more.
        double there = Unloaded(piece), lacks = (Math.Clamp(there, Same, Shut) - there) / _h - gets;        // what a cut corner still lacks (Join) is not there
        hard = lacks > 0 ? _ea / Math.Min(Size(piece), Size(piece + 1)) * _h * _h : 0;
        double held = lacks * hard;
        if (_bends) held += Gains(_gain0[piece], _bent0[piece], _part0[piece], gets, piece, ref hard) + Gains(_gain1[piece], _bent1[piece], _part1[piece], gets, piece + 1, ref hard);
        return held;
    }

    /// <summary>
    /// More material in a bend makes it softer: it draws the material in, N·s. Taken over the whole tick, so that the work is just what the bend has less at its end.
    /// </summary>
    private double Gains(double gain, double bends, double part, double gets, int node, ref double hard)
    {
        if (gain == 0) return 0;
        double then = bends + part * gets * _h, least = Math.Min(bends, Least * Unit(node));
        if (then < least) then = least; else hard += gain * part * part * _h * _h / (bends * then * then);
        return gain * part * _h / (bends * then);
    }

    /// <summary>How fast a piece gets more material, from these speeds at the slides, m/s.</summary>
    private void Give(ReadOnlySpan<double> speed)
    {
        for (int c = 0; c < _slid; c++) _give[_slot[c] - 1] = _give[_slot[c]] = 0;
        for (int c = 0; c < _slid; c++) { _give[_slot[c] - 1] -= speed[c] * _h; _give[_slot[c]] += speed[c] * _h; }
    }

    /// <summary>Of values that belong to the slides, what one piece gets: from the slide where it begins, less what leaves it at the slide where it ends.</summary>
    private double Into(int piece, double[] of)
    {
        double sum = 0;
        if (_which[piece] is > 0 and var one) sum += of[one - 1];
        if (_which[piece + 1] is > 0 and var two) sum -= of[two - 1];
        return sum;
    }

    /// <summary>After the elimination of the nodes and of the turning: the cable's answer to material that runs at each slide, and with that the slides are taken out as well.</summary>
    private void FactorSlides(ref Matrix3 ba)
    {
        int n = Pieces;
        Give(_sigAt.AsSpan(0, _slid));
        Span<double> d = stackalloc double[_slid * _slid];
        for (int c = 0; c < _slid; c++) for (int i = _slot[c] - 1; i <= _slot[c]; i++) _back0[i] = Holds(_give[i] / _h, i, out _back1[i]) + _back1[i] * _give[i] / _h;
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            Vector3D one = _n[e - 1] * _axial[e - 1], two = _n[e] * _axial[e];
            Slips(c, e);
            double at = Holds(c, _sigLin[c], out double slope);
            (_f0[c], _f1[c]) = (at - slope * _sigLin[c], slope);
            double Solid(int i) => _h * _pull[i] - _axial[i] * (Vector3D.Dot(_n[i], _rel[i]) - _give[i] / _h);
            _drive[c] = _brings[c] + Solid(e) - Solid(e - 1) - _f0[c] + _back0[e] - _back0[e - 1] - _slipDrive[c];
            d[c * _slid + c] = _axial[e - 1] + _axial[e] + _back1[e - 1] + _back1[e] + slope + _runsWith[c];
        }
        Answers();
        Span<double> row = stackalloc double[_wide];
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            if (c + 1 < _slid && _slot[c + 1] == e + 1) { d[c * _slid + c + 1] -= _axial[e] + _back1[e]; d[(c + 1) * _slid + c] -= _axial[e] + _back1[e]; }
            d.Slice(c * _slid, _slid).CopyTo(row);
            Stretch(row, c, e);
            if (_bends)
            {
                for (int i = Math.Max(1, e - 2); i <= Math.Min(n - 1, e + 2); i++) Less(row, Of(_replies, i), _slipOn[c * 5 + i - e + 2]);
                Less(row, _turnsOf.AsSpan(0, 3 * _wide), _slipTurn[c]);
                for (int k = 0; k < _slid; k++)
                    for (int j = Math.Max(1, Math.Max(e, _slot[k]) - 1); j <= Math.Min(n - 1, Math.Min(e, _slot[k]) + 1); j++) row[k] += Vector3D.Dot(_slip[c * 3 + j - e + 1], _slip[k * 3 + j - _slot[k] + 1]) * (_stiff[j] * _h * _h);
            }
            row[.._slid].CopyTo(d[(c * _slid)..]);
        }
        Small(d, _slid, _soften);
        for (int c = 0; c < _slid; c++)
        {
            Vector3D a = default, b = default;
            for (int k = 0; k < _slid; k++) { a += _slideA[k] * _soften[c * _slid + k]; b += _slideB[k] * _soften[c * _slid + k]; }
            _aa -= Outer(_slideA[c], a);
            ba += Outer(_slideB[c], a);
            _bb -= Outer(_slideB[c], b);
        }
    }

    private static Matrix3 Outer(in Vector3D a, in Vector3D b) => new() { Xx = a.X * b.X, Xy = a.X * b.Y, Xz = a.X * b.Z, Yx = a.Y * b.X, Yy = a.Y * b.Y, Yz = a.Y * b.Z, Zx = a.Z * b.X, Zy = a.Z * b.Y, Zz = a.Z * b.Z };

    /// <summary>
    /// Material that runs over an edge makes one piece longer and the other shorter, and the nodes behind it move along: that bends nothing. The bends go by how the nodes move against each other, and took
    /// this for a change of direction as well; it held the cable back by stiffness x way / length² in every tick, up to twice the load for a heavy cable in short pieces (test WrapWork).
    /// So what runs is taken off there: "_slip" is what one m/s at this slide would change the three bends around it by, "_slipOn" what that does to the five nodes.
    /// </summary>
    private void Slips(int c, int e)
    {
        for (int k = 0; k < 5; k++) _slipOn[c * 5 + k] = default;
        _slipTurn[c] = default;
        _slipDrive[c] = 0;
        for (int k = 0; k < 3; k++) _slip[c * 3 + k] = default;
        if (!_bends) return;
        for (int j = Math.Max(1, e - 1); j <= Math.Min(Pieces - 1, e + 1); j++)
        {
            Vector3D one = (X[e] - X[e - 1]) / (Rest[e - 1] * Rest[e - 1]), two = (X[e + 1] - X[e]) / (Rest[e] * Rest[e]), slip = j < e ? one : j > e ? two : -(one + two);
            _slip[c * 3 + j - e + 1] = slip;
            var push = slip * (_stiff[j] * _h * _h);
            int at = c * 5 + j - e + 2;
            _slipOn[at - 1] -= push * _before1[j]; _slipOn[at] += push * (_before1[j] + _after1[j]); _slipOn[at + 1] -= push * _after1[j];
            _slipDrive[c] += Vector3D.Dot(_pushes[j], slip);
            if (_turns) _slipTurn[c] += _curve[j].Cross(push);
        }
    }
    private readonly Vector3D[] _slip = new Vector3D[3 * MostSlides], _slipOn = new Vector3D[5 * MostSlides], _slipTurn = new Vector3D[MostSlides];
    private readonly double[] _slipDrive = new double[MostSlides];       // what the bends themselves draw the material with, N·s: each pulls along its two pieces as well
    /// <summary>How much of a change of this bend is only material that runs, at these speeds.</summary>
    private Vector3D OnlyRuns(int j, double[] speeds, double[]? less = null)
    {
        Vector3D sum = default;
        for (int e = j - 1; e <= j + 1; e++) if (_which[e] is > 0 and var c) sum += _slip[(c - 1) * 3 + j - e + 1] * (speeds[c - 1] - (less?[c - 1] ?? 0));
        return sum;
    }

    /// <summary>What the running of a slide does to a node, N·s per m/s: it shortens one of its two pieces and lengthens the other, and takes the bends along.</summary>
    private Vector3D PushOn(int c, int e, int i)
    {
        Vector3D one = _n[e - 1] * _axial[e - 1], two = _n[e] * _axial[e];
        return (i == e - 1 ? one : i == e ? -(one + two + _along2[c]) : i == e + 1 ? two : default) + (Math.Abs(i - e) <= 2 ? _slipOn[c * 5 + i - e + 2] : default);
    }
    /// <summary>What the two pieces beside slide c feel when each of the others runs. The nodes against each other first, then times the stiffness: the other way round the digits that count would go.</summary>
    private void Stretch(Span<double> row, int c, int e)
    {
        int w = row.Length;
        var to = MemoryMarshal.Cast<double, Vector<double>>(row);
        ReadOnlySpan<Vector<double>> before = MemoryMarshal.Cast<double, Vector<double>>(Of(_replies, e - 1)), at = MemoryMarshal.Cast<double, Vector<double>>(Of(_replies, e)), after = MemoryMarshal.Cast<double, Vector<double>>(Of(_replies, e + 1));
        Vector3D one = _n[e - 1], two = _n[e], along = _along2[c];
        int y = to.Length, z = 2 * y;
        for (int i = 0; i < y; i++)
        {
            to[i] += along.X * at[i] + along.Y * at[y + i] + along.Z * at[z + i];
            to[i] -= (one.X * (before[i] - at[i]) + one.Y * (before[y + i] - at[y + i]) + one.Z * (before[z + i] - at[z + i])) * _axial[e - 1] + (two.X * (after[i] - at[i]) + two.Y * (after[y + i] - at[y + i]) + two.Z * (after[z + i] - at[z + i])) * _axial[e];
        }
    }

    private Span<double> Of(double[] all, int node) => all.AsSpan(3 * node * _wide, 3 * _wide);
    /// <summary>row -= x, y and z of all slides times "by".</summary>
    private static void Less(Span<double> row, ReadOnlySpan<double> xyz, in Vector3D by)
    {
        int w = row.Length;
        var to = MemoryMarshal.Cast<double, Vector<double>>(row);
        ReadOnlySpan<Vector<double>> x = MemoryMarshal.Cast<double, Vector<double>>(xyz[..w]), y = MemoryMarshal.Cast<double, Vector<double>>(xyz.Slice(w, w)), z = MemoryMarshal.Cast<double, Vector<double>>(xyz.Slice(2 * w, w));
        for (int i = 0; i < to.Length; i++) to[i] -= x[i] * by.X + y[i] * by.Y + z[i] * by.Z;
    }

    /// <summary>
    /// How the whole cable answers when the material of a slide runs: through the elimination that <see cref="Factor"/> prepared, forwards and back. For all slides, as many at once as the processor can take:
    /// one after the other this was the largest part of a cable that is wound tightly over 30 edges (the eighth test in the game, 2026-12-29).
    /// Every number is added in the same order as one after the other, so the results are the same to the last bit: tests of cables on rough ground hang on that.
    /// </summary>
    private void Answers()
    {
        int n = Pieces, lanes = Vector<double>.Count, w = _wide = (_slid + lanes - 1) / lanes * lanes, size = 3 * (n + 1) * w;
        if (_carried.Length < size) { _carried = new double[2 * size]; _replies = new double[2 * size]; }
        Array.Clear(_carried, 0, size);
        Of(_replies, 0).Clear(); Of(_replies, n).Clear();
        Array.Clear(_turnsOf);
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            (_turnsOf[c], _turnsOf[c + w], _turnsOf[c + 2 * w]) = (_slipTurn[c].X, _slipTurn[c].Y, _slipTurn[c].Z);
            for (int i = Math.Max(0, e - 2); i <= Math.Min(n, e + 2); i++) { var push = PushOn(c, e, i); int at = 3 * i * w + c; (_carried[at], _carried[at + w], _carried[at + 2 * w]) = (push.X, push.Y, push.Z); }
        }
        Span<Vector<double>> on = stackalloc Vector<double>[3 * _cols];
        for (int q = 0; q < w; q += lanes)
        {
            Vector<double> lx = default, ly = default, lz = default, bx = default, by = default, bz = default, rx = default, ry = default, rz = default;      // of the last node and the one before
            Vector<double> ax = new(_carried, q), ay = new(_carried, q + w), az = new(_carried, q + 2 * w), tx = new(_turnsOf, q), ty = new(_turnsOf, q + w), tz = new(_turnsOf, q + 2 * w);     // it takes the turning along from the start
            on.Clear();
            for (int i = Math.Max(1, _slot[q] - 2); i <= n; i++)
            {
                int at = 3 * i * w + q;
                (rx, ry, rz) = (new(_carried, at), new(_carried, at + w), new(_carried, at + 2 * w));
                if (_bends && i > 2) { double far = _far[i - 2]; rx += bx * far; ry += by * far; rz += bz * far; }
                if (i > 1) Turned(_to[i - 1], lx, ly, lz, ref rx, ref ry, ref rz);
                if (i == n) break;
                rx.CopyTo(_carried, at); ry.CopyTo(_carried, at + w); rz.CopyTo(_carried, at + 2 * w);
                (bx, by, bz) = (lx, ly, lz);
                lx = ly = lz = default;
                Straight(_inverse[i], rx, ry, rz, ref lx, ref ly, ref lz);
                Turned(_b[i], lx, ly, lz, ref ax, ref ay, ref az);
                if (_turns) Turned(_w[i], lx, ly, lz, ref tx, ref ty, ref tz);
                for (int k = 0; k < _cols; k++) if (_firstTied[k] <= i) Turned(_z[k][i], lx, ly, lz, ref on[3 * k], ref on[3 * k + 1], ref on[3 * k + 2]);
            }
            Vector<double> ux = default, uy = default, uz = default;
            if (_turns) { Straight(_ww, tx, ty, tz, ref ux, ref uy, ref uz); Turned(_wa, ux, uy, uz, ref ax, ref ay, ref az); Turned(_wb, ux, uy, uz, ref rx, ref ry, ref rz); }
            ux.CopyTo(_turnsOf, q); uy.CopyTo(_turnsOf, q + w); uz.CopyTo(_turnsOf, q + 2 * w);
            int last = Math.Min(lanes, _slid - q);
            for (int c = 0; c < last; c++)
            {
                _slideA[q + c] = new Vector3D(ax[c], ay[c], az[c]);
                _slideB[q + c] = new(rx[c], ry[c], rz[c]);
                _slideTurn[q + c] = new(ux[c], uy[c], uz[c]);
            }
            for (int k = 0; k < _cols; k++)
            {
                bool tied = _firstTied[k] < int.MaxValue;
                if (tied) Turned(_wk[k], ux, uy, uz, ref on[3 * k], ref on[3 * k + 1], ref on[3 * k + 2]);
                for (int c = 0; c < last; c++) _slideK[(q + c) * _cols + k] = tied ? new(on[3 * k][c], on[3 * k + 1][c], on[3 * k + 2][c]) : default;
            }
            lx = ly = lz = bx = by = bz = default;
            for (int i = n - 1; i > 0; i--)
            {
                int at = 3 * i * w + q;
                (rx, ry, rz) = (new(_carried, at), new(_carried, at + w), new(_carried, at + 2 * w));
                if (i + 1 < n) Straight(_to[i], lx, ly, lz, ref rx, ref ry, ref rz);
                if (_bends && i + 2 < n) { double far = _far[i]; rx += bx * far; ry += by * far; rz += bz * far; }
                if (_turns) Straight(_w[i], ux, uy, uz, ref rx, ref ry, ref rz);
                (bx, by, bz) = (lx, ly, lz);
                lx = ly = lz = default;
                Straight(_inverse[i], rx, ry, rz, ref lx, ref ly, ref lz);
                lx.CopyTo(_replies, at); ly.CopyTo(_replies, at + w); lz.CopyTo(_replies, at + 2 * w);
            }
        }
        // to += m times v, and the same with m turned
        static void Straight(in Matrix3 m, in Vector<double> x, in Vector<double> y, in Vector<double> z, ref Vector<double> toX, ref Vector<double> toY, ref Vector<double> toZ)
        {
            toX += x * m.Xx + y * m.Xy + z * m.Xz;
            toY += x * m.Yx + y * m.Yy + z * m.Yz;
            toZ += x * m.Zx + y * m.Zy + z * m.Zz;
        }
        static void Turned(in Matrix3 m, in Vector<double> x, in Vector<double> y, in Vector<double> z, ref Vector<double> toX, ref Vector<double> toY, ref Vector<double> toZ)
        {
            toX += x * m.Xx + y * m.Yx + z * m.Zx;
            toY += x * m.Xy + y * m.Yy + z * m.Zy;
            toZ += x * m.Xz + y * m.Yz + z * m.Zz;
        }
    }

    /// <summary>Inverts a small symmetric positive matrix.</summary>
    private static void Small(Span<double> d, int m, double[] result)
    {
        // Row by row, the columns before c are done in "d" and those after it are still empty in the result.
        for (int i = 0; i < m; i++) for (int j = 0; j < m; j++) result[i * m + j] = i == j ? 1 : 0;
        for (int c = 0; c < m; c++)
        {
            double s = 1 / d[c * m + c];
            Span<double> left = d.Slice(c * m + c, m - c), right = result.AsSpan(c * m, c + 1);
            for (int j = 0; j < left.Length; j++) left[j] *= s;
            for (int j = 0; j < right.Length; j++) right[j] *= s;
            for (int i = 0; i < m; i++)
            {
                double q = d[i * m + c];
                if (i == c || q == 0) continue;
                Less(d.Slice(i * m + c, m - c), left, q);
                Less(result.AsSpan(i * m, c + 1), right, q);
            }
        }
        static void Less(Span<double> row, ReadOnlySpan<double> by, double q)
        {
            int lanes = Vector<double>.Count, j = 0;
            for (; j + lanes <= row.Length; j += lanes) (new Vector<double>(row[j..]) - new Vector<double>(by[j..]) * q).CopyTo(row[j..]);
            for (; j < row.Length; j++) row[j] -= q * by[j];
        }
    }

    private void FillSlides()
    {
        for (int c = 0; c < _slid; c++) _c0[c] += _drive[c] + (_turns ? Vector3D.Dot(_slideTurn[c], _driven) : 0);
        for (int c = 0; c < _slid; c++)
        {
            double s = 0;
            for (int k = 0; k < _slid; k++) s += _soften[c * _slid + k] * _c0[k];
            _ra += _slideA[c] * s;
            _rb += _slideB[c] * s;
            for (int k = 0; k < _cols; k++) _rk[k] += _slideK[c * _cols + k] * s;
        }
    }

    private void RecoverSlides()
    {
        int n = Pieces;
        Span<double> drive = stackalloc double[_slid];
        for (int c = 0; c < _slid; c++) drive[c] = _c0[c] + Vector3D.Dot(_slideA[c], _next[0]) + Vector3D.Dot(_slideB[c], _next[n]);
        for (int c = 0; c < _slid; c++) for (int k = 0; k < _cols; k++) drive[c] += Vector3D.Dot(_slideK[c * _cols + k], _next[n + 1 + k]);
        for (int c = 0; c < _slid; c++)
        {
            double s = 0;
            for (int k = 0; k < _slid; k++) s += _soften[c * _slid + k] * drive[k];
            _sig[c] = s;
        }
        for (int c = 0; c < _slid; c++) _turn += _slideTurn[c] * _sig[c];
        for (int i = 1; i < n; i++)
        {
            ReadOnlySpan<double> reply = Of(_replies, i), y = reply[_wide..], z = reply[(2 * _wide)..];
            var sum = _next[i];
            for (int c = 0; c < _slid; c++) { double by = _sig[c]; sum.X += reply[c] * by; sum.Y += y[c] * by; sum.Z += z[c] * by; }
            _next[i] = sum;
        }
    }

    /// <summary>The pull in the pieces beside the slides, after <see cref="Recover"/> has set it as if nothing ran.</summary>
    private void PullSlides()
    {
        _ranIn = 0;
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            double more = _sig[c] - _sigAt[c];
            Tension[e - 1] += _axial[e - 1] / _h * more;
            Tension[e] -= _axial[e] / _h * more;
            if (e == 1) _ranIn = -more;
        }
    }

    /// <summary>By how much more a piece holds back at these speeds of the slides than was solved with, N·s.</summary>
    private double Refused(int piece, double[] speeds) => Holds(Into(piece, speeds), piece, out _) - _back0[piece] + _back1[piece] * Into(piece, _sig);

    /// <summary>How far what holds at the slides is from what was solved with, N·s.</summary>
    private double WrongSlides()
    {
        double wrong = 0;
        for (int c = 0; c < _slid; c++)
        {
            wrong = Math.Max(wrong, Math.Abs(Holds(c, _sig[c], out _) - _f0[c] - _f1[c] * _sig[c]));
            for (int i = _slot[c] - 1; i <= _slot[c]; i++) wrong = Math.Max(wrong, Math.Abs(Refused(i, _sig)));
        }
        return wrong;
    }

    /// <summary>As <see cref="CableTouch.Reload"/>: the pull that friction goes by follows only a finished solution.</summary>
    private bool ReloadSlides(double fine)
    {
        if (_slid == 0 || _shares >= FrictionRounds) return false;
        double worst = 0;
        for (int c = 0; c < _slid; c++) worst = Math.Max(worst, _holds[c] * Math.Abs(Math.Max(0, Math.Max(Tension[_slot[c] - 1], Tension[_slot[c]])) * _h - _load[c]));
        if (worst <= fine) return false;
        _shares++;
        for (int c = 0; c < _slid; c++) _load[c] = Math.Max(0, Math.Max(Tension[_slot[c] - 1], Tension[_slot[c]])) * _h;
        return true;
    }

    private readonly double[] _keptLoad = new double[MostSlides];
    private void KeepSlides() => Array.Copy(_load, _keptLoad, _slid);
    private void KeptSlides() => Array.Copy(_keptLoad, _load, _slid);

    private void FinishSlides()
    {
        // In a tick that was not solved to the end, a piece could still run empty. Then all slides stop a little sooner, together: no length is made or lost.
        double part = 1;
        Give(_sig.AsSpan(0, _slid));
        for (int c = 0; c < _slid; c++)
            for (int i = _slot[c] - 1; i <= _slot[c]; i++)
                if (_give[i] < 0) part = Math.Min(part, Math.Max(0, Rest[i] - Math.Min(Same / 2, Rest[i])) / -_give[i]);
        double part_ = Math.Max(part, 1e-9);
        for (int c = 0; c < _slid; c++) _sig[c] *= part;
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            // with the speed that was solved: if they stop sooner, the material still has its momentum
            Vector3D one = _next[e] + _start[e - 1] * (_sig[c] / part_), two = _next[e] + _start[e] * (_sig[c] / part_);
            (Comes[e], Goes[e]) = (one, two);
            SlideLoss += (_f0[c] + _f1[c] * _sig[c]) * _sig[c];
            Flow[e] = _sig[c];
        }
        // What runs into a piece first, then what runs out of it, whichever way: so none of them is empty in between.
        for (int c = 0; c < _slid; c++) if (_sig[c] > 0) RunOver(_slot[c], _sig[c] * _h, 1);
        for (int c = _slid - 1; c >= 0; c--) if (_sig[c] < 0) RunOver(_slot[c], -_sig[c] * _h, -1);
    }

    /// <summary>
    /// So much cable, m, runs over the edge at this node. Half of each piece belongs to the node at either end of it, and these halves move along: the node before gives half of what ran, all of it goes round
    /// the corner, and half goes on to the next node. Everything takes its momentum along. That the direction is another one behind the edge is for the next tick: there the cable pushes at the edge for it.
    /// </summary>
    private void RunOver(int e, double ran, int way)
    {
        int from = way > 0 ? e - 1 : e, to = way > 0 ? e : e - 1, before = e - way, next = e + way;
        double half = _mu * ran / 2, one = _mu * Rest[from] / 2, two = _mu * Rest[to] / 2;
        Vector3D Now(int node, int piece) => node == 0 || node == Pieces || !Slides[node] ? _next[node] : piece < node ? Comes[node] : Goes[node];
        ref var here = ref way > 0 ? ref Comes[e] : ref Goes[e];
        ref var there = ref way > 0 ? ref Goes[e] : ref Comes[e];
        here = (here * one + Now(before, from) * half) / (one + half);
        there = (there * two + here * (2 * half)) / (two + 2 * half);
        Rest[from] -= ran;
        Rest[to] += ran;
        // What a cut corner still lacks (Join) cannot be more than what is left there: the rest of it went along.
        double along = Math.Max(0, _short[from] - Math.Max(0, Rest[from] - Same));
        _short[from] -= along;
        _short[to] += along;
        if (next == 0) _kickA += (there - _next[0]) * half;
        else if (next == Pieces) _kickB += (there - _next[next]) * half;
        else if (Slides[next]) Mix(next, to, there, half, two + half);
        else _next[next] += (there - _next[next]) * (half / Mass(next));
    }
}
