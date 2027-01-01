using System.Diagnostics;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>Gives the shapes of one body that may be near a box, in that body's coordinates. The game's side of it is Game\Solids; the solver only asks.</summary>
internal interface IShapes
{
    /// <returns>True: this answer stays right until <see cref="Version"/> changes. False: ask again in the next tick.</returns>
    bool Near(in Vector3D min, in Vector3D max, List<Hull> into);
    /// <summary>Another number whenever something about the shapes has changed, or may have.</summary>
    int Version { get; }
}

/// <summary>Something the cable can touch: a body with its place and turning, and its shapes. Set by the caller every tick.</summary>
internal struct Obstacle
{
    /// <summary>Its number on the solver's list.</summary>
    public int Body;
    public IShapes Shapes;
    /// <summary>Where its own coordinates begin, and their three directions, in the world.</summary>
    public Vector3D Origin, X, Y, Z;
    /// <summary>
    /// For a body that can move: the speed its own fall adds in this tick after the solver, m/s, and with how much of that it moves already in this tick, 0..1
    /// (<see cref="Tether.FallsA"/>). The caller knows both. Whether it falls at all, or stands on something, is what the solution of the tick tells.
    /// </summary>
    public Vector3D Gains;
    public double Share;
    /// <summary>Not a thing but somebody: is pushed until he goes this fast against "Frame", m/s, and by no more. 0: a real surface.</summary>
    public double Bears;
    public Vector3D Frame;
    public readonly Vector3D In(in Vector3D p) { var d = p - Origin; return new(Vector3D.Dot(d, X), Vector3D.Dot(d, Y), Vector3D.Dot(d, Z)); }
    public readonly Vector3D Turned(in Vector3D v) => X * v.X + Y * v.Y + Z * v.Z;
}

/// <summary>
/// Where one cable touches something, and what happens there.
///
/// A contact sits anywhere on a piece and acts on the two nodes of that piece by its place between them, so a sharp edge between two nodes holds the cable as
/// well as a floor below a node. It is part of the cable's own solution (<see cref="Chain"/>): pull, bending, drum, grids and contacts are found together.
///
/// A surface only pushes, and only as much as it takes for the cable not to get into it within this tick. There is no bounce. Friction is Coulomb's: never more
/// than its share of that push, always against the sliding. Both are taken at the END of the tick, so a contact with something that stands still takes energy
/// and gives none. For a given push of the surface both are the slope of one bowl-shaped energy, like everything else in the tick; so the same search finds
/// the solution however many places touch. The push that friction goes by is held until that solution is found, then set to what was found, and all is solved
/// again until the two agree. Never in between: a push from a half-finished solution makes a wild friction, and that a wilder push.
///
/// Where it touches is looked for on the whole way of each piece through the tick, not only at its end. The middle line of the cable never enters a shape: the
/// first face or edge it would cross stops it. That is what keeps a fast cable from coming out on the other side of a thin wall.
/// </summary>
internal sealed partial class CableTouch
{
    /// <summary>What one body that can move gets from the whole cable in this tick: an impulse at this point, N·s, and what turns it besides, N·m·s.</summary>
    internal struct Reaction { public int Obstacle; public Vector3D At, Impulse, Turn; }
    /// <summary>For the caller, after the solver: this has to go to the bodies.</summary>
    public List<Reaction> Reactions { get; } = [];

    internal struct Contact
    {
        /// <summary>On this piece, this far along it, 0..1.</summary>
        public int Piece;
        public double U;
        public int Obstacle;
        public Hull Hull;
        /// <summary>Out of the surface, in the world.</summary>
        public Vector3D Normal;
        /// <summary>How fast that place on the cable has to leave the surface at least, m/s: negative while there is air between them.</summary>
        public double Wanted;
        /// <summary>So much of that is only what the grid at the end of this piece still falls in this tick, m/s along the normal (see <see cref="FallsA"/>).</summary>
        internal double Falls;
        /// <summary>So much of it is what a body that can move came closer by what only the engine knew, m/s.</summary>
        internal double Back;
        /// <summary>The surface's own speed there, less how fast the material of the cable runs along the piece.</summary>
        public Vector3D Moves;
        /// <summary>The surface's own speed there. An edge has only this one, however fast the cable runs over it.</summary>
        internal Vector3D Surface;
        /// <summary>The push that friction goes by, N·s.</summary>
        public double Load;
        /// <summary>The one it went by before that in this tick, and the push that came of it; below 0: none yet.</summary>
        internal double Tried, Got;
        /// <summary>What friction went by in the end. Where that was not quite found (see <see cref="Reload"/>) the next tick begins there, not at the push that came of it.</summary>
        internal double Went;
        /// <summary>It is on a body that can move: which one (see Movable.cs), and from its centre to this place. Its own speed is then not in "Moves". -1: something that stands still.</summary>
        internal int Slot;
        internal Vector3D Arm;
        /// <summary>It lies on an edge there, not on a face.</summary>
        public bool Edge;
        /// <summary>With "Most": the place is in the ground, which holds it against any other way than the one out.</summary>
        internal bool Holds;
        /// <summary>It never pushes with more than this, N·s, and does not rub: ground that the cable is dug out of (see DigOut), or a person. 0: a real surface, which pushes as much as it takes.</summary>
        internal double Most;
        /// <summary>A person takes no more than this, N·s, from all places that touch him together (see <see cref="Crowded"/>).</summary>
        internal double Together;
        internal readonly bool Dug => Most > 0 && Hull.Ground;
        /// <summary>With the speeds that were looked at it goes through the ground there, on its way or at its end.</summary>
        internal bool Through;
        // about the state looked at last: impulse on the cable = P - G x speed
        internal Matrix3 G;
        internal Vector3D P;
        /// <summary>What the cable gets here in this tick, N·s. The body gets the opposite.</summary>
        public Vector3D Impulse;
    }

    /// <summary>
    /// A surface is so many times as stiff as a piece of the cable is against pull. The cable then sinks in by micrometres. A thousand times more would not be
    /// more real, only harder to solve: one pull that bends over an edge would jump between nothing and everything with every step of the search.
    /// </summary>
    private const double Harder = 20;
    /// <summary>What a surface puts against a speed into it, N·s per m/s.</summary>
    private double _hard;
    /// <summary>Slower than this, m/s, friction holds and does not rub: 36 mm in an hour.</summary>
    internal const double Creeps = 1e-5;
    /// <summary>How much of the exact slope of sliding friction the search goes by. All of it would be flat along the sliding, and the steps too long.</summary>
    internal const double Exact = 0.9;
    /// <summary>With less air than this it counts as a contact that may act, m. Only a matter of looking less often.</summary>
    private const double Margin = 0.01;
    /// <summary>A cable that is inside something is brought out by this share per tick, at most so fast, m/s.</summary>
    private const double Recovers = 0.35, RecoverSpeed = 0.5;
    /// <summary>
    /// Deeper than this in a shape at the start of a tick, m, it did not get there by moving: a block was built where the cable runs, or a cable was made through a
    /// wall. Pushing it out would tear at both. It is left alone, for this shape, until it has come out.
    /// </summary>
    private const double Deep = 0.1;
    /// <summary>A contact that is off by less within this tick, m, needs no other look.</summary>
    private const double Fine = 1e-4;
    /// <summary>An edge that sticks out no further than a face by this, m, is that face.</summary>
    private const double Level = 1e-6;
    internal const int MostRounds = 8;
    internal const int MostReloads = 6;

    // set by the caller
    public readonly List<Obstacle> Obstacles = [];
    public double Radius, Friction;
    /// <summary>The bodies as they go on their joints, for the first look only (<see cref="Joints.Goes"/>); null: as they are.</summary>
    internal BodyState[]? Goes;
    /// <summary>What holds bodies together; null: nothing.</summary>
    internal Joints? Joined;
    /// <summary>Shapes of this block are not there for the cable: its own winch, while an empty head comes home over its rim (<see cref="Winch.ComingHome"/>).</summary>
    public object? Housing;
    /// <summary>A cable fits in a slot that is this much wider than itself.</summary>
    internal const double Fits = 1.1;
    /// <summary>This shape is not there for this cable: its own housing on the way home, or what closes a slot that it fits in.</summary>
    private bool Absent(Hull hull) => Housing != null && ReferenceEquals(hull.Owner, Housing) || hull.Slit > 0 && hull.Slit >= 2 * Radius * Fits;
    /// <summary>What <see cref="Between"/> found last.</summary>
    public Hull? Blocks { get; private set; }
    /// <summary>The end itself is kept out as well: a loose end. Not a head, which has its own contact, and not a fixing.</summary>
    public bool OpenA, OpenB;

    // readings
    /// <summary>Places that push now.</summary>
    public int Count { get; private set; }
    /// <summary>All of them together, N.</summary>
    public double Force { get; private set; }
    /// <summary>How far the cable's surface is inside something at the start of the tick, at worst, m.</summary>
    public double Depth { get; private set; }
    /// <summary>What friction has taken out so far, J.</summary>
    public double Loss { get; private set; }
    /// <summary>Shapes it is deep inside of, and which are therefore not there for it.</summary>
    public int Inside { get; private set; }
    /// <summary>How often it was looked for contacts in this tick, pairs of piece and shape looked at, and the time for it.</summary>
    public int Rounds { get; private set; }
    public int Pairs { get; private set; }
    /// <summary>How many of the places where it touches are on the ground.</summary>
    public int OnGround { get { int n = 0; foreach (ref readonly var c in Contacts) if (c.Hull.Ground && c.Load > 0) n++; return n; } }
    public double Microseconds { get; private set; }
    public ReadOnlySpan<Contact> Contacts => _now.AsSpan(0, _count);
    /// <summary>Did this piece lie on something in the last tick, or next to it, closer than it is thick?</summary>
    internal bool Near(int piece) { for (int i = 0; i < _count; i++) if (_now[i].Piece == piece && _now[i].Wanted * _h > -2 * Radius) return true; return false; }

    /// <summary>
    /// What the grids at both ends still get to move in this tick besides their speed (<see cref="Tether.FallsA"/>): a place on the first or the last piece goes with them. Without it a
    /// cable that lay on something close to a load was taken 2 to 3 mm further down in every tick than it was held, and sank in until coming out was as fast: 8 mm, a whole Light cable.
    /// </summary>
    internal Vector3D FallsA, FallsB;
    private double Falls(Chain c, int p, double u, in Vector3D normal) => (p == 0 ? Vector3D.Dot(FallsA, normal) * (1 - u) : 0) + (p == c.Pieces - 1 ? Vector3D.Dot(FallsB, normal) * u : 0);

    private Contact[] _now = new Contact[16], _found = new Contact[16];
    private int _count, _foundCount;
    private Vector3D[] _from = [], _to = [];
    /// <summary>What is near each piece, for each obstacle: gathered once per tick with some room, and again only if a look goes past it.</summary>
    private (int Look, Vector3D Min, Vector3D Max, int First, int Count)[] _places = [];
    private List<Hull> _near = [], _before = [];
    // What was found near is kept as long as the cable stays within the places that were searched and nothing has changed there: for a cable that lies still, the search was a quarter of all work.
    private int _gathered, _age, _fresh, _known;
    private bool _final;
    private readonly List<(IShapes Shapes, int Version)> _of = [];
    private const int Oldest = 60;
    private const double Room = 0.25;
    /// <summary>Shapes that came to be where the cable already was: not there for it until it is out of them. And those that were looked at closely and are none.</summary>
    private readonly List<Hull> _between = [], _over = [], _still = [], _fine = [];
    private bool _knows;
    /// <summary>Less than this inside of a new shape, m, is a surface that is where one was before.</summary>
    private const double New = 2e-3;
    /// <summary>The speeds of the last look that found nothing new.</summary>
    private Vector3D[] _clean = [];
    private bool _isClean;
    private double _h;
    private double _depth;
    private double[] _acts = [];
    private int _inside, _reloads, _crowds;


    /// <summary>This tick is the last one again (<see cref="Rest"/>): nothing is looked for.</summary>
    internal void Rests() => (Rounds, Pairs, Microseconds) = (0, 0, 0);

    /// <summary>What is near is asked for anew in the next tick that is solved. Ground that nobody asks for is forgotten after a while, and then nobody hears of it when somebody digs there (test LandKept).</summary>
    internal void Renews() => _final = false;

    /// <summary>Nothing is near any more.</summary>
    public void Clear() { Obstacles.Clear(); _over.Clear(); _near.Clear(); _knows = Open = _final = false; (_count, Count, Force, Depth, Inside, Rounds, Pairs, Microseconds) = (0, 0, 0, 0, 0, 0, 0, 0); }

    // ------------------------------------------------------------------------------------------------ where

    /// <summary>The first look in a tick, along the way the cable would go with the speeds it has.</summary>
    internal void Begin(Chain c, ReadOnlySpan<BodyState> bodies, double h, double stiffness)
    {
        Open = false;
        (_h, Rounds, Pairs, Microseconds, _depth, _inside, _reloads, _crowds) = (h, 0, 0, 0, 0, 0, 0, 0);
        _hard = Harder * stiffness * h * h;
        if (!Kept(c.Pieces))
        {
            (_near, _before) = (_before, _near);
            _near.Clear();
            _gathered++;
            (_age, _fresh, _final) = (0, -1, true);
            _of.Clear();
            foreach (var o in Obstacles) _of.Add((o.Shapes, o.Shapes.Version));
        }
        _known = _age == 0 ? -1 : _near.Count;
        _still.Clear(); _fine.Clear();
        _isClean = false;
        for (int i = 0; i < _count; i++) if (_now[i] is { Load: > 0, Went: > 0 }) _now[i].Load = _now[i].Went;
        Look(c, c.V, bodies);
        if (_fresh < 0) _fresh = _near.Count;
        Looked(c, c.V);
        for (int i = _over.Count - 1; i >= 0; i--) if (!_still.Contains(_over[i])) _over.RemoveAt(i);
        _knows = true;
        Keep(c.V, all: false);
        (Depth, Inside) = (_depth, _inside);
    }

    /// <summary>Is what was found near in the ticks before still all there is?</summary>
    private bool Kept(int pieces)
    {
        if (!_final || ++_age >= Oldest || pieces != _pieces || _of.Count != Obstacles.Count || _near.Count > 2 * _fresh + 32 /* a cable that moves: much of it is far behind by now */) return false;
        for (int k = 0; k < _of.Count; k++) if (!ReferenceEquals(_of[k].Shapes, Obstacles[k].Shapes) || _of[k].Version != Obstacles[k].Shapes.Version) return false;
        return true;
    }
    /// <summary>Was this shape near in the last tick already?</summary>
    private bool Before(Hull hull) => _known < 0 ? _before.Contains(hull) : _near.IndexOf(hull, 0, _known) >= 0;

    /// <summary>It was looked often enough, and there is still a place where it would get into something: <see cref="Stop"/> has to see to it.</summary>
    internal bool Open { get; private set; }

    /// <summary>With these speeds of the nodes, does it touch where it was not looked at? Then those contacts are there now, and all has to be solved again.</summary>
    internal bool Again(Chain c, Vector3D[] speed, ReadOnlySpan<BodyState> bodies)
    {
        if (Obstacles.Count == 0) return false;
        if (Clean(c, speed)) return false;       // the pushes were only made a little more exact since then
        // A cable that lies still goes where it was looked at first. By the same measure that look counts here too: all that it found was solved with.
        if (Rounds == 1 && Near(c, speed))
        {
            bool kept = true;
            for (int i = 0; i < _count && kept; i++) kept = _now[i].Dug || !_now[i].Through;
            if (kept) { _isClean = true; return false; }
        }
        Look(c, speed, bodies);
        bool bad = false;
        for (int i = 0; i < _foundCount && !bad; i++)
        {
            ref readonly var f = ref _found[i];
            bad = !f.Dug && Lacks(f, speed) > Fine && !Held(f, speed);
        }
        bool slips = false;     // through a ridge sideways, and at the end on the right side of the plane it was held by: no push can say that, only Stop
        for (int i = 0; i < _foundCount && !bad && !slips; i++) slips = _found[i].Through;
        // A plane that holds it goes on for ever, the side of a shape does not: has it gone past the end of what it is held by?
        for (int i = 0; i < _count && !bad && Rounds <= 3; i++) bad = !_now[i].Dug && _now[i].P != default && Push(_now[i], speed) > 0 && !Known(_now[i]);
        Open = bad || slips;
        if (_isClean = !Open) Looked(c, speed);
        if (!bad || Rounds > MostRounds) return false;
        Keep(speed, all: Rounds > 3);       // else two places could take turns for ever
        return true;
    }

    /// <summary>
    /// Has it been looked with these speeds, and nothing was in the way? Not so if the last pass that was allowed found the solution: then there was none left for a
    /// look, and what it goes through would not be known.
    /// </summary>
    internal bool Clean(Chain c, Vector3D[] speed)
    {
        return _isClean && Near(c, speed);
    }
    private void Looked(Chain c, Vector3D[] speed)
    {
        int all = c.Pieces + 1 + 2 * Slots;
        if (_clean.Length < all) _clean = new Vector3D[2 * all];
        Array.Copy(speed, _clean, all);
    }
    private bool Near(Chain c, Vector3D[] speed)
    {
        double most = 0;
        for (int i = 0; i <= c.Pieces; i++) most = Math.Max(most, (speed[i] - _clean[i]).LengthSquared());
        for (int s = 0, i = c.Pieces + 1; s < Slots; s++, i += 2)
        {
            double far = (speed[i] - _clean[i]).Length() + (speed[i + 1] - _clean[i + 1]).Length() * _movers[s].Reach;
            most = Math.Max(most, far * far);
        }
        return most * _h * _h < Fine * Fine / 16;
    }

    /// <summary>How far it gets in at this place with these speeds, m.</summary>
    private double Lacks(in Contact c, Vector3D[] speed) => (c.Wanted - Vector3D.Dot(At(c, speed) - c.Moves, c.Normal)) * _h;

    /// <summary>
    /// Was it solved with this place already, and does it get in no further than that? A surface gives way by a little under what presses on it, a tight cable over an edge
    /// by 0.25 mm with 170 kN: that is the solution and nothing new. It was looked for eleven times in every tick, by a cable that hung still.
    /// </summary>
    private bool Held(in Contact f, Vector3D[] speed)
    {
        double lacks = Lacks(f, speed);
        for (int k = 0; k < _count; k++)
        {
            ref readonly var c = ref _now[k];
            if ((ReferenceEquals(c.Hull, f.Hull) || c.Hull.Ground && f.Hull.Ground) && !c.Dug && Math.Abs(c.Piece + c.U - f.Piece - f.U) < .3 && Vector3D.Dot(c.Normal, f.Normal) > .99 && lacks <= Lacks(c, speed) + Fine) return true;
        }
        return false;
    }

    private bool Known(in Contact c)
    {
        for (int i = 0; i < _foundCount; i++) if (ReferenceEquals(_found[i].Hull, c.Hull) && Math.Abs(_found[i].Piece + _found[i].U - c.Piece - c.U) < .3 && Vector3D.Dot(_found[i].Normal, c.Normal) > .9) return true;
        return false;
    }

    /// <summary>So close to a slide the contact is the slide's own.</summary>
    internal double Nearby(Hull hull) => 2 * (Radius + hull.Round);

    /// <summary>What was found counts from now on. The push at places that were known is taken over: friction starts from it.</summary>
    private void Keep(Vector3D[] speed, bool all)
    {
        for (int i = 0; i < _foundCount; i++)
        {
            ref var f = ref _found[i];
            double near = .3, load = 0;     // of the nearest one: beside a node that hangs in the air there may be an edge that carries all
            for (int k = 0; k < _count; k++)
            {
                ref readonly var old = ref _now[k];
                double away = Math.Abs(old.Piece + old.U - f.Piece - f.U);
                if (away < near && (ReferenceEquals(old.Hull, f.Hull) || old.Hull.Ground && f.Hull.Ground) && Vector3D.Dot(old.Normal, f.Normal) > .9) (near, load) = (away, old.Load);
            }
            f.Load = Math.Max(f.Load, load);
        }
        if (all)
            for (int k = 0; k < _count; k++)
            {
                bool known = false;
                for (int i = 0; i < _foundCount && !known; i++) known = ReferenceEquals(_found[i].Hull, _now[k].Hull) && _found[i].Piece == _now[k].Piece && Math.Abs(_found[i].U - _now[k].U) < 1e-3 && Vector3D.Dot(_found[i].Normal, _now[k].Normal) > 1 - 1e-6;
                if (!known && !_now[k].Dug) Add(_now[k]);
            }
        (_now, _found) = (_found, _now);
        _count = _foundCount;
        if (all) Pinched(_now, _count);       // one side may be from this look, the other from an earlier one
    }

    private void Add(in Contact c)
    {
        if (_foundCount == _found.Length) Array.Resize(ref _found, _found.Length * 2);
        _found[_foundCount++] = c;
    }

    private void Look(Chain c, Vector3D[] speed, ReadOnlySpan<BodyState> bodies)
    {
        long start = Stopwatch.GetTimestamp();
        Rounds++;
        _foundCount = 0;
        int n = c.Pieces;
        if (_from.Length <= n) { _from = new Vector3D[2 * n + 1]; _to = new Vector3D[2 * n + 1]; }
        Span<double> soonest = stackalloc double[n];
        soonest.Fill(2);
        if (_places.Length < n * Obstacles.Count) Array.Resize(ref _places, 2 * n * Obstacles.Count);
        _pieces = n;
        Later(c, speed, bodies);
        if (Rounds == 1) { if (_dug.Length < n) _dug = new bool[2 * n]; Array.Clear(_dug); _lifts.Clear(); (_digging, _dugBefore) = (_dugBefore, _digging); _digging.Clear(); }
        for (int k = 0; k < Obstacles.Count; k++)
        {   // first what is near, of all bodies: whether a side of a shape is open depends on the others
            Ways(c, speed, bodies, k);
            for (int p = 0; p < n; p++)
            {
                Reach(p, out var min, out var max);
                ref var place = ref _places[k * n + p];
                if (place.Look == _gathered && min.X >= place.Min.X && min.Y >= place.Min.Y && min.Z >= place.Min.Z && max.X <= place.Max.X && max.Y <= place.Max.Y && max.Z <= place.Max.Z) continue;
                int first = _near.Count;
                var room = new Vector3D(Room);
                _final &= Obstacles[k].Shapes.Near(min - room, max + room, _near);
                place = (_gathered, min - room, max + room, first, _near.Count - first);
            }
            if (Rounds == 1) DigOut(c, Obstacles[k], k, bodies[Obstacles[k].Body]);
        }
        for (int k = 0; k < Obstacles.Count; k++)
        {
            var o = _then[k];
            ref readonly var body = ref bodies[o.Body];
            if (Obstacles.Count > 1) Ways(c, speed, bodies, k);
            for (int p = 0; p < n; p++)
            {
                Vector3D a = _from[p], b = _from[p + 1], a1 = _to[p], b1 = _to[p + 1];
                Reach(p, out var min, out var max);
                var place = _places[k * n + p];
                for (int q = place.First; q < place.First + place.Count; q++)
                {
                    var hull = _near[q];
                    if (Absent(hull)) continue;
                    double r = hull.Round;
                    if (hull.Min.X - r > max.X || hull.Max.X + r < min.X || hull.Min.Y - r > max.Y || hull.Max.Y + r < min.Y || hull.Min.Z - r > max.Z || hull.Max.Z + r < min.Z) continue;
                    Pairs++;
                    if (hull.Ground) { if (!_dug[p]) PairGround(c, o, k, hull, p, a, b, a1, b1, body); }
                    else Pair(c, o, k, hull, p, a, b, a1, b1, body, soonest);
                }
            }
        }
        _stood = c.X;
        Pinched(_found, _foundCount);
        foreach (var lift in _lifts) Add(lift);
        Microseconds += Stopwatch.GetElapsedTime(start).TotalMicroseconds;
    }

    /// <summary>Where the nodes are, for all bodies alike.</summary>
    private Vector3D[] _stood = [];

    /// <summary>
    /// In a gap that is narrower than the cable, both sides would bring it out, against each other, and crush it. There it is only kept from getting deeper: that both sides can do at once. So two
    /// that push against each other may ask for no more than a straight piece can do for both: use the room that one of them has, and, if they are far enough apart and nothing holds it on the
    /// other side of one of them, turn. A cable that a load beside it bends like a lever, over the floor of a passage and against its roof, is in no gap. Never brought out, it sank in there in
    /// every tick by what a surface gives way under the load, and before that by what the load still falls in the tick (test TouchPassage).
    /// The two sides of a thin crest that the cable is bent around are no gap either: they look away from each other, in a gap they face each other. Taken for one, a cable stayed in such crests for
    /// hundreds of ticks while it was dragged (test LandRough).
    /// </summary>
    private void Pinched(Contact[] c, int count)
    {
        Vector3D Place(in Contact at) => _stood[at.Piece] + (_stood[at.Piece + 1] - _stood[at.Piece]) * at.U;
        for (int i = 0; i < count; i++)
            for (int j = 0; j < i; j++)
            {
                if (!Against(c[i], c[j])) continue;
                double one = c[i].Wanted + c[i].Falls, two = c[j].Wanted + c[j].Falls, turns = RecoverSpeed * Math.Max(0, Math.Abs(c[i].Piece + c[i].U - c[j].Piece - c[j].U) - Beside);
                if (one + two <= 0) continue;
                for (int k = 0; k < count && turns > 0; k++) if (Behind(c[k], c[i], c[j]) && Against(c[k], c[j]) || Behind(c[k], c[j], c[i]) && Against(c[k], c[i])) turns = 0;
                if (c[i].Slot != c[j].Slot && (Gives(c[i]) || Gives(c[j]))) turns = Math.Max(turns, Raises);
                if (one > 0) c[i].Wanted = Math.Min(one, (two > 0 ? turns / 2 : turns - two) + Back(c[i])) - c[i].Falls;
                if (two > 0) c[j].Wanted = Math.Min(two, (one > 0 ? turns / 2 : turns - one) + Back(c[j])) - c[j].Falls;
            }
        bool Gives(in Contact a) => a.Slot >= 0 && _movers[a.Slot].Free;
        // what the cable pushed it away by a tick ago and something else, which it stands against, put back at once
        double Back(in Contact a) => Gives(a) ? a.Back : 0;
        bool Against(in Contact a, in Contact b)
        {
            if (Math.Abs(a.Piece + a.U - b.Piece - b.U) > 1 || a.Dug || b.Dug) return false;      // most of them, in a coil
            double turned = Vector3D.Dot(a.Normal, b.Normal);
            if (turned > -.5) return false;
            Vector3D over = Place(b) - Place(a);
            double facing = Radius * (1 - turned);
            return Vector3D.Dot(over, a.Normal) >= -facing && Vector3D.Dot(over, b.Normal) <= facing;
        }
        // On the same straight piece as both, past "b" as "a" sees it, and with no room there.
        static bool Behind(in Contact x, in Contact a, in Contact b)
        {
            double at = x.Piece + x.U, from = a.Piece + a.U, to = b.Piece + b.U;
            return (at - to) * (to - from) > 0 && Math.Floor(Math.Min(at, from) + 1e-9) + 1 >= Math.Max(at, from) - 1e-9 && x.Wanted + x.Falls > -RecoverSpeed;
        }
    }
    /// <summary>
    /// A loose piece of wreckage that came to lie on the cable is lifted by it this fast, m/s, until the cable has its room. Taken for a gap that cannot give way, it was never lifted, and with every stir of the
    /// heap the cable was a little deeper in it, up to its middle line and through it (in the game on 2026-12-31, and test TouchScrap).
    /// </summary>
    private const double Raises = .05;
    /// <summary>Closer together than this, as a share of a piece, two places move as one.</summary>
    private const double Beside = .25;

    /// <summary>
    /// How far a place on the cable is followed in one tick, seen from what it may meet, m: nothing goes faster than the caller's speed limit, neither the cable nor what it meets. A pass that is not at its end may have thrown a node, or a
    /// light part of a ship, a kilometre away. Followed all the way, the engine was asked for all shapes in 170 x 870 x 520 m for a cable of a few metres, once for each piece, and one tick took from 1 to 15 s (test RotorWinch).
    /// </summary>
    internal double Farthest = double.PositiveInfinity;
    private Vector3D Within(in Vector3D way)
    {
        double far = way.LengthSquared();
        return far > Farthest * Farthest ? way * (Farthest / Math.Sqrt(far)) : way;
    }

    /// <summary>Where the nodes are and where they would get to, as someone who moves with the body sees it.</summary>
    private void Ways(Chain c, Vector3D[] speed, ReadOnlySpan<BodyState> bodies, int k)
    {
        var o = Obstacles[k];
        ref readonly var body = ref bodies[o.Body];
        if (_moverOf[k] >= 0)
        {   // seen from the body: where it is now, and where both are then
            var then = _then[k];
            for (int i = 0; i <= c.Pieces; i++)
            {
                _from[i] = o.In(c.X[i]);
                _to[i] = _from[i] + Within(then.In(c.X[i] + (speed[i] + (i == 0 ? _moreA : i == c.Pieces ? _moreB : default)) * _h) - _from[i]);
            }
            return;
        }
        for (int i = 0; i <= c.Pieces; i++)
        {
            _from[i] = o.In(c.X[i]);
            _to[i] = o.In(c.X[i] + Within((speed[i] + (i == 0 ? FallsA : i == c.Pieces ? FallsB : default) - body.VelocityAt(c.X[i])) * _h));
        }
    }
    private void Reach(int p, out Vector3D min, out Vector3D max)
    {
        var reach = new Vector3D(Radius + Margin);
        min = Vector3D.Min(Vector3D.Min(_from[p], _from[p + 1]), Vector3D.Min(_to[p], _to[p + 1])) - reach;
        max = Vector3D.Max(Vector3D.Max(_from[p], _from[p + 1]), Vector3D.Max(_to[p], _to[p + 1])) + reach;
    }

    /// <summary>
    /// Is there room outside of this place on a shape's surface? Where blocks stand side by side, most of their faces and edges are buried in the next one. Nothing
    /// can be pushed out there: the other one would push it back, and the cable would be crushed between the two (the first test in the game: 6,400 kN).
    /// </summary>
    private bool Free(int k, Hull hull, int p, in Vector3D surface, in Vector3D normal)
    {
        return Free(k, hull, p, surface + normal * (hull.Round + Outside), Flush);
    }
    private bool Free(int k, Hull hull, int p, in Vector3D q, double flush)
    {
        for (int j = 0; j < Obstacles.Count; j++)
        {
            if (hull.Ground && j == k) continue;      // a surface that knows its neighbours: where it is met from outside, it is open
            var at = j == k ? q : _then[j].In(_then[k].Origin + _then[k].Turned(q));
            var place = _places[j * _pieces + p];
            for (int i = place.First; i < place.First + place.Count; i++)
            {
                var other = _near[i];
                double wide = other.Round + flush;
                if (at.X < other.Min.X - wide || at.X > other.Max.X + wide || at.Y < other.Min.Y - wide || at.Y > other.Max.Y + wide || at.Z < other.Min.Z - wide || at.Z > other.Max.Z + wide || ReferenceEquals(other, hull)) continue;
                if (hull.Ground && other.Ground) continue;      // a surface that knows its neighbours: where it is met from outside, it is open
                bool holds = true;
                foreach (ref readonly var f in other.Faces.AsSpan()) if (Vector3D.Dot(at, f.Normal) - f.Far > wide) { holds = false; break; }
                if (holds && !Absent(other) && !_over.Contains(other)) return false;
            }
        }
        return true;
    }
    /// <summary>
    /// Does an edge or a corner stick out in this direction, with all that is around it? Where two flush blocks meet, each of them has an edge and the floor has none:
    /// there it can only push the way the floor does. Looked at a little to four sides, almost square to the direction.
    /// </summary>
    private bool SticksOut(int k, Hull hull, int p, in Vector3D surface, in Vector3D normal)
    {
        const double wide = 5e-3, up = .05;
        var side = normal.Cross(Math.Abs(normal.X) < .7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0));
        side = Vector3D.Normalize(side);
        var other = normal.Cross(side);
        var from = surface + normal * (hull.Round + wide * up);
        return Free(k, hull, p, from + side * wide, 0) && Free(k, hull, p, from - side * wide, 0) && Free(k, hull, p, from + other * wide, 0) && Free(k, hull, p, from - other * wide, 0);
    }

    /// <summary>So far outside of a surface, m, it is looked whether there is something else.</summary>
    private const double Outside = 1e-3;
    /// <summary>Two blocks are side by side if there is less than this between them, m.</summary>
    private const double Flush = 1e-4;
    private int _pieces;

    /// <summary>The nearest way out of a shape for a piece that is in it, through a side that is open.</summary>
    private bool Out(int k, Hull hull, int p, in Vector3D a, in Vector3D b, out Side best)
    {
        Side level = default;
        for (double below = double.MaxValue; Next(hull, a, b, below, out best); below = best.Far)
        {
            Span(hull, a, b, out double from, out double to);
            best.U = best.Kind == Kind.Edge ? Math.Clamp(best.U, from, to) : (from + to) / 2;
            var x = a + (b - a) * best.U;
            x -= best.Normal * Vector3D.Dot(x - best.Place, best.Normal);
            if (!Free(k, hull, p, x, best.Normal)) continue;
            if (best.Kind != Kind.Edge || SticksOut(k, hull, p, x, best.Normal)) return true;
            if (level.Kind == Kind.None) level = best;      // an edge that is flush with what is beside it is a way out only if there is no other
        }
        best = level;
        return best.Kind != Kind.None;
    }

    /// <summary>Of all sides that are further in than "below" the one with the shortest way out.</summary>
    private static bool Next(Hull hull, in Vector3D a, in Vector3D b, double below, out Side best)
    {
        best = new() { Far = double.MinValue };
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double sa = Vector3D.Dot(a, f.Normal) - f.Far, sb = Vector3D.Dot(b, f.Normal) - f.Far, s = Math.Min(sa, sb);
            if (s > best.Far && s < below) best = new() { Kind = Kind.Face, Normal = f.Normal, Place = f.Normal * f.Far, Far = s, U = sa < sb ? 0 : 1 };
        }
        foreach (ref readonly var e in hull.Edges.AsSpan())
            if (Over(e, a, b, out var m, out double s, out double u) && u > 0 && u < 1 && s > best.Far + Level && s < below) best = new() { Kind = Kind.Edge, Normal = m, Place = e.A, Far = s, U = u };
        return best.Kind != Kind.None;
    }


    private enum Kind { None, Face, Edge }
    /// <summary>What keeps a piece and a shape apart, or would do it with the least way: a face or an edge, its direction and a place on it, how far.</summary>
    private struct Side { public Kind Kind; public Vector3D Normal, Place; public double Far, U; }

    /// <summary>The largest distance in any direction that can tell them apart. Below 0: the piece runs through the shape. False: further apart than "reach".</summary>
    private static bool Apart(Hull hull, in Vector3D a, in Vector3D b, double reach, out Side best)
    {
        best = new() { Far = double.MinValue };
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double sa = Vector3D.Dot(a, f.Normal) - f.Far, sb = Vector3D.Dot(b, f.Normal) - f.Far, s = Math.Min(sa, sb);
            if (s > reach) return false;
            if (s > best.Far) best = new() { Kind = Kind.Face, Normal = f.Normal, Place = f.Normal * f.Far, Far = s, U = sa < sb ? 0 : 1 };
        }
        foreach (ref readonly var e in hull.Edges.AsSpan())
        {
            if (!Over(e, a, b, out var m, out double s, out double u)) continue;
            if (s > reach) return false;
            // Beside the piece or level with a face, the face tells more: it holds the piece at two places.
            if (u > 0 && u < 1 && s > best.Far + Level) best = new() { Kind = Kind.Edge, Normal = m, Place = e.A, Far = s, U = u };
        }
        return true;
    }

    /// <summary>The direction square to an edge and a piece, if the shape sticks out furthest there with this edge; how far the piece is above it; and where on the piece.</summary>
    private static bool Over(in Hull.Edge e, in Vector3D a, in Vector3D b, out Vector3D m, out double far, out double u)
    {
        var way = b - a;
        m = e.Along.Cross(way);
        double l2 = way.LengthSquared(), m2 = m.LengthSquared();
        (far, u) = (0, 0);
        if (m2 <= 1e-8 * l2 || l2 <= 1e-12) return false;       // side by side: the faces and the nodes see to it
        m /= Math.Sqrt(m2);
        const double lean = 1e-6;
        double in1 = Vector3D.Dot(m, e.In1), in2 = Vector3D.Dot(m, e.In2);
        if (in1 > lean || in2 > lean)
        {
            if (in1 < -lean || in2 < -lean) return false;
            m = -m;
        }
        var from = a - e.A;
        far = Vector3D.Dot(from, m);
        // the place on the piece where the line of the edge passes
        double along = Vector3D.Dot(way, e.Along);
        double square = l2 - along * along;
        u = (Vector3D.Dot(from, e.Along) * along - Vector3D.Dot(from, way)) / square;
        return true;
    }

    private void Pair(Chain c, in Obstacle o, int k, Hull hull, int p, in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, in BodyState body, Span<double> soonest)
    {
        double air = Radius + hull.Round, move = Math.Sqrt(Math.Max((a1 - a).LengthSquared(), (b1 - b).LengthSquared()));
        if (!Apart(hull, a, b, air + Margin + move, out var side)) return;
        if (Appeared(o, hull, p, side, air)) return;
        if (side.Far < 0)
        {
            if (-side.Far > Deep) { if (Rounds == 1) _inside++; return; }
            if (Out(k, hull, p, a, b, out side)) Within(c, o, k, hull, p, side, a, b, air, body, false);
            return;
        }
        // Along its way: always as far as there is surely nothing, and at the shape by less than it is thick. Where does the middle line first run through it?
        Vector3D at = a, bt = b;
        for (double t = 0; t < 1 && move > 0;)
        {
            double step = Math.Min(1 - t, Math.Max(side.Far, Math.Max(.9 * hull.Thin, 1e-3)) / move), until = t + step;
            if (until > 1 - 1e-9) until = 1;
            Vector3D an = a + (a1 - a) * until, bn = b + (b1 - b) * until;
            Apart(hull, an, bn, double.MaxValue, out var then);
            if (then.Far < 0)
            {
                Enters(c, o, k, hull, p, at, bt, an, bn, t, step, air, body, side, soonest);
                return;
            }
            (at, bt, side, t) = (an, bn, then, until);
        }
        // It ends outside. What it is close to there:
        foreach (ref readonly var e in hull.Edges.AsSpan())
            if (Over(e, a1, b1, out var m, out double far, out double u) && far >= 0 && far < air + Margin && u > 0 && u < 1)
                if (OnEdge(hull, e, a1 + (b1 - a1) * u - m * far)) Touch(c, o, k, hull, p, u, m, e.A, air, body, edge: true, was: Over(e, a, b, out var m0, out double far0, out double u0) && far0 >= 0 && u0 > 0 && u0 < 1 && OnEdge(hull, e, a + (b - a) * u0 - m0 * far0) ? far0 : -1);
        if (side.Far < air + Margin) Across(c, o, k, hull, p, a1, b1, side.Normal, air, body);
        if (p > 0 || OpenA) Node(c, o, k, hull, p, 0, a1, air, body);
        if (p == c.Pieces - 1 && OpenB) Node(c, o, k, hull, p, 1, b1, air, body);
    }

    /// <summary>
    /// A piece that lies flat across a face is held at both rims of it. Leaning by a hair, it is nearest to one of the two edges only: held there alone it would tip
    /// into the other one, then back, and the search would go to and fro between the two for as long as it lies there (the second test in the game: 20 passes in
    /// every tick for a cable at rest over a ring of blocks). So the face holds it at both rims from the start.
    /// </summary>
    private void Across(Chain c, in Obstacle o, int k, Hull hull, int p, in Vector3D a, in Vector3D b, in Vector3D out_, double air, in BodyState body)
    {
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            if (Vector3D.Dot(f.Normal, out_) < .99) continue;       // not the face it lies on
            double sa = Vector3D.Dot(a, f.Normal) - f.Far, sb = Vector3D.Dot(b, f.Normal) - f.Far;
            Span(hull, a, b, out double from, out double to);
            if (to - from < 1e-3) return;
            double low = sa + (sb - sa) * from, high = sa + (sb - sa) * to;
            if (low < 0 || high < 0 || low >= air + Margin || high >= air + Margin) continue;
            if (from > 0) Rim(c, o, k, hull, p, from, a + (b - a) * from - f.Normal * low, f.Normal, air, body);
            if (to < 1) Rim(c, o, k, hull, p, to, a + (b - a) * to - f.Normal * high, f.Normal, air, body);
        }
    }
    private void Rim(Chain c, in Obstacle o, int k, Hull hull, int p, double u, in Vector3D place, in Vector3D normal, double air, in BodyState body)
    {
        if (!OnEdge(hull, default, place)) return;       // it passes beside the shape
        var way = o.Turned(normal);
        for (int i = _foundCount - 1; i >= 0 && _found[i].Piece == p; i--)      // that edge is known already
            if (ReferenceEquals(_found[i].Hull, hull) && Math.Abs(_found[i].U - u) < 1e-2 && Vector3D.Dot(_found[i].Normal, way) > .999) return;
        Touch(c, o, k, hull, p, u, normal, place, air, body, edge: true);
    }

    /// <summary>
    /// Is this a shape that was not there in the last tick, and the cable is in it already? Then somebody built it over the cable, and it would tear at it to push it
    /// out, the more so with a floor on the other side. A surface that took the place of one the cable lay on is none of that: the game joins its shapes anew
    /// whenever a block is added.
    /// </summary>
    private bool Appeared(in Obstacle o, Hull hull, int p, in Side side, double air)
    {
        if (side.Far >= air - New) return false;
        if (_over.Contains(hull)) { if (Rounds == 1) { _inside++; if (!_still.Contains(hull)) _still.Add(hull); } return true; }
        if (Rounds > 1 || !_knows || _fine.Contains(hull)) return false;
        _fine.Add(hull);
        if (Before(hull)) return false;
        var normal = o.Turned(side.Normal);
        for (int i = 0; i < _count; i++)
            if (_now[i].Load > 0 && Math.Abs(_now[i].Piece + _now[i].U - p - .5) < 2.5 /* pieces were divided or joined since */ && Vector3D.Dot(_now[i].Normal, normal) > .7) return false;
        _over.Add(hull);
        _still.Add(hull);
        _inside++;
        return true;
    }

    /// <summary>Is this place on the edge itself, and not on its line beyond the corners?</summary>
    private static bool OnEdge(Hull hull, in Hull.Edge e, in Vector3D place)
    {
        foreach (ref readonly var f in hull.Faces.AsSpan())
            if (Vector3D.Dot(place, f.Normal) - f.Far > 2e-3) return false;
        return true;
    }

    private void Node(Chain c, in Obstacle o, int k, Hull hull, int p, double u, in Vector3D at, double air, in BodyState body)
    {
        if (hull.Nearest(at, air + Margin, out double far, out var normal, out bool edge)) Touch(c, o, k, hull, p, u, normal, at - normal * far, air, body, edge: edge);
    }

    /// <summary>
    /// Between two moments the piece has got into the shape. It went in through what it came past last: of all faces and edges that still kept the two apart before,
    /// the one that did so the longest ("side": if none of them says, what kept them furthest apart). If it meets several shapes on its way, only the first ones count: without them it would not have got to the others.
    /// </summary>
    private void Enters(Chain c, in Obstacle o, int k, Hull hull, int p, in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, double from, double step, double air, in BodyState body, in Side side, Span<double> soonest)
    {
        double last = -1;
        Side by = side;
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double before = Math.Min(Vector3D.Dot(a, f.Normal), Vector3D.Dot(b, f.Normal)) - f.Far, after = Math.Min(Vector3D.Dot(a1, f.Normal), Vector3D.Dot(b1, f.Normal)) - f.Far;
            if (before < 0 || after >= 0) continue;
            double t = before / (before - after);
            if (!(t > last)) continue;
            var x = a + (a1 - a) * t; var y = b + (b1 - b) * t;     // where they meet
            Span(hull, x, y, out double lo, out double hi);
            x += (y - x) * ((lo + hi) / 2);
            if (Free(k, hull, p, x - f.Normal * (Vector3D.Dot(x, f.Normal) - f.Far), f.Normal)) (last, by) = (t, new() { Kind = Kind.Face, Normal = f.Normal, Place = f.Normal * f.Far });
        }
        foreach (ref readonly var e in hull.Edges.AsSpan())
        {
            if (!Over(e, a, b, out var m, out double before, out double u) || before < 0 || u <= 0 || u >= 1) continue;
            double after = Vector3D.Dot(a1 + (b1 - a1) * u - e.A, m);
            if (after >= 0) continue;
            double t = before / (before - after);
            if (!(t > last + Level)) continue;
            var x = a1 + (b1 - a1) * u;
            if (Free(k, hull, p, x - m * after, m)) (last, by) = (t, new() { Kind = Kind.Edge, Normal = m, Place = e.A, U = u });
        }
        if (last < 0)
        {
            last = 0;
            var x = a + (b - a) * side.U;
            if (!Free(k, hull, p, x - side.Normal * side.Far, side.Normal) && !Out(k, hull, p, a1, b1, out by)) return;     // it is in the one beside it first
        }
        double when = from + last * step;
        if (when > soonest[p] + 1e-3) return;
        if (when < soonest[p] - 1e-3)
        {   // sooner than what was found for this piece so far
            for (int i = 0; i < _foundCount && soonest[p] <= 1; i++) if (_found[i].Piece == p && _found[i].Load < 0) _found[i--] = _found[--_foundCount];
            soonest[p] = when;
        }
        Within(c, o, k, hull, p, by, a1, b1, air, body, true);
    }

    /// <summary>
    /// A piece that lies in a shape like this is kept out by that side of it, and only where it is over the shape: its nodes may well be past the end of the
    /// face, and there is nothing there that could hold them.
    /// </summary>
    private void Within(Chain c, in Obstacle o, int k, Hull hull, int p, in Side by, in Vector3D a, in Vector3D b, double air, in BodyState body, bool entered)
    {
        Span(hull, a, b, out double from, out double to);
        if (by.Kind == Kind.Edge) { Touch(c, o, k, hull, p, Math.Clamp(by.U, from, to), by.Normal, by.Place, air, body, entered, true, open: true); return; }
        if (to - from < 1e-3) { Touch(c, o, k, hull, p, (from + to) / 2, by.Normal, by.Place, air, body, entered, open: true); return; }
        // Where neither end of that part is open, it is held where Out found it to be.
        if (!(Touch(c, o, k, hull, p, from, by.Normal, by.Place, air, body, entered) | Touch(c, o, k, hull, p, to, by.Normal, by.Place, air, body, entered)))
            Touch(c, o, k, hull, p, by.U, by.Normal, by.Place, air, body, open: true);
    }

    /// <summary>The part of a piece that is over or in a shape.</summary>
    private static void Span(Hull hull, in Vector3D a, in Vector3D b, out double from, out double to)
    {
        (from, to) = (0, 1);
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double sa = Vector3D.Dot(a, f.Normal) - f.Far, sb = Vector3D.Dot(b, f.Normal) - f.Far;
            if (sa > 0 && sb < 0) from = Math.Max(from, sa / (sa - sb));
            else if (sb > 0 && sa < 0) to = Math.Min(to, sa / (sa - sb));
        }
        if (from > to) from = to = (from + to) / 2;
    }

    /// <param name="was">So far the piece was from that place when the tick began, m; below 0: not known.</param>
    /// <param name="open">That side is known to be open there.</param>
    /// <returns>False: nothing holds the cable there.</returns>
    private bool Touch(Chain c, in Obstacle o, int k, Hull hull, int p, double u, in Vector3D normal, in Vector3D place, double air, in BodyState body, bool entered = false, bool edge = false, double was = -1, bool open = false)
    {
        if (p == 0 && !OpenA && u < .02 || p == c.Pieces - 1 && !OpenB && u > .98) return true;      // on the fixing itself: nothing there can give way
        var start = _from[p] + (_from[p + 1] - _from[p]) * u;
        double gap = Vector3D.Dot(start - place, normal) - air, depth = 0;
        if (!entered)
        {   // the place it would touch at the end of the tick
            var end = _to[p] + (_to[p + 1] - _to[p]) * u;
            var surface = end - normal * Vector3D.Dot(end - place, normal);
            if (edge)       // where two blocks are flush, both have this edge: one is enough
                for (int i = _foundCount - 1; i >= 0 && _found[i].Piece == p; i--)
                    if (_found[i].Edge && _found[i].Obstacle == k && Math.Abs(_found[i].U - u) < 1e-4 && Math.Abs((_found[i].Wanted + _found[i].Falls) * _h + gap) < 1e-5 && Vector3D.Dot(_found[i].Normal, o.Turned(normal)) > 1 - 1e-9) return true;
            if (hull.Ground)        // two triangles that meet there say the same
                for (int i = _foundCount - 1; i >= 0 && _found[i].Piece == p; i--)
                    if (_found[i].Hull.Ground && Math.Abs(_found[i].U - u) < 1e-4 && Vector3D.Dot(_found[i].Normal, o.Turned(normal)) > 1 - 1e-9) return true;
            if (!open && (!Free(k, hull, p, surface, normal) || edge && !SticksOut(k, hull, p, surface, normal))) return false;
        }
        // The direction is that of the end of the tick. Coming round a corner it can say "inside" of a place that is not: how deep it is now, only the shape itself tells.
        // A ridge is asked how far the piece was from it: the place of the cable that is over it now was somewhere else before if the cable runs, and "not in it" there. So nothing brought a cable out
        // while it was dragged along: it sank a little further with every tick, up to 13 of its 14 mm (test LandRough).
        if (gap < 0) depth = Math.Min(-gap, was >= 0 ? Math.Max(0, air - was) : hull.Nearest(start, air, out double far, out _) ? air - far : hull.Holds(start) ? -gap : 0);
        if (Rounds == 1) _depth = Math.Max(_depth, depth);
        Vector3D x = c.X[p] + (c.X[p + 1] - c.X[p]) * u, stands = body.VelocityAt(x);
        // Cable that runs through here lengthwise rubs, but it does not leave the surface by it, nor get into it: that is only where the nodes go.
        Vector3D out_ = o.Turned(normal), runs = c.Runs(p, u, Nearby(hull));
        double falls = Falls(c, p, u, out_);
        var moves = -(runs - out_ * Vector3D.Dot(runs, out_));
        int slot = _moverOf[k];
        Vector3D arm = default;
        if (slot < 0) moves = body.VelocityAt(x) + moves;
        else
        {   // all that both do besides their speeds, not only along the normal
            ref readonly var m = ref _movers[slot];
            arm = x - m.Com;
            moves += m.Falls + m.Arc * arm - (p == 0 ? _moreA * (1 - u) : default) - (p == c.Pieces - 1 ? _moreB * u : default);
            falls = 0;
        }
        double most = 0;
        if (o.Bears > 0)
        {
            if (slot < 0) return true;
            // no further than to that speed, whatever way he goes then; who comes faster by himself may be sent back as fast
            var goes = _movers[slot].Before - o.Frame;
            double off = Vector3D.Dot(goes, out_);
            most = (off + Math.Sqrt(off * off + Math.Max(0, o.Bears * o.Bears - goes.LengthSquared()))) / body.InvMass;
            if (most < 1e-6) return true;
        }
        double unseen = slot < 0 ? 0 : Math.Max(0, Vector3D.Dot(_movers[slot].Unseen + _movers[slot].UnseenTurn.Cross(arm), out_));
        Add(new()
        {
            Piece = p, U = u, Back = depth > 0 ? Math.Min(depth / _h, unseen) : 0, Obstacle = k, Slot = slot, Arm = arm, Hull = hull, Normal = out_, Falls = falls, Load = entered ? -1 : 0, Tried = -1, Edge = edge, Through = entered && hull.Ground,
            // Something that stands still can stop the cable, never throw it: standing still itself, the cable gets into nothing. So all contacts together can always be
            // met, and none of them gives energy. Only what is really inside comes out, slowly.
            // A body under thrust comes closer in every tick by what only the engine knew: a speed the cable has to take on anyway, so that much comes out at once and gives nothing extra. With the share and the limit
            // of the others the cable lay three times as deep, and sank in for ever at 50 m/s². What is deeper than that comes out like all else.
            Wanted = (gap > 0 ? -gap / _h : Math.Min(depth / _h, unseen) + Math.Min(Math.Max(0, depth / _h - unseen) * Recovers, RecoverSpeed)) - falls,
            Moves = moves, Surface = stands,
            Together = most, Most = most > 0 ? most : _shared > 0 ? Lifted(c, p, _shared, Vector3D.Dot(stands - c.V[p] - (c.V[p + 1] - c.V[p]) * u, out_)) : 0,
        });
        return true;
    }

    /// <summary>
    /// Would a straight cable between these two places run into something? Two pieces that lie around an edge must not become one. Asked with the cable's thickness, less a
    /// little that is pressed out at once: asked only for its middle line, one join could sink it as deep as its radius, 44 mm of the heavy one (in the game, and test LandWound).
    /// </summary>
    /// <param name="drawn">It is tight there: it may sink in by a quarter of its radius, which the pull soon presses out.</param>
    internal bool Between(in Vector3D a, in Vector3D b, bool drawn = false) => Between(a, b, Math.Min(Radius / 4, drawn ? 1 : .003), Math.Min(Radius / 4, drawn ? 1 : .003));
    /// <param name="sinks">It may sink in by so much, m; by its whole radius: only the middle line is asked for.</param>
    /// <param name="ground">The same into the ground.</param>
    internal bool Between(in Vector3D a, in Vector3D b, double sinks, double ground)
    {
        double wide = Radius - Math.Min(sinks, ground);
        if (wide > 0) wide += Margin;
        var round = new Vector3D(wide, wide, wide);
        foreach (var o in Obstacles)
        {
            Vector3D from = o.In(a), to = o.In(b);
            _between.Clear();       // a list of its own: the other still says what was near in the last tick
            o.Shapes.Near(Vector3D.Min(from, to) - round, Vector3D.Max(from, to) + round, _between);
            foreach (var hull in _between)
            {
                double thick = Radius - (hull.Ground ? ground : sinks);
                bool thin = thick <= 0;
                if (!_over.Contains(hull) && !Absent(hull) && (hull.Ground ? Beneath(hull, from, to, 0) || !thin && (Beneath(hull, from, to, thick) || OverRidge(hull, from, to, thick)) : Apart(hull, from, to, thin ? 0 : thick + hull.Round, out _))) { Blocks = hull; return true; }
            }
        }
        return false;
    }

    /// <summary>
    /// Is the straight line, lowered by this much, in the ground under this triangle? For a thick cable the middle line has to be asked too: sunk a little below a sharp ridge it is over neither side of it when
    /// lowered, and no longer above the ridge itself. A node was taken out there, and the cable was through the ridge (test DragHunt).
    /// </summary>
    private static bool Beneath(Hull hull, in Vector3D a, in Vector3D b, double lowered) =>
        Under(hull, a - hull.Faces[0].Normal * lowered, b - hull.Faces[0].Normal * lowered, out _, out _, out double deep) && deep > Level;

    // ------------------------------------------------------------------------------------------------ what

    /// <summary>The impulse on the cable if this place moves so fast, and how it changes with that speed.</summary>
    private Vector3D Law(in Contact c, in Vector3D speed, bool slope, out Matrix3 g)
    {
        g = default;
        var rel = speed - c.Moves;
        double out_ = Vector3D.Dot(rel, c.Normal), push = (c.Wanted - out_) * _hard;
        Vector3D sum = default;
        if (c.Holds)
        {
            var wrong = rel - c.Normal * c.Wanted;
            double much = wrong.Length() * _hard;
            if (much <= c.Most) { if (slope) g = Matrix3.Diagonal(_hard); return wrong * -_hard; }
            double soft = c.Most / wrong.Length();
            if (slope) g = Matrix3.Diagonal(soft) - Matrix3.Along(wrong / wrong.Length(), soft * Exact);
            return wrong * -soft;
        }
        if (c.Most > 0)
        {
            if (push <= 0) return sum;
            if (slope && push < c.Most) g = Matrix3.Along(c.Normal, _hard);
            return c.Normal * Math.Min(push, c.Most);
        }
        if (push > 0)
        {
            sum = c.Normal * push;
            if (slope) g = Matrix3.Along(c.Normal, _hard);
        }
        double most = Friction * c.Load, sticks = Math.Min(_hard, most / Creeps);
        if (!(most > 0)) return sum;
        var slides = rel - c.Normal * out_;
        double fast = slides.Length();
        if (fast * sticks <= most)
        {
            sum -= slides * sticks;
            if (slope) g += Matrix3.Diagonal(sticks) - Matrix3.Along(c.Normal, sticks);
        }
        else
        {
            double q = most / fast;
            sum -= slides * q;
            if (slope) g += Matrix3.Diagonal(q) - Matrix3.Along(c.Normal, q) - Matrix3.Along(slides / fast, q * Exact);
        }
        return sum;
    }

    /// <summary>Takes all contacts as straight lines about these speeds of the nodes.</summary>
    internal void Straighten(Vector3D[] speed)
    {
        for (int i = 0; i < _count; i++)
        {
            ref var c = ref _now[i];
            c.Load = Math.Max(0, c.Load);
            var v = At(c, speed);
            var j = Law(c, v, true, out c.G);
            c.P = j + c.G * v;
        }
    }

    /// <summary>Adds them to the cable's equations: at each node, and between the two nodes of a piece.</summary>
    internal void Share(Matrix3[] at, Matrix3[] between, Vector3D[] push, Chain chain)
    {
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            double u = c.U, o = 1 - u;
            at[c.Piece] += c.G * (o * o); at[c.Piece + 1] += c.G * (u * u); between[c.Piece] += c.G * (o * u);
            push[c.Piece] += c.P * o; push[c.Piece + 1] += c.P * u;
            if (c.Slot >= 0) chain.Tie(c.Piece, u, c.G, c.P, c.Slot, c.Arm);
        }
    }

    /// <summary>
    /// With the speeds just solved: how far is what the contacts then really do from what was solved with, N·s? "most": the strongest push. "through": how far, m,
    /// the cable would get into something because a contact was taken not to act. Each is measured by what acts on the nodes it touches, the pulls and the pushes there: this "share" of it is as good as exact. By its own push alone, one beside a cable squeezed hard was never exact enough (test LandGap). Measured by the strongest pull anywhere, as pieces are,
    /// a heavy cable with 20 kN on one side was left 200 N off where it only lay, and jumped to and fro there by its friction in every tick, for ever (test LandRooted).
    /// </summary>
    internal double Wrong(Vector3D[] speed, double[] pull, int pieces, double share, out double most, out double through)
    {
        double wrong = most = through = 0;
        if (_count == 0) return 0;
        if (_acts.Length <= pieces) _acts = new double[2 * pieces + 1];
        for (int i = 0; i <= pieces; i++) _acts[i] = Math.Max(i > 0 ? Math.Abs(pull[i - 1]) : 0, i < pieces ? Math.Abs(pull[i]) : 0) * _h;
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            double push = Push(c, speed);
            if (c.U < 1) _acts[c.Piece] = Math.Max(_acts[c.Piece], push);
            if (c.U > 0) _acts[c.Piece + 1] = Math.Max(_acts[c.Piece + 1], push);
            most = Math.Max(most, push);
        }
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            var v = At(c, speed);
            var solved = c.P - c.G * v;
            wrong = Math.Max(wrong, (Law(c, v, false, out _) - solved).Length() - share * Math.Max(_acts[c.Piece], _acts[c.Piece + 1]));
            through = Math.Max(through, (Push(c, speed) - Vector3D.Dot(solved, c.Normal)) / _hard * _h);
        }
        return wrong;
    }

    /// <summary>
    /// The solution for these pushes is found. Is friction off by more than this, N·s, with the pushes it has now? Then they count from here on, and all has to be
    /// solved again. After a few times it is left at that: it is friction all the same, only by a push that is a little off.
    /// </summary>
    internal bool Reload(Vector3D[] speed, double fine, ReadOnlySpan<BodyState> bodies, int rounds = MostReloads)
    {
        if (_count == 0) return false;
        if (_reloads >= rounds) return _crowds++ < MostReloads && Crowded(speed);      // what a person takes holds after a late look too
        bool carry = Slots > 0 && Carry(bodies) | Crowded(speed);
        if (Friction <= 0) { if (carry) _reloads++; return carry; }
        double worst = 0;
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            if (c.Most <= 0) worst = Math.Max(worst, Friction * Math.Abs(Push(c, speed) - c.Load));
        }
        if (worst <= fine) { if (carry) _reloads++; return carry; }
        _reloads++;
        for (int i = 0; i < _count; i++)
        {
            // Between two steep walls more friction takes away more push than it came from: going by the whole new push swings to and fro, further each time. What the
            // last change did to the push says how far to go instead. Where it is found, both are the same.
            ref var c = ref _now[i];
            if (c.Most > 0) continue;
            double got = Push(c, speed), part = 1;
            if (_reloads > 1 && c.Tried >= 0 && Math.Abs(c.Load - c.Tried) > 1e-9 && (got - c.Got) / (c.Load - c.Tried) is < 0 and var slope) part = 1 / (1 - slope);
            else if (_reloads == 1) part = 1 / (1 + Friction * Wedge(i));
            (c.Tried, c.Got) = (c.Load, got);
            c.Load += (got - c.Load) * part;
        }
        return true;
    }
    /// <summary>The pushes friction goes by now, to come back to (see Chain.Keep). The contacts stay the same until then.</summary>
    internal void KeepLoads()
    {
        if (_keptLoads.Length < _count) _keptLoads = new double[2 * _count];
        for (int i = 0; i < _count; i++) _keptLoads[i] = _now[i].Load;
    }
    internal void KeptLoads() { for (int i = 0; i < _count; i++) _now[i].Load = _keptLoads[i]; }
    private double[] _keptLoads = [];
    /// <summary>Do several places together push a person harder than he takes? Then each of them may only do its part of that.</summary>
    private bool Crowded(Vector3D[] speed)
    {
        bool less = false;
        for (int k = 0; k < Obstacles.Count; k++)
        {
            if (Obstacles[k].Bears <= 0) continue;
            double sum = 0, all = 0;
            for (int i = 0; i < _count; i++) if (_now[i].Obstacle == k) { sum += Push(_now[i], speed); all = Math.Max(all, _now[i].Together); }
            if (sum <= 1.01 * all) continue;
            for (int i = 0; i < _count; i++) if (_now[i].Obstacle == k) _now[i].Most = Math.Max(1e-9, Push(_now[i], speed) * all / sum);       // those that push nothing now too: else they would take over
            less = true;
        }
        return less;
    }
    /// <summary>How much more its push changes than what presses the cable into the gap between this contact and one opposite of it: 1 / tan of half the angle between the walls. 0: nothing is opposite.</summary>
    private double Wedge(int i)
    {
        ref readonly var c = ref _now[i];
        double least = 0;
        for (int j = 0; j < _count; j++)
            if (Math.Abs(c.Piece + c.U - _now[j].Piece - _now[j].U) <= 1) least = Math.Min(least, Vector3D.Dot(c.Normal, _now[j].Normal));
        return least < 0 ? Math.Sqrt((1 - least) / Math.Max(1e-3, 1 + least)) : 0;
    }
    private double Push(in Contact c, Vector3D[] speed)
    {
        if (c.Holds) return Math.Max(0, Vector3D.Dot(Law(c, At(c, speed), false, out _), c.Normal));
        double push = Math.Max(0, (c.Wanted - Vector3D.Dot(At(c, speed) - c.Moves, c.Normal)) * _hard);
        return c.Most > 0 ? Math.Min(push, c.Most) : push;
    }

    /// <summary>For the search along the way from one state to the next: how much steeper than solved the contacts' energy rises at this share of the way.</summary>
    /// <param name="bow">The way is an arc: so far beside the straight one at its end, and less by the square of the share before.</param>
    internal double Slope(double part, Vector3D[]? bow)
    {
        double sum = 0;
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            ref readonly var on = ref _onWay[i];
            Vector3D way = on.Way, there = on.Old + way * part;
            if (bow != null) { var bent = bow[c.Piece] * (1 - c.U) + bow[c.Piece + 1] * c.U; there += bent * (part * part); way += bent * (2 * part); }
            sum += Vector3D.Dot(way, on.Solved - Law(c, there, false, out _));
        }
        return sum;
    }
    /// <summary>What <see cref="Slope"/> needs of each contact for this step, whatever the part of it.</summary>
    internal void Steps(Vector3D[] from, Vector3D[] to)
    {
        if (_onWay.Length < _count) _onWay = new (Vector3D, Vector3D, Vector3D)[2 * _count];
        for (int i = 0; i < _count; i++)
        {
            ref readonly var c = ref _now[i];
            Vector3D old = At(c, from), end = At(c, to);
            _onWay[i] = (old, end - old, c.P - c.G * end);
        }
    }
    private (Vector3D Old, Vector3D Way, Vector3D Solved)[] _onWay = [];

    /// <summary>
    /// Only after a tick that ran out of passes: its speeds are not quite the solution, and might take the cable through something. The nodes that would get
    /// there are stopped at the surface, like something soft that hits it. That takes energy and never gives any.
    /// </summary>
    internal void Stop(Chain c, Vector3D[] speed, Span<BodyState> bodies)
    {
        for (int round = 0; ; round++)
        {
            Look(c, speed, bodies);
            bool hit = false;
            if (round >= MostRounds)
            {   // It goes to and fro between several of them: then these nodes stay where they are, seen from what they touch. And looked at again: the pieces beside
                // them now go another way. That ends, at the latest when none moves any more.
                for (int i = 0; i < _foundCount; i++)
                {
                    ref readonly var f = ref _found[i];
                    if (f.Most > 0 || !f.Through && (Math.Min(0, f.Wanted + f.Falls) - f.Falls - Vector3D.Dot(At(f, speed) - f.Moves, f.Normal)) * _h <= Fine) continue;
                    hit = true;
                    if (f.Slot >= 0) { Block(c, f, speed, bodies, 0, all: true); continue; }
                    if (f.Piece > 0) speed[f.Piece] = f.Moves;
                    if (f.Piece + 1 < c.Pieces) speed[f.Piece + 1] = f.Moves;
                }
                if (!hit || round > MostRounds + c.Pieces) return;
                continue;
            }
            for (int again = 0; again < 4; again++)
                for (int i = 0; i < _foundCount; i++)
                {
                    ref readonly var f = ref _found[i];
                    double lacks = f.Wanted - Vector3D.Dot(At(f, speed) - f.Moves, f.Normal);
                    if (f.Most > 0 || lacks * _h <= Fine) continue;
                    if (f.Slot >= 0) { Block(c, f, speed, bodies, lacks, all: false); hit = true; continue; }
                    double a = f.Piece > 0 ? (1 - f.U) / c.Mass(f.Piece) : 0, b = f.Piece + 1 < c.Pieces ? f.U / c.Mass(f.Piece + 1) : 0, gives = a * (1 - f.U) + b * f.U;
                    if (gives <= 0) continue;
                    hit = true;
                    c.Hit(f.Piece, f.U, f.Normal * (lacks / gives), speed, bodies);
                }
            if (hit) continue;
            for (int i = 0; i < _foundCount && !hit; i++) hit = _found[i].Through;
            if (!hit) return;
            round = MostRounds - 1;
        }
    }

    /// <summary>The tick is decided.</summary>
    internal void Finish(Vector3D[] speed)
    {
        (Count, Force) = (0, 0);
        for (int i = 0; i < _count; i++)
        {
            ref var c = ref _now[i];
            var v = At(c, speed);
            c.Impulse = c.P - c.G * v;
            if (c.Most > 0) { Force += (c.Load = Math.Max(0, Vector3D.Dot(c.Impulse, c.Normal))) / _h; if (!c.Dug && c.Load > 0) Count++; continue; }
            (c.Went, c.Load) = (c.Load, Math.Max(0, Vector3D.Dot(c.Impulse, c.Normal)));
            if (c.Load <= 0) continue;
            Count++;
            Force += c.Load / _h;
            var rel = v - c.Moves;
            Loss -= Vector3D.Dot(c.Impulse - c.Normal * c.Load, rel);
        }
        for (int i = 0; i < _count; i++)
        {   // for the slides of the next tick, and for whoever reads it: how fast the surface really moves there
            ref var c = ref _now[i];
            if (c.Slot < 0) continue;
            int s = _pieces + 1 + 2 * c.Slot;
            c.Moves += speed[s] + speed[s + 1].Cross(c.Arm);
            c.Surface = speed[s] + speed[s + 1].Cross(c.Arm);
            c.Slot = -1;
        }
    }

    internal Vector3D Sum { get { Vector3D sum = default; for (int i = 0; i < _count; i++) sum += _now[i].P; return sum; } }
}
