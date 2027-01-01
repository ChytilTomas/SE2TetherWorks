using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Cables that lie still and slack are not solved again in every tick. The same tick has the same solution: as long as nothing that goes into it has changed, the one that was really solved last is given out again, with
/// all that the ends, the head and loose things under the cable get from it. That is no guess from past ticks (see <see cref="TetherSolver"/>): what goes in is compared every tick, and with the first thing that differs
/// all is solved again in that same tick.
///
/// What is compared: the length and what the drum is asked for, both ends and all bodies near the cable with their places, speeds and masses, the joints that hold those, the shapes of blocks and ground, gravity, the
/// head's surfaces and the magnet's pull, a shot, the settings. A body that comes near is a new one on the list. Besides, every two seconds one tick is solved whatever is said: something forgotten here would show then.
///
/// Cables that push the same body rest together or not at all. Those that only have the same thing near them do not ask each other: one that swings kept all its neighbours awake for minutes. A cable that is taut between
/// two bodies never rests: there is little to save, and what hangs on it counts more.
/// </summary>
internal sealed class Rest
{
    /// <summary>
    /// For so many ticks nothing may have moved further than this, m, a quarter of the thinnest cable; and in the tick that is given out again nothing may go faster than this, m/s. It must be all but the balance of a cable
    /// that lies: taken at 2 cm/s, on the way there, it held a cable with 4.8 times its weight (test LandGap).
    /// </summary>
    internal const int Waits = 40;
    private const double Stirs = 5e-3, Fast = .01;
    /// <summary>After so many ticks one is solved to see.</summary>
    private const int Looks = 120;
    /// <summary>
    /// What went in differs if a place is off by more than this, m; a speed, m/s; a share of anything else. Places: the game does not have them to the last digit so far from its world's middle. Wreckage that lies still
    /// was read up to .35 mm beside itself, over a tenth of one every eighth tick (recorded, 2026-12-31): with that as the limit a cable hardly ever rested in the game (test SlackGrain).
    /// </summary>
    private const double Moved = 1e-3, Sped = 2e-3, Other = 1e-3;
    /// <summary>A turn, rad/s: more than a speed, since light pieces are read to rock by up to .003 where they lie, and one that really turns moves against the cable (<see cref="Ways"/>).</summary>
    private const double Spun = .01;

    /// <summary>What went into the tick for one body, and what it had after it. "Pushed": by these cables.</summary>
    private struct Seen { public BodyState Before; public Vector3D V, W; public int Index; public bool Pushed; }
    private sealed class Cable
    {
        public required Tether Of;
        public required TetherSettings? Own;
        public Vector3D A, B, GravityA, GravityB, FallsA, FallsB;
        public double Length, Radius, Friction;
        public bool Free;
        public object? Housing;
        public HeadTouch? Touch;
        public Contact[] Surfaces = [];
        public (IShapes Shapes, int Version, Vector3D First, Vector3D Middle, Vector3D Last, Vector3D Gains, double Bears)[] Around = [];
    }

    private readonly Cable[] _cables;
    private readonly List<Seen> _bodies = [];
    private readonly List<Joint> _joints = [];
    private readonly double _h;
    private int _ticks;
    private bool _same;
    /// <summary>It is the wind that differs. If the cable lies as still in this one too, it rests again after the usual time; after one gust it has seen them all.</summary>
    private bool _calm;

    private Rest(List<Tether> tethers, ReadOnlySpan<BodyState> before, ReadOnlySpan<BodyState> after, double h, Joints? joints)
    {
        _h = h;
        _ticks = tethers[0].Id * 37 % Looks;        // not all of them look in the same tick
        _cables = new Cable[tethers.Count];
        for (int i = 0; i < _cables.Length; i++)
        {
            var t = tethers[i];
            var c = _cables[i] = new Cable { Of = t, Own = t.Own, A = t.PointA, B = t.PointB, GravityA = t.GravityA, GravityB = t.GravityB, FallsA = t.FallsA, FallsB = t.FallsB, Length = t.RestLength, Touch = t.Touch, Free = t.Drum?.Free == true };
            if (t.Touch is { } touch) c.Surfaces = touch.Contacts.AsSpan(0, touch.Count).ToArray();
            if (t.Rub is not { } rub) continue;
            (c.Radius, c.Friction, c.Housing) = (rub.Radius, rub.Friction, rub.Housing);
            c.Around = new (IShapes, int, Vector3D, Vector3D, Vector3D, Vector3D, double)[rub.Obstacles.Count];
            for (int k = 0; k < c.Around.Length; k++) { var o = rub.Obstacles[k]; var (first, middle, last) = Ways(t.Chain!, o); c.Around[k] = (o.Shapes, o.Shapes.Version, first, middle, last, o.Gains, o.Bears); }
        }
        var pushed = new HashSet<int>();
        foreach (var t in tethers) Pushes(t, before, pushed);
        foreach (int body in Bodies(tethers, joints)) _bodies.Add(new() { Before = before[body], V = after[body].V, W = after[body].W, Index = body, Pushed = pushed.Remove(body) });
        if (joints != null) foreach (var j in joints.All) if (Holds(j)) _joints.Add(j);
    }

    /// <summary>Three places of the cable as a body has them: none of them moves against it unless it moves or turns.</summary>
    private static (Vector3D, Vector3D, Vector3D) Ways(Chain c, in Obstacle o) => (o.In(c.X[0]), o.In(c.X[c.Pieces / 2]), o.In(c.X[c.Pieces]));

    /// <summary>All bodies that go into the solution, always in the same order; some more than once.</summary>
    private static List<int> Bodies(List<Tether> tethers, Joints? joints)
    {
        var all = new List<int>();
        foreach (var t in tethers)
        {
            all.Add(t.BodyA);
            all.Add(t.BodyB);
            if (t.Touch is { } touch) for (int i = 0; i < touch.Count; i++) all.Add(touch.Contacts[i].Body);
            if (t.Rub is { } rub) foreach (var o in rub.Obstacles) all.Add(o.Body);
        }
        // what joints hold them to gives way with them
        for (bool more = joints != null; more; )
        {
            more = false;
            foreach (var j in joints!.All)
            {
                bool a = all.Contains(j.A), b = all.Contains(j.B);
                if (a == b) continue;
                all.Add(a ? j.B : j.A);
                more = true;
            }
        }
        return all;
    }
    private bool Holds(in Joint j) { foreach (var b in _bodies) if (b.Index == j.A || b.Index == j.B) return true; return false; }

    /// <summary>The bodies this cable gives something to that can feel it.</summary>
    private static void Pushes(Tether t, ReadOnlySpan<BodyState> bodies, HashSet<int> into)
    {
        if (bodies[t.BodyA].InvMass > 0) into.Add(t.BodyA);
        if (bodies[t.BodyB].InvMass > 0) into.Add(t.BodyB);
        if (t.Touch is { } touch) for (int i = 0; i < touch.Count; i++) if (touch.Contacts[i].On && bodies[touch.Contacts[i].Body].InvMass > 0) into.Add(touch.Contacts[i].Body);
        if (t.Rub is { } rub) foreach (var r in rub.Reactions) into.Add(rub.Obstacles[r.Obstacle].Body);
    }

    // ------------------------------------------------------------------------------------------------ before a tick

    /// <summary>Those that rest are done with: the bodies have what they get from them. Returns the others.</summary>
    internal static IReadOnlyList<Tether> Sleep(IReadOnlyList<Tether> tethers, Span<BodyState> bodies, double h, Joints? joints)
    {
        List<Rest>? all = null;
        foreach (var t in tethers) if (t.Rest is { } rest && !(all ??= []).Contains(rest)) all.Add(rest);
        if (all == null) return tethers;
        // first all are asked, then all give: what one gives a body is nothing new for another
        foreach (var rest in all)
        {
            bool looks = ++rest._ticks % Looks == 0;
            rest._calm = false;
            rest._same = !looks && rest.Same(tethers, bodies, h, joints);
            if (!rest._same) rest.Wake(looks, rest._calm);
        }
        foreach (var rest in all) if (rest._same) rest.Again(bodies);
        var others = new List<Tether>();
        foreach (var t in tethers) if (t.Rest == null) others.Add(t);
        return others;
    }

    /// <param name="calm">They were still, and may rest again with the next solution.</param>
    /// <param name="wind">It blows as it has not yet while they lay there: what they have seen still counts.</param>
    private void Wake(bool calm, bool wind = false) { foreach (var c in _cables) { c.Of.Rest = null; c.Of.Rub?.Renews(); if (!calm) c.Of.Calm = wind ? Math.Min(c.Of.Calm, 2) : 0; } }

    /// <summary>A cable that could rest at all. Not without gravity: there it goes to where it stays by its own stiffness alone, so slowly that it would be stopped on the way (test ClassBends).</summary>
    private static bool Ready(Tether t, ReadOnlySpan<BodyState> bodies) =>
        t is { Chain: not null, State: TetherState.Slack or TetherState.SameBody, Struck: null, LengthRate: 0, Drum: null or { Wanted: 0, Rate: 0 }, Touch: null or { PulledBody: < 0 } } && t.GravityA != default && t.GravityB != default && (t.Touch == null || t.Touch.Pull == default)
        && (uint)t.BodyA < (uint)bodies.Length && (uint)t.BodyB < (uint)bodies.Length;

    private bool Same(IReadOnlyList<Tether> tethers, ReadOnlySpan<BodyState> bodies, double h, Joints? joints)
    {
        if (h != _h) return false;
        var mine = new List<Tether>(_cables.Length);
        foreach (var t in tethers) if (t.Rest == this) mine.Add(t);
        if (mine.Count != _cables.Length) return false;
        for (int i = 0; i < _cables.Length; i++)
        {
            var (t, c) = (mine[i], _cables[i]);
            if (!ReferenceEquals(t, c.Of) || !Ready(t, bodies) || t.RestLength != c.Length || (t.Drum?.Free == true) != c.Free || !ReferenceEquals(t.Touch, c.Touch) || !ReferenceEquals(t.Own, c.Own) && t.Own != c.Own) return false;
            if (Far(t.PointA, c.A, Moved) || Far(t.PointB, c.B, Moved) || Odd(t.GravityA, c.GravityA) || Odd(t.GravityB, c.GravityB) || Far(t.FallsA, c.FallsA, Sped) || Far(t.FallsB, c.FallsB, Sped)) return false;
            if (t.Wind?.Known() == false) { _calm = true; return false; }
            if (t.Touch is { } touch)
            {
                if (touch.Count != c.Surfaces.Length) return false;
                for (int k = 0; k < touch.Count; k++) if (Math.Abs(touch.Contacts[k].Gap - c.Surfaces[k].Gap) > Moved || Far(touch.Contacts[k].Normal, c.Surfaces[k].Normal, .01) || Far(touch.Contacts[k].Falls, c.Surfaces[k].Falls, Sped)) return false;
            }
            if (t.Rub is not { } rub) { if (c.Around.Length > 0) return false; continue; }
            if (rub.Obstacles.Count != c.Around.Length || rub.Radius != c.Radius || rub.Friction != c.Friction || !ReferenceEquals(rub.Housing, c.Housing)) return false;
            for (int k = 0; k < c.Around.Length; k++)
            {
                var o = rub.Obstacles[k];
                ref readonly var was = ref c.Around[k];
                if (!ReferenceEquals(o.Shapes, was.Shapes) || o.Shapes.Version != was.Version || o.Bears != was.Bears || Far(o.Gains, was.Gains, Sped)) return false;
                var (first, middle, last) = Ways(t.Chain!, o);
                if (Far(first, was.First, Moved) || Far(middle, was.Middle, Moved) || Far(last, was.Last, Moved)) return false;
            }
        }
        int at = 0;
        foreach (int body in Bodies(mine, joints))
        {
            if (at == _bodies.Count || (uint)body >= (uint)bodies.Length) return false;
            var was = _bodies[at];
            ref readonly var now = ref bodies[body];
            if (Math.Abs(now.InvMass - was.Before.InvMass) > Other * was.Before.InvMass || Far(now.V, was.Before.V, Sped) || Far(now.W, was.Before.W, Spun) || now.InvMass > 0 && Far(now.Com, was.Before.Com, Moved)) return false;
            was.Index = body;
            _bodies[at++] = was;
        }
        if (at != _bodies.Count) return false;
        at = 0;
        if (joints != null) foreach (var j in joints.All)
        {
            if (!Holds(j)) continue;
            if (at == _joints.Count) return false;
            var was = _joints[at++];
            if (Far(j.Pivot, was.Pivot, Moved) || Far(j.Axis, was.Axis, Other) || (j.Slides, j.Driven, j.Speed, j.Most) != (was.Slides, was.Driven, was.Speed, was.Most)) return false;
        }
        return at == _joints.Count;
    }
    private static bool Far(in Vector3D a, in Vector3D b, double most) => !((a - b).LengthSquared() <= most * most);
    private static bool Odd(in Vector3D a, in Vector3D b) => Far(a, b, Other * b.Length());

    /// <summary>The same solution once more. What the caller hands on, the pulls at both ends and what loose things get, still stands where the last tick left it.</summary>
    private void Again(Span<BodyState> bodies)
    {
        foreach (var b in _bodies) if (b.Pushed) { bodies[b.Index].V += b.V - b.Before.V; bodies[b.Index].W += b.W - b.Before.W; }
        foreach (var c in _cables)
        {
            var t = c.Of;
            if (c.Touch is { } touch) { touch.Again(c.Surfaces, bodies[t.BodyB].Com); bodies[t.BodyB].V = default; }
            if (t.Curve.RadiusM < (t.Own?.MinBendRadiusM ?? 0)) { t.OverbentS += _h; t.Overbent += (t.Own!.MinBendRadiusM / t.Curve.RadiusM - 1) * _h; }
            t.Chain!.Rests();
            t.Rub?.Rests();
        }
    }

    // ------------------------------------------------------------------------------------------------ after a tick

    /// <summary>How long has each of them been still? Those that have for long enough, and all that push the same bodies, rest from now on.</summary>
    /// <param name="solved">Those that were solved in this tick, of all of them.</param>
    /// <param name="before">The bodies before any cable pulled at them.</param>
    internal static void After(IReadOnlyList<Tether> solved, IReadOnlyList<Tether> tethers, ReadOnlySpan<BodyState> before, ReadOnlySpan<BodyState> after, double h, Joints? joints)
    {
        bool any = false;
        foreach (var t in solved)
        {
            t.Calm = Ready(t, after) && t.BrokeAt == 0 && t.Chain!.Stays(t.RestLength, Stirs) ? t.Calm + 1 : 0;
            t.Wind?.LiesIn(first: t.Calm <= 1);
            if (t.Calm < Waits) continue;
            // It has not gone anywhere for long, but a loose piece rattles between it and the ground, and it trembles with it, for ever. The trembling is stopped, and it rests with the first tick that is in balance.
            if (t.Chain!.Slower(Fast)) any = true; else { t.Chain.Calms(); t.Calm = Waits - 1; }
        }
        var held = new HashSet<int>();      // bodies that cables at rest push
        if (solved.Count < tethers.Count)
        {
            var pushed = new HashSet<int>();
            foreach (var t in solved) if (t.State != TetherState.Released && t.Chain != null) Pushes(t, before, pushed);
            var its = new HashSet<int>();
            foreach (var t in tethers)
            {
                if (t.Rest is not { } rest) continue;
                its.Clear();
                Pushes(t, before, its);
                held.UnionWith(its);
                if (its.Overlaps(pushed)) rest.Wake(true);        // from now on they are solved together
            }
        }
        if (!any) return;
        var groups = new List<(List<Tether> Cables, HashSet<int> Pushed)>();
        foreach (var t in solved)
        {
            if (t.State == TetherState.Released || t.Chain == null) continue;
            var (cables, its) = (new List<Tether> { t }, new HashSet<int>());
            Pushes(t, before, its);
            for (int i = groups.Count - 1; i >= 0; i--)
            {
                if (!groups[i].Pushed.Overlaps(its)) continue;
                cables.InsertRange(0, groups[i].Cables);
                its.UnionWith(groups[i].Pushed);
                groups.RemoveAt(i);
            }
            groups.Add((cables, its));
        }
        foreach (var (cables, its) in groups)
        {
            if (cables.Exists(t => t.Calm < Waits) || its.Overlaps(held)) continue;
            cables.Sort((a, b) => Place(solved, a).CompareTo(Place(solved, b)));
            var rest = new Rest(cables, before, after, h, joints);
            if (!rest._joints.Exists(j => Math.Abs(j.Speed) > Sped && j.Most > 0)) foreach (var t in cables) t.Rest = rest;
        }
    }
    private static int Place(IReadOnlyList<Tether> all, Tether of) { for (int i = 0; i < all.Count; i++) if (ReferenceEquals(all[i], of)) return i; return -1; }
}
