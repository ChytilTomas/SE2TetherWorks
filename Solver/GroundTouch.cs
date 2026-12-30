using System.Runtime.InteropServices;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Cable on ground. Ground is a surface with an open side and no other, and the pieces of a cable are as long as its triangles are wide: one piece may lie over
/// several of them, with an end far below the plane of the first. So it is not asked which side of a solid shape is the nearest, but what a straight piece
/// that moves can meet first on such a surface: with a node, a triangle; between its nodes, a ridge. Both times are found exactly, however far it goes in a tick.
/// </summary>
internal sealed partial class CableTouch
{
    /// <summary>Beside a triangle by less than this, m, still counts as on it: nothing may slip through between two.</summary>
    private const double Seam = 1e-6;

    private void PairGround(Chain c, in Obstacle o, int k, Hull hull, int p, in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, in BodyState body)
    {
        double air = Radius;
        if (hull.Clear(a, b, a1, b1, air + Margin)) return;
        ref readonly var top = ref hull.Faces[0];
        if (Under(hull, a, b, out double from, out double to, out double deep) && deep > Level && Really(k, p, hull, a, b, from, to, out _, out bool nearest))
        {   // its middle line is under the ground already, by less than Deep: else it would be one that is dug out (see DigOut)
            if (!nearest) return;
            var side = new Side { Kind = Kind.Face, Normal = top.Normal, Place = top.Normal * top.Far };
            if (Free(k, hull, p, a + (b - a) * ((from + to) / 2) - top.Normal * (Vector3D.Dot(a + (b - a) * ((from + to) / 2), top.Normal) - top.Far), top.Normal))
            {
                _shared = p > 0 && _dug[p - 1] && from < 1e-3 ? Shared(c, p, p - 1) : p + 1 < c.Pieces && _dug[p + 1] && to > 1 - 1e-3 ? Shared(c, p, p + 1) : 0;
                Within(c, o, k, hull, p, side, a, b, air, body, false);
                _shared = 0;
            }
            return;
        }
        double sa = Vector3D.Dot(a, top.Normal) - top.Far, sa1 = Vector3D.Dot(a1, top.Normal) - top.Far, sb = Vector3D.Dot(b, top.Normal) - top.Far, sb1 = Vector3D.Dot(b1, top.Normal) - top.Far;
        bool met = false;
        // A node that a piece shares with one that is dug out: the ground holds it as it holds that one, by no more than a few times what hangs on it, so the cable can still be drawn through. Held by nothing
        // it hung beside the surface, sank in, was thrown out by this piece, and so in every other tick for ever (test LandRooted).
        double first = p > 0 && _dug[p - 1] ? Shared(c, p, p - 1) : 0, last = p + 1 < c.Pieces && _dug[p + 1] ? Shared(c, p, p + 1) : 0;
        if (p > 0 || OpenA) { _shared = first; met |= Lands(c, o, k, hull, p, 0, a, a1, sa, sa1, air, body); }
        if (p == c.Pieces - 1 ? OpenB : last > 0) { _shared = last; met |= Lands(c, o, k, hull, p, 1, b, b1, sb, sb1, air, body); }
        _shared = 0;
        // Whatever the piece meets on its way is at the end no further from it than it has moved: so lines that pass each other further apart have nothing to do with each other.
        double moved = Math.Max((a1 - a).LengthSquared(), (b1 - b).LengthSquared()), touches = (air + Margin) * (air + Margin), apart = Math.Max(moved, touches) * (1 + 1e-9);
        foreach (ref readonly var e in hull.Edges.AsSpan())
        {
            var across = e.Along.Cross(b1 - a1);
            double passes = Vector3D.Dot(a1 - e.A, across);
            if (passes * passes > apart * across.LengthSquared()) continue;
            if (Meets(hull, e, a, b, a1, b1, out double u, out var m))
            {
                met = true;
                Touch(c, o, k, hull, p, u, m, e.A, air, body, entered: true, edge: true, was: Was(hull, e, a, b));
            }
            else if (Over(e, a1, b1, out m, out double far, out u) && far >= 0 && far < air + Margin && u > 0 && u < 1 && OnRidge(hull, e, a1 + (b1 - a1) * u - m * far))
                Touch(c, o, k, hull, p, u, m, e.A, air, body, edge: true, was: Was(hull, e, a, b));
        }
        // And between its nodes a corner: what lies along a ridge, or over a top, is held where that ends. Without it, a piece almost along a ridge has one place that
        // jumps from end to end with every hair it turns, and the search goes to and fro with it for as long as it lies there.
        for (int i = 0; i < hull.Peaks; i++)
            if (hull.Peak(i, a1, b1, air + Margin, out double u, out _, out var m, out var corner)) Touch(c, o, k, hull, p, u, m, corner, air, body, edge: true, was: hull.Peak(i, a, b, air, out _, out double was, out _, out _) ? was : -1);
        if (met) return;
        // It ends outside. What it is close to there:
        if (Math.Min(sa1, sb1) < air + Margin && hull.Above(a1, b1, out from, out to, out double low, out double high, out bool ridge1, out bool ridge2) && to - from > 1e-3 && low >= 0 && high >= 0 && low < air + Margin && high < air + Margin)
        {   // flat over it: held at both rims (see Across)
            if (ridge1) Brim(c, o, k, hull, p, from, a1 + (b1 - a1) * from - top.Normal * low, top.Normal, air, body);
            if (ridge2) Brim(c, o, k, hull, p, to, a1 + (b1 - a1) * to - top.Normal * high, top.Normal, air, body);
        }
        if (p > 0 || OpenA) { _shared = first; Node(c, o, k, hull, p, 0, a1, air, body); }
        if (p == c.Pieces - 1 ? OpenB : last > 0) { _shared = last; Node(c, o, k, hull, p, 1, b1, air, body); }
        _shared = 0;
    }

    /// <summary>What hangs on a node between a piece and one that is dug out, kg. While it is above 0 it limits the contacts that are found: see <see cref="Lifted"/>.</summary>
    private double _shared;
    private static double Shared(Chain c, int p, int dug) => c.PerMetre * (c.Rest[p] + c.Rest[dug]);
    /// <summary>
    /// So much ground pushes at most at a place on which so many kg hang and that comes at it with so many m/s, N·s. A stiff cable must be bent as well before one piece of it gets over a crest, by its own thickness:
    /// with a few times its weight alone the heavy one stayed stuck on a crest 3 cm high for ever (test LandLate).
    /// </summary>
    private double Lifted(Chain c, int p, double mass, double comes) => mass * ((Lifts * Weighs + LiftsMore) * _h + Math.Max(0, comes)) + 12 * c.Stiffness * 2 * Radius / Math.Pow(Math.Max(c.Rest[p], c.PieceLength / 2), 3) * _h;

    /// <summary>How far a piece was from this ridge, m. Below 0: it was not over it.</summary>
    private static double Was(Hull hull, in Hull.Edge e, in Vector3D a, in Vector3D b) => Over(e, a, b, out var m, out double far, out double u) && u > 0 && u < 1 && OnRidge(hull, e, a + (b - a) * u - m * far) ? far : -1;

    /// <summary>A thin crest that goes through the cable: its faces look along the cable, and cannot push it out sideways however hard they push. So it is dug out from this much on already, m.</summary>
    private const double Pierced = 1e-3, Facing = .7;

    /// <summary>
    /// Is this piece deep under the ground anywhere? Then it is stuck through the surface, because the ground came late or was put there, and is dug out as a
    /// whole. Beside the place where it goes through it is not deep yet: a triangle that took it there for one that lies on it pushed for a tick, again and again.
    /// </summary>
    private bool Through(int k, int p, in Vector3D a, in Vector3D b)
    {
        var place = _places[k * _pieces + p];
        for (int i = place.First; i < place.First + place.Count; i++)
        {
            if (!_near[i].Ground || !Under(_near[i], a, b, out double from, out double to, out double deep) || deep < Pierced || !Really(k, p, _near[i], a, b, from, to, out deep, out bool nearest)) continue;
            if (deep > Deep || nearest && deep > Pierced && Math.Abs(Vector3D.Dot(_near[i].Faces[0].Normal, b - a)) > Facing * (b - a).Length()) return true;
        }
        return false;
    }

    // ---- ground that came to be where the cable is
    //
    // Such a piece is in the ground with some places and out of it with others. If the surface held it like any other, the cable would be a thread through a hill that cannot run:
    // it held 50 % of what breaks it, with slack behind it. So nothing holds it there. It is dug out: each metre of it is pushed to the nearest open place across its own
    // direction, slowly, by a few times its weight at most. Ground holds what is in it: any other way it is slowed by as much, else it fell through the world and whipped. Where the pull is
    // stronger than that, the cable stays where it is and runs through the ground meanwhile.

    /// <summary>So far around a piece that is dug out it is looked for a surface, m. Deeper than that nobody knows where out is, and it is left alone.</summary>
    private const double Digs = 2;
    /// <summary>It is pushed out by so many times its weight and m/s² more at most, at one place every so many m.</summary>
    private const double Lifts = 3, LiftsMore = 5, Step = 1;
    /// <summary>Gravity there, m/s². Set by the caller.</summary>
    internal double Weighs;
    private bool[] _dug = [];
    private readonly List<Contact> _lifts = [];

    /// <summary>Once per tick, when it is known what is near: which pieces are to be dug out of this ground, and what pushes them.</summary>
    private void DigOut(Chain c, in Obstacle o, int k, in BodyState body)
    {
        int n = c.Pieces;
        double at = 0;
        for (int p = n - 1; p >= 0; p--)
        {
            double middle = at + c.Rest[p] / 2;
            at += c.Rest[p];
            if (_dug[p]) continue;
            if (Through(k, p, _from[p], _from[p + 1])) Dig(c, o, k, p, body, Why.Through);
            else if (!Before(middle) || !Dig(c, o, k, p, body, Why.Before)) continue;
            // The pieces beside it may be so far down that no surface is near them. Nobody would know of them, and they would sink through the world.
            for (int q = p - 1; q >= 0 && !_dug[q] && Dig(c, o, k, q, body, Why.Beside); q--) { }
            for (int q = p + 1; q < n && !_dug[q] && Dig(c, o, k, q, body, Why.Beside); q++) { }
        }
        at = 0;
        for (int p = n - 1; p >= 0; p--) { if (_dug[p]) _digging.Add((at, at + c.Rest[p])); at += c.Rest[p]; }
    }

    /// <summary>
    /// The parts that are being dug out, in m of cable from its end: pieces come, go and shift while it is wound. Once begun it goes on until all of the piece is out. Ended as soon as it was
    /// no longer deep, the piece was left to a surface that could not hold it there, sank in again, and so for ever.
    /// </summary>
    private List<(double From, double To)> _digging = [], _dugBefore = [];
    private bool Before(double at) { foreach (var (from, to) in _dugBefore) if (at >= from && at <= to) return true; return false; }
    private enum Why { Through, Beside, Before }

    private bool Dig(Chain c, in Obstacle o, int k, int p, in BodyState body, Why why)
    {
        Vector3D a = _from[p], b = _from[p + 1], way = b - a;
        double length = way.Length();
        _between.Clear();
        var room = new Vector3D(Digs);
        o.Shapes.Near(Vector3D.Min(a, b) - room, Vector3D.Max(a, b) + room, _between);
        if (why == Why.Beside)
        {
            bool under = false;
            for (int i = 0; i <= 2 && !under; i++) under = Nearest(_between, 0, _between.Count, a + way * (i / 2.0), out bool inside) is var d && inside && d > Deep;
            if (!under) return false;
        }
        if (length >= 1e-6)
        {
            way /= length;
            Parts(a, b, way, length);
            if (why == Why.Before && _parts.Count == 0) return false;
        }
        _dug[p] = true;
        _inside++;
        if (length < 1e-6) return true;
        var up = Upwards();
        int first = _lifts.Count, held = 0;
        double open = 0;
        var by = body;
        foreach (var (from, to) in _parts) { Places(open, from, false); Places(from, to, true); open = to; }
        Places(open, length, false);
        void Places(double from, double to, bool within)
        {
            int places = (int)Math.Ceiling((to - from) / Step - 1e-9);
            for (int i = 0; i < places; i++)
            {
                double u = (from + (to - from) * (i + .5) / places) / length;
                if (!WayOut(_from[p] + (_from[p + 1] - _from[p]) * u, way, up, out var normal, out double deep)) continue;
                _depth = Math.Max(_depth, deep);
                if (deep > Radius && within) held++;
                _lifts.Add(new()
                {
                    Piece = p, U = u, Obstacle = k, Slot = -1, Hull = _between[0], Normal = Obstacles[k].Turned(normal), Falls = Falls(c, p, u, Obstacles[k].Turned(normal)), Tried = -1, Moves = by.VelocityAt(c.X[p] + (c.X[p + 1] - c.X[p]) * u), Holds = deep > Radius && within,
                    Wanted = (deep > 0 ? Math.Min(deep * Recovers / _h, RecoverSpeed) : deep / _h) - Falls(c, p, u, Obstacles[k].Turned(normal)),
                });
            }
        }
        // Only what is under the ground is lifted by it, but the rest of the piece and half of those beside it hang on that.
        double hangs = c.Rest[p] + ((p > 0 ? c.Rest[p - 1] : 0) + (p + 1 < c.Pieces ? c.Rest[p + 1] : 0)) / 2, share = c.PerMetre * hangs / Math.Max(1, held), most = Lifted(c, p, share, 0);
        // And ground stops whatever moves into it. A cable thrown at a hill with 100 m/s got 4 mm into a steep side: a few times its weight took half a metre to stop it.
        foreach (ref var lift in CollectionsMarshal.AsSpan(_lifts)[first..]) lift.Most = most + share * Math.Max(0, Vector3D.Dot(lift.Moves - At(lift, c.V), lift.Normal));
        return true;
    }

    /// <summary>The parts of a line that are in the ground, in m along it, exactly: a thin crest between two places that are looked at would hold the cable for ever.</summary>
    private void Parts(in Vector3D a, in Vector3D b, in Vector3D way, double length)
    {
        _cuts.Clear();
        _parts.Clear();
        foreach (var hull in _between)
        {
            if (!hull.Ground) continue;
            if (hull.Leaves(a, way, out double far) && far <= length) _cuts.Add((far, true));
            if (hull.Leaves(b, -way, out far) && far <= length) _cuts.Add((length - far, false));
        }
        _cuts.Sort((x, y) => x.At.CompareTo(y.At));
        Nearest(_between, 0, _between.Count, a, out bool inside);
        double since = 0;
        foreach (var (at, leaves) in _cuts)
        {   // at an edge two triangles may both say it
            if (leaves && inside && at > since) _parts.Add((since, at));
            if (!leaves && !inside) since = at;
            inside = !leaves;
        }
        if (inside && length > since) _parts.Add((since, length));
    }
    private readonly List<(double At, bool Leaves)> _cuts = [];
    private readonly List<(double From, double To)> _parts = [];

    /// <summary>
    /// Where is open air from here, and how far is it to where the cable has room there, m; below 0: it has that much air. In the ground all places of a piece go the way in which the ground
    /// around it is open on the whole ("up"): each to its own nearest side, two of them held each other in a hill for ever. False: no ground is near, or it is well above.
    /// </summary>
    private bool WayOut(in Vector3D x, in Vector3D along, in Vector3D up, out Vector3D normal, out double deep)
    {
        (normal, deep) = (default, 0);
        double least = Nearest(_between, 0, _between.Count, x, out bool inside);
        if (least >= Digs) return false;
        double far = 2 * Digs;
        foreach (var hull in _between)
        {
            if (!hull.Ground) continue;
            if (inside && hull.Leaves(x, up, out double d) && d < far) (far, normal) = (d, up);
        }
        if (far == 2 * Digs)
            foreach (var hull in _between)
            {
                if (!hull.Ground || !hull.Cut(x, along, out var q)) continue;
                var to = q - x;
                double d = to.Length();
                if (d < far && d > 1e-6) (far, normal) = (d, to / (inside ? d : -d));
            }
        if (far == 2 * Digs) return false;
        deep = inside ? Radius + far : Radius - far;
        return deep > -Margin;
    }
    /// <summary>
    /// Which way the ground around is open on the whole. Nothing if it is so nowhere. For a piece that stands in it too: asked only for a way square to the piece, an upright one was pushed sideways, towards
    /// a surface metres away, or not at all from one tick to the next, and shook for ever (test LandRooted). Pushed up it stands still, like a rope that floats from an anchor.
    /// </summary>
    private Vector3D Upwards()
    {
        Vector3D sum = default;
        double all = 0;
        foreach (var hull in _between) if (hull.Ground) { sum += hull.Wide; all += hull.Wide.Length(); }
        double much = sum.Length();
        return much > .5 * all && much > 0 ? sum / much : default;
    }

    /// <summary>
    /// A triangle of the ground reaches some way down, and behind a steep, thin crest it comes out of it again: 95 % of the pieces that were under one of them hung in the air beside the
    /// ground, and were pushed there or lost what really held them (up to 14 cm deep on hills, as the log said). So only if the nearest surface says the same is it in the ground, and
    /// only that surface pushes: "deep" is how far it is under it, at the worst of three places.
    /// What was gathered for a piece reaches only a little further than the cable. A crest 30 cm away was seen from behind, and the slope between not at all: a cable that lay on that slope
    /// was "in the ground", nothing held it any more, and it went through (test LandRough). So where the nearest one is further away than what was gathered, it is asked again, as far as that.
    /// </summary>
    private bool Really(int k, int p, Hull hull, in Vector3D a, in Vector3D b, double from, double to, out double deep, out bool nearest)
    {
        var place = _places[k * _pieces + p];
        ref readonly var top = ref hull.Faces[0];
        (deep, nearest) = (0, false);
        for (int i = 0; i < 3; i++)
        {
            var x = a + (b - a) * (from + (to - from) * i / 2);
            double d = Nearest(_near, place.First, place.Count, x, out bool inside);
            Vector3D low = x - place.Min, high = place.Max - x;
            if (d > Math.Min(Math.Min(Math.Min(low.X, low.Y), low.Z), Math.Min(Math.Min(high.X, high.Y), high.Z)))
            {
                var far = new Vector3D(d);
                _between.Clear();
                Obstacles[k].Shapes.Near(x - far, x + far, _between);
                d = Nearest(_between, 0, _between.Count, x, out inside);
            }
            if (!inside || d <= deep) continue;
            (deep, nearest) = (d, top.Far - Vector3D.Dot(x, top.Normal) <= d + 1e-4);
        }
        return deep > Level;
    }
    private static double Nearest(List<Hull> of, int first, int count, in Vector3D x, out bool inside)
    {
        double least = double.MaxValue;
        inside = false;
        for (int i = first; i < first + count; i++)
        {
            var hull = of[i];
            if (!hull.Ground) continue;
            // no nearer than its box: most of them need not be measured
            double ax = Math.Max(0, Math.Max(hull.Min.X - x.X, x.X - hull.Max.X)), ay = Math.Max(0, Math.Max(hull.Min.Y - x.Y, x.Y - hull.Max.Y)), az = Math.Max(0, Math.Max(hull.Min.Z - x.Z, x.Z - hull.Max.Z));
            if (ax * ax + ay * ay + az * az >= least * least) continue;
            if (hull.Away(x, out bool under) is var d && d < least) (least, inside) = (d, under);
        }
        return least;
    }

    private void Brim(Chain c, in Obstacle o, int k, Hull hull, int p, double u, in Vector3D place, in Vector3D normal, double air, in BodyState body)
    {
        var way = o.Turned(normal);
        for (int i = _foundCount - 1; i >= 0 && _found[i].Piece == p; i--)      // that ridge is known already, by its own direction
            if (_found[i].Hull.Ground && Math.Abs(_found[i].U - u) < 1e-2 && Vector3D.Dot(_found[i].Normal, way) > .999) return;
        Touch(c, o, k, hull, p, u, normal, place, air, body, edge: true);
    }

    /// <summary>A node goes through the triangle from its open side.</summary>
    private bool Lands(Chain c, in Obstacle o, int k, Hull hull, int p, double u, in Vector3D from, in Vector3D to, double before, double after, double air, in BodyState body)
    {
        if (before < 0 || after >= 0) return false;
        double t = before / (before - after);
        var x = from + (to - from) * t;
        for (int i = 1; i <= 3; i++) if (Vector3D.Dot(x, hull.Faces[i].Normal) - hull.Faces[i].Far > Seam) return false;
        ref readonly var top = ref hull.Faces[0];
        if (!Free(k, hull, p, x, top.Normal)) return false;
        Touch(c, o, k, hull, p, u, top.Normal, top.Normal * top.Far, air, body, entered: true);
        return true;
    }

    /// <summary>
    /// When does a piece whose ends move evenly cross this ridge from outside? The two lines meet when the box they span has no volume; that is a square equation
    /// in time. "u": where on the piece, "m": out of the ridge there.
    /// </summary>
    private static bool Meets(Hull hull, in Hull.Edge e, in Vector3D a, in Vector3D b, in Vector3D a1, in Vector3D b1, out double u, out Vector3D m)
    {
        (u, m) = (0, default);
        Vector3D d0 = b - a, dd = b1 - a1 - d0, r0 = a - e.A, rd = a1 - a;
        Vector3D n0 = e.Along.Cross(d0), nd = e.Along.Cross(dd);        // n(t) . r(t) = 0
        double z = Vector3D.Dot(n0, r0), y = Vector3D.Dot(n0, rd) + Vector3D.Dot(nd, r0), x = Vector3D.Dot(nd, rd);
        double first, second, square = y * y - 4 * x * z;
        if (square < 0) return false;
        double root = Math.Sqrt(square), q = -.5 * (y + (y < 0 ? -root : root));
        first = x != 0 ? q / x : double.NaN;
        second = q != 0 ? z / q : double.NaN;
        if (first > second || double.IsNaN(first)) (first, second) = (second, first);
        for (int i = 0; i < 2; i++)
        {
            double t = i == 0 ? first : second;
            if (!(t >= 0 && t <= 1)) continue;
            Vector3D at = a + rd * t, bt = at + d0 + dd * t;
            if (!Over(e, at, bt, out m, out _, out u) || u < 0 || u > 1) continue;
            var on = at + (bt - at) * u;
            if (!OnRidge(hull, e, on)) continue;
            if (Vector3D.Dot(rd * (1 - u) + (b1 - b) * u, m) >= 0) continue;       // on its way out
            return true;
        }
        return false;
    }

    private static bool OnRidge(Hull hull, in Hull.Edge e, in Vector3D place)
    {
        double along = Vector3D.Dot(place - e.A, e.Along);
        return along >= -Seam && along <= e.Length + Seam;
    }

    /// <summary>Is a ridge or a corner of this triangle closer to a straight piece than this? Its faces do not know: what is over a ridge is over neither of them.</summary>
    private static bool OverRidge(Hull hull, in Vector3D a, in Vector3D b, double thick)
    {
        foreach (ref readonly var e in hull.Edges.AsSpan())
            if (Over(e, a, b, out var m, out double far, out double u) && far >= 0 && far < thick - Level && u > 0 && u < 1 && OnRidge(hull, e, a + (b - a) * u - m * far)) return true;
        for (int i = 0; i < hull.Peaks; i++) if (hull.Peak(i, a, b, thick - Level, out _, out _, out _, out _)) return true;
        return false;
    }

    /// <summary>The part of a piece that is under this triangle, and how deep. False: none of it.</summary>
    private static bool Under(Hull hull, in Vector3D a, in Vector3D b, out double from, out double to, out double deep)
    {
        (from, to, deep) = (0, 1, 0);
        foreach (ref readonly var f in hull.Faces.AsSpan())
        {
            double sa = Vector3D.Dot(a, f.Normal) - f.Far, sb = Vector3D.Dot(b, f.Normal) - f.Far;
            if (sa > 0 && sb > 0) return false;
            if (sa > 0) from = Math.Max(from, sa / (sa - sb)); else if (sb > 0) to = Math.Min(to, sa / (sa - sb));
        }
        if (from >= to) return false;
        ref readonly var top = ref hull.Faces[0];
        double ha = Vector3D.Dot(a, top.Normal) - top.Far, hb = Vector3D.Dot(b, top.Normal) - top.Far;
        deep = -Math.Min(ha + (hb - ha) * from, ha + (hb - ha) * to);
        return true;
    }
}
