using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>What the magnet of a winch looks for. Public and with this name for the game: panel and toolbar show the texts "TetherAttachmentMode_...".</summary>
public enum TetherAttachmentMode
{
    /// <summary>Every surface, the nearest one. An anchor is taken like any other; it holds no more than its class does, in every mode.</summary>
    AnySurface,
    /// <summary>An anchor of its class in reach comes before every surface; where there is none, or it cannot be got to, as <see cref="AnySurface"/>.</summary>
    PreferAnchors,
    /// <summary>Nothing but anchors of its class.</summary>
    AnchorsOnly,
}

/// <summary>
/// The size of an anchor, m: a plate with a socket in its middle, made for the head of the same class (<see cref="WinchSettings.HeadRadiusM"/>). The socket is half a head's radius deep,
/// so its rim stands against the side of the ball, and some 12 mm wider than the ball is at that height. A smaller head lies loose in it and a larger one on top of it: neither sits.
/// The block's collision shape (tools/anchors) is made from the same numbers; a test compares the two.
/// </summary>
internal sealed record AnchorShape(double Side, double Thick, double Deep, double Open)
{
    /// <summary>The plate ends so far below the end of its cells.</summary>
    public const double Edge = .002;
    /// <summary>From the middle of the block to the floor of the socket, outwards.</summary>
    public double Floor => Thick / 2 - Edge - Deep;
    public static AnchorShape Of(CableKind kind) => kind switch { CableKind.Light => new(.5, .25, .08, .15), CableKind.Heavy => new(1.5, .5, .175, .315), _ => new(1, .25, .1, .185) };
    /// <summary>How far a ball of this radius can move aside while it stands on the floor.</summary>
    public double Room(double radius) => Open - Math.Sqrt(Math.Max(0, radius * radius - Math.Pow(Math.Max(0, radius - Deep), 2)));
}

/// <summary>What an anchor block lets a head hold. "MostN": never more than this, whatever the head could do; "Seats": its socket is whole. For what is no anchor: no limit, no socket.</summary>
internal readonly record struct AnchorGrip(double MostN, bool Seats) { public static readonly AnchorGrip None = new(double.PositiveInfinity, false); }

/// <summary>
/// Which anchor a head goes for, and how the magnet leads it there. It keeps what it once chose: two anchors at nearly the same distance must not pull in turns. It leaves it only for one that is
/// clearly nearer, when something solid has come between, when it is out of reach, or when the head gets no nearer though it lies against something or could have a surface instead.
/// </summary>
internal sealed class AnchorGuide
{
    /// <summary>The chosen one counts a little beyond the reach; another has to be this much nearer.</summary>
    internal const double Keeps = 1.1, Nearer = 0.6;
    /// <summary>Ticks behind something solid before it is left, and ticks without getting nearer: against something, and in the air while there is a surface it could have instead.</summary>
    private const int Hidden = 10, Stuck = 180, Adrift = 300;
    private const double Step = .005, Again = .05;

    private object? _chosen;
    private int _hidden, _stuck;
    private double _best;
    private readonly Dictionary<object, double> _leftOut = [];

    /// <summary>One in reach. "Far": from the head's middle to where it is when the head sits.</summary>
    internal readonly record struct Spot(object Part, double Far);

    public object? Chosen => _chosen;
    public void Forget() { (_chosen, _hidden, _stuck, _best) = (null, 0, 0, double.MaxValue); _leftOut.Clear(); }

    /// <summary>Which of them, or -1. "open": is there nothing solid between? Asked only where it matters. "waits": one is chosen but hidden just now; nothing is pulled, and nothing else taken either.</summary>
    /// <param name="touches">The head lies against something, and can be stuck there.</param>
    /// <param name="instead">There is a plain surface it could take: then it does not hang in the air for ever before an anchor the magnet is too weak to reach.</param>
    public int Choose(IReadOnlyList<Spot> spots, double reach, bool touches, bool instead, Func<int, bool> open, out bool waits)
    {
        waits = false;
        foreach (var (part, far) in _leftOut.ToArray())
        {   // tried in vain: again once it is out of reach, or the head has got nearer in some other way
            int i = Find(spots, part);
            if (i < 0 || spots[i].Far > reach || spots[i].Far < far - Again) _leftOut.Remove(part);
        }
        int mine = _chosen == null ? -1 : Find(spots, _chosen);
        if (mine >= 0 && (spots[mine].Far > reach * Keeps || _leftOut.ContainsKey(_chosen!))) mine = -1;
        bool sees = mine >= 0 && open(mine);
        if (mine >= 0) { _hidden = sees ? 0 : _hidden + 1; if (_hidden > Hidden) mine = -1; }
        int other = -1;
        for (int i = 0; i < spots.Count; i++)
            if (i != mine && spots[i].Far <= reach && (other < 0 || spots[i].Far < spots[other].Far) && (mine < 0 || spots[i].Far < Nearer * spots[mine].Far) && !_leftOut.ContainsKey(spots[i].Part) && open(i))
                other = i;
        if (other >= 0) { (_chosen, _hidden, _stuck, _best) = (spots[other].Part, 0, 0, spots[other].Far); return other; }
        if (mine < 0) { (_chosen, _hidden, _stuck) = (null, 0, 0); return -1; }
        if (!sees) { waits = true; return -1; }
        if (spots[mine].Far < _best - Step) (_best, _stuck) = (spots[mine].Far, 0);
        else if ((touches || instead) && ++_stuck > (touches ? Stuck : Adrift)) { _leftOut[_chosen!] = spots[mine].Far; (_chosen, _stuck) = (null, 0); return -1; }
        return mine;
    }

    /// <summary>The head sits: it is where it should be, not stuck.</summary>
    public void Sits() => _stuck = 0;

    private static int Find(IReadOnlyList<Spot> spots, object part) { for (int i = 0; i < spots.Count; i++) if (Equals(spots[i].Part, part)) return i; return -1; }

    /// <summary>It sits if its middle is this near to the axis, m; how fast it goes there per metre beside it, 1/s; and how fast it is let down at least, m/s.</summary>
    internal const double Slack = .015;
    private const double Aside = 20, Down = .5;

    /// <summary>
    /// How fast the head should move against the anchor: first over the socket, then down into it. The magnet gets there by force alone, with no more of it than it has (<see cref="Pull"/>).
    /// "side": from the axis to the head, across; "air": between the ball and the floor of the socket.
    /// </summary>
    public static Vector3D Course(Vector3D side, double air, Vector3D face, double most)
    {
        double off = side.Length();
        var way = off > 1e-6 ? side * (-Math.Min(most, Aside * off) / off) : default;
        if (off <= Math.Max(Slack, air)) way -= face * Math.Min(most, Math.Max(Down, 4 * air));
        double fast = way.Length();
        return fast > most ? way * (most / fast) : way;
    }

    /// <summary>
    /// The push for it, N·s, on the head; the same backwards on the anchor's body, at the same place, so that neither momentum nor spin comes from nothing. It also slows down what swings past:
    /// a magnet over steel does that by the currents it makes in it. Never more than "most".
    /// </summary>
    public static Vector3D Pull(in BodyState body, Vector3D at, double mass, Vector3D missing, double most)
    {
        double fast = missing.Length();
        if (!(fast > 1e-9)) return default;
        var way = missing / fast;
        return way * Math.Min(most, fast / (1 / mass + body.Mobility(at, way)));
    }
}
