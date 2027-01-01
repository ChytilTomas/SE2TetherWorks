using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// The wind on one cable. The caller says every tick how it blows where the cable is, and now and then whether a place along the cable lies open to it; the solver makes the push of that, piece by piece.
///
/// The push is the one the game gives grids: half the density of the air, times the area, times the speed of the wind, times how fast the air passes. Of a cable only the wind across it counts. What goes with the wind
/// feels less of it, and what swings against it is braked: so it gives no more energy than air that blows, and no swing grows by itself.
///
/// Close to a surface the air is slowed by it. What lies on something feels half the speed, a quarter of the push; the rest is friction's.
/// </summary>
internal sealed class Wind
{
    /// <summary>Where nothing is in its way, m/s. Zero: calm.</summary>
    public Vector3D Blows;
    /// <summary>Of the air, kg/m³, times how strong the player wants the wind.</summary>
    public double Density;
    /// <summary>m; the head's counts only while it hangs free.</summary>
    public double Diameter, HeadRadius;

    /// <summary>Share of the speed close to a surface. Over rough ground the air has about a third of its speed at the height of a cable, over smooth plates more than half.</summary>
    private const double Near = .5;

    // ------------------------------------------------------------------------------------------------ shelter

    /// <summary>A place to look from about every so many metres, but no more than this.</summary>
    private const double Apart = 10;
    private const int Fewest = 3, Most = 24;
    /// <summary>Shelter comes and goes within about this time, s, as the game has it for grids.</summary>
    private const double Takes = .5;
    private double[] _open = [], _found = [];
    private int _next;

    /// <summary>So many places along the cable are looked at, evenly spread, the ends among them.</summary>
    public int Places => _open.Length;
    /// <summary>How much of the wind reaches the cable, all in all, 0..1.</summary>
    public double Open { get { double sum = 0; foreach (double o in _open) sum += o; return _open.Length == 0 ? 0 : sum / _open.Length; } }

    /// <summary>Every tick, for a cable of this length.</summary>
    public void Goes(double length, double h)
    {
        int places = Math.Clamp((int)Math.Ceiling(length / Apart) + 1, Fewest, Most);
        if (places != _open.Length)
        {
            double[] open = new double[places], found = new double[places], least = new double[places], most = new double[places];
            for (int i = 0; i < places; i++)
            {
                double u = i / (places - 1.0);
                (open[i], found[i], least[i], most[i]) = _open.Length == 0 ? (0, double.NaN, 0, 0) : (At(_open, u), _found[(int)Math.Round(u * (_found.Length - 1))], At(_least, u), At(_most, u));
            }
            (_open, _found, _least, _most, _next) = (open, found, least, most, _next % places);
        }
        for (int i = 0; i < places; i++) if (!double.IsNaN(_found[i])) _open[i] += (_found[i] - _open[i]) * (1 - Math.Exp(-h / Takes));
    }

    /// <summary>The place whose turn it is, 0..1 along the cable.</summary>
    public double Looks => _next / (_open.Length - 1.0);
    /// <param name="open">What was found there, 0..1. Until then no wind blows there.</param>
    public void Found(double open) { _found[_next] = open; _next = (_next + 1) % _open.Length; }

    /// <summary>The wind at this share of the cable, m/s.</summary>
    public Vector3D At(double u) => _open.Length == 0 ? default : Blows * At(_open, u);
    private static double At(double[] of, double u)
    {
        double at = Math.Clamp(u, 0, 1) * (of.Length - 1);
        int i = Math.Min((int)at, of.Length - 2);
        return of[i] + (of[i + 1] - of[i]) * (at - i);
    }

    // ------------------------------------------------------------------------------------------------ push

    /// <summary>On a piece of the cable, N.</summary>
    /// <param name="along">The piece as it lies, m.</param>
    /// <param name="v">Its speed.</param>
    internal Vector3D On(double u, Vector3D along, Vector3D v, bool lies)
    {
        var wind = At(u) * (lies ? Near : 1);
        var passes = wind - v;
        double length = along.Length();
        if (!(length > 1e-9)) return default;
        along /= length;
        passes -= along * Vector3D.Dot(along, passes);
        return passes * (Density / 2 * Diameter * length * wind.Length());
    }

    /// <summary>On the free head, N.</summary>
    internal Vector3D OnHead(Vector3D v, bool lies) => At(1) * (lies ? Near : 1) is var wind ? (wind - v) * (Density / 2 * Math.PI * HeadRadius * HeadRadius * wind.Length()) : default;

    // ------------------------------------------------------------------------------------------------ rest

    /// <summary>A cable at rest is solved again when the wind differs by more than this from all in which it has lain still, m/s.</summary>
    private const double Differs = .5;
    private double[] _least = [], _most = [];
    private Vector3D _way;

    /// <summary>The cable lies still in this wind: then it does so in any between this one and the others in which it did.</summary>
    /// <param name="first">It has only just come to lie like that: what was before does not count.</param>
    internal void LiesIn(bool first)
    {
        double speed = Blows.Length();
        if (speed > 0) _way = Blows / speed;
        for (int i = 0; i < _open.Length; i++)
        {
            double now = speed * _open[i];
            (_least[i], _most[i]) = first ? (now, now) : (Math.Min(_least[i], now), Math.Max(_most[i], now));
        }
    }

    /// <summary>Has the cable been seen to lie still in such a wind?</summary>
    internal bool Known()
    {
        double speed = Blows.Length();
        if (speed > 0 && _way != default && (Blows / speed - _way).LengthSquared() > .05 * .05) return false;
        for (int i = 0; i < _open.Length; i++) { double now = speed * _open[i]; if (now < _least[i] - Differs || now > _most[i] + Differs) return false; }
        return true;
    }
}
