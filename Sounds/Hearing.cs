using Keen.VRage.Library.Mathematics;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Sounds;

/// <summary>What of a winch can be heard after one tick. Immutable; for whoever plays it.</summary>
/// <param name="Gain">Of each <see cref="Loop"/>.</param>
/// <param name="Tense">Where the cable is most tense, as a share of the way through its nodes; and where it scrapes.</param>
internal sealed record Heard(double[] Gain, double[] Pitch, double Tense, double Contact);

/// <summary>A sound that is played once.</summary>
/// <param name="At">For a break: the place in the world. The others come from the winch, the head or the cable, wherever that is by then.</param>
internal readonly record struct Shot(int Winch, CableKind Kind, string Name, double Level, Vector3D At);

/// <summary>Reads one winch after each tick of the solver and asks the rules what is heard of it. Changes nothing.</summary>
internal sealed class Hearing
{
    private readonly SoundRules _rules;
    private double _slipped = double.NaN, _tense = .5, _contact = .5;
    private bool _rubbed;

    public Hearing(int id) { var random = new Random(id * 7919); _rules = new(id, random.NextDouble); }
    public SoundRules Rules => _rules;
    /// <summary>What the rules were asked last. For the tests.</summary>
    public Now Last { get; private set; }

    /// <param name="own">The settings of its class.</param>
    /// <param name="broke">Where the cable broke, if it did in this tick.</param>
    public Heard Listen(Winch w, CableKind kind, TetherSettings own, double h, Vector3D broke, Action<Shot> says)
    {
        double slips = double.IsNaN(_slipped) ? 0 : Math.Max(0, w.Slipped - _slipped) / h;
        _slipped = w.Slipped;
        var now = new Now
        {
            Rate = w.Rate / Math.Max(1e-3, w.Rate > 0 ? own.Winch.SpeedOut : own.Winch.SpeedIn),
            Runs = w.State is WinchState.Deploying or WinchState.Retracting,
            Stalled = w.State == WinchState.Stalled,
            Pull = w.Load, Brake = w.Brake, Slips = slips,
            Magnet = w.Shown, Seated = w.Seated, Overloaded = w.MagnetOverloaded, Broken = w.Broken,
        };
        if (w.Cable is { } cable && cable.State != TetherState.Released)
        {
            now.Tension = cable.Tension / own.MaxTensionN;
            if (cable.Chain is { } chain) { Tense(chain, h); Scrapes(cable, chain, own.MaxTensionN, h, ref now); }
        }
        Last = now;
        _rules.Tick(now, h, (name, level) => says(new(w.Id, kind, name, level, broke)));
        return new((double[])_rules.Gain.Clone(), (double[])_rules.Pitch.Clone(), _tense, _contact);
    }

    /// <summary>The place stays where it is as long as no other pulls clearly more, and moves there evenly: in a taut cable all pieces pull nearly the same, and the sound would jump about.</summary>
    private void Tense(Chain c, double h)
    {
        int most = 0, last = Math.Min(c.Pieces - 1, (int)(_tense * c.Pieces));
        for (int i = 1; i < c.Pieces; i++) if (c.Tension[i] > c.Tension[most]) most = i;
        if (c.Tension[most] > 1.03 * c.Tension[last]) _tense += ((most + .5) / c.Pieces - _tense) * (1 - Math.Exp(-h / .3));
    }

    /// <summary>The place that rubs hardest: contacts by the speed of the material over the surface, edges by the cable that runs through them.</summary>
    private void Scrapes(Tether t, Chain c, double strength, double h, ref Now now)
    {
        double most = 0, at = 0;
        if (t.Rub is { } rub)
            foreach (ref readonly var k in rub.Contacts)
            {
                if (k.Load <= 0 || k.Most > 0 || k.Piece >= c.Pieces) continue;      // people, and ground that it is only lifted out of, do not scrape
                var slides = c.V[k.Piece] + (c.V[k.Piece + 1] - c.V[k.Piece]) * k.U - k.Moves;
                double speed = (slides - k.Normal * Vector3D.Dot(slides, k.Normal)).Length(), load = k.Load / h;
                if (load * speed <= most) continue;
                (most, at, now.Rubs, now.Slides, now.Ground) = (load * speed, k.Piece + k.U, load / strength, speed, k.Hull.Ground);
            }
        for (int i = 1; i < c.Pieces; i++)
        {
            if (!c.Slides[i] || c.Flow[i] == 0) continue;
            double speed = Math.Abs(c.Flow[i]), load = (Way(c, i - 1) * c.Tension[i - 1] - Way(c, i) * c.Tension[i]).Length();
            if (load * speed <= most) continue;
            (most, at, now.Rubs, now.Slides, now.Ground) = (load * speed, i, load / strength, speed, false);
            if (t.Rub != null)
                foreach (ref readonly var k in t.Rub.Contacts)
                    if (k.Load > 0 && k.Hull.Ground && Math.Abs(k.Piece + k.U - i) < .5) now.Ground = true;
        }
        if (most <= 0) { _rubbed = false; return; }
        double place = at / c.Pieces;
        _contact = _rubbed ? _contact + (place - _contact) * (1 - Math.Exp(-h / .1)) : place;
        _rubbed = true;
    }

    private static Vector3D Way(Chain c, int piece) { var d = c.X[piece + 1] - c.X[piece]; double l = d.Length(); return l > 1e-9 ? d / l : default; }
}
