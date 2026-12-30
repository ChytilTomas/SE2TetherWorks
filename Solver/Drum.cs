namespace SE2TetherWorks.Solver;

/// <summary>
/// The drum at end A of a flexible cable. It has inertia of its own (drum, gears and above all the motor's rotor), and what turns or holds it has a limit.
///
/// The solver first takes the rate that is asked for. If that needs more force than there is, the drum gives way, and by how much is found together with the
/// cable in the same tick: the pull at the drum is then exactly the limit plus what it takes to speed the drum up. Nothing is estimated from earlier ticks,
/// and a brake that slips is friction: it takes energy and gives none.
/// </summary>
internal sealed class Drum(double mass)
{
    /// <summary>Its inertia as felt by the cable, kg.</summary>
    public double Mass { get; set; } = Math.Max(mass, 1);
    /// <summary>How fast cable comes off, m/s, negative = goes on. After the solver: what really happened this tick.</summary>
    public double Rate { get; internal set; }

    // set before each tick
    /// <summary>The rate asked for this tick. The length of the cable already contains it.</summary>
    public double Wanted;
    /// <summary>The strongest force that can wind in, N, and the most work it can do in a second, W.</summary>
    public double MostWinding, MostPower;
    /// <summary>Above this pull a clutch between motor and drum slips while it winds in, N: else the motor's own inertia would pull far harder than the motor when the cable is caught.</summary>
    public double Clutch = double.PositiveInfinity;
    /// <summary>The clutch slips in this tick: only the drum itself is left to be slowed down, and the motor pulls with what it has.</summary>
    internal bool Slips;
    /// <summary>The drum without the motor, as a share of all.</summary>
    private const double Bare = 0.01;
    internal double Felt => Slips ? Mass * Bare : Mass;
    /// <summary>The strongest force that can hold the drum when it stands or runs out, N.</summary>
    public double MostHolding;
    /// <summary>So much cable is left on the drum once the wanted length is out, m. Its end is fixed to the drum.</summary>
    public double Left;

    /// <summary>By how much the cable is stretched where it leaves the drum. It is wound on like that: the drum turns so much further than the length changes.</summary>
    public double Stretch { get; internal set; }
    /// <summary>What motor and brake together did against the cable this tick, N. Positive = against the pull.</summary>
    public double Force { get; internal set; }
    /// <summary>Energy of the turning drum that became heat, J: in the clutch, and what is lost by going in steps.</summary>
    public double Burnt { get; internal set; }
    /// <summary>The drum was dragged against what was asked, because the force did not suffice.</summary>
    public bool Dragged { get; internal set; }

    /// <summary>
    /// The pull at the drum if the cable would pull "asked" at the wanted rate and "softer" less for every m/s the drum gives way.
    /// "extra" is how much faster than wanted it runs; "firm" how much of the cable's stiffness is still felt.
    /// </summary>
    internal double Pull(double asked, double softer, double h, out double extra, out double firm)
    {
        double inertia = Felt / h, power = Slips ? double.PositiveInfinity : MostPower, start = asked - inertia * (Wanted - Rate), both = softer + inertia;       // start: the force it takes if nothing gives way
        double most = Math.Max(0, Left / h);
        extra = 0; firm = 1;
        if (Wanted >= 0 ? start <= MostHolding : start <= Math.Min(MostWinding, power / -Wanted)) return asked;
        firm = inertia / both;
        if (Wanted < 0)
        {
            // as fast as the power allows: force times speed is given
            double rest = start + both * Wanted, speed = Slips ? 0 : (Math.Sqrt(rest * rest + 4 * both * power) - rest) / (2 * both);
            if (speed > 0 && power <= MostWinding * speed) (extra, firm) = (-Wanted - speed, 1 - softer / (both + power / (speed * speed)));
            else extra = (start - MostWinding) / both;
            if (Wanted + extra < 0) return asked - softer * extra;
            // it comes to a stop, and there the brake holds
            if (asked + Wanted * softer <= MostHolding) { (extra, firm) = (-Wanted, 1); return asked - softer * extra; }
            firm = inertia / both;
        }
        extra = (start - MostHolding) / both;
        if (extra > most) (extra, firm) = (most, 1);       // the end of the cable
        return asked - softer * extra;
    }
}
