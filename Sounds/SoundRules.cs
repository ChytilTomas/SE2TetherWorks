using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Sounds;

/// <summary>The sounds that go on for as long as something lasts. The order is that of their names in <see cref="SoundRules.Names"/>.</summary>
public enum Loop { MotorOut, MotorIn, MotorLoad, CableRun, BrakeSlip, CableStrain, ScrapeMetal, ScrapeGround, MagnetPull }

/// <summary>One tick of one winch, as the solver has it. Nothing is estimated.</summary>
internal struct Now
{
    /// <summary>Cable speed at the drum as a share of the class's full speed, + out.</summary>
    public double Rate;
    /// <summary>The motor winds.</summary>
    public bool Runs;
    public bool Stalled;
    /// <summary>Pull at the drum as a share of the motor's strongest.</summary>
    public double Pull;
    public bool Brake;
    /// <summary>Cable drawn through the closed brake, m/s.</summary>
    public double Slips;
    /// <summary>The most tense place of the cable as a share of the breaking force.</summary>
    public double Tension;
    /// <summary>The strongest sliding contact: its load as a share of the breaking force, and how fast it slides there, m/s.</summary>
    public double Rubs, Slides;
    /// <summary>On terrain, not on a grid.</summary>
    public bool Ground;
    public MagnetState Magnet;
    /// <summary>The head is locked in an anchor's socket.</summary>
    public bool Seated;
    /// <summary>It let go because of too much pull.</summary>
    public bool Overloaded;
    public bool Broken;
}

/// <summary>
/// What is heard when: the rules between the simulation and the sounds. One for each winch, one step for each tick of the solver. It only reads.
/// This is tools/sound/rules.py line by line: there it is tried out and checked, and tests/sound.sh compares the two step by step. Change both.
/// </summary>
/// <param name="seed">Another one for each winch: each is tuned a little higher or lower, so that several never lock into one phase.</param>
internal sealed class SoundRules(int seed, Func<double> random)
{
    public static readonly string[] Names = ["motor_out_loop", "motor_in_loop", "motor_load_loop", "cable_run_loop", "brake_slip_loop", "cable_strain_loop", "cable_scrape_metal_loop", "cable_scrape_ground_loop", "magnet_pull_loop"];
    /// <summary>The game's own sounds of its magnetic plate; everything else is a file of the plugin.</summary>
    public const string GameReady = "game_ready", GameLock = "game_lock", GameUnlock = "game_unlock";

    /// <summary>How loud (0 to about 1.1) and how high each loop is now.</summary>
    public readonly double[] Gain = new double[9], Pitch = new double[9];

    private readonly double _tune = 1 + .024 * (seed * .6180339887 % 1 - .5);
    private Now? _was;
    private double _t;
    private bool _run, _strain, _rub, _slip, _told;
    private double _quiet = 9, _v0, _pull, _tension, _base, _last, _stir, _nextCreak, _creakAt, _nextWire, _wired = .85, _readyFor, _away = 9, _rubFor, _slipFor, _brakeFor = 9;
    private bool? _braked;

    private static double Step(double x, double a, double b) { x = Math.Min(1, Math.Max(0, (x - a) / (b - a))); return x * x * (3 - 2 * x); }

    private void To(Loop loop, double gain, double pitch, double dt, double tau = .10)
    {
        int i = (int)loop;
        double k = 1 - Math.Exp(-dt / tau), g = Gain[i];
        Gain[i] = gain == 0 && g < 1e-3 ? 0 : g + (gain - g) * k;
        if (gain > 0) Pitch[i] = g < .02 ? pitch : Pitch[i] + (pitch - Pitch[i]) * k;      // starts at the right pitch, then glides
    }

    /// <summary>Tells the single sounds of this tick, with their level. The loops are in <see cref="Gain"/> and <see cref="Pitch"/>.</summary>
    public void Tick(in Now n, double dt, Action<string, double> says)
    {
        _t += dt;
        var was = _was ?? n;
        if (_was == null) (_tension, _base, _last, _pull) = (n.Tension, n.Tension, n.Tension, n.Pull);      // a world is loaded with a load on the hook: nothing happened there

        // ---- motor: pitch from the cable's speed, body from the load
        double v = Math.Min(1.2, Math.Abs(n.Rate));
        _pull += (n.Pull - _pull) * (1 - Math.Exp(-dt / .15));
        double load = Step(_pull, .30, .95);
        bool moves = n.Runs && !n.Stalled && v > (_run ? .01 : .03);
        if (moves && !_run && _quiet > .3) says("motor_start", .75 + .25 * load);
        if (n.Stalled && !was.Stalled) says("motor_stall", 1);      // the state itself: a motor may have crept to a halt long before it gives up
        else if (_run && !moves && !n.Runs && _v0 > .12) says("motor_stop", .45 + .55 * Math.Min(1, _v0));
        _run = moves;
        _quiet = moves ? 0 : _quiet + dt;
        if (moves) _v0 += (v - _v0) * (1 - Math.Exp(-dt / .25)); else _v0 = 0;
        double pitch = (.55 + .45 * v) * (1 - .04 * load) * _tune, body = moves ? .30 + .70 * Math.Pow(v, .7) : 0;
        To(Loop.MotorOut, n.Rate > 0 ? body * (1 - .3 * load) : 0, pitch, dt, .15);
        To(Loop.MotorIn, n.Rate <= 0 ? body * (1 - .3 * load) : 0, pitch, dt, .15);
        To(Loop.MotorLoad, moves ? load * (.55 + .45 * v) : 0, pitch, dt, .18);
        To(Loop.CableRun, v > .03 && n.Magnet != MagnetState.Docked && !n.Broken ? v : 0, .6 + .4 * v, dt);

        // ---- brake: only a change that lasts, and only real slipping
        _brakeFor = n.Brake == was.Brake ? _brakeFor + dt : 0;
        if (_braked == null) _braked = n.Brake;
        else if (n.Brake != _braked && _brakeFor >= .05) { _braked = n.Brake; says(n.Brake ? "brake_on" : "brake_off", 1); }
        _slipFor = n.Slips > (_slip ? .01 : .02) ? _slipFor + dt : 0;
        _slip = _slipFor >= .05;
        To(Loop.BrakeSlip, _slip ? .5 + .5 * Math.Min(1, n.Slips / .5) : 0, .82 + .26 * Math.Min(1, n.Slips), dt, .06);

        // ---- strain. A rope that carries a steady load is silent; what works in it is a pull that changes. Near its strength it is never silent.
        _tension += (n.Tension - _tension) * (1 - Math.Exp(-dt / .12));
        double r = _tension;
        _stir = Math.Max(_stir * Math.Exp(-dt / 2.5), Math.Min(1, Math.Abs(r - _last) / dt / .15));
        _last = r;
        _strain = !n.Broken && r > (_strain ? .50 : .58);
        To(Loop.CableStrain, _strain ? Step(r, .45, 1) * Math.Max(Math.Max(_stir, Step(r, .78, .95)), .12) : 0, .92 + .14 * r, dt, .25);
        _base += (Math.Min(r, _base) - _base) * (1 - Math.Exp(-dt / .4));
        if (!n.Broken && r > .12 && r - _base > _nextCreak + .05 && _t > _creakAt)
        {
            _base = r;
            _nextCreak = .05 * random();
            _creakAt = _t + .5 + 1.1 * random();
            says("cable_creak", .45 + .55 * Math.Min(1, r / .6));
        }
        if (n.Broken || r < .80) _wired = .85;
        else if (r > _wired && _t > _nextWire)
        {
            _wired = r + .02;
            _nextWire = _t + .18 + .5 * random();
            says("cable_wire", .6 + .4 * Step(r, .85, 1));
        }

        // ---- scraping: a contact that carries something and really slides, for a tenth of a second
        double less = _rub ? .5 : 1;
        _rubFor = n.Rubs > 4e-4 * less && n.Slides > .05 * less ? _rubFor + dt : 0;
        _rub = _rubFor >= (_rub ? 0 : .1) && _rubFor > 0;
        double scrape = _rub ? Math.Min(1, Math.Pow(n.Rubs / .02, .35)) * Math.Min(1.1, Math.Sqrt(n.Slides)) : 0, high = .75 + .35 * Math.Min(1.5, n.Slides);
        To(Loop.ScrapeMetal, n.Ground ? 0 : scrape, high, dt, .07);
        To(Loop.ScrapeGround, n.Ground ? scrape : 0, high, dt, .07);

        // ---- magnetic head: the states themselves
        double pulls = n.Broken ? 0 : n.Magnet switch { MagnetState.Seeking => .35, MagnetState.Attracting => 1, MagnetState.Ready => .8, MagnetState.Locked => .10, _ => 0 };
        To(Loop.MagnetPull, pulls, n.Magnet == MagnetState.Attracting ? 1.02 : 1, dt, .12);
        // "ready": the game's magnetic plate says it once. Only a head that really waits for the player: 0.1 s, and not again for one that trembles on the surface or has just let go
        bool ready = n.Magnet == MagnetState.Ready;
        _readyFor = ready ? _readyFor + dt : 0;
        _away = ready ? 0 : _away + dt;
        if (n.Magnet == MagnetState.Locked) (_told, _away) = (true, 0);
        else if (_away > .5) _told = false;
        if (_readyFor >= .1 && !_told) { _told = true; says(GameReady, 1); }
        if (n.Magnet != was.Magnet && !n.Broken && !was.Broken)      // a winch that was welded up has its new head in the housing: nothing moved there
        {
            if (was.Magnet == MagnetState.Docked) says("head_undock", 1);
            if (n.Magnet == MagnetState.Docked) says("head_dock", 1);
            else if (n.Magnet == MagnetState.Locked) { says(n.Seated ? "anchor_seat" : "magnet_lock", 1); says(GameLock, 1); }
            else if (was.Magnet == MagnetState.Locked)
            {
                if (n.Overloaded) says("magnet_overload", 1);
                else { says("magnet_release", 1); says(GameUnlock, 1); }
            }
            else if (was.Magnet is MagnetState.Docked or MagnetState.Unlocked && n.Magnet is MagnetState.Seeking or MagnetState.Attracting or MagnetState.Ready) says("magnet_on", 1);
        }
        if (n.Broken && !was.Broken) { says("cable_snap", 1); says("cable_recoil", 1); }
        _was = n;
    }

    public enum Voice { None, Motor, All }

    /// <summary>Several winches: the four that are loudest at the listener have all their sounds, four more only the motor, the rest none. And they share: six at once are 4 dB above one, not 8. Returns that share.</summary>
    public static double Voices(ReadOnlySpan<double> weights, Span<Voice> who, int full = 4, int some = 4)
    {
        double total = 0;
        for (int i = 0; i < weights.Length; i++)
        {
            total += weights[i];
            int before = 0;
            for (int j = 0; j < weights.Length; j++) if (weights[j] > weights[i] || weights[j] == weights[i] && j < i) before++;
            who[i] = weights[i] <= 0 ? Voice.None : before < full ? Voice.All : before < full + some ? Voice.Motor : Voice.None;
        }
        return total > 1 ? Math.Pow(total, -.25) : 1;
    }
}
