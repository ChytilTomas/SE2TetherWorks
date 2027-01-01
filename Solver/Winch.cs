using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

internal enum WinchState { Docked, Deploying, Retracting, Holding, Stalled, BrakeOverload, NoPower, MagneticOverload, BrokenCable, NoCable, FreeSpool }
/// <summary>Locked: the head holds on to a grid. Fixed: the cable is fixed to a grid instead of ending in a head (tests). Gone: lost with the broken cable.</summary>
internal enum HeadState { Docked, Undocking, Free, Docking, Locked, Fixed, Gone }
/// <summary>What keeps a winch from winding in with all its pull. Head: the free head is caught. Cable: more than half of the pull stays on the way, the cable is trapped. Load: too heavy, or something holds it; which of the two nobody can tell from here.</summary>
internal enum JamKind { None, Head, Cable, Load }
/// <summary>
/// Unlocked: attraction is off, or rests. Seeking: it is on, nothing in reach. Attracting: pulls towards a surface. Ready: touches one properly, by whatever way it came there, and could lock.
/// Docked: the head is in its housing, whatever is set.
/// </summary>
internal enum MagnetState { Docked, Unlocked, Seeking, Attracting, Ready, Locked }

/// <summary>
/// Motor, brake and head of one winch. It decides how fast the drum should turn and how strong motor and brake are; what then happens is found by the
/// solver together with the cable (<see cref="Drum"/>). Nothing here ever holds or moves a grid.
///
/// The brake is closed whenever the motor does not run, and needs no electricity. The one exception is a drum that is let go (<see cref="LetsGo"/>).
/// Whatever stops the motor against the player's will (no electricity,
/// switched off, stalled) also forgets the command: it takes a new one to move again.
///
/// Electricity: work at the drum divided by the efficiency, plus the controls while it runs. A load that pulls cable out gives nothing back, that work
/// becomes heat in the brake. The game grants electricity a tick after it is asked for; a small store inside the winch bridges that, so that what
/// is paid and what is used are the same.
///
/// The magnet: it takes electricity while it seeks and pulls, and none to hold (as a magnet that is switched, not fed). So a loss of electricity never drops a load:
/// a locked head stays locked, and like the game's magnetic plate it can neither lock nor unlock without. Pulling and locking are two things: attraction alone never locks, and a
/// head that touches properly can be locked without it (<see cref="WinchControl"/>). What it touches and where it holds on is found
/// outside (Magnet in the game's part); here is only what it wants and may.
/// </summary>
internal sealed class Winch
{
    /// <summary>The store inside, in seconds at full power.</summary>
    private const double Store = 0.25;
    private const double StallTime = 0.5;
    /// <summary>So many ticks without electricity count as a loss.</summary>
    private const int Patience = 3;
    /// <summary>Ticks until the first electricity: a grid has to take a new consumer into its network first. Nothing moves meanwhile, the brake is closed.</summary>
    private const int FirstPatience = 30;

    public int Id { get; }
    public Drum Drum { get; }
    /// <summary>The cable outside the housing. Null while the head is docked or led by the housing.</summary>
    public Tether? Cable { get; private set; }
    public CableHead? Head { get; private set; }
    public HeadState HeadState { get; private set; }
    public WinchState State { get; private set; }
    /// <summary>Why the motor stopped by itself.</summary>
    public string? Trouble { get; private set; }
    public double Length { get; private set; }
    public bool SwitchedOn { get; private set; } = true;
    /// <summary>What is wanted of it, by whatever control.</summary>
    public WinchControl Control { get; }

    /// <summary>Closed: the drum is held by it alone.</summary>
    public bool Brake { get; private set; } = true;
    /// <summary>What it holds or what it rubs with, as a share of the most it can.</summary>
    public double BrakeLoad { get; private set; }
    /// <summary>The motor's pull as a share of the most it can.</summary>
    public double Load { get; private set; }
    /// <summary>Electricity used in this tick, W.</summary>
    public double Power { get; private set; }
    /// <summary>Electricity to ask the grid for, W. 0 while the winch does not run.</summary>
    public double Demand { get; private set; }
    /// <summary>All electricity used and all work done on the cable by the motor so far, J, and the heat in brake and motor.</summary>
    public double Electricity { get; private set; }
    public double Work { get; private set; }
    public double Heat { get; private set; }
    /// <summary>What the brake has let through under overload so far, m.</summary>
    public double Slipped { get; private set; }
    /// <summary>How fast cable comes out, m/s; negative = goes in.</summary>
    public double Rate => Drum.Rate;

    public MagnetState Magnet => HeadState switch { HeadState.Free => Ready ? MagnetState.Ready : Attracting ? MagnetState.Attracting : Pulling && !Starved ? MagnetState.Seeking : MagnetState.Unlocked, HeadState.Locked => MagnetState.Locked, HeadState.Fixed or HeadState.Gone => MagnetState.Unlocked, _ => MagnetState.Docked };
    /// <summary>
    /// What lamp, sounds and readings say of the magnet. Not the same as <see cref="Magnet"/>: with Attraction off a head that merely lies on something is no news. It can still be locked there, but
    /// nothing may look or sound as if the magnet were at work.
    /// </summary>
    public MagnetState Shown => Seen(Magnet, Control.Attraction);
    internal static MagnetState Seen(MagnetState magnet, bool attraction) => !attraction && magnet is (MagnetState.Ready or MagnetState.Attracting or MagnetState.Seeking) ? MagnetState.Unlocked : magnet;
    /// <summary>The player has it wound in.</summary>
    public bool WindsIn => _way < 0;
    /// <summary>The magnet may pull in this tick: wanted, paid for, and the head is not just being brought home.</summary>
    public bool MagnetPulls { get; private set; }
    /// <summary>The head may lock in this tick if it touches properly: told to, or by itself.</summary>
    public bool MayLock { get; private set; }
    /// <summary>It has let go, and waits until nothing is near it: whoever looks for surfaces says so (<see cref="WinchControl.Clear"/>).</summary>
    public bool Rests => Control.RestsPull || Control.RestsLock;
    /// <summary>Set by whoever looks for surfaces: there is one that it pulls at.</summary>
    public bool Attracting { get; set; }
    /// <summary>Set by the same: it touches one properly; or it touches one, and why it cannot lock there yet.</summary>
    public bool Ready { get; set; }
    public string? NotReady { get; set; }
    private bool Pulling => Control.Attraction && !Control.RestsPull && SwitchedOn;
    private bool Starved => _magnetWithout >= (_magnetGranted ? Patience : FirstPatience);
    /// <summary>What a locked head holds, N, and as a share of the most it can in that direction.</summary>
    public double MagnetLoad { get; private set; }
    public double MagnetUse { get; private set; }
    /// <summary>The load tore the head off. Until the magnet is told something new; nothing is broken by it.</summary>
    public bool MagnetOverloaded { get; private set; }
    /// <summary>There is no cable and no head: broken, or not built in yet (<see cref="State"/> says which). Stays until <see cref="FitCable"/>: nothing moves, holds or locks, whatever is asked.</summary>
    public bool Broken { get; private set; }
    /// <summary>What broke it, for the panel.</summary>
    public string? Failure { get; private set; }
    /// <summary>Why the head let go, or why it does not do what it was told.</summary>
    public string? MagnetTrouble { get; private set; }
    /// <summary>All the electricity to ask for: motor, controls and magnet, W.</summary>
    public double Asks => Demand + _magnetDemand;
    /// <summary>Set before each tick: something stands where the head would leave its guide, or between it and the guide it should go into.</summary>
    public bool Blocked { get; set; }
    /// <summary>Set before each tick by <see cref="Places"/>: why the head may not leave its housing now. Null: it may.</summary>
    public string? NoPlace { get; set; }

    /// <summary>
    /// The head is on its last metres home, on a cable that is taut. Its own winch is a solid thing for head and cable like any other, or let out upwards the head would fall back into it; but a ball that is
    /// drawn against the rim of its winch by a cable that ends in its middle is stuck there. So on this way, and only on it, both pass their own winch: one of them alone would hook the cable round the
    /// block. It stays so until the head is in, or that much is let out again that it is clear of the block. Nothing but the head hangs on the cable then.
    /// </summary>
    public bool ComingHome { get; private set; }
    /// <summary>From the outlet over the rim of the block and down to its foot, and the head, m.</summary>
    private const double Home = 4;
    /// <summary>The way over the rim is at most this much longer than the straight one.</summary>
    private const double Detour = 1.4;

    /// <summary>
    /// Why it cannot wind in, since it stopped for that. A caught head and a trapped cable are not pulled at again before something has changed: cable was let out, the pull is gone, or the head is
    /// somewhere else as seen from here. Else a held button would pull with everything, again and again. Letting out is always possible, past the player's own limit too (<see cref="Longest"/>).
    /// </summary>
    public JamKind Jam { get; private set; }
    /// <summary>What of the pull at the drum does not reach the other end, N: held by edges and surfaces on the way. Without what the cable itself may weigh.</summary>
    public double Held { get; private set; }
    /// <summary>How far the cable turns off the way out where it leaves the winch, degrees. For the readings: rollers there, in Phase 7, are built for some angle.</summary>
    public double OutletDeg { get; private set; }
    private double _jamLength, _jamPull, _relief;
    private Vector3D _jamWay;
    private double _heldSum, _pullSum;          // over the time it has been stuck
    private double _tried, _triedFrom, _asks, _hard;    // the same over a longer time: a cable that creeps or trembles is never still
    private const double Trying = 2, Gets = .02;
    /// <summary>So much cable, m, can be let out after a jam whatever the player's limit says.</summary>
    private const double Relief = 2;

    /// <summary>The drum is let go in this tick.</summary>
    public bool RunsFree { get; private set; }
    /// <summary>Since it was let go the motor has not taken hold of it again: it turns alone.</summary>
    private bool _loose;
    /// <summary>A drum that is let go is braked by all there is once it runs so much faster than it may, m/s.</summary>
    private const double Above = 1;

    private double _magnetDemand, _magnetPaid;
    private int _magnetWithout, _magnetOver;
    private bool _magnetGranted;
    private int _lockTried;         // ticks that a Lock has been waiting
    private int _asked;             // the last Ask
    private double _away;          // from the outlet to the middle of the head, m
    private int _way;               // the command that counts in this tick: +1 out, -1 in
    private double _min, _max;      // the limits in the last tick
    private bool _moved;            // a limit was moved while the drum turns: it may be too near to stop evenly
    private bool _granted;          // there has been electricity since the motor was started
    private bool _running;
    private HeadState _headBefore;
    private int _without;
    private bool _available, _stalled;
    private double _charge, _slow, _rateBefore;

    private Winch(int id, WinchSettings s, WinchControl? control) { Id = id; Drum = new Drum(s.DrumMassKg); Control = control ?? new(); }

    /// <summary>With its head in the housing.</summary>
    public static Winch Docked(int id, WinchSettings s, WinchControl? control = null) => new(id, s, control) { HeadState = HeadState.Docked, State = WinchState.Docked };
    /// <summary>With the end of the cable fixed to something.</summary>
    public static Winch Fixed(int id, WinchSettings s, double length, WinchControl? control = null)
    {
        var w = new Winch(id, s, control) { HeadState = HeadState.Fixed, State = WinchState.Holding, Length = length };
        w.Cable = new Tether(id, length) { Drum = w.Drum };
        return w;
    }

    /// <summary>One whose cable broke earlier, or whose block is not finished: it stays so, whatever has been done to the plugin's list of winches since.</summary>
    public static Winch WithoutCable(int id, WinchSettings s, WinchControl? control = null, bool unfinished = false)
    {
        var w = new Winch(id, s, control);
        if (unfinished) w.Lose("the winch is not finished", WinchState.NoCable); else w.Lose("it broke earlier");
        return w;
    }

    /// <summary>What there is to save of cable and head, or null: docked, in its guide, or broken.</summary>
    public SavedCable? Save(SavedCable.Frame f)
    {
        if (HeadState is not (HeadState.Free or HeadState.Locked) || Head is not { } head || Cable is not { Chain: { } chain }) return null;
        var saved = new SavedCable
        {
            Length = SavedCable.Round(Length, 1e9), Rate = SavedCable.Round(Drum.Rate), Locked = HeadState == HeadState.Locked, Rests = Rests, ComingHome = ComingHome,
            Head = f.At(head.X), HeadSpeed = f.Moves(head.V), Facing = f.Way(head.Facing),
        };
        chain.Save(saved, f);
        return saved;
    }

    /// <summary>
    /// With its cable outside, as it was saved. No command is carried on: a drum that was turning is stopped by its brake, as when the electricity fails. A head that held something is locked;
    /// the caller says at once what it holds (Magnet), or lets it go.
    /// </summary>
    public static Winch Restored(int id, TetherSettings all, SavedCable from, SavedCable.Frame f, Vector3D outlet, WinchControl? control = null)
    {
        var w = new Winch(id, all.Winch, control) { HeadState = from.Locked ? HeadState.Locked : HeadState.Free, State = WinchState.Holding, Length = from.Length, ComingHome = from.ComingHome };
        w.Head = new CableHead(all.Winch.HeadMassKg, f.At(from.Head), f.Moves(from.HeadSpeed)) { Facing = f.Way(from.Facing) };
        w.Drum.Rate = from.Rate;
        w.Cable = new Tether(id, from.Length) { Drum = w.Drum, Chain = Chain.Restored(from, f, outlet, all) };
        if (from.Rests) w.Control.Rest();
        return w;
    }

    private void Lose(string why, WinchState state = WinchState.BrokenCable)
    {
        (Cable, Head, HeadState, State, Broken, Failure) = (null, null, HeadState.Gone, state, true, why);
        (Length, Drum.Rate, Drum.Force, Drum.Burnt, Drum.Dragged) = (0, 0, 0, 0, false);
        (Load, BrakeLoad, Power, Demand, MagnetLoad, MagnetUse, _magnetDemand, _magnetPaid) = (0, 0, 0, 0, 0, 0, 0, 0);
        (Trouble, MagnetTrouble, MagnetOverloaded, MagnetPulls, Attracting, Seated, ToAnchor, Brake) = (null, null, false, false, false, false, false, true);
        (_running, _granted, _stalled, _charge, _slow, _without, _magnetOver, RunsFree, _loose) = (false, false, false, 0, 0, 0, 0, false, false);
        (Jam, Held, _relief, _tried) = (JamKind.None, 0, 0, 0);
        Control.Disabled = true;
    }

    /// <summary>
    /// The cable broke in the tick that was just solved, of its pull or because something went through it. The winch is left without cable and head and takes no command; returned is what flies about. Within
    /// that tick the cable still pulled with its strength, so both ends have got their last impulse already.
    /// </summary>
    public Stump Break(double h, TetherSettings all)
    {
        var (cable, head, state, id) = (Cable!, Head, HeadState, Id);
        double strength = (cable.Own ?? all).MaxTensionN;
        var left = new Stump(cable, h, all, part =>
        {
            return new Winch(id, all.Winch, null) { Cable = part, Head = head, HeadState = state, State = WinchState.BrokenCable, Length = part.RestLength };      // as it was: locked it stays, free it takes hold of nothing
        });
        Lose(cable.Struck is { } struck ? $"cut by {struck.By}" : FormattableString.Invariant($"more pull than the {strength / 1000:0} kN it carries"));
        return left;
    }

    /// <summary>A new cable with a new head, in the housing. No old command is carried on; what is set on the winch stays.</summary>
    public void FitCable()
    {
        if (!Broken) return;
        (Broken, Failure, HeadState, State, Length) = (false, null, HeadState.Docked, WinchState.Docked, 0);
        Control.Disabled = false;
    }

    /// <summary>For a control that says again and again what is held down: +1 out, -1 in, 0 nothing. After trouble it takes a release, or the other direction, to count again.</summary>
    public void Ask(int way)
    {
        if (way == _asked) return;
        _asked = way;
        if (way == 0) Control.LetGo(this); else Control.Hold(this, way);
    }

    public void Switch(bool on) { if (SwitchedOn == on) return; SwitchedOn = on; if (!on) Control.UseUp(); }

    /// <summary>The head holds on to a grid from now on. Its cable and its mass are still there; the caller puts them on that grid.</summary>
    public void Lock()
    {
        if (HeadState == HeadState.Free) (HeadState, Attracting, ToAnchor, Ready, MagnetTrouble, MagnetOverloaded) = (HeadState.Locked, false, false, false, null, false);
        _magnetOver = 0;
        if (Control.Wish == WinchWish.Lock) Control.Wish = WinchWish.None;
        Control.Clear();
    }
    /// <summary>It lets go, by command or because what it held is gone; then it takes hold of nothing by itself before it was clear of everything.</summary>
    public void LetGo(string? why = null)
    {
        if (HeadState != HeadState.Locked) return;
        (HeadState, MagnetLoad, MagnetUse, MagnetTrouble, Seated) = (HeadState.Free, 0, 0, why, false);
        Control.Rest();
    }

    /// <summary>The locked head sits in an anchor: its rim holds against a pull along the plate.</summary>
    public bool Seated { get; private set; }
    /// <summary>The magnet leads the head to an anchor.</summary>
    public bool ToAnchor { get; internal set; }

    /// <summary>After the solver: what the locked head pulls with at the surface it holds, N, and the way out of that surface. Too much tears it off, and it does not take hold again by itself.</summary>
    /// <param name="grip">What it holds on to: a plain surface, or an anchor. An anchor of a smaller class never holds more than that class does, however strong the head is.</param>
    public void Holds(Vector3D pull, Vector3D away, WinchSettings s, AnchorGrip grip)
    {
        if (HeadState != HeadState.Locked) return;
        Seated = grip.Seats;
        double hold = Math.Min(s.MagnetHoldN, grip.MostN), off = Vector3D.Dot(pull, away), along = Math.Sqrt(Math.Max(0, pull.LengthSquared() - off * off)) / (Seated ? s.AnchorSideShare : s.MagnetSideShare);
        off = Math.Max(0, off);
        MagnetLoad = pull.Length();
        MagnetUse = Math.Sqrt(off * off + along * along) / hold;
        _magnetOver = MagnetUse > 1 ? _magnetOver + 1 : 0;
        if (_magnetOver == 0 || MagnetUse < Tether.Clearly && _magnetOver < Tether.Lasts) return;       // like the cable: clearly too much at once, a little only if it lasts
        LetGo(FormattableString.Invariant($"more pull than it can hold ({MagnetUse:P0})"));
        MagnetOverloaded = true;
    }

    /// <summary>A Lock that comes while the head is just touching down waits so many ticks for it. Never longer: what is not there then was not meant.</summary>
    private const int LockTries = 30;
    private const string Unpaid = "no electricity", CannotUnlock = "no electricity to unlock", InHousing = "cannot lock, the head is in the housing";

    /// <summary>What the magnet may do in this tick, and the commands for once. Returns what is left of the electricity for the motor.</summary>
    private double MagnetBefore(WinchSettings s, double paid, bool available)
    {
        bool works = SwitchedOn && available;
        if (HeadState == HeadState.Docked) Control.Clear();
        if (HeadState == HeadState.Docked != (MagnetTrouble == InHousing) || Control.Changed || Control.Wish != WinchWish.None && _lockTried == 0) (MagnetTrouble, MagnetOverloaded) = (null, false);       // over, or something new was said
        Control.Changed = false;
        _magnetPaid = Math.Min(paid, _magnetDemand);
        bool powered = SwitchedOn && _magnetDemand > 0 && _magnetPaid > 0.5 * _magnetDemand;
        if (powered) (_magnetWithout, _magnetGranted) = (0, true);
        else if (_magnetDemand > 0) { if (!Starved) _magnetWithout++; }
        else (_magnetWithout, _magnetGranted) = (0, false);
        if (HeadState == HeadState.Free && Starved) MagnetTrouble = Unpaid;
        else if (MagnetTrouble == Unpaid || MagnetTrouble == CannotUnlock && works) MagnetTrouble = null;

        var wish = Control.Wish;
        if (wish == WinchWish.SwitchLock) wish = HeadState == HeadState.Locked ? WinchWish.Unlock : WinchWish.Lock;
        Control.Wish = WinchWish.None;
        if (wish == WinchWish.Unlock && HeadState == HeadState.Locked) { if (works) LetGo(); else MagnetTrouble = CannotUnlock; }        // like the magnetic plate
        if (wish == WinchWish.Reset) ResetCable();
        if (wish == WinchWish.Lock && HeadState != HeadState.Locked)
        {
            if (HeadState != HeadState.Free) MagnetTrouble = InHousing;
            else if (!works) MagnetTrouble = "no electricity to lock";
            else if (_lockTried++ >= LockTries) MagnetTrouble = $"cannot lock, {NotReady ?? "the head touches nothing it could hold"}";
            else { Control.Wish = WinchWish.Lock; Control.Clear(); }        // who wants it to hold does not want it to stay away
        }
        if (Control.Wish == WinchWish.None) _lockTried = 0;

        bool comes = _way < 0 && Length < 3 * s.GuideM;
        MagnetPulls = HeadState == HeadState.Free && Pulling && powered && !comes;
        MayLock = HeadState == HeadState.Free && works && !comes && (Control.Wish == WinchWish.Lock || Control.AutoLock && !Control.RestsLock);
        if (!MagnetPulls) (Attracting, ToAnchor) = (false, false);
        return paid - _magnetPaid;
    }

    /// <summary>
    /// An emergency, for a cable that nothing else gets back: everything outside is taken away and the winch is as one whose head is docked, at rest, with its brake closed. It pushes nothing and moves
    /// nothing; what the cable lay on or was wound around is only rid of it. Never while the head holds on to something, which would be a way to let go of any load; and never for a broken
    /// cable, which is the welder's: that winch takes no command at all. What is set stays, and nothing starts again by itself: neither the motor nor, docked, the magnet.
    /// </summary>
    private void ResetCable()
    {
        if (HeadState is HeadState.Locked or HeadState.Fixed) { MagnetTrouble = "the cable cannot be reset while the head is locked: unlock it first"; return; }
        Control.Stop();
        Control.Clear();
        if (HeadState == HeadState.Docked) return;
        Resets++;
        (Cable, Head, HeadState, State, Length) = (null, null, HeadState.Docked, WinchState.Docked, 0);
        (Drum.Rate, Drum.Force, Drum.Burnt, Drum.Stretch, Drum.Dragged) = (0, 0, 0, 0, false);
        (Trouble, Attracting, Ready, NotReady, ComingHome, Brake) = (null, false, false, null, false, true);
        (_running, _granted, _stalled, _moved, _slow, _without, _rateBefore, RunsFree, _loose) = (false, false, false, false, 0, 0, 0, false, false);
        (Jam, Held, _relief, _tried, _away, Demand, _magnetDemand) = (JamKind.None, 0, 0, 0, 0, 0, 0);
    }
    /// <summary>How often that was done.</summary>
    public int Resets { get; private set; }

    private void Stop(string why) { Control.UseUp(); _running = false; Trouble = why; }

    /// <summary>
    /// Is there somebody who wants the drum let go, and against which drag, N? Null: nobody, or it cannot be now. Whoever else is to draw cable off by hand, an engineer with the head for one, is asked here and
    /// nowhere else: the way out, the braking before the end and every limit are then the same. Not while the head is in the housing: there it stays. Not from the longest length on either: there the brake
    /// is closed and has its full force, as ever, and what is too much for it, for the magnet or for the cable is so as ever.
    /// </summary>
    private double? LetsGo(WinchSettings s, double longest) => !SwitchedOn || Cable == null || Length >= longest - 1e-6 ? null : Control.FreeSpool ? s.FreeDragN : null;

    /// <summary>
    /// Before the cables are solved: how fast the drum should turn in this tick, and how strong motor and brake are.
    /// "paid": the electricity the grid has given since the last tick, W. "available": whether there is any to be had, for the display.
    /// </summary>
    /// <param name="headPull">What the head's weight pulls along the guide, N.</param>
    public void Before(double h, TetherSettings all, double paid, bool available, double headPull = 0)
    {
        if (Broken) { _available = available; return; }
        var s = all.Winch;
        paid = double.IsFinite(paid) ? Math.Max(0, paid) : 0;
        paid = MagnetBefore(s, paid, available);
        _charge += paid * h;
        if (!Control.UsedUp) Trouble = null;
        if (!SwitchedOn) Control.UseUp();
        _way = Control.Way;
        if (_way < 0 && Jam is JamKind.Head or JamKind.Cable) { Stop(Says(Jam)); _stalled = true; _way = 0; }
        double least = Least(all), longest = Longest(all);
        _moved = Drum.Rate != 0 && (_moved || least != _min && (HeadState == _headBefore || HeadState == HeadState.Locked) || longest != _max);
        (_min, _max, _headBefore) = (least, longest, HeadState);
        if (NoPlace is { } full && _way > 0 && HeadState == HeadState.Docked) { Stop(full); _stalled = true; _way = 0; }
        if (Blocked && _way > 0 && HeadState is HeadState.Docked or HeadState.Undocking) { Stop("the way out is blocked"); _stalled = true; _way = 0; }       // no command is left that could "arrive" and take the reason with it
        if (Blocked && ComingHome && _way < 0 && HeadState == HeadState.Free && Length <= s.GuideM) {        // before that its own winch is in the way too
            Stop("something is between the head and its housing"); _stalled = true; _way = 0; }
        bool wanted = Wanted(all);
        if (_way != 0 && !wanted && Drum.Rate == 0) Control.Arrived();
        // Electricity: none for some ticks after having asked for it is a loss. A command alone does not open the brake.
        if (paid > 0) { _without = 0; _granted = true; }
        else if (Demand > 0 && ++_without >= (_granted ? Patience : FirstPatience))
        {   // a switch that has never yet let the drum go waits for its electricity: so does one that was saved with the world
            if (!Control.FreeSpool || RunsFree) Stop("no electricity");
            _granted = false; _without = 0; wanted = false;
        }
        bool powered = _granted && SwitchedOn;
        _running = wanted && powered;
        if (RunsFree && !powered) Control.FreeSpool = false;
        var drag = LetsGo(s, longest);
        RunsFree = drag != null && powered && Drum.Rate >= 0;       // a drum that winds in comes to rest first
        _loose = RunsFree || _loose && (_running ? Drum.Rate > s.SpeedOut : Drum.Rate > 0);
        Drum.Mass = s.DrumMassKg * (_loose ? Drum.Bare : 1);
        if (HeadState != HeadState.Free || Length > Home + s.GuideM) ComingHome = false;
        else if (_running && _way < 0 && Length < Home && Length < Detour * _away + s.GuideM) ComingHome = true;
        if (_running && _way < 0) _relief = 0;       // what was let out to free it comes in again, and from then on the player's limit counts

        double before = Drum.Rate, power = powered ? Math.Min(s.PowerW, _charge / (4 * h)) * s.Efficiency : 0;      // at the cable, W
        double goal = !_running ? 0 : _way > 0 ? Math.Min(s.SpeedOut, Control.Pace) : -Math.Min(s.SpeedIn, Control.Pace);
        // The motor brings the drum to rest as evenly as it starts it. Without it the brake does.
        double change = (_running || powered && before != 0 && !_loose ? s.Acceleration : Math.Min(s.BrakeDeceleration, s.BrakeHoldN / Drum.Mass)) * h;
        if (goal > before && goal > 0) change = Math.Min(change, Math.Min(s.PullN, power / Math.Max(before, 0.05)) / Drum.Mass * h);
        double rate = before + Math.Clamp(goal - before, -change, change);
        double Most(double room) => Math.Min(Math.Sqrt(2 * s.Acceleration * room), room / h);
        if (RunsFree) rate = 0;       // nothing is asked of it: how fast it runs is found with the cable
        double most = Most(Math.Max(0, rate > 0 ? longest - Length : Length - least));
        if (_moved) most = Math.Min(Math.Max(most, Math.Abs(before) - change), Most(Math.Max(0, rate > 0 ? all.MaxLengthM - Length : Length - (HeadState == HeadState.Locked ? 0.8 * s.GuideM : End(all)))));      // as evenly as ever, past the new limit if need be, never past the end of the drum
        rate = Math.Clamp(rate, -most, most);

        Drum.Wanted = rate;
        Drum.MostWinding = powered ? s.PullN : 0;
        Drum.MostPower = power;
        Drum.Clutch = 1.05 * s.PullN;
        Drum.MostHolding = s.BrakeHoldN;
        (Drum.Free, Drum.Drag, Drum.Fastest, Drum.Grip) = (RunsFree, Math.Min(drag ?? 0, s.BrakeHoldN), Most(Math.Max(0, longest - Length)), s.BrakeHoldN / Above);       // so it comes to the longest length as evenly as the motor brings it there
        Length += rate * h;
        Drum.Left = Math.Max(0, all.MaxLengthM - Length);
        Brake = !RunsFree && !_running && (_loose || !(powered && before != 0));
        _available = available;
        if (Cable is { } c) { c.RestLength = Length; c.LengthRate = rate; }
        else
        {   // no cable outside: the head in its guide is moved by the drum, and there is nothing that could be too strong for it
            Drum.Force = (HeadState == HeadState.Docked && rate == 0 ? 0 : headPull) - Drum.Mass * (rate - before) / h;
            Drum.Burnt = Drum.Mass / 2 * (rate - before) * (rate - before);
            Drum.Rate = rate; Drum.Dragged = false; Drum.Stretch = 0;
        }
    }

    /// <summary>The head enters or leaves the guide, once the cables are solved. Returns the impulse on the winch, N·s: the momentum the head brings or takes.</summary>
    /// <param name="at">Where the cable leaves the housing, how fast that point moves, and the way out.</param>
    public Vector3D After(double h, TetherSettings all, Vector3D at, Vector3D velocity, Vector3D outwards)
    {
        if (Broken) return Vector3D.Zero;
        var s = all.Winch;
        if (Cable is { } cable) Length = cable.RestLength;
        Watch(all);
        _away = Head is { } ball ? (ball.X - at).Length() : 0;
        OutletDeg = Cable is { Chain: { } left } && (left.X[1] - left.X[0]) is var first && first.Length() > 1e-6 ? Math.Acos(Math.Clamp(Vector3D.Dot(first, outwards) / first.Length(), -1, 1)) * 180 / Math.PI : 0;
        double rate = Drum.Rate, force = Drum.Force, work = -force * rate * (1 + Drum.Stretch);      // what the motor does, W; negative = the cable drives the drum
        double used = work > 0 ? work / s.Efficiency : 0;
        Work += Math.Max(0, work) * h;
        Heat += (work > 0 ? used - work : -work) * h + Drum.Burnt;
        bool on = _running || !Brake;
        Power = used + (on ? s.ControlPowerW : 0);
        _charge = Math.Max(0, _charge - Power * h);
        Power += _magnetPaid;
        Electricity += Power * h;
        Load = on && !RunsFree ? Math.Max(0, force) / s.PullN : 0;
        BrakeLoad = Brake || RunsFree ? Math.Abs(force) / s.BrakeHoldN : 0;
        bool slips = Drum.Dragged && rate > 1e-4 && !RunsFree;
        if (slips) Slipped += rate * h;

        // what will be needed, and the store filled again; asked for as long as there is a command or the drum still turns under the motor
        double need = RunsFree || LetsGo(s, Longest(all)) != null && !Wanted(all) ? s.ControlPowerW : Wanted(all) || !Brake && rate != 0 ? Math.Min(s.PowerW, used + Math.Max(0, Store * s.PowerW - _charge) / Store) + s.ControlPowerW : 0;
        if (need == 0 || Math.Abs(need - Demand) > 0.02 * Demand) Demand = need;       // the grid shares out anew after every change: not for a trifle, the store evens it out
        if (Demand == 0) { _granted = false; _without = 0; }

        // Stalled: it should wind in and does not get anywhere. A drum that still turns out and slows down does: it was told to reverse.
        bool stuck = _running && _way < 0 && Wanted(all) && rate > _rateBefore - 0.1 * s.Acceleration * h && -rate < 0.01 * Math.Min(s.SpeedIn, Control.Pace);
        (_slow, _heldSum, _pullSum) = stuck ? (_slow + h, _heldSum + Held, _pullSum + force) : (0, 0, 0);
        _rateBefore = rate;
        bool creeps = Creeps(h, s, force);
        if (_slow > StallTime || creeps)
        {
            bool hard = force > 0.9 * s.PullN;
            if (hard) Caught(force, _pullSum > 0 ? _heldSum / _pullSum : Held / force);
            Stop(hard ? Says(Jam) : "too little electricity"); _stalled = true; _slow = 0; Demand = 0; _granted = false;
        }
        if (!Control.UsedUp) _stalled = false;

        var kick = Vector3D.Zero;
        if (HeadState == HeadState.Free && Cable is { } c && Head is { } head)
        {
            if (!Blocked && Length <= s.GuideM && rate <= 0 && (head.X - at).Length() < 1.25 * s.GuideM)
            {   // the guide takes it: its motion against the winch goes into the winch
                kick = (head.V - velocity) * head.Mass;
                for (int i = 1; c.Chain is { } chain && i < chain.Pieces; i++) kick += (chain.V[i] - velocity) * chain.Mass(i);
                (Cable, Head, HeadState) = (null, null, HeadState.Docking);
            }
        }
        else if (HeadState is not (HeadState.Fixed or HeadState.Locked))
        {
            if (Length <= 1e-6) (HeadState, Length, Drum.Rate) = (HeadState.Docked, 0, Math.Max(0, Drum.Rate));
            else if (Length >= s.GuideM)
            {   // out of the guide, as fast as the cable comes out
                Head = new CableHead(s.HeadMassKg, at + outwards * Length, velocity + outwards * rate) { Facing = outwards };      // as it stood in the guide
                Cable = new Tether(Id, Length) { Drum = Drum };
                HeadState = HeadState.Free;
                kick = outwards * (-rate * s.HeadMassKg);
            }
            else if (rate != 0) HeadState = rate > 0 ? HeadState.Undocking : HeadState.Docking;
        }
        _magnetDemand = HeadState == HeadState.Free && Pulling ? s.MagnetPowerW : 0;
        State = slips && Brake ? WinchState.BrakeOverload
            : _stalled ? WinchState.Stalled
            : HeadState == HeadState.Docked && !_running ? WinchState.Docked
            : _running && _way > 0 ? WinchState.Deploying
            : _running ? WinchState.Retracting
            : RunsFree ? WinchState.FreeSpool
            : MagnetOverloaded ? WinchState.MagneticOverload
            : !_available || Trouble != null ? WinchState.NoPower
            : WinchState.Holding;
        return kick;
    }
    /// <summary>What stays on the way, and whether a jam is over.</summary>
    private void Watch(TetherSettings all)
    {
        Held = 0;
        if (Cable is not { } c || c.State == TetherState.Released) { (Jam, _relief) = (JamKind.None, 0); return; }
        Held = Math.Max(0, c.TensionA - c.TensionB - all.MassPerMetreKg * Length * Math.Max(c.GravityA.Length(), c.GravityB.Length()));
        if (Jam == JamKind.None) return;
        if (Math.Abs(Length - _jamLength) > .5 || c.TensionA < .5 * _jamPull || Vector3D.Dot(Direction(c), _jamWay) < Turned) Jam = JamKind.None;
    }
    private static readonly double Turned = Math.Cos(5 * Math.PI / 180);
    private static Vector3D Direction(Tether c) { var way = c.PointB - c.PointA; double far = way.Length(); return far > 1e-6 ? way / far : default; }

    /// <summary>It pulled with all it has and got nowhere. "share": how much of the pull did not reach the other end.</summary>
    private void Caught(double force, double share)
    {
        Jam = Cable == null ? JamKind.Load : share >= .5 ? JamKind.Cable : HeadState == HeadState.Free ? JamKind.Head : JamKind.Load;
        (_jamLength, _jamPull, _relief) = (Length, force, Length + Relief);
        if (Cable is { } c) _jamWay = Direction(c);
    }
    private static string Says(JamKind jam) => jam switch { JamKind.Head => "the head is caught, let some cable out", JamKind.Cable => "the cable is trapped, let some cable out", _ => "the load is too heavy or held" };

    /// <summary>For some seconds nearly all its pull, and next to nothing wound in: that is a stall as well, even if the drum is never quite still.</summary>
    private bool Creeps(double h, WinchSettings s, double force)
    {
        if (!_running || _way >= 0) { _tried = 0; return false; }
        if (_tried == 0) (_triedFrom, _asks, _hard) = (Length, 0, 0);
        _tried += h; _asks += Math.Min(s.SpeedIn, Control.Pace) * h; if (force > .9 * s.PullN) _hard += h;
        if (_tried < Trying) return false;
        bool stuck = _hard > .75 * _tried && _triedFrom - Length < Gets * _asks;
        _tried = 0;
        return stuck && force > .9 * s.PullN;
    }

    /// <summary>A command that counts, and there is somewhere to go.</summary>
    private bool Wanted(TetherSettings all) => _way != 0 && !Control.UsedUp && SwitchedOn && (_way > 0 ? Length < Longest(all) - 1e-6 : Length > Least(all) + 1e-6);
    /// <summary>What there is of cable to wind in, and the player's own limits inside that. Only the motor heeds the latter: cable that slips through the brake does not ask.</summary>
    private double End(TetherSettings all) => HeadState is HeadState.Fixed or HeadState.Locked ? all.MinLengthM : HeadState == HeadState.Free ? 0.8 * all.Winch.GuideM : 0;
    private double Least(TetherSettings all) => Math.Max(End(all), Control.MinLength);
    private double Longest(TetherSettings all) => Math.Min(all.MaxLengthM, Math.Max(Control.MaxLength, _relief));
}
