namespace SE2TetherWorks.Solver;

/// <summary>A command for once, waiting for the winch.</summary>
internal enum WinchWish { None, Lock, Unlock, SwitchLock, Reset }

/// <summary>
/// The one way every control reaches a winch: control panel, toolbar, the Control action, groups, keys. It only says what is wanted; how the drum gets
/// there, and whether it can, is for <see cref="Winch"/> alone.
///
/// Two kinds of command. Extend, Retract and Reverse run until a limit, Stop, or trouble. A held one runs as long as its holder holds it. The newest
/// command counts, whoever gives it; Stop ends any; letting go ends only what one holds oneself. After trouble (no electricity, stalled, switched
/// off) the command is used up: only a new one moves the winch again. Besides, <see cref="FreeSpool"/>: a switch, which the commands end.
///
/// The magnet has controls of its own, and neither of the two touches the other; as at the game's landing gear and magnetic plate. Two settings that stay as they are
/// set, each for itself: <see cref="Attraction"/> pulls and never locks, <see cref="AutoLock"/> locks what touches properly. And commands for once: Lock, Unlock, Switch Lock,
/// Reset Cable. Whether one can be done, and what happens then, is again for the winch.
/// </summary>
internal sealed class WinchControl
{
    public const double LeastVelocity = 0.1;

    private double _velocity = double.PositiveInfinity, _held = double.PositiveInfinity, _min, _max = double.PositiveInfinity;
    private object? _holder;
    private int _way, _last;

    /// <summary>For both directions, m/s, when a command runs by itself. The winch never exceeds what its kind can do.</summary>
    public double Velocity { get => _velocity; set { if (value > 0) _velocity = Math.Max(LeastVelocity, value); } }
    /// <summary>The same while a command is held: the Control action has a speed of its own, as at the game's rotors and pistons.</summary>
    public double HeldVelocity { get => _held; set { if (value > 0) _held = Math.Max(LeastVelocity, value); } }
    /// <summary>The one that counts now.</summary>
    public double Pace => Held ? HeldVelocity : Velocity;
    /// <summary>Where the motor stops by itself, m of cable outside. A new limit moves nothing.</summary>
    public double MinLength { get => _min; set { if (value >= 0) _min = Math.Min(value, _max); } }
    public double MaxLength { get => _max; set { if (value >= 0) _max = Math.Max(value, _min); } }

    /// <summary>+1 out, -1 in, 0 nothing; also while the command is used up.</summary>
    public int Way => UsedUp ? 0 : _way;
    public bool Held => _holder != null;
    public bool UsedUp { get; private set; }

    /// <summary>
    /// Nothing gets through any more, from no control: neither motor nor magnet. For a winch whose cable is broken. What was asked before is forgotten, and does
    /// not come back afterwards; what is set stays as it is set.
    /// </summary>
    public bool Disabled { get => _disabled; internal set { _disabled = value; if (value) { Stop(); Wish = WinchWish.None; } } }
    private bool _disabled;

    public void Extend() => Take(null, 1);
    public void Retract() => Take(null, -1);
    /// <summary>The other way than now, or than the last time. A winch that has never moved extends.</summary>
    public void Reverse() => Take(null, _last == 0 ? 1 : -_last);
    public void Stop() => (_holder, _way, UsedUp, _freeSpool) = (null, 0, false, false);

    /// <summary>
    /// The drum is let go: whatever pulls at the cable draws it out, and nothing winds it in. Switched on it ends any command, and every command to the motor ends it, Stop too: the newest counts. Switched off
    /// it starts nothing. Trouble ends it once the drum has run free (<see cref="Winch"/>): what hangs there must not fall by itself when the electricity is back.
    /// </summary>
    public bool FreeSpool { get => _freeSpool; set { if (_freeSpool == value || value && Disabled) return; if (value) Stop(); _freeSpool = value; } }
    private bool _freeSpool;

    /// <summary>To be called once when somebody begins to hold, not again and again: it is a new command each time.</summary>
    public void Hold(object holder, int way) => Take(holder, Math.Sign(way));
    /// <summary>Also for a holder that is gone.</summary>
    public void LetGo(object holder) { if (ReferenceEquals(_holder, holder)) Stop(); }

    /// <summary>The magnet pulls the head to surfaces near it. It never locks, and switched off it does not release what is locked.</summary>
    public bool Attraction { get => _attraction; set { if (_attraction == value) return; _attraction = value; RestsPull = false; Changed = true; } }
    /// <summary>The head locks by itself as soon as it touches properly, whether it was pulled there or not.</summary>
    public bool AutoLock { get => _autoLock; set { if (_autoLock == value) return; _autoLock = value; RestsLock = false; Changed = true; } }
    private bool _attraction, _autoLock;
    /// <summary>What the magnet goes for and holds on to: surfaces, anchors, or anchors first. It touches neither of the two, and like them it releases nothing that is locked.</summary>
    public TetherAttachmentMode Mode { get => _mode; set { if (_mode == value || !Enum.IsDefined(value)) return; _mode = value; Changed = true; } }
    private TetherAttachmentMode _mode = TetherAttachmentMode.PreferAnchors;

    /// <summary>
    /// After letting go both wait until the head is clear of all surfaces, or it would stick to the same one again at once. The game's own rule for Auto Lock (its cooldown lasts
    /// as long as something is near, and ends when the setting is changed); for the attraction the same, or the head would never get clear.
    /// </summary>
    internal bool RestsPull { get; private set; }
    internal bool RestsLock { get; private set; }
    internal void Rest() => (RestsPull, RestsLock) = (Attraction, AutoLock);
    internal void Clear() => (RestsPull, RestsLock) = (false, false);

    /// <summary>What was asked last and not yet answered; for the winch, which takes it.</summary>
    internal WinchWish Wish { get; set; }
    /// <summary>One of the magnet's settings was changed; for the winch, which takes it back.</summary>
    internal bool Changed { get; set; }
    public void Lock() => Want(WinchWish.Lock);
    public void Unlock() => Want(WinchWish.Unlock);
    /// <summary>Unlock if the head is locked when the winch gets to it, else Lock.</summary>
    public void SwitchLock() => Want(WinchWish.SwitchLock);
    /// <summary>In an emergency: the cable back into the housing without winding it in. See <see cref="Winch.Before"/> for when that is refused.</summary>
    public void ResetCable() => Want(WinchWish.Reset);
    private void Want(WinchWish wish) { if (!Disabled) Wish = wish; }

    /// <summary>From the winch: trouble. The command does not come back when the trouble is over.</summary>
    internal void UseUp() => UsedUp = true;
    /// <summary>From the winch: at the limit and at rest. Moving the limit later must not start it again.</summary>
    internal void Arrived() { if (_holder == null) Stop(); }

    private void Take(object? holder, int way)
    {
        if (way == 0 || Disabled) { Stop(); return; }
        (_holder, _way, _last, UsedUp, _freeSpool) = (holder, way, way, false, false);
    }
}
