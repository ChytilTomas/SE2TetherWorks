using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Looks;

/// <summary>
/// The readings of a winch in the control panel: what the head does, cable, load, motor, and a line for each warning there is. No game types: checked by tests/looks.sh.
/// The load is a share of the force the cable breaks at. Motor, brake and magnet have limits of their own and speak up when they get near them.
/// </summary>
internal static class PanelText
{
    /// <summary>From this share of a limit on the panel warns.</summary>
    private const double Near = 0.85;

    public static string Of(Winch w, TetherSettings own, double tensionN, bool built)
    {
        double share = tensionN / own.MaxTensionN;
        var lines = new List<string>
        {
            $"Status: {Head(w)}",
            FormattableString.Invariant($"Cable length: {w.Length:0.0} / {Math.Min(own.MaxLengthM, w.Control.MaxLength):0.#} m"),
            $"Cable tension: {KN(tensionN, own.MaxTensionN)} / {Limit(own.MaxTensionN)}",
            FormattableString.Invariant($"Cable load: {share * 100:0}% of breaking force"),
            $"Motor status: {Motor(w)}",
        };
        if (w is { HeadState: HeadState.Free, Attracting: false, NotReady: { } not }) lines.Add($"Cannot lock: {not}");       // it touches something that is no good
        void Warn(bool so, string what) { if (so) lines.Add("Warning: " + what); }
        Warn(!built, "Parts are missing, weld the winch");
        Warn(w.State == WinchState.Stalled, "Motor stalled" + (w.Trouble == null ? "" : ", " + w.Trouble));
        Warn(w.State == WinchState.BrakeOverload, $"Brake slips, it holds {Limit(own.Winch.BrakeHoldN)}");
        bool gave = w.State == WinchState.MagneticOverload;
        Warn(gave, "Magnet overloaded, it let go");
        Warn(!gave && w.MagnetTrouble != null, Capital(w.MagnetTrouble ?? ""));
        Warn(share > Near, "Cable close to breaking");
        Warn(w.Load > Near && w.State is (WinchState.Deploying or WinchState.Retracting), $"Motor near its limit of {Limit(own.Winch.PullN)}");
        Warn(w.BrakeLoad > Near && w.State != WinchState.BrakeOverload, $"Brake near its limit of {Limit(own.Winch.BrakeHoldN)}");
        Warn(w.MagnetUse > Near && w.HeadState == HeadState.Locked, "Magnet near its limit");
        return string.Join('\n', lines);
    }

    /// <summary>A winch without a whole cable: only what is wrong, and what mends it.</summary>
    public static string OfBroken(WinchState state, string? why, long missing, long parts) =>
        (state == WinchState.NoCable ? "Status: Not finished" : $"Status: Cable broken{(why == null ? "" : $"\nCause: {Capital(why)}")}")
        + $"\nWarning: Weld the winch completely, {missing} of {parts} parts are missing";

    private static string Head(Winch w) => w.HeadState switch
    {
        HeadState.Docked => "Docked",
        HeadState.Undocking => "Undocking",
        HeadState.Docking => "Docking",
        HeadState.Locked => w.Seated ? "Locked to anchor" : "Locked",
        HeadState.Free => w.Shown == MagnetState.Ready ? "Ready to lock"
            : w.Attracting ? w.ToAnchor ? "Attracting to anchor" : "Attracting"
            : w.Magnet == MagnetState.Ready ? "Unlocked, can lock here"        // Attraction is off: nothing says "ready" by itself then
            : "Unlocked",
        _ => "Fixed to a block",
    };

    private static string Motor(Winch w) => w.State switch
    {
        WinchState.Deploying => "Deploying",
        WinchState.Retracting => "Retracting",
        WinchState.Stalled => "Stalled",
        WinchState.BrakeOverload => "Brake slipping",
        _ when !w.SwitchedOn => "Off",
        WinchState.NoPower => "No power",
        WinchState.FreeSpool => "Free Spool",
        _ when w.Control.FreeSpool => w.Cable == null ? "Free Spool, extend the head first" : w.Length >= w.Control.MaxLength - .01 ? "Free Spool, at maximum length" : "Holding",
        WinchState.Docked => "Idle",
        _ => "Holding",
    };

    /// <summary>Forces are in kN everywhere, as in event controllers. Where the limit is in the thousands no tenths.</summary>
    private static string KN(double n, double limit) => (n / 1000).ToString(limit < 1e6 ? "0.0" : "0", System.Globalization.CultureInfo.InvariantCulture);
    private static string Limit(double n) => FormattableString.Invariant($"{n / 1000:0} kN");
    private static string Capital(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..];
}
