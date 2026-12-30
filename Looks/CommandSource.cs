namespace SE2TetherWorks.Looks;

/// <summary>Who gave a command, read from the names of the methods it came through. Only for the log.</summary>
internal static class CommandSource
{
    /// <summary>From the innermost call outwards. A toolbar action always comes through one of the game's own classes for it; without one the panel has changed the value.</summary>
    internal static string Of(IEnumerable<string> calls)
    {
        bool action = false;
        foreach (string call in calls)
        {
            action |= call.Contains("ToolbarAction", StringComparison.Ordinal);
            if (!action) continue;
            if (call.Contains("SensorComponent")) return "a sensor";
            if (call.Contains("EventController")) return "an event controller";
            if (call.Contains("TimerBlock")) return "a timer";
            if (call.Contains("ActivateToolbarActionComponent")) return "a mission";
            if (call.Contains("RequestActivateTile")) return "a player's toolbar";
        }
        return action ? "a toolbar or automation" : "the control panel";
    }
}
