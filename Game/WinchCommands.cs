using System.Collections.Concurrent;
using System.Diagnostics;
using SE2TetherWorks.Looks;

namespace SE2TetherWorks.Game;

/// <summary>
/// Every change of the magnet's switches and every Lock, Unlock and Switch lock, for the log: what was asked, of which winch, and from where. It only writes down; nothing here decides anything.
/// The game does not say who gives a command, but the way it takes to the block tells: this is read from the call stack, which costs nothing while nobody gives commands.
/// </summary>
internal static class WinchCommands
{
    internal readonly record struct Note(WinchBlockComponent Block, string What, string From);
    /// <summary>Given on the game's threads, written down by the plugin's own tick.</summary>
    internal static readonly ConcurrentQueue<Note> Waiting = new();
    private const int MostWaiting = 200, MostLooks = 20;       // a second: something automatic may give the same command in every tick
    private static long _second;
    private static int _looks;

    public static void Add(WinchBlockComponent block, string what)
    {
        if (Waiting.Count < MostWaiting) Waiting.Enqueue(new(block, what, Source()));
    }

    private static string Source()
    {
        long now = Environment.TickCount64 / 1000;
        if (Interlocked.Exchange(ref _second, now) != now) _looks = 0;
        if (++_looks > MostLooks) return "an unknown source (too many commands in this second to look)";
        try { return CommandSource.Of(new StackTrace(1, false).GetFrames().Select(f => f.GetMethod() is { } m ? $"{m.DeclaringType?.FullName}.{m.Name}" : "")); }
        catch (Exception) { return "an unknown source"; }
    }
}
