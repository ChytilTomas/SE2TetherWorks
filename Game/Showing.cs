using System.Diagnostics;
using System.Diagnostics.CodeAnalysis;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.GameSystems.GameTimes;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Multiplayer.Replications;
using SE2TetherWorks.Looks;

namespace SE2TetherWorks.Game;

/// <summary>
/// The cables at an even moment between two ticks (<see cref="SmoothClock"/>), so that a swing is smooth on the screen. The game itself can show grids that way (MotionStateApplicationSystem), but has it switched
/// off: it shows each as the newest tick has it. Should it be switched on one day, the cables go by the game's own clock. The server's thread adds, the client's reads.
/// </summary>
internal static class Showing
{
    private sealed record Moment(Tethers.View View, TimeSpan At);
    private static Moment[] _last = [];      // the newest at the end; replaced as a whole

    private static readonly SmoothClock Own = new();
    private static long _before;

    /// <summary>After each tick of the server: what it left goes with the grids that it sent.</summary>
    public static void Add(Session server)
    {
        if (Tethers.Shown is not { } view)
        {
            if (_last.Length > 0) Volatile.Write(ref _last, []);
            return;
        }
        var at = server.Get<IGameTime>().FrameTime;
        var last = _last;
        if (last.Length > 0 && (ReferenceEquals(last[^1].View, view) || last[^1].At > at || !ReferenceEquals(last[^1].View.Server, view.Server)))
        {
            if (ReferenceEquals(last[^1].View, view) && last[^1].At <= at) return;
            last = [];
        }
        Volatile.Write(ref _last, [.. last.Skip(Math.Max(0, last.Length - 5)), new(view, at)]);
    }

    /// <summary>What to draw in this frame of the client.</summary>
    public static Tethers.View? Now(Session client)
    {
        var last = Volatile.Read(ref _last);
        if (Tethers.Shown is not { } newest) return null;
        if (last.Length < 2) return newest;
        var gap = last[^1].At - last[^2].At;
        var clock = TimeSpan.FromSeconds(Own.Next(last[^1].At.TotalSeconds, gap.TotalSeconds, Stopwatch.GetElapsedTime(_before).TotalSeconds));
        _before = Stopwatch.GetTimestamp();
        double most = 1;
        if (client.SessionComponents.TryGet<MotionInterpolationSessionComponent>() is { Enabled: true } game && (game.Clock - clock).Duration() < 4 * gap)
            (clock, most) = (game.Clock - (gap > game.FrameStep ? gap - game.FrameStep : TimeSpan.Zero), 2);        // as the game does it
        int b = last.Length - 1;
        while (b > 1 && last[b - 1].At >= clock) b--;
        double u = Math.Clamp((clock - last[b - 1].At) / (last[b].At - last[b - 1].At), 0, most);
        return Between(last[b - 1].View, last[b].View, u);
    }

    private static Tethers.View Between(Tethers.View was, Tethers.View now, double u)
    {
        var cables = new Tethers.CableView[now.Cables.Length];
        for (int i = 0; i < cables.Length; i++)
        {
            var c = now.Cables[i];
            var before = Array.Find(was.Cables, o => o.Id == c.Id);
            if (before != null && (before.Nodes.Length < 2 || c.Nodes.Length < 2 || before.B.GridId != c.B.GridId || before.Winch.Head != c.Winch.Head)) before = null;      // another head, another place
            Vector3D[]? moved = null;
            var nodes = before == null ? c.Nodes : RopeLine.Between(before.Nodes, before.Edges, c.Nodes, c.Edges, u, out moved);
            if (before != null) c = c with { A = Between(before.A, c.A, u), B = Between(before.B, c.B, u), Winch = c.Winch with { Facing = Turned(before.Winch.Facing, c.Winch.Facing, u) } };
            var (line, node) = nodes.Length < 3 ? (nodes, null) : RopeLine.Round(nodes, c.Edges, c.Winch.CableRadius, c.Rests);
            cables[i] = c with { Nodes = line, OnGround = On(c.OnGround, node), Moved = On(moved, node) };
        }
        var parts = new Tethers.PartView[now.Parts.Length];
        for (int i = 0; i < parts.Length; i++)
        {
            var p = now.Parts[i];
            var before = Array.Find(was.Parts, o => o.Id == p.Id && o.HeadRadius == p.HeadRadius && o.A.GridId == p.A.GridId && o.B.GridId == p.B.GridId);
            Vector3D[]? moved = null;
            var nodes = before == null ? p.Nodes : RopeLine.Between(before.Nodes, before.Edges, p.Nodes, p.Edges, u, out moved);
            if (before != null) p = p with { A = Between(before.A, p.A, u), B = Between(before.B, p.B, u), HeadFacing = p.HeadFacing is { } f && before.HeadFacing is { } g ? Turned(g, f, u) : p.HeadFacing };
            var (line, node) = nodes.Length < 3 ? (nodes, null) : RopeLine.Round(nodes, p.Edges, p.Radius, p.Rests);
            parts[i] = p with { Nodes = line, OnGround = On(p.OnGround, node), Moved = On(moved, node) };
        }
        return now with { Cables = cables, Parts = parts };
    }

    private static Tethers.EndView Between(Tethers.EndView was, Tethers.EndView now, double u) => now with { Point = was.Point + (now.Point - was.Point) * u };
    private static Vector3D Turned(Vector3D was, Vector3D now, double u) => was + (now - was) * u is var way && way.Length() is > 1e-6 and var length ? way / length : now;
    [return: NotNullIfNotNull(nameof(of))]
    private static T[]? On<T>(T[]? of, int[]? node) where T : struct
    {
        if (node == null || of is not { Length: > 0 }) return of;
        var on = new T[node.Length];
        for (int i = 0; i < on.Length; i++) on[i] = node[i] < of.Length ? of[node[i]] : default;
        return on;
    }
}
