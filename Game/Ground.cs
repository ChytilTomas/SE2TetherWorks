using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Game;

/// <summary>
/// The ground near cables and heads. The game gives terrain (and trees) a body only close to loose things and people (VoxelPhysicsComponent, 4.1.1.97). A cable
/// is neither, so away from them it would fall through the ground. This asks the game to keep the terrain around it loaded, by its own service for that
/// (ISpaceProbeSystem). Space is divided into boxes; each is asked for once, for all cables together, and given back when nobody has needed it for a while.
/// Nothing is added to the world. Only called in the server's tick.
/// </summary>
/// <param name="load">Asks for a box. Disposing of what comes gives it back.</param>
/// <param name="giveBack">Gives a box back, also one that is still on its way.</param>
/// <param name="log">Is told once if it does not work.</param>
internal sealed class Ground(Func<BoundingBoxD, Task<IDisposable>> load, Action<Task<IDisposable>> giveBack, Action<string> log)
{
    /// <summary>The boxes, m. The game's own pieces of terrain are 31 m wide.</summary>
    private const double Box = 32;
    /// <summary>So long nobody has needed it, ticks: then it is given back.</summary>
    private const int Rests = 120;
    /// <summary>So long a box is held, ticks: then it is asked for anew, for ground that came into the world after it. The old one is given back once the new one is there.</summary>
    private const int Renews = 600;
    /// <summary>So many boxes are asked for in one tick at most. The others come in the next.</summary>
    private const int MostAsked = 24;
    /// <summary>What moves needs the ground it gets to in this time, s, but no further than <see cref="MostAhead"/>, m.</summary>
    private const double Ahead = 0.75, MostAhead = 60;

    private sealed class Held { public required Task<IDisposable> Space; public Task<IDisposable>? Newer; public int Used, Since; public long Asked; public double Took; }
    private readonly Dictionary<(long, long, long), Held> _held = [];
    private int _tick, _asked;
    private bool _failed;

    public int Count => _held.Count;
    /// <summary>How long the slowest of them took to come, ms.</summary>
    public double Took { get; private set; }

    /// <summary>Once per tick, before anything is needed.</summary>
    public void Next()
    {
        (_tick, _asked) = (_tick + 1, 0);
        bool renewed = false;
        foreach (var (at, held) in _held)
        {
            if (held.Took == 0 && held.Space.IsCompleted)
            {
                held.Took = System.Diagnostics.Stopwatch.GetElapsedTime(held.Asked).TotalMilliseconds;
                Took = Math.Max(Took, held.Took);
                if (!held.Space.IsCompletedSuccessfully) { Fail(held.Space.Exception?.GetBaseException().ToString() ?? "it was called off"); return; }
            }
            if (_tick - held.Used > Rests)
            {
                _held.Remove(at);
                Give(held);
            }
            else if (held.Newer is { IsCompleted: true } newer)
            {
                if (!newer.IsCompletedSuccessfully) { Fail(newer.Exception?.GetBaseException().ToString() ?? "it was called off"); return; }
                giveBack(held.Space);
                (held.Space, held.Newer, held.Since) = (newer, null, _tick);
            }
            else if (!renewed && held.Newer == null && held.Took > 0 && _tick - held.Since > Renews)
            {
                renewed = true;         // one in a tick
                try { held.Newer = load(Place(at)); }
                catch (Exception ex) { Fail(ex.ToString()); return; }
            }
        }
    }

    /// <summary>Keeps the ground loaded this far around a place that moves.</summary>
    public void Need(in Vector3D at, in Vector3D velocity, double around)
    {
        var to = at + Way(velocity);
        Need(Vector3D.Min(at, to) - new Vector3D(around), Vector3D.Max(at, to) + new Vector3D(around));
    }

    /// <summary>The same along a whole cable, a stretch at a time.</summary>
    public void Need(ReadOnlySpan<Vector3D> nodes, ReadOnlySpan<Vector3D> velocities, double around)
    {
        const double stretch = Box / 2;
        var room = new Vector3D(around);
        for (int i = 0; i < nodes.Length;)
        {
            Vector3D min = nodes[i], max = min;
            int first = i;
            for (; i < nodes.Length; i++)
            {
                var to = nodes[i] + Way(velocities[i]);
                Vector3D low = Vector3D.Min(min, Vector3D.Min(nodes[i], to)), high = Vector3D.Max(max, Vector3D.Max(nodes[i], to));
                if (i > first + 1 && (high - low).LengthSquared() > stretch * stretch) { i--; break; }      // the piece between two stretches belongs to the next
                (min, max) = (low, high);
            }
            Need(min - room, max + room);
        }
    }

    private static Vector3D Way(in Vector3D velocity)
    {
        var way = velocity * Ahead;
        double l = way.Length();
        return l > MostAhead ? way * (MostAhead / l) : way;
    }
    private static BoundingBoxD Place((long X, long Y, long Z) at) { var from = new Vector3D(at.X, at.Y, at.Z) * Box; return new(from, from + new Vector3D(Box)); }
    private void Give(Held held) { giveBack(held.Space); if (held.Newer != null) giveBack(held.Newer); }
    private static long Cell(double x) => (long)Math.Floor(x / Box);

    private void Need(in Vector3D min, in Vector3D max)
    {
        if (_failed || !double.IsFinite((max - min).LengthSquared())) return;
        for (long x = Cell(min.X); x <= Cell(max.X); x++) for (long y = Cell(min.Y); y <= Cell(max.Y); y++) for (long z = Cell(min.Z); z <= Cell(max.Z); z++)
        {
            if (_held.TryGetValue((x, y, z), out var held)) { held.Used = _tick; continue; }
            if (_asked >= MostAsked) return;
            _asked++;
            try { _held[(x, y, z)] = new() { Space = load(Place((x, y, z))), Used = _tick, Since = _tick, Asked = System.Diagnostics.Stopwatch.GetTimestamp() }; }
            catch (Exception ex) { Fail(ex.ToString()); return; }
        }
    }

    /// <summary>Is the ground at this place there, if there is any?</summary>
    public bool Ready(in Vector3D at) => _held.TryGetValue((Cell(at.X), Cell(at.Y), Cell(at.Z)), out var held) && held.Space.IsCompletedSuccessfully;

    private void Fail(string why)
    {
        _failed = true;
        log($"FAULT the ground near cables cannot be asked for, they may fall through terrain: {why}");
        Rest();
    }

    /// <summary>Everything is given back.</summary>
    public void Rest()
    {
        foreach (var held in _held.Values) Give(held);
        _held.Clear();
    }
}
