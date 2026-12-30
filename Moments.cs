using System.Globalization;
using System.Text;
using SE2TetherWorks.Solver;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks;

/// <summary>
/// Every tick of a cable around a violent moment (moment-*.txt next to the log): the readings are ten a second, and what throws a load takes one tick. It only looks: nothing here changes what the cable does.
/// Server thread only; the file is written on another one.
/// </summary>
internal static class Moments
{
    /// <summary>So many ticks before the moment and after it, and so long until the next one of the same kind, ticks: a cable that is only squeezed must not hide the arm that is thrown after it.</summary>
    private const int Before = 120, After = 40, Quiet = 300;
    /// <summary>Files of one kind in one run of the game.</summary>
    private const int Most = 4;

    private struct Thing { public int Number; public BodyState Was, Is; public Vector3D Origin, X, Y, Z; }
    private sealed class Frame
    {
        public long Tick; public double Length, Tension, Off; public int Passes, Rounds, Pieces, Touches; public string Why = ""; public double With;
        public Vector3D[] X = [], V = []; public CableTouch.Contact[] Contacts = []; public readonly List<Thing> Things = []; public readonly List<Joint> Joints = []; public readonly List<int> Of = [];
    }
    private sealed class Track { public Frame[] Ring = new Frame[Before + After]; public int Count, Left = -1; public string Why = ""; }

    private static readonly Dictionary<int, Track> _tracks = [];
    private static BodyState[] _was = [];
    private static readonly Dictionary<string, (int Files, long Until)> _kinds = [];
    private static int _known;
    private static long _tick;

    public static Action<string>? Says;
    /// <summary>The file that is being written.</summary>
    internal static Task Writing = Task.CompletedTask;
    public static void Forget() { _tracks.Clear(); _kinds.Clear(); }

    /// <summary>Before the solver: how the engine left the bodies.</summary>
    public static void Note(ReadOnlySpan<BodyState> bodies)
    {
        _tick++;
        if (_was.Length < bodies.Length) _was = new BodyState[bodies.Length * 2];
        bodies.CopyTo(_was);
        _known = bodies.Length;
    }

    /// <summary>After it, for every cable that touches something. Returns the name of the file when one is written.</summary>
    public static string? Look(int cable, Tether t, double strength, ReadOnlySpan<BodyState> bodies, Joints joints, double h, string folder)
    {
        if (t is not { Chain: { } c, Rub: { } rub }) return null;
        if (!_tracks.TryGetValue(cable, out var track)) _tracks[cable] = track = new();
        if (rub.Count == 0 && t.BrokeAt == 0 && track.Left < 0) { track.Count = 0; return null; }
        var f = track.Ring[track.Count % track.Ring.Length] ??= new();
        track.Count++;
        (f.Tick, f.Length, f.Tension, f.Off, f.Passes, f.Rounds, f.Pieces, f.Touches) = (_tick, t.RestLength, t.Tension, c.OffM, c.Passes, rub.Rounds, c.Pieces, rub.Contacts.Length);
        Copy(c.X, ref f.X, c.Pieces + 1);
        Copy(c.V, ref f.V, c.Pieces + 1);
        if (f.Contacts.Length < f.Touches) f.Contacts = new CableTouch.Contact[f.Touches * 2];
        rub.Contacts.CopyTo(f.Contacts);
        f.Things.Clear(); f.Joints.Clear(); f.Of.Clear();
        f.With = t.BrokeAt > 0 ? t.BrokeWith : 0;
        double most = 0, spin = 0;
        foreach (ref readonly var q in rub.Contacts) most = Math.Max(most, q.Impulse.Length() / h);
        foreach (var o in rub.Obstacles) f.Of.Add(o.Body);
        foreach (var o in rub.Obstacles) if (o.Body >= 0 && o.Body < bodies.Length) { Add(f, o.Body, bodies, o); spin = Math.Max(spin, bodies[o.Body].InvMass > 0 ? Math.Max(_was[o.Body].W.Length(), bodies[o.Body].W.Length()) : 0); }
        double turns = 0;
        foreach (var j in joints.All) if (f.Things.Exists(x => x.Number == j.A || x.Number == j.B)) { f.Joints.Add(j); Add(f, j.A, bodies, null); Add(f, j.B, bodies, null); turns = Math.Max(turns, Math.Abs(j.Speed)); }
        for (int i = 0; i < Math.Min(bodies.Length, 16); i++) Add(f, i, bodies, null);      // what else is near: an engineer in the arm's way
        f.Why = t.BrokeAt > 0 ? "broke" : c.OffM > 1e-3 ? "not solved" : most > 2 * strength && t.Tension < .1 * strength ? "squeezed" : f.Joints.Count > 0 && spin > 3 * turns + 5 ? "thrown" : "";
        var kind = _kinds.GetValueOrDefault(f.Why);
        if (track.Left < 0 && f.Why != "" && _tick >= kind.Until && kind.Files < Most)
        {
            (track.Left, track.Why) = (t.BrokeAt > 0 ? 0 : After, f.Why);
            _kinds[f.Why] = (kind.Files + 1, _tick + Quiet);
        }
        else if (track.Left > 0) track.Left = t.BrokeAt > 0 ? 0 : track.Left - 1;
        if (track.Left != 0) return null;
        // handed over whole: the next tick begins a new one
        var (ring, count, why) = (track.Ring, track.Count, track.Why);
        _tracks[cable] = new();
        string path = Path.Combine(folder, $"moment-{DateTime.Now:yyyyMMdd-HHmmss}-{cable}-{why.Replace(' ', '-')}.txt");
        Writing = Task.Run(() => { try { File.WriteAllText(path, Text(ring, count, cable, why, h)); } catch (Exception ex) { Says?.Invoke($"MOMENT not written: {ex.Message}"); } });
        return Path.GetFileName(path);
    }

    private static void Copy(Vector3D[] from, ref Vector3D[] to, int n) { if (to.Length < n) to = new Vector3D[n + 16]; Array.Copy(from, to, Math.Min(n, from.Length)); }
    private static void Add(Frame f, int body, ReadOnlySpan<BodyState> bodies, Obstacle? seen)
    {
        if (body < 0 || body >= bodies.Length || body >= _known || f.Things.Exists(x => x.Number == body)) return;
        var o = seen ?? default;
        f.Things.Add(new() { Number = body, Was = _was[body], Is = bodies[body], Origin = o.Origin, X = o.X, Y = o.Y, Z = o.Z });
    }

    private static string Text(Frame[] ring, int count, int cable, string why, double h)
    {
        var s = new StringBuilder();
        var names = new Dictionary<Hull, int>(ReferenceEqualityComparer.Instance);
        s.Append(CultureInfo.InvariantCulture, $"cable {cable}, {why}; the world's coordinates, m, m/s, N\n");
        for (int i = Math.Max(0, count - ring.Length); i < count; i++)
        {
            var f = ring[i % ring.Length];
            s.Append(CultureInfo.InvariantCulture, $"TICK {f.Tick} length {f.Length:0.0000} pull {f.Tension:0} off {f.Off * 1000:0.000} mm passes {f.Passes} rounds {f.Rounds} {f.Why}{(f.With > 0 ? string.Create(CultureInfo.InvariantCulture, $" at {f.With:0.00} times what it carries") : "")}\n");
            foreach (var b in f.Things) s.Append(CultureInfo.InvariantCulture, $" BODY {b.Number} mass {(b.Is.InvMass > 0 ? 1 / b.Is.InvMass : 0):0.0} com {V(b.Is.Com, 5)} v {V(b.Was.V, 4)} > {V(b.Is.V, 4)} w {V(b.Was.W, 4)} > {V(b.Is.W, 4)} i {V(b.Is.I1, 6)} {V(b.Is.I2, 6)} {V(b.Is.I3, 6)} at {V(b.Origin, 5)} x {V(b.X, 6)} y {V(b.Y, 6)} z {V(b.Z, 6)}\n");
            foreach (var j in f.Joints) s.Append(CultureInfo.InvariantCulture, $" JOINT {j.A} {j.B} pivot {V(j.Pivot, 5)} axis {V(j.Axis, 6)} slides {j.Slides} speed {j.Speed:0.000} most {j.Most:0}\n");
            for (int k = 0; k <= f.Pieces; k++) s.Append(CultureInfo.InvariantCulture, $" N {k} {V(f.X[k], 5)} {V(f.V[k], 4)}\n");
            for (int k = 0; k < f.Touches; k++)
            {
                ref readonly var q = ref f.Contacts[k];
                if (!names.TryGetValue(q.Hull, out int hull)) { names[q.Hull] = hull = names.Count; s.Append(CultureInfo.InvariantCulture, $" HULL {hull} {V(q.Hull.Min, 4)} {V(q.Hull.Max, 4)} faces {q.Hull.Faces.Length}\n"); }
                s.Append(CultureInfo.InvariantCulture, $" C {q.Piece} {q.U:0.0000} body {(q.Obstacle >= 0 && q.Obstacle < f.Of.Count ? f.Of[q.Obstacle] : -1)} hull {hull} n {V(q.Normal, 5)} push {V(q.Impulse / h, 0)} load {q.Load / h:0} wants {q.Wanted:0.0000} edge {q.Edge}\n");
            }
        }
        return s.ToString();
    }
    private static string V(Vector3D v, int digits) => string.Create(CultureInfo.InvariantCulture, $"{Math.Round(v.X, digits)},{Math.Round(v.Y, digits)},{Math.Round(v.Z, digits)}");
}
