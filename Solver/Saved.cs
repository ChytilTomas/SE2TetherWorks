using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// A cable outside its winch at one moment, in plain numbers: enough to go on in the next tick as if nothing had been in between. Places and ways are those of the winch's grid, speeds are
/// against the point where the cable leaves it; whoever saves and restores says how the two are turned into each other (<see cref="Frame"/>).
/// </summary>
internal sealed class SavedCable
{
    public double Length { get; set; }
    /// <summary>How fast the drum turned, m/s.</summary>
    public double Rate { get; set; }
    public bool Locked { get; set; }
    /// <summary>The head let go and is not clear of everything yet: neither of the two begins again by itself.</summary>
    public bool Rests { get; set; }
    public bool ComingHome { get; set; }
    public double[] Head { get; set; } = [];
    public double[] HeadSpeed { get; set; } = [];
    public double[] Facing { get; set; } = [];

    /// <summary>Length of a whole piece, and whether some are shorter because of an edge.</summary>
    public double Piece { get; set; }
    public bool Graded { get; set; }
    /// <summary>Of each node between the two ends: place and speed, three numbers each.</summary>
    public double[] X { get; set; } = [];
    public double[] V { get; set; } = [];
    /// <summary>Of each piece: its length without load, what a cut corner still lacks, and its pull.</summary>
    public double[] Rest { get; set; } = [];
    public double[] Short { get; set; } = [];
    public double[] Pull { get; set; } = [];
    public List<Edge> Edges { get; set; } = [];
    /// <summary>A node on an edge, over which the material runs.</summary>
    public sealed class Edge
    {
        public int Node { get; set; }
        public bool Coarse { get; set; }
        public double Flow { get; set; }
        public double[] Comes { get; set; } = [];
        public double[] Goes { get; set; } = [];
    }

    /// <summary>The winch's grid now: a place in it, a way in it, and how fast the point moves where the cable leaves.</summary>
    internal sealed record Frame(Func<Vector3D, Vector3D> InAt, Func<Vector3D, Vector3D> InWay, Func<Vector3D, Vector3D> OutAt, Func<Vector3D, Vector3D> OutWay, Vector3D Speed)
    {
        internal double[] At(Vector3D x) => Numbers(InAt(x), 1e7);
        internal double[] Way(Vector3D x) => Numbers(InWay(x), 1e7);
        internal double[] Moves(Vector3D v) => Way(v - Speed);
        internal Vector3D At(double[] n, int i = 0) => OutAt(Vector(n, i));
        internal Vector3D Way(double[] n, int i = 0) => OutWay(Vector(n, i));
        internal Vector3D Moves(double[] n, int i = 0) => Way(n, i) + Speed;
    }
    /// <summary>A tenth of a micrometre is far less than the solver's own accuracy, and keeps the text short.</summary>
    internal static double Round(double x, double steps = 1e7) => Math.Round(x * steps) / steps;
    internal static double[] Numbers(Vector3D v, double steps) => [Round(v.X, steps), Round(v.Y, steps), Round(v.Z, steps)];
    internal static Vector3D Vector(double[] n, int i = 0) => new(n[i * 3], n[i * 3 + 1], n[i * 3 + 2]);

    /// <summary>Why it cannot be used, or null. A save may be damaged, or from a version that is not known here.</summary>
    internal string? Fault(double longest)
    {
        int n = Rest?.Length ?? 0;
        if (n < 2 || n > 1000 || X?.Length != (n - 1) * 3 || V?.Length != (n - 1) * 3 || Short?.Length != n || Pull?.Length != n || Head?.Length != 3 || HeadSpeed?.Length != 3 || Facing?.Length != 3) return "parts of it are missing";
        if (Edges == null || Edges.Any(e => e == null || e.Node < 1 || e.Node >= n || e.Comes?.Length != 3 || e.Goes?.Length != 3 || !double.IsFinite(e.Flow))) return "an edge is wrong";
        foreach (var list in new[] { X, V, Rest!, Short, Pull, Head, HeadSpeed, Facing }) foreach (double x in list) if (!double.IsFinite(x) || Math.Abs(x) > 1e9) return "a number is wrong";
        if (!(Length > 0) || Length > longest * 1.01 || !double.IsFinite(Rate) || !(Piece > 0) || Piece > 1e3) return "its length is wrong";
        double sum = 0;
        for (int i = 0; i < n; i++) { if (!(Rest![i] > 0) || Short[i] < 0 || Short[i] > Rest[i]) return "a piece is wrong"; sum += Rest[i]; }
        if (Math.Abs(sum - Length) > .5) return "its pieces do not add up";
        // no piece drawn out or torn apart: that would pull with a force from nowhere
        for (int i = 1; i < n - 1; i++) if ((Vector(X, i) - Vector(X, i - 1)).Length() > Rest![i] * 1.05 + .05) return "it is torn apart";
        return (Vector(Head) - Vector(X, n - 2)).Length() > Rest![n - 1] * 1.05 + .05 ? "it does not reach its head" : null;
    }
}

internal sealed partial class Chain
{
    internal void Save(SavedCable to, SavedCable.Frame f)
    {
        (to.Piece, to.Graded) = (PieceLength, _graded);
        (to.X, to.V) = (new double[(Pieces - 1) * 3], new double[(Pieces - 1) * 3]);
        for (int i = 1; i < Pieces; i++) { f.At(X[i]).CopyTo(to.X, (i - 1) * 3); f.Moves(V[i]).CopyTo(to.V, (i - 1) * 3); }
        (to.Rest, to.Short, to.Pull) = (new double[Pieces], new double[Pieces], new double[Pieces]);
        for (int i = 0; i < Pieces; i++) (to.Rest[i], to.Short[i], to.Pull[i]) = (SavedCable.Round(Rest[i], 1e9), SavedCable.Round(_short[i], 1e9), SavedCable.Round(Tension[i], 1e2));
        for (int i = 1; i < Pieces; i++) if (Slides[i]) to.Edges.Add(new() { Node = i, Coarse = _coarse[i], Flow = SavedCable.Round(Flow[i]), Comes = f.Moves(Comes[i]), Goes = f.Moves(Goes[i]) });
    }

    /// <summary>The cable as it was saved. Nothing is laid: the next tick goes on from here (<see cref="Fit"/>).</summary>
    internal static Chain Restored(SavedCable from, SavedCable.Frame f, Vector3D outlet, TetherSettings s)
    {
        int n = from.Rest.Length;
        var c = new Chain { Pieces = n, PieceLength = from.Piece, Short = Math.Min(from.Piece, s.PieceLengthM), _graded = from.Graded, _opened = from.Graded, _mu = s.MassPerMetreKg };
        c.Room(n);
        (c.X[0], c.V[0], c.X[n], c.V[n]) = (outlet, f.Speed, f.At(from.Head), f.Moves(from.HeadSpeed));
        for (int i = 1; i < n; i++) (c.X[i], c.V[i]) = (f.At(from.X, i - 1), f.Moves(from.V, i - 1));
        for (int i = 0; i < n; i++)
        {
            (c.Rest[i], c._short[i], c.Tension[i], c._taut[i]) = (from.Rest[i], from.Short[i], from.Pull[i], from.Pull[i] > 0);
            c._ends[i] = (c.X[i + 1] - c.X[i]).Length();       // the resistance sideways is pull by length: without it the first tick would hold the pieces as by a wall
        }
        foreach (var e in from.Edges)
            (c.Slides[e.Node], c._coarse[e.Node], c.Flow[e.Node], c.Comes[e.Node], c.Goes[e.Node]) = (true, e.Coarse, e.Flow, f.Moves(e.Comes), f.Moves(e.Goes));
        return c;
    }
}

/// <summary>What a locked head holds on to. A grid: its number in the world, and the head's place on it. Ground: the head's place in the world, and how far away the ground was around it.</summary>
internal sealed class SavedHold
{
    public bool Ground { get; set; }
    public int Grid { get; set; } = -1;
    public bool Seated { get; set; }
    public double[] At { get; set; } = [];
    public double[] Normal { get; set; } = [];
    /// <summary>Null where no ground was near enough: NaN has no place in JSON.</summary>
    public double?[]? Far { get; set; }

    internal string? Fault() =>
        At?.Length != 3 || Normal?.Length != 3 || At.Concat(Normal).Concat(Far?.Select(x => x ?? 0) ?? []).Any(x => !double.IsFinite(x)) || !(Math.Abs(SavedCable.Vector(Normal).Length() - 1) < .01) || (Ground ? Far?.Length is not > 0 : Grid < 0) ? "what it held is not known" : null;
}

/// <summary>All that a save keeps of one winch. What is missing or cannot be right becomes what a new winch has: nothing in a save may stop a world from loading.</summary>
internal sealed class SavedWinch
{
    public float Velocity { get; set; } = 1;
    /// <summary>0: the same as <see cref="Velocity"/>.</summary>
    public float ControlVelocity { get; set; }
    public float MinLength { get; set; }
    /// <summary>0: as much as its class has.</summary>
    public float MaxLength { get; set; }
    public bool Attraction { get; set; }
    public bool AutoLock { get; set; }
    /// <summary>Only in the save of a world: a copy or a blueprint starts with its brake closed.</summary>
    public bool FreeSpool { get; set; }
    /// <summary>A <see cref="TetherAttachmentMode"/> and a <see cref="CableState"/>, by name.</summary>
    public string? Attachment { get; set; }
    public string? Cable { get; set; }
    /// <summary>Only in the save of a world, and only while the head is outside: copies and blueprints have it docked.</summary>
    public SavedCable? Out { get; set; }
    public SavedHold? Holds { get; set; }
}

/// <summary>
/// Puts data behind the name of an entity, on a line of its own, and takes it off again. The name is a field of the game, so a save holds no type of the plugin and opens without it.
/// </summary>
internal static class SavedText
{
    private const string Mark = "\nTetherWorks/";
    private const int Version = 1;
    private static readonly System.Text.Json.JsonSerializerOptions Options = new() { DefaultIgnoreCondition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingNull };

    public static string Plain(string? name) => name == null ? "" : name.IndexOf(Mark, StringComparison.Ordinal) is >= 0 and var i ? name[..i] : name;
    public static bool Has(string? name) => name?.Contains(Mark, StringComparison.Ordinal) == true;
    public static string Join<T>(string? name, T what) => FormattableString.Invariant($"{Plain(name)}{Mark}{Version} {System.Text.Json.JsonSerializer.Serialize(what, Options)}");

    /// <summary>What stands behind the name; null if there is nothing, or nothing that can be read. Then "fault" says why.</summary>
    public static T? Read<T>(string? name, out string? fault) where T : class
    {
        fault = null;
        if (name == null || name.IndexOf(Mark, StringComparison.Ordinal) is not (>= 0 and var i)) return null;
        int from = name.IndexOf(' ', i);
        try
        {
            if (from > 0 && System.Text.Json.JsonSerializer.Deserialize<T>(name.AsSpan(from + 1), Options) is { } what) return what;
            fault = "there is no data in it";
        }
        catch (Exception ex) when (ex is System.Text.Json.JsonException or NotSupportedException or FormatException or InvalidOperationException or ArgumentException) { fault = ex.Message; }
        return null;
    }
}
