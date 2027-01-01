using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Everything that is a choice and not physics. Read from tetherworks.json next to the plugin; saved changes count at once.
/// Properties of the game (mass, gravity, how it moves bodies inside a tick) are never set here: they are read or measured every tick.
/// </summary>
internal sealed record TetherSettings
{
    public WinchClass Light { get; init; } = WinchClass.Light;
    public WinchClass Medium { get; init; } = WinchClass.Medium;
    public WinchClass Heavy { get; init; } = WinchClass.Heavy;
    /// <summary>These settings with everything that belongs to one class of winch.</summary>
    public TetherSettings For(CableKind kind) => Class(kind) is var c ? this with
    {
        StiffnessN = c.StiffnessN, DampingRatio = c.DampingRatio, MassPerMetreKg = c.MassPerMetreKg, BendingNm2 = c.BendingNm2, CableHalfLifeS = c.CableHalfLifeS,
        MaxTensionN = c.BreakingN, MaxLengthM = c.MaxLengthM, Winch = c.Winch, DiameterM = c.DiameterM, MinBendRadiusM = c.MinBendRadiusM,
    } : this;
    public WinchClass Class(CableKind kind) => kind switch { CableKind.Light => Light, CableKind.Heavy => Heavy, _ => Medium };
    /// <summary>A broken cable is taken away after so many seconds, s.</summary>
    public double BrokenCableS { get; init; } = 8;

    // What one cable and its winch are. In the game each has that of its class (For), and what stands here is not in the file; the bench sets it directly.
    /// <summary>Stiffness of the rope itself in newtons (E times cross-section). Spring rate = this / length.</summary>
    [JsonIgnore] public double StiffnessN { get; init; } = 3.5e7;
    /// <summary>Friction inside the rope when it stretches. 1 = no bounce, 0 = bounces for long.</summary>
    [JsonIgnore] public double DampingRatio { get; init; } = 0.3;
    /// <summary>Friction where the cable is fixed: a hanging load swings half as wide after this many seconds. A choice for the game, not a property of
    /// steel. 0 = none. No air drag: it works only between cable and grids, under tension, with air or without.</summary>
    public double SwingHalfLifeS { get; init; } = 20;
    /// <summary>What the cable weighs. It makes the cable sag, swing and lag behind. 0 = the straight, weightless cable of Phase 1 (the bench only; a winch counts it as 0.1).</summary>
    [JsonIgnore] public double MassPerMetreKg { get; init; } = 2.9;
    /// <summary>How much the rope resists being bent, N·m². A steel rope of 2.9 kg/m has about 100. Seen only where the cable is slack and nothing pulls on it.</summary>
    [JsonIgnore] public double BendingNm2 { get; init; } = 100;
    /// <summary>For the reading of how sharply it is bent, and for nothing else.</summary>
    [JsonIgnore] public double DiameterM { get; init; } = 0.028;
    [JsonIgnore] public double MinBendRadiusM { get; init; } = 0.3;
    /// <summary>How fast the cable's own sway fades: half as wide after this many seconds. Friction inside the cable, not in air; without tension there is none. 0 = none.</summary>
    [JsonIgnore] public double CableHalfLifeS { get; init; } = 8;
    /// <summary>Length of the pieces a cable is calculated in. Doubled as often as it takes to stay below MaxPieces, and halved for short cables. A larger value counts for new cables only.</summary>
    public double PieceLengthM { get; init; } = 1;
    public int MinPieces { get; init; } = 4;
    public int MaxPieces { get; init; } = 32;
    /// <summary>The cable lies on grids and bends around them. Off: it passes through, as before Phase 6.</summary>
    public bool CableTouches { get; init; } = true;
    /// <summary>It touches grids that move as well, and pushes them (Phase 6C). Off: only what stands still, and terrain.</summary>
    public bool CableTouchesMoving { get; init; } = true;
    /// <summary>
    /// Cables and heads push an engineer out of their way until he goes this fast, m/s against the winch; from there on they pass through him. So one that stands still stops him however fast he comes, and none that
    /// whips about throws him. 0: they do not touch people.
    /// </summary>
    public double EngineerPushSpeed { get; init; } = 8;
    /// <summary>Friction of the cable on what it touches, as a share of the push there. Steel rope on steel, not oiled, has about this much.</summary>
    public double CableFriction { get; init; } = 0.2;
    /// <summary>Slack cables that lie still are not calculated anew in every tick until something stirs them (see <see cref="Rest"/>). Off: they always are, for comparison.</summary>
    public bool CablesRest { get; init; } = true;
    /// <summary>How strongly a storm's wind pushes cables, free heads and broken ends: 1 = as the game pushes grids, 0 = not at all. What hangs on a cable has the game's own wind either way.</summary>
    public double WindStrength { get; init; } = 1;
    /// <summary>A shot, a rocket or an explosion that would damage a block cuts a cable where it hits it. Off: they go through it.</summary>
    public bool CablesTakeDamage { get; init; } = true;
    /// <summary>The strength: no cable pulls harder, and at more it breaks.</summary>
    [JsonIgnore] public double MaxTensionN { get; init; } = 5e6;
    [JsonIgnore] public double MaxLengthM { get; init; } = 250;
    public double MinLengthM { get; init; } = 1;
    /// <summary>Added to the distance of the two points when a cable is made. 0 = just taut.</summary>
    public double ExtraLengthM { get; init; } = 0;
    /// <summary>For cables without a winch (the bench only): how fast they are made longer or shorter. In the game: <see cref="Winch"/>.</summary>
    [JsonIgnore] public double LengthSpeed { get; init; } = 2;
    /// <summary>How evenly it gets up to that speed and stops again, m/s². More than the local gravity makes the cable slack at the start of lowering.</summary>
    [JsonIgnore] public double LengthAcceleration { get; init; } = 3;
    /// <summary>The key for shorter stops above this tension.</summary>
    [JsonIgnore] public double MaxShortenTensionN { get; init; } = 1e6;
    [JsonIgnore] public WinchSettings Winch { get; init; } = new();

    public double AimRangeM { get; init; } = 200;
    /// <summary>So many cables may be out at once in a world; docked winches do not count. See <see cref="Places"/>.</summary>
    public int MaxTethers { get; init; } = 32;
    /// <summary>The speed the push key gives (tests only).</summary>
    public double PushSpeed { get; init; } = 3;

    /// <summary>Rounds for cables that share a grid.</summary>
    public int MaxIterations { get; init; } = 60;
    public double Tolerance { get; init; } = 1e-5;
    /// <summary>
    /// How often a flexible cable is solved again within a tick until every piece pulls what its length says. Two or three are normal, 7 while it is thrown over edges. With 20, one tick in 150 of the wildest
    /// scenes ended before it was there, though every pass came closer: steel that is thrown sideways gets longer by the square of the way, and the search has to follow that bend in small steps.
    /// </summary>
    public int MaxPasses { get; init; } = 60;

    /// <summary>How loud the winches are, under the game's own volume sliders: 1 = as designed, 0 = silent.</summary>
    public double SoundVolume { get; init; } = 1;
    /// <summary>Whose sounds the head has for ready, locked and released: "MagneticPlate" or "Connector", the game's own blocks, or "None".</summary>
    public string LockSounds { get; init; } = "MagneticPlate";
    private static readonly string[] LockSoundsOf = ["MagneticPlate", "Connector", "None"];

    /// <summary>For diagnosis: numbers, messages and marks of the plugin on the screen. The log has them either way.</summary>
    public bool ShowReadings { get; init; }
    /// <summary>For tests only: the plugin's own keys on the number pad work. Off, no key of the player does anything here.</summary>
    public bool TestKeys { get; init; }
    /// <summary>For tests only: the keys may make a winch on any block, as before there was a winch block.</summary>
    public bool TestWinchOnAnyBlock { get; init; }
    /// <summary>Lines per second in the readings file (tethers-*.csv); 0 = no file.</summary>
    public double ReadingsPerSecond { get; init; } = 10;

    public static readonly TetherSettings Default = new();
    private static readonly JsonSerializerOptions Json = new() { WriteIndented = true, AllowTrailingCommas = true, ReadCommentHandling = JsonCommentHandling.Skip, PropertyNameCaseInsensitive = true };

    public string ToJson() => JsonSerializer.Serialize(this, Json);
    /// <summary>What the file does not mention keeps its normal value, inside a class as well: a light winch without "PullN" is not to get that of another kind.</summary>
    public static TetherSettings Parse(string json, out string? corrected)
    {
        var all = JsonNode.Parse(Default.ToJson())!.AsObject();
        if (JsonNode.Parse(json, null, new() { AllowTrailingCommas = true, CommentHandling = JsonCommentHandling.Skip }) is JsonObject read) Over(all, read);
        return (all.Deserialize<TetherSettings>(Json) ?? Default).Checked(out corrected);
        static void Over(JsonObject onto, JsonObject from)
        {
            foreach (var (name, value) in from)
            {
                string key = onto.Select(x => x.Key).FirstOrDefault(x => x.Equals(name, StringComparison.OrdinalIgnoreCase)) ?? name;
                if (value is JsonObject inner && onto[key] is JsonObject there) Over(there, inner);
                else if (value != null) onto[key] = value.DeepClone();
            }
        }
    }

    /// <summary>Values that would break the solver are replaced by the nearest allowed ones.</summary>
    public TetherSettings Checked(out string? corrected)
    {
        var changes = new List<string>();
        double Range(double v, double min, double max, double normal, string name)
        {
            double ok = double.IsFinite(v) ? Math.Clamp(v, min, max) : normal;
            if (ok != v) changes.Add(FormattableString.Invariant($"{name} {v} -> {ok}"));
            return ok;
        }
        var (light, medium, heavy) = ((Light ?? WinchClass.Light).Checked(CableKind.Light, Range), (Medium ?? WinchClass.Medium).Checked(CableKind.Medium, Range), (Heavy ?? WinchClass.Heavy).Checked(CableKind.Heavy, Range));
        string locks = LockSoundsOf.FirstOrDefault(x => x.Equals(LockSounds, StringComparison.OrdinalIgnoreCase)) ?? LockSoundsOf[0];
        if (!locks.Equals(LockSounds, StringComparison.OrdinalIgnoreCase)) changes.Add($"{nameof(LockSounds)} {LockSounds} -> {locks}");
        double minLength = Range(MinLengthM, 0.5, 1000, Default.MinLengthM, nameof(MinLengthM));
        var result = this with
        {
            Light = light, Medium = medium, Heavy = heavy,
            BrokenCableS = Range(BrokenCableS, 0.1, 60, Default.BrokenCableS, nameof(BrokenCableS)),
            StiffnessN = Range(StiffnessN, 1e3, 1e10, Default.StiffnessN, nameof(StiffnessN)),
            DampingRatio = Range(DampingRatio, 0, 2, Default.DampingRatio, nameof(DampingRatio)),
            SwingHalfLifeS = SwingHalfLifeS == 0 ? 0 : Range(SwingHalfLifeS, 1, 1e5, Default.SwingHalfLifeS, nameof(SwingHalfLifeS)),
            MassPerMetreKg = MassPerMetreKg == 0 ? 0 : Range(MassPerMetreKg, 0.01, 1000, Default.MassPerMetreKg, nameof(MassPerMetreKg)),
            BendingNm2 = Range(BendingNm2, 0, 1e5, Default.BendingNm2, nameof(BendingNm2)),
            CableHalfLifeS = CableHalfLifeS == 0 ? 0 : Range(CableHalfLifeS, 0.5, 1e5, Default.CableHalfLifeS, nameof(CableHalfLifeS)),
            PieceLengthM = Range(PieceLengthM, 0.25, 50, Default.PieceLengthM, nameof(PieceLengthM)),
            MinPieces = (int)Range(MinPieces, 3, 8, Default.MinPieces, nameof(MinPieces)),
            MaxPieces = (int)Range(MaxPieces, 24, 128, Default.MaxPieces, nameof(MaxPieces)),
            EngineerPushSpeed = Range(EngineerPushSpeed, 0, 50, Default.EngineerPushSpeed, nameof(EngineerPushSpeed)),
            CableFriction = Range(CableFriction, 0, 1, Default.CableFriction, nameof(CableFriction)),
            WindStrength = Range(WindStrength, 0, 5, Default.WindStrength, nameof(WindStrength)),
            MaxTensionN = Range(MaxTensionN, 1, 1e9, Default.MaxTensionN, nameof(MaxTensionN)),
            MinLengthM = minLength,
            MaxLengthM = Range(MaxLengthM, minLength, 5000, Default.MaxLengthM, nameof(MaxLengthM)),
            ExtraLengthM = Range(ExtraLengthM, 0, 1000, 0, nameof(ExtraLengthM)),
            LengthSpeed = Range(LengthSpeed, 0, 50, Default.LengthSpeed, nameof(LengthSpeed)),
            LengthAcceleration = Range(LengthAcceleration, 0.1, 100, Default.LengthAcceleration, nameof(LengthAcceleration)),
            MaxShortenTensionN = Range(MaxShortenTensionN, 0, 1e9, Default.MaxShortenTensionN, nameof(MaxShortenTensionN)),
            Winch = (Winch ?? WinchSettings.Default).Checked(Range),
            AimRangeM = Range(AimRangeM, 1, 2000, Default.AimRangeM, nameof(AimRangeM)),
            PushSpeed = Range(PushSpeed, 0, 50, Default.PushSpeed, nameof(PushSpeed)),
            MaxTethers = (int)Range(MaxTethers, 1, 500, Default.MaxTethers, nameof(MaxTethers)),
            MaxIterations = (int)Range(MaxIterations, 1, 1000, Default.MaxIterations, nameof(MaxIterations)),
            MaxPasses = (int)Range(MaxPasses, 60 /* fewer are not safe against grids that move: with 20, 107 of 20,000 ticks stay unsolved and up to 11 % of energy comes from nothing; with 60 one, and none (MoveBare, 2026-12-28) */, 200, Default.MaxPasses, nameof(MaxPasses)),
            Tolerance = Range(Tolerance, 1e-12, 0.1, Default.Tolerance, nameof(Tolerance)),
            SoundVolume = Range(SoundVolume, 0, 3, Default.SoundVolume, nameof(SoundVolume)),
            LockSounds = locks,
            ReadingsPerSecond = Range(ReadingsPerSecond, 0, 60, Default.ReadingsPerSecond, nameof(ReadingsPerSecond)),
        };
        corrected = changes.Count == 0 ? null : string.Join(", ", changes);
        return result;
    }
}
