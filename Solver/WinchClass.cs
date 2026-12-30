namespace SE2TetherWorks.Solver;

internal enum CableKind { Light, Medium, Heavy }

/// <summary>
/// One class of winch: its cable, its drum and its head. What the cable costs stands in the block's recipe (mod/). Lengths, breaking force, speeds and bending are the order for Phase 5, Light's 200 kN one of its own (planning/pending/light-200kN.md); the
/// rest is worked out from real wire rope of that strength (docs/phase5-findings.md has the reasoning). Every value is a choice for the game and can be changed.
///
/// The four limits stand in one order in every class, as shares of the breaking force B: magnet sideways 0.36, motor 0.4, brake 0.6, cable 1, magnet straight 1.2.
/// So the motor can pull the head off along a surface, but lifts whatever hangs straight below the head until it stalls; what is heavier still pulls cable
/// through the brake; and the cable breaks when nothing else can give way: at the end of the drum, or in a blow.
/// </summary>
internal sealed record WinchClass
{
    // the cable
    public double DiameterM { get; init; }
    public double MassPerMetreKg { get; init; }
    public double StiffnessN { get; init; }
    public double BendingNm2 { get; init; }
    /// <summary>For Phase 6: nothing bends the cable around anything yet.</summary>
    public double MinBendRadiusM { get; init; }
    public double DampingRatio { get; init; } = 0.3;
    public double CableHalfLifeS { get; init; } = 8;
    public double BreakingN { get; init; }
    public double MaxLengthM { get; init; }
    // drum, motor, brake, head
    public WinchSettings Winch { get; init; } = new();

    public static readonly WinchClass Light = new()
    {
        DiameterM = 0.018, MassPerMetreKg = 1.2, StiffnessN = 1.4e7, BendingNm2 = 8 /* finer wires: with 16, the same make as Medium, it bends too much like Medium */, MinBendRadiusM = 0.2, CableHalfLifeS = 10, BreakingN = 2e5, MaxLengthM = 25,
        Winch = new()
        {
            PullN = 8e4, PowerW = 1.8e5, ControlPowerW = 1e3, SpeedOut = 3, SpeedIn = 3, BrakeHoldN = 1.2e5, DrumMassKg = 5.2e3,
            HeadMassKg = 35, HeadRadiusM = 0.16, CaptureRangeM = 0.9, AttractionN = 1e3, AnchorAttractionN = 1750, MagnetHoldN = 2.4e5,
        },
    };
    public static readonly WinchClass Medium = new()
    {
        DiameterM = 0.028, MassPerMetreKg = 2.9, StiffnessN = 3.5e7, BendingNm2 = 100, MinBendRadiusM = 0.3, CableHalfLifeS = 8, BreakingN = 5e5, MaxLengthM = 100,
        Winch = new() { PullN = 2e5, PowerW = 3e5, ControlPowerW = 2e3, SpeedOut = 2, SpeedIn = 2, BrakeHoldN = 3e5, DrumMassKg = 1.3e4, MagnetHoldN = 6e5 },
    };
    public static readonly WinchClass Heavy = new()
    {
        DiameterM = 0.088, MassPerMetreKg = 29, StiffnessN = 3.5e8, BendingNm2 = 1e4, MinBendRadiusM = 0.95, CableHalfLifeS = 6, BreakingN = 5e6, MaxLengthM = 250,
        Winch = new()
        {
            PullN = 2e6, PowerW = 1.5e6, ControlPowerW = 8e3, SpeedOut = 1, SpeedIn = 1, Acceleration = 1.5, BrakeHoldN = 3e6, DrumMassKg = 1.3e5,
            HeadMassKg = 400, HeadRadiusM = 0.35, CaptureRangeM = 1.5, AttractionN = 2e3, AnchorAttractionN = 1.4e4, MagnetHoldN = 6e6, ApproachSpeed = 1,
        },
    };

    public static WinchClass Default(CableKind kind) => kind switch { CableKind.Light => Light, CableKind.Heavy => Heavy, _ => Medium };

    internal WinchClass Checked(CableKind kind, Func<double, double, double, double, string, double> range)
    {
        var normal = Default(kind);
        double R(double v, double min, double max, double n, string name) => range(v, min, max, n, $"{kind}.{name}");
        return this with
        {
            DiameterM = R(DiameterM, 1e-3, 1, normal.DiameterM, nameof(DiameterM)),
            MassPerMetreKg = R(MassPerMetreKg, 0.05, 1000, normal.MassPerMetreKg, nameof(MassPerMetreKg)),
            StiffnessN = R(StiffnessN, 1e4, 1e10, normal.StiffnessN, nameof(StiffnessN)),
            BendingNm2 = R(BendingNm2, 0, 1e5, normal.BendingNm2, nameof(BendingNm2)),
            MinBendRadiusM = R(MinBendRadiusM, 0.01, 100, normal.MinBendRadiusM, nameof(MinBendRadiusM)),
            DampingRatio = R(DampingRatio, 0, 2, normal.DampingRatio, nameof(DampingRatio)),
            CableHalfLifeS = CableHalfLifeS == 0 ? 0 : R(CableHalfLifeS, 0.5, 1e5, normal.CableHalfLifeS, nameof(CableHalfLifeS)),
            BreakingN = R(BreakingN, 100, 1e9, normal.BreakingN, nameof(BreakingN)),
            MaxLengthM = R(MaxLengthM, 2, 5000, normal.MaxLengthM, nameof(MaxLengthM)),
            Winch = (Winch ?? normal.Winch).Checked((v, min, max, _, name) => R(v, min, max, min, name)),
        };
    }
}
