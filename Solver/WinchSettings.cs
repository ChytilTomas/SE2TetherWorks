namespace SE2TetherWorks.Solver;

/// <summary>What one kind of winch can do. Every value stands on its own; how much the cable itself carries is <see cref="TetherSettings.MaxTensionN"/>.</summary>
internal sealed record WinchSettings
{
    /// <summary>The strongest pull of the motor. A load that needs more stalls it.</summary>
    public double PullN { get; init; } = 3e5;
    /// <summary>The most electricity the motor takes, W. It decides how fast a heavy load comes up.</summary>
    public double PowerW { get; init; } = 4e5;
    /// <summary>Work at the cable per electricity.</summary>
    public double Efficiency { get; init; } = 0.8;
    /// <summary>Electricity for controls and for keeping the brake open, W. Only while the winch runs.</summary>
    public double ControlPowerW { get; init; } = 2e3;
    public double SpeedOut { get; init; } = 2;
    public double SpeedIn { get; init; } = 2;
    /// <summary>How evenly the motor gets up to speed and stops, m/s². It takes longer when power or pull do not suffice.</summary>
    public double Acceleration { get; init; } = 3;
    /// <summary>The brake holds the drum up to this pull; above, it slips.</summary>
    public double BrakeHoldN { get; init; } = 5e5;
    /// <summary>What a drum that is let go resists with (Free Spool), as a share of the motor's pull: so a bigger one is harder to turn. Friction in bearings and seals, and a brake that only just drags, so that it does not run on by itself.</summary>
    public double FreeDragShare { get; init; } = 0.0125;
    internal double FreeDragN => FreeDragShare * PullN;
    /// <summary>How hard the brake stops a running drum, m/s².</summary>
    public double BrakeDeceleration { get; init; } = 4;
    /// <summary>Inertia of drum, gears and motor as felt at the cable, kg. The rotor of a 400 kW motor turns some 80 times per metre of cable: it alone makes tens of tonnes.</summary>
    public double DrumMassKg { get; init; } = 2e4;
    public double HeadMassKg { get; init; } = 60;
    /// <summary>For the last bit the head is led by the housing, m.</summary>
    public double GuideM { get; init; } = 0.5;

    // the magnet in the head
    /// <summary>
    /// The most a locked head holds, straight away from the surface, N. Along the surface only this share of it: nothing but friction holds there. A pull in
    /// between counts as both together, as the root of the sum of the squares. Pressed on, it holds anything.
    /// </summary>
    public double MagnetHoldN { get; init; } = 6e5;
    public double MagnetSideShare { get; init; } = 0.3;
    /// <summary>
    /// The same for a head that sits in an anchor of its class: there the rim of the socket holds against a pull along the plate, not friction. The rim meets the ball half a radius above the floor,
    /// so such a pull would lift the head with 0.58 of itself: the magnet could stand 1.7 times its straight hold. It is kept under 1, so that no pull holds better than the straight one.
    /// </summary>
    public double AnchorSideShare { get; init; } = 0.8;
    /// <summary>
    /// How far it reaches, m of air between head and surface, and its pull at contact, N. It leads the head to a surface and is no crane: for every class it is less than an empty 1.5 m container
    /// weighs (245 kg, 4.8 kN), so nothing of that size is lifted before the head has locked (user, 2026-12-30).
    /// </summary>
    public double CaptureRangeM { get; init; } = 1;
    public double AttractionN { get; init; } = 1.8e3;
    /// <summary>The same at an anchor of its class, which has magnets of its own: enough to draw the head up into one that faces down.</summary>
    public double AnchorAttractionN { get; init; } = 3e3;
    /// <summary>
    /// The pull across so much air, N, on the head and backwards on what it pulls at. At a surface it falls off quickly: a quarter is left at half the reach. An anchor leads the head for longer.
    /// </summary>
    internal double PullAt(double gap, bool anchor = false)
    {
        double far = Math.Clamp(gap / Math.Max(CaptureRangeM, 1e-3), 0, 1);
        return anchor ? AnchorAttractionN * (1 - far * far) : AttractionN * (1 - far) * (1 - far);
    }
    /// <summary>The magnet does not make the head come closer faster than this, m/s. It never slows it down either.</summary>
    public double ApproachSpeed { get; init; } = 2;
    /// <summary>It locks when it touches, slides no faster than this, m/s, and faces the surface to within this angle, degrees (the game's magnetic plate: 15).</summary>
    public double LockSpeed { get; init; } = 1;
    public double LockAngle { get; init; } = 15;
    /// <summary>How fast the face turns towards a surface, degrees per second.</summary>
    public double TurnSpeed { get; init; } = 270;
    public double HeadRadiusM { get; init; } = 0.2;
    /// <summary>Friction of a head that is not locked, as a share of what presses it on.</summary>
    public double HeadFriction { get; init; } = 0.5;
    /// <summary>Electricity while the magnet seeks or pulls, W: enough for all the work it could do. A locked head needs none.</summary>
    internal double MagnetPowerW => Math.Max(AttractionN, AnchorAttractionN) * ApproachSpeed / Efficiency;

    public static readonly WinchSettings Default = new();

    internal WinchSettings Checked(Func<double, double, double, double, string, double> range) => this with
    {
        PullN = range(PullN, 1, 1e9, Default.PullN, "Winch." + nameof(PullN)),
        PowerW = range(PowerW, 1, 1e10, Default.PowerW, "Winch." + nameof(PowerW)),
        Efficiency = range(Efficiency, 0.05, 1, Default.Efficiency, "Winch." + nameof(Efficiency)),
        ControlPowerW = range(ControlPowerW, 1, 1e7, Default.ControlPowerW, "Winch." + nameof(ControlPowerW)),
        SpeedOut = range(SpeedOut, 0.05, 20, Default.SpeedOut, "Winch." + nameof(SpeedOut)),
        SpeedIn = range(SpeedIn, 0.05, 20, Default.SpeedIn, "Winch." + nameof(SpeedIn)),
        Acceleration = range(Acceleration, 0.1, 50, Default.Acceleration, "Winch." + nameof(Acceleration)),
        BrakeHoldN = range(BrakeHoldN, 1, 1e9, Default.BrakeHoldN, "Winch." + nameof(BrakeHoldN)),
        FreeDragShare = range(FreeDragShare, 1e-4, 1, Default.FreeDragShare, "Winch." + nameof(FreeDragShare)),
        BrakeDeceleration = range(BrakeDeceleration, 0.1, 50, Default.BrakeDeceleration, "Winch." + nameof(BrakeDeceleration)),
        DrumMassKg = range(DrumMassKg, 10, 1e7, Default.DrumMassKg, "Winch." + nameof(DrumMassKg)),
        HeadMassKg = range(HeadMassKg, 1, 1e5, Default.HeadMassKg, "Winch." + nameof(HeadMassKg)),
        GuideM = range(GuideM, 0.2, 2, Default.GuideM, "Winch." + nameof(GuideM)),
        MagnetHoldN = range(MagnetHoldN, 1, 1e9, Default.MagnetHoldN, "Winch." + nameof(MagnetHoldN)),
        MagnetSideShare = range(MagnetSideShare, 0.01, 1, Default.MagnetSideShare, "Winch." + nameof(MagnetSideShare)),
        AnchorSideShare = range(AnchorSideShare, 0.01, 1, Default.AnchorSideShare, "Winch." + nameof(AnchorSideShare)),
        CaptureRangeM = range(CaptureRangeM, 0, 10, Default.CaptureRangeM, "Winch." + nameof(CaptureRangeM)),
        AttractionN = range(AttractionN, 1, 1e6, Default.AttractionN, "Winch." + nameof(AttractionN)),
        AnchorAttractionN = range(AnchorAttractionN, 1, 1e6, Default.AnchorAttractionN, "Winch." + nameof(AnchorAttractionN)),
        ApproachSpeed = range(ApproachSpeed, 0.1, 10, Default.ApproachSpeed, "Winch." + nameof(ApproachSpeed)),
        LockSpeed = range(LockSpeed, 0.05, 10, Default.LockSpeed, "Winch." + nameof(LockSpeed)),
        LockAngle = range(LockAngle, 1, 90, Default.LockAngle, "Winch." + nameof(LockAngle)),
        TurnSpeed = range(TurnSpeed, 10, 3600, Default.TurnSpeed, "Winch." + nameof(TurnSpeed)),
        HeadRadiusM = range(HeadRadiusM, 0.05, 1, Default.HeadRadiusM, "Winch." + nameof(HeadRadiusM)),
        HeadFriction = range(HeadFriction, 0, 2, Default.HeadFriction, "Winch." + nameof(HeadFriction)),
    };
}
