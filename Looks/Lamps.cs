using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Looks;

/// <summary>What the lamps of winch and head say (docs/phase7a-refined.md). The names are those of the materials: the game's own where it has the same meaning.</summary>
internal enum Lamp { Dark, Broken, Strained, Locked, NoPower, Off, Ready, Pulling, Armed, Passive }

internal static class Lamps
{
    /// <summary>The share of the breaking or holding force from which the lamp warns.</summary>
    public const double Warning = .85;

    /// <param name="Functional">Built and not damaged below the level at which the game counts a block as working.</param>
    /// <param name="Broken">The cable is broken or missing.</param>
    /// <param name="Share">The larger of pull against breaking force, and load against holding force.</param>
    /// <param name="Armed">Attraction or automatic locking is switched on.</param>
    internal readonly record struct State(bool Functional, bool Broken, bool Powered, bool On, MagnetState Magnet, double Share, bool Armed);

    /// <summary>From the most important to the least; the first that fits.</summary>
    public static Lamp Of(State s) =>
        s.Broken ? Lamp.Broken      // first: a broken cable takes the winch below the level from which it works
        : !s.Functional ? Lamp.Dark
        : s.Magnet == MagnetState.Locked ? s.Share >= Warning ? Lamp.Strained : Lamp.Locked
        : !s.Powered ? Lamp.NoPower
        : !s.On ? Lamp.Off
        : s.Share >= Warning ? Lamp.Strained
        : s.Magnet switch
        {
            MagnetState.Ready => Lamp.Ready,
            MagnetState.Attracting => Lamp.Pulling,      // only while it really pulls
            _ => s.Armed ? Lamp.Armed : Lamp.Passive
        };

    /// <summary>The material each lamp gets. Null: the model's own dark one.</summary>
    public static Guid? Material(Lamp lamp) => lamp switch
    {
        Lamp.Locked => new("b290e27f-5acc-4235-aa1e-b2f7f237e539"),      // IndicatorMaterial+ACT
        Lamp.NoPower => new("b6fdd8d4-e494-47d9-bdb4-5ddfdf10fcc8"),     // IndicatorMaterial-POW
        Lamp.Off => new("a9ca4ce7-175d-4bc1-a47c-c109966f5928"),         // IndicatorMaterial-ENA
        Lamp.Ready => new("1565ddbb-0ba9-4a75-a1eb-321f6c2485a6"),       // IndicatorMaterial+RDY
        Lamp.Armed => new("5fa3aeb0-0e36-406c-b22c-3e05ebde345b"),       // IndicatorMaterialMagneticBlockAutoLock
        Lamp.Passive => new("4501676a-6812-4869-af19-e33ddeae57e0"),     // IndicatorMaterial-RDY
        Lamp.Broken => Own("LampBroken"),
        Lamp.Strained => Own("LampStrained"),
        Lamp.Pulling => Own("LampPulling"),
        _ => null
    };

    /// <summary>The three that the game does not have are definitions of the mod (tools/blocks/define_winch.py).</summary>
    private static Guid Own(string name) => name switch { "LampBroken" => BrokenId, "LampStrained" => StrainedId, _ => PullingId };
    public static readonly Guid BrokenId = new("b3d98d35-f94e-584c-8f88-ef39417ac246"), StrainedId = new("812eb316-59d6-5c2e-8c20-895d2944f143"), PullingId = new("b4af5a0b-e0bd-5621-8068-c3798604cb2c");
}
