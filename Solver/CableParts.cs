namespace SE2TetherWorks.Solver;

/// <summary>Unfinished: the block has never had all its parts. Breaking: broken, and the block has yet to lose the cable's parts. Broken: they are gone.</summary>
internal enum CableState { Unfinished, Whole, Breaking, Broken }

/// <summary>What has to be done to the winch now.</summary>
internal enum CableStep { None, Damage, Fit, TakeOff }

/// <summary>
/// The cable as a part of the block. Its parts are the last ones in the block's recipe, so they go in last and are the first that damage and grinder take:
/// that is how the game itself counts. A break takes exactly these parts by damaging the block; the welder puts them back and has them paid for; and only a
/// block with every part in it gets a cable. Nothing here pays, gives or takes anything.
/// </summary>
internal static class CableParts
{
    /// <summary>The share of all parts at which the block has everything but its cable: in the middle of a part, so that rounding cannot make it one more or less.</summary>
    public static double WithoutCable(long total, long cable) => (total - cable - 0.5) / total;

    /// <param name="inside">The parts in the block, less what damage has destroyed.</param>
    /// <param name="built">The parts built in, damaged or not: only the grinder makes them fewer.</param>
    public static CableStep Next(ref CableState state, long total, long cable, long inside, long built)
    {
        switch (state)
        {
            case CableState.Whole when cable > 0 && built <= total - cable:      // all its parts are back in somebody's inventory
                state = CableState.Unfinished;
                return CableStep.TakeOff;
            case CableState.Breaking when inside > total - cable:
                return CableStep.Damage;
            case CableState.Breaking:
                state = CableState.Broken;
                return CableStep.None;
            case CableState.Unfinished or CableState.Broken when inside >= total:
                state = CableState.Whole;
                return CableStep.Fit;
            default:
                return CableStep.None;
        }
    }
}
