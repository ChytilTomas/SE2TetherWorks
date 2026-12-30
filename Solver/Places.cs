namespace SE2TetherWorks.Solver;

/// <summary>
/// How many cables may be out at once in a world. Docked winches cost next to nothing and do not count; every cable outside costs time in every tick, wherever it is.
/// Only leaving the housing is refused: what is out stays out, and a saved cable always comes back. One of these for each tick: first Count all, then Give each its turn.
/// </summary>
internal struct Places(int most)
{
    public int Out { get; private set; }

    /// <param name="remains">Are parts of its broken cable still flying about? They cost the same.</param>
    public void Count(Winch w, bool remains) { if (remains || w.HeadState is not (HeadState.Docked or HeadState.Gone)) Out++; }

    /// <summary>Before <see cref="Winch.Before"/>. False: this winch wants out now and there is no place; it will say so itself.</summary>
    public bool Give(Winch w)
    {
        w.NoPlace = null;
        if (w.HeadState != HeadState.Docked || w.Control.Way <= 0) return true;
        if (Out >= most) { w.NoPlace = Says(Out); return false; }
        Out++;
        return true;
    }

    public static string Says(int cables) => cables == 1 ? "1 cable is already out" : $"{cables} cables are already out";
}
