using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Scenes;

namespace SE2TetherWorks.Game;

internal static class Living
{
    /// <summary>
    /// Is this body still there? A search of the engine still finds a body for a moment after it was removed. If its entity was made only in this tick, the scene's own check then looks past the end of a
    /// list and throws (Scene.IsEntityAliveCold, 4.1.1.97; it let go of all cables in the seventh test in the game, 2026-12-29). No entry means that it is gone.
    /// </summary>
    public static bool Lives(this Scene scene, DEntity entity)
    {
        try { return scene.IsEntityAlive(entity); }
        catch (ArgumentOutOfRangeException) { return false; }
    }
}
