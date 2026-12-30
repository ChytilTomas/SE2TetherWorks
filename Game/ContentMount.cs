using Keen.VRage.Core.Plugins;
using Keen.VRage.Core.Project;
using SE2Core;

namespace SE2TetherWorks.Game;

/// <summary>Gives the game the plugin's own block: a content project in the folder "Mod" next to the DLL. The game loads it beside its own.</summary>
internal static class ContentMount
{
    /// <summary>
    /// A button or slider in the toolbar names its panel page by the type's plain name, and the game looks it up with Type.GetType: that searches only
    /// the game's own library (BlockToolbarServerComponent.TryGetDetailModelType, 4.1.1.97). .NET then asks here, and gets the plugin.
    /// </summary>
    private const string Page = $"{nameof(SE2TetherWorks)}.{nameof(Game)}.{nameof(WinchBlockDetailModel)}";     // no type of the game is touched this early
    public static void AnswerForPages()
    {
        var own = typeof(ContentMount).Assembly;
        AppDomain.CurrentDomain.TypeResolve += (_, e) => e.Name == Page ? own : null;
    }

    public static void Prepare(PluginHost host) => host.OnBeforeProjectsLoaded += projects =>
    {
        var file = new FileInfo(Path.Combine(Path.GetDirectoryName(typeof(ContentMount).Assembly.Location) ?? "", "Mod", "TetherWorks.vrgproj"));
        try
        {
            if (!file.Exists)
            {
                Log.Write($"CONTENT missing: there is no winch block. Expected {file.Name} in the folder Mod next to the plugin");
                return;
            }
            var project = LocalProjectLocator.GetProject(file);
            if (projects.Contains(project))     // equal by the project's id. The SE2 Plugin Loader finds Mod\*.vrgproj itself and gives it to the game
            {
                Log.Write("CONTENT the winch block is already handed to the game by the launcher");
                return;
            }
            projects.Add(project);
            Log.Write("CONTENT the winch block is handed to the game");
        }
        catch (Exception ex) { Log.Write($"CONTENT not loaded, there is no winch block: {ex}"); }
    };
}
