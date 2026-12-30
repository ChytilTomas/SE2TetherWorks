using SE2Core;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks;

/// <summary>tetherworks.json next to the plugin. Written with the default values if it is missing; a saved change counts within a second.</summary>
internal static class SettingsFile
{
    private static readonly string File = Path.Combine(Path.GetDirectoryName(typeof(SettingsFile).Assembly.Location) ?? AppContext.BaseDirectory, "tetherworks.json");
    private static DateTime _read;
    private static TetherSettings _current = TetherSettings.Default;

    public static TetherSettings Current => Volatile.Read(ref _current);

    /// <summary>Once a second. A file that cannot be read leaves the last good values in force.</summary>
    public static void Check()
    {
        try
        {
            if (!System.IO.File.Exists(File))
            {
                System.IO.File.WriteAllText(File, TetherSettings.Default.ToJson());
                Log.Write("SETTINGS tetherworks.json written with the default values");
            }
            var time = System.IO.File.GetLastWriteTimeUtc(File);
            if (time == _read)
                return;
            _read = time;
            var settings = TetherSettings.Parse(System.IO.File.ReadAllText(File), out string? corrected);
            Volatile.Write(ref _current, settings);
            Log.Write($"SETTINGS {settings}{(corrected == null ? "" : $"; corrected: {corrected}")}");
        }
        catch (Exception ex)
        {
            Log.Write($"SETTINGS not read, the last ones stay: {ex.Message}");
        }
    }
}
