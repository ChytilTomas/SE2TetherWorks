using Keen.VRage.Core;
using Keen.VRage.Core.Plugins;
using Keen.VRage.Library.Utils;
using SE2Core;

namespace SE2TetherWorks;

/// <summary>
/// SE2 prototype: TetherWorks.
///
/// Steel cables between grids that are not connected otherwise. Two keys fix a cable to two grids; from then on a solver on the server gives both
/// ends what the cable pulls. The cable has a mass, sags and bends (Phase 2), and is wound on a winch with motor and brake (Phase 3). No blocks, no sound yet.
///
/// Layout (keeps game updates cheap - see the skill's "Surviving game updates"):
///   Game\      the ONLY code that touches the game: feature declarations + hooks (Game\Hooks.cs)
///              and reads/writes of game state. A game update means fixing this folder.
///   Solver\    the cable physics, without game types: tests\HavokBench compiles the same files
///   *.cs       settings, readings, keys. No Keen.* namespaces except math.
///   SE2Core\   shared core, vendored from the skill (log, sessions, features, compat). Don't edit.
///
/// Load: SpaceEngineers2.exe "-plugins:C:\path\to\SE2TetherWorks.dll"
/// Log:  %APPDATA%\SpaceEngineers2\TetherWorks\TetherWorks*.log
/// </summary>
public class TetherWorksPlugin : IPlugin, IDisposable
{
    private readonly Timer _timer;
    private HarmonyLib.Harmony? _harmony;
    private int _begun;                     // the timer comes again while the first call is still installing
    private volatile bool _installed;       // only now may the engine thread be given work: before, there are no features yet
    private bool _hooked;       // nothing left to try again; engine thread only
    private int _tickQueued;
    private volatile bool _disposed;

    public TetherWorksPlugin(PluginHost host)
    {
        // Keep the constructor tiny. The game relaunches itself once at startup, so this runs in
        // a bootstrapper process too, long before the engine or Avalonia exist. Never patch,
        // bind ports or touch game/Avalonia types here.
        Log.Init("TetherWorks");
        Log.Write("Plugin loaded.");
        global::SE2TetherWorks.Game.ContentMount.AnswerForPages();
        global::SE2TetherWorks.Game.ContentMount.Prepare(host);       // only listens; the game asks for content later
        _timer = new Timer(_ => Pump(), null, TimeSpan.FromSeconds(2), TimeSpan.FromSeconds(1));
    }

    private void Pump()
    {
        try
        {
            // Only the process that brings up the engine gets past this check.
            if (!_disposed && VRageCore.HasValue)
            {
                if (Interlocked.Exchange(ref _begun, 1) == 0)
                {
                    // The solver touches nothing of the game: it can be made ready here, long before there is a world.
                    try { var watch = System.Diagnostics.Stopwatch.StartNew(); Solver.Warmup.Run(); long solver = watch.ElapsedMilliseconds; int methods = global::SE2TetherWorks.Game.Hooks.Prepare(); Log.Write($"WARM the solver after {solver} ms, {methods} more methods after {watch.ElapsedMilliseconds} ms (on the timer's thread, nothing waits for it)"); }
                    catch (Exception ex) { Log.Write($"Warming up failed, the first cable will take longer: {ex}"); }
                    // Declares every feature, checks all its game hooks/members exist, then patches
                    // only the features that are complete. Logs one ON/OFF line per feature.
                    try { Feature.InstallAll(_harmony = new HarmonyLib.Harmony("se2.tetherworks")); _installed = true; }
                    catch (Exception ex) { Log.Write($"Install failed: {ex}"); }
                }

                // Game state is only safe to touch on the engine thread: queue a 1 Hz tick there.
                if (_installed && Interlocked.CompareExchange(ref _tickQueued, 1, 0) == 0)
                {
                    Singleton<VRageCore>.Instance.UpdateQueue.Enqueue(() =>
                    {
                        Interlocked.Exchange(ref _tickQueued, 0);
                        if (_disposed)
                            return;
                        try { _hooked = _hooked || HookRetry.Step(_harmony!); }
                        catch (Exception ex) { _hooked = true; Log.Write($"Trying again failed: {ex}"); }
                        try { Sessions.Refresh(); }
                        catch (Exception ex) { Log.Write($"Session refresh failed: {ex.Message}"); }
                        global::SE2TetherWorks.Game.Hooks.Tick();
                    });
                }
            }
        }
        catch (Exception ex)
        {
            Log.Write($"Pump error: {ex.Message}");
        }
        Log.Flush();
    }

    public void Dispose()
    {
        _disposed = true;
        _timer.Dispose();
        Log.Close();
    }
}
