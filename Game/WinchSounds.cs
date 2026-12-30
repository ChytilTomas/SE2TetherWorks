using System.Collections.Concurrent;
using System.Diagnostics;
using System.Reflection;
using Keen.VRage.Audio.EngineComponents;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Utils;
using SE2Core;
using SE2TetherWorks.Sounds;

namespace SE2TetherWorks.Game;

/// <summary>
/// The winches' sounds in the running world. The server's tick asks the rules what each winch says (<see cref="Hearing"/>) and leaves it in its view and in a queue; the client's tick
/// plays that where the client shows the cables. It only reads: without it everything works the same, silently.
/// </summary>
internal static class WinchSounds
{
    private static readonly object Gate = new();        // the client's tick, and the engine thread once a second
    private static readonly ConcurrentQueue<Shot> Shots = new();
    private static readonly List<Shot> Now = [];
    private static readonly List<WinchVoices.Source> Sources = [];
    private static WinchVoices? _voices;
    private static FmodSounds? _files;
    private static Session? _client;
    private static Tethers.View? _seen;
    private static long _seenAt, _last, _freeAt;
    private static bool _playing;
    private static PropertyInfo? _listener;
    private static object? _manager;

    public static void Declare(Feature f)
    {
        _listener = f.NeedProperty("Keen.VRage.Audio.AudioManager", "ListenerTransform");
        f.NeedField("Keen.VRage.Audio.AudioManager", "_system");
    }

    /// <summary>Server thread.</summary>
    public static void Say(Shot shot) { if (Shots.Count < 256) Shots.Enqueue(shot); }      // nobody plays them when the sound is off

    /// <summary>Client thread, every tick.</summary>
    /// <param name="cables">The nodes of each cable where the client shows them.</param>
    public static void Update(Session client, Tethers.View? view, Vector3D[][]? cables)
    {
        lock (Gate)
        {
            long now = Stopwatch.GetTimestamp();
            double dt = Math.Min(.1, Stopwatch.GetElapsedTime(_last, now).TotalSeconds);
            _last = now;
            Now.Clear();
            while (Shots.TryDequeue(out var shot)) Now.Add(shot);
            Renew();
            if (!ReferenceEquals(client, _client)) { Stop("another world"); _client = client; Now.Clear(); }
            if (!ReferenceEquals(view, _seen)) (_seen, _seenAt) = (view, now);
            var settings = SettingsFile.Current;
            // The server makes a new view in every tick while there is a winch. No new one: the game is paused, and what stands still is silent.
            if (view == null || cables == null || Stopwatch.GetElapsedTime(_seenAt, now).TotalSeconds > .25 || settings.SoundVolume <= 0
                || Singleton<VRageCore>.Instance.Engine.Get<AudioEngineComponent>() is not { IsLoaded: true } || Listener() is not { } listener)
            {
                if (_playing) { _voices!.Silence(.15f); _playing = false; }
                return;
            }
            Sources.Clear();
            for (int i = 0; i < view.Cables.Length && i < cables.Length; i++)
                if (view.Cables[i].Heard is { } heard) Sources.Add(new(view.Cables[i].Id, view.Cables[i].Winch.Kind, heard, cables[i]));
            if (Sources.Count == 0 && !_playing && Now.Count == 0) return;
            if (_voices == null)
            {
                string folder = Path.Combine(Path.GetDirectoryName(typeof(WinchSounds).Assembly.Location) ?? AppContext.BaseDirectory, "audio");
                var table = SoundTable.Built();
                _files = new FmodSounds(folder, "bus:/SFX/Block");
                _voices = new(_files, table);
                Log.Write($"SOUND {table.Count} sounds known, {(Directory.Exists(folder) ? Directory.GetFiles(folder, "*.wav").Length : 0)} files beside the plugin; volume {settings.SoundVolume:0.##}, lock sounds {settings.LockSounds}");
            }
            (_playing, _freeAt) = (true, 0);
            _voices.Step(listener, Sources, Now, dt, settings.SoundVolume, settings.LockSounds);
        }
    }

    /// <summary>Engine thread, once a second, in the menu too: a world that is left stops ticking before anything above would notice.</summary>
    public static void Check(Session? client)
    {
        lock (Gate)
        {
            Renew();
            if (_client != null && (!ReferenceEquals(client, _client) || _client.IsUnloading)) Stop("world left");
            else if (_playing && Stopwatch.GetElapsedTime(_last).TotalSeconds > .5) { _voices!.Silence(.15f); _playing = false; }      // nobody moves the loops any more, whatever the reason: they must not go on for ever
            Free();
        }
    }

    private static void Free()
    {
        if (_freeAt == 0 || Environment.TickCount64 < _freeAt || _voices == null) return;
        _freeAt = 0;
        Log.Write($"SOUND {_voices.Unload()} files freed");
    }

    private static void Renew()
    {
        if (_files?.Renewed() != true) return;
        _voices!.Forget();
        (_playing, _freeAt) = (false, 0);
        Log.Write("SOUND the game started its sound system anew; the files are loaded again");
    }

    /// <summary>Silence, and forget everything.</summary>
    public static void Stop(string why)
    {
        lock (Gate)
        {
            (_client, _seen) = (null, null);
            Shots.Clear();
            if (_voices == null) return;
            if (_playing) { _voices.Silence(.25f); _playing = false; Log.Write($"SOUND silent: {why}"); }
            if (_voices.Loaded && _freeAt == 0) _freeAt = Environment.TickCount64 + 1000;      // also when the pause had silenced it before
            Free();
        }
    }

    /// <summary>What the game itself measures its sounds against: the camera, or the origin it was given instead.</summary>
    private static WorldTransform? Listener()
    {
        _manager ??= _listener!.DeclaringType!.BaseType!.GetProperty("Instance", BindingFlags.Public | BindingFlags.Static)!.GetValue(null);
        return _manager == null ? null : (WorldTransform)_listener!.GetValue(_manager)!;
    }
}
