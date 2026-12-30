using System.Reflection;
using FMOD;
using FMOD.Studio;
using Keen.VRage.Audio.EngineComponents;
using SE2Core;

namespace SE2TetherWorks.Game;

/// <summary>
/// Sound files beside the DLL, played through FMOD core into one of the game's Studio buses, so the game's volume sliders and what muffles
/// that bus apply. And the game's own events, from its own banks. Missing files are skipped (logged once). Not thread-bound; callers keep
/// to one thread each. Mono files, placed in space: inverse rolloff tapering to silence at the max distance. Proven in Subspace Drive.
/// </summary>
internal sealed class FmodSounds(string folder, string bus)
{
    private static FMOD.System _core;
    private static FMOD.Studio.System _studio;
    private readonly Dictionary<string, Sound?> _sounds = [];
    private FMOD.Studio.Bus _bus;
    private bool _locked;

    /// <summary>Lock the bus early: its channel group exists only after the game's next audio update.</summary>
    public bool Prepare()
    {
        // The lock belongs to the bus, not to its caller: when another player here holds it already, the group exists just as well.
        if (!_locked && Open() && _studio.getBus(bus, out _bus) == RESULT.OK && _bus.lockChannelGroup() is RESULT.OK or RESULT.ERR_ALREADY_LOCKED)
            _locked = true;
        return _locked;
    }

    /// <summary>
    /// A positioned sound, held until <see cref="Start"/>. <paramref name="position"/> is relative to the listener, in the game's own
    /// convention (what the game gives its native events). Plays only through the locked game bus: without it there is no sound, so the
    /// volume sliders always apply. <paramref name="at"/>: seconds into the file.
    /// </summary>
    public Channel PlaySpatial(string name, float volume, float pitch, VECTOR position, float min, float max, double at = 0)
    {
        if (!Prepare() || Load(name) is not { } sound || _bus.getChannelGroup(out var group) != RESULT.OK)
            return default;
        if (_core.playSound(sound, group, true, out var channel) != RESULT.OK)
            return default;
        Move(channel, position);
        channel.set3DMinMaxDistance(min, max);
        channel.setVolume(volume);
        channel.setPitch(pitch);
        if (at > 0 && sound.getDefaults(out float rate, out _) == RESULT.OK)
            channel.setPosition((uint)(at * rate), TIMEUNIT.PCM);
        return channel;
    }

    /// <summary>Starts a held channel, and a second one on exactly the same sample; <paramref name="fade"/>: seconds to fade in.</summary>
    public static void Start(Channel channel, Channel with, float fade)
    {
        if (channel.getDSPClock(out _, out ulong now) == RESULT.OK && _core.getSoftwareFormat(out int rate, out _, out _) == RESULT.OK)
        {
            now += 2048;            // a mixer block or two ahead, so both are seen in time
            foreach (var c in (ReadOnlySpan<Channel>)[channel, with])
            {
                c.setDelay(now, 0, false);
                if (fade > 0)
                {
                    c.addFadePoint(now, 0f);
                    c.addFadePoint(now + (ulong)(rate * fade), 1f);
                }
            }
        }
        channel.setPaused(false);
        with.setPaused(false);
    }

    /// <summary>Loads a file before it is needed, so that starting it does not touch the disk. False: not yet possible.</summary>
    public bool Preload(string name)
    {
        if (!Prepare())
            return false;
        Load(name);
        return true;
    }

    /// <summary>Frees every loaded file (channels still playing one stop); they load again on the next use. Only while the game's audio runs.</summary>
    public int Unload()
    {
        int freed = 0;
        if (_studio.isValid())
            foreach (var sound in _sounds.Values)
                if (sound?.release() == RESULT.OK)
                    freed++;
        _sounds.Clear();
        return freed;
    }

    public static void Move(Channel channel, VECTOR position)
    {
        var velocity = default(VECTOR);
        channel.set3DAttributes(ref position, ref velocity);
    }

    /// <summary>
    /// One of the game's own sounds that end by themselves, in the state that its label names, as the game's blocks play it: same bank, same loudness, same range.
    /// FMOD takes the instance away when it has ended; until then <see cref="Move"/> moves it.
    /// </summary>
    public static EventInstance PlayEvent(string path, string parameter, string label, float volume, VECTOR position)
    {
        if (!Open() || _studio.getEvent(path, out var kind) != RESULT.OK || kind.createInstance(out var instance) != RESULT.OK)
        {
            if (Missing.Add(path)) Log.Write($"The game has no sound {path}: silent");
            return default;
        }
        if (instance.setParameterByNameWithLabel(parameter, label, true) is var set && set != RESULT.OK && Missing.Add(path + label))
            Log.Write($"The game's sound {path} has no {parameter} '{label}' ({set})");
        Move(instance, position);
        instance.setVolume(volume);
        if (set == RESULT.OK) instance.start();       // else it would say something else than what happened
        instance.release();
        return instance;
    }
    private static readonly HashSet<string> Missing = [];

    public static void Move(EventInstance instance, VECTOR position) =>
        instance.set3DAttributes(new ATTRIBUTES_3D { position = position, forward = new VECTOR { z = 1 }, up = new VECTOR { y = 1 } });

    public static bool Playing(EventInstance instance) => instance.isValid() && instance.getPlaybackState(out var state) == RESULT.OK && state != PLAYBACK_STATE.STOPPED;

    /// <summary>For the test without the game: its sound system instead of the game's.</summary>
    internal static void Use(FMOD.Studio.System studio) { _studio = studio; studio.getCoreSystem(out _core); }

    public static bool Playing(Channel channel) =>
        channel.hasHandle() && channel.isPlaying(out bool playing) == RESULT.OK && playing;

    /// <summary>Click-free stop: an FMOD fade point ramps the channel to silence, then the mixer stops it.</summary>
    public static void FadeOut(Channel channel, float seconds)
    {
        if (!Playing(channel))
            return;
        if (channel.getDSPClock(out _, out ulong now) != RESULT.OK || _core.getSoftwareFormat(out int rate, out _, out _) != RESULT.OK)
        {
            channel.stop();
            return;
        }
        ulong end = now + (ulong)(rate * seconds);
        float level = FadeLevel(channel, now);
        channel.removeFadePoints(now, ulong.MaxValue);
        channel.addFadePoint(now, level);
        channel.addFadePoint(end, 0f);
        channel.setDelay(0, end, true);
    }

    /// <summary>The fade points' own gain at a clock (1 without any): a sound faded out while it still fades in must not jump.</summary>
    private static float FadeLevel(Channel channel, ulong clock)
    {
        uint count = 0;
        if (channel.getFadePoints(ref count, null!, null!) != RESULT.OK || count == 0)
            return 1;
        var clocks = new ulong[count];
        var levels = new float[count];
        if (channel.getFadePoints(ref count, clocks, levels) != RESULT.OK)
            return 1;
        int next = Array.FindIndex(clocks, c => c > clock);
        return next < 0 ? levels[^1] : next == 0 ? levels[0]
            : levels[next - 1] + (levels[next] - levels[next - 1]) * ((clock - clocks[next - 1]) / (float)(clocks[next] - clocks[next - 1]));
    }

    public static void Stop(ref Channel channel)
    {
        if (channel.hasHandle())
            channel.stop();
        channel = default;
    }

    /// <summary>The game's FMOD Studio system. It is on an internal singleton; reflection only reads it.</summary>
    private static FMOD.Studio.System Theirs()
    {
        var type = typeof(AudioEngineComponent).Assembly.GetType("Keen.VRage.Audio.AudioManager", true)!;
        _manager ??= type.BaseType!.GetProperty("Instance", BindingFlags.Public | BindingFlags.Static)!.GetValue(null);
        _system ??= type.GetField("_system", BindingFlags.NonPublic | BindingFlags.Instance)!;
        return (FMOD.Studio.System)_system.GetValue(_manager)!;
    }
    private static object? _manager;
    private static FieldInfo? _system;

    /// <summary>
    /// The game ends its sound system and starts another one when its audio settings are loaded again. Everything made with the old one is gone then and must not be touched: true, once, if that happened.
    /// </summary>
    public bool Renewed()
    {
        if (!_core.hasHandle() || Theirs().handle == _studio.handle && (!_locked || _bus.isValid()))      // a new one may get the old one's address
            return false;
        (_core, _studio, _bus, _locked) = (default, default, default, false);
        _sounds.Clear();
        return true;
    }

    private static bool Open()
    {
        if (_core.hasHandle())
            return true;
        var studio = Theirs();
        if (!studio.isValid() || studio.getCoreSystem(out var core) != RESULT.OK)
            return false;
        _studio = studio;
        _core = core;
        return true;
    }

    private Sound? Load(string name)
    {
        if (_sounds.TryGetValue(name, out var cached))
            return cached;
        string file = Path.Combine(folder, name + ".wav");
        var mode = MODE.CREATESAMPLE | MODE._3D | MODE._3D_INVERSETAPEREDROLLOFF | (name.EndsWith("_loop", StringComparison.Ordinal) ? MODE.LOOP_NORMAL : MODE.LOOP_OFF);
        if (!_core.hasHandle() || !File.Exists(file) || _core.createSound(file, mode, out var sound) != RESULT.OK)
        {
            Log.Write($"Sound file missing or unreadable, skipped: {file}");
            return _sounds[name] = null;
        }
        return _sounds[name] = sound;
    }
}
