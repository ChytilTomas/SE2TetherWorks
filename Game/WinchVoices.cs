using FMOD;
using FMOD.Studio;
using Keen.VRage.Core;
using Keen.VRage.Library.Mathematics;
using SE2TetherWorks.Solver;
using SE2TetherWorks.Sounds;

namespace SE2TetherWorks.Game;

/// <summary>
/// Plays what the winches say (<see cref="Heard"/>, <see cref="Shot"/>) at the places where it happens, for a listener anywhere. Knows FMOD, but no world and no session:
/// tests/sound.sh runs this same file with the game's own sound banks and without the game. One thread at a time.
/// </summary>
internal sealed class WinchVoices(FmodSounds files, SoundTable table, Random? random = null)
{
    /// <summary>One winch as it is seen: its nodes from the winch to the head, in the world.</summary>
    public readonly record struct Source(int Id, CableKind Kind, Heard Heard, Vector3D[] Nodes)
    {
        public Vector3D At(Place from, Vector3D broke) => from switch { Place.Winch => Nodes[0], Place.Head => Nodes[^1], Place.Tense => Along(Heard.Tense), Place.Contact => Along(Heard.Contact), _ => broke };
        private Vector3D Along(double share)
        {
            double place = Math.Clamp(share, 0, 1) * (Nodes.Length - 1);
            int i = Math.Min((int)place, Nodes.Length - 2);
            return i < 0 ? Nodes[0] : Nodes[i] + (Nodes[i + 1] - Nodes[i]) * (place - i);
        }
    }

    private sealed class Winch { public readonly Channel[] Loops = new Channel[9]; public readonly Dictionary<string, string> Last = []; public bool Seen; }
    private readonly record struct Single(int Winch, Place From, Vector3D At, Channel Channel, EventInstance Event);

    /// <summary>At most so many single sounds at the same time, all winches together. A break always gets through.</summary>
    private const int MostSingles = 24;
    private const float Fade = .08f;
    private readonly Dictionary<int, Winch> _winches = [];
    private readonly List<Single> _singles = [];
    private readonly Queue<string> _load = new();
    private readonly HashSet<CableKind> _loaded = [];
    private readonly Random _random = random ?? new();      // the test gives one that can be repeated
    private double _share = 1;
    private double[] _weights = [];
    private SoundRules.Voice[] _who = [];

    /// <summary>For log and tests: loops and single sounds that run now.</summary>
    public (int Loops, int Singles) Running => (_winches.Values.Sum(w => w.Loops.Count(FmodSounds.Playing)), _singles.Count);

    /// <param name="volume">The player's own setting, 1 = as designed.</param>
    /// <param name="locks">Whose sounds say ready, locked and released: "MagneticPlate", "Connector", or none.</param>
    public void Step(WorldTransform listener, IReadOnlyList<Source> winches, IReadOnlyList<Shot> shots, double dt, double volume, string locks)
    {
        if (_load.TryPeek(out var next) && files.Preload(next)) _load.Dequeue();       // one a tick: a class is there after less than a second, and no tick waits for the disk
        if (_weights.Length < winches.Count) (_weights, _who) = (new double[winches.Count * 2], new SoundRules.Voice[winches.Count * 2]);
        for (int i = 0; i < winches.Count; i++)
        {
            var w = winches[i];
            if (_loaded.Add(w.Kind)) foreach (string name in table.Of(w.Kind)) _load.Enqueue(name);
            var motor = table.Takes("motor_in_loop", w.Kind)[0];
            // where it is heard from: the winch, the head, and the places on a long cable that make a sound now
            double weight = Math.Max(Near(w.Nodes[0]), Near(w.Nodes[^1]));
            if (w.Heard.Gain[(int)Loop.CableStrain] > .001) weight = Math.Max(weight, Near(w.At(Place.Tense, default)));
            if (Math.Max(w.Heard.Gain[(int)Loop.ScrapeMetal], w.Heard.Gain[(int)Loop.ScrapeGround]) > .001) weight = Math.Max(weight, Near(w.At(Place.Contact, default)));
            _weights[i] = weight;
            double Near(Vector3D at) => SoundTable.Away((at - listener.Position).Length(), motor.Near, 1.5 * motor.Far);
        }
        double share = SoundRules.Voices(_weights.AsSpan(0, winches.Count), _who);
        _share += (share - _share) * (1 - Math.Exp(-dt / .4));        // one that joins does not turn the others down at once
        float all = (float)(volume * _share);

        foreach (var w in _winches.Values) w.Seen = false;
        for (int i = 0; i < winches.Count; i++)
        {
            var source = winches[i];
            if (!_winches.TryGetValue(source.Id, out var w)) _winches[source.Id] = w = new();
            w.Seen = true;
            for (int l = 0; l < w.Loops.Length; l++)
            {
                double gain = source.Heard.Gain[l];
                bool may = _who[i] == SoundRules.Voice.All || _who[i] == SoundRules.Voice.Motor && l <= (int)Loop.MotorLoad;
                ref var channel = ref w.Loops[l];
                if (gain <= .001 || !may || all <= 0) { Quiet(ref channel, Fade); continue; }
                var file = table.Takes(SoundRules.Names[l], source.Kind)[0];
                var at = Seen(source.At(file.From, default), listener);
                if (Far(at) >= file.Far * (FmodSounds.Playing(channel) ? 1.05 : 1)) { Quiet(ref channel, Fade); continue; }
                float loud = (float)(gain * file.Volume) * all, high = (float)source.Heard.Pitch[l];
                if (FmodSounds.Playing(channel))
                {
                    channel.setVolume(loud);
                    channel.setPitch(high);
                    FmodSounds.Move(channel, at);
                }
                else
                {
                    channel = files.PlaySpatial(file.Name, loud, high, at, file.Near, file.Far, _random.NextDouble() * file.Seconds);
                    FmodSounds.Start(channel, default, .05f);
                }
            }
        }
        foreach (var (id, w) in _winches)
            if (!w.Seen) { for (int l = 0; l < w.Loops.Length; l++) Quiet(ref w.Loops[l], .3f); _winches.Remove(id); }      // taken away: what it said last is heard to its end

        for (int i = _singles.Count - 1; i >= 0; i--)
        {
            var s = _singles[i];
            if (!FmodSounds.Playing(s.Channel) && !FmodSounds.Playing(s.Event)) { _singles.RemoveAt(i); continue; }
            var from = s.At;
            for (int k = 0; k < winches.Count; k++) if (winches[k].Id == s.Winch && s.From != Place.Break) from = winches[k].At(s.From, default);
            var at = Seen(from, listener);
            if (s.Channel.hasHandle()) FmodSounds.Move(s.Channel, at); else FmodSounds.Move(s.Event, at);
            _singles[i] = s with { At = from };
        }
        if (all > 0) foreach (var shot in shots) Play(shot, listener, winches, all, locks);
    }

    private void Play(Shot shot, WorldTransform listener, IReadOnlyList<Source> winches, float all, string locks)
    {
        Source? source = null;
        foreach (var w in winches) if (w.Id == shot.Winch) source = w;
        bool native = shot.Name is SoundRules.GameReady or SoundRules.GameLock or SoundRules.GameUnlock;
        var takes = native ? [] : table.Takes(shot.Name, shot.Kind);
        var from = native ? Place.Head : takes.Length > 0 ? takes[0].From : Place.Break;
        if (source == null && from != Place.Break || !native && takes.Length == 0 || _singles.Count >= MostSingles && from != Place.Break) return;
        var place = source?.At(from, shot.At) ?? shot.At;
        var at = Seen(place, listener);
        if (native)
        {
            if (Game(shot, locks) is not { } g || Far(at) > 20) return;
            var instance = FmodSounds.PlayEvent(g.Path, g.Parameter, g.Label, g.Volume * all, at);
            if (instance.isValid()) _singles.Add(new(shot.Winch, from, place, default, instance));
            return;
        }
        if (Far(at) >= takes[0].Far) return;
        // never the same take twice in a row, and never quite the same
        string? last = null;
        if (source != null && _winches.TryGetValue(shot.Winch, out var winch)) winch.Last.TryGetValue(shot.Name, out last); else winch = null;
        var free = takes.Length > 1 ? takes.Where(t => t.Name != last).ToArray() : takes;
        var file = free[_random.Next(free.Length)];
        if (winch != null) winch.Last[shot.Name] = file.Name;
        float loud = (float)(file.Volume * shot.Level * Math.Pow(10, (_random.NextDouble() * 1.5 - 1) / 20)) * all, high = (float)Math.Pow(2, (_random.NextDouble() - .5) / 12);
        var channel = files.PlaySpatial(file.Name, loud, high, at, file.Near, file.Far);
        if (!channel.hasHandle()) return;
        FmodSounds.Start(channel, default, 0);
        _singles.Add(new(shot.Winch, from, place, channel, default));
    }

    /// <summary>
    /// The game's own sound for it, as its magnetic plate or its connector plays it. Played from the installed game: nothing of it is in the plugin. Locking and letting go come together with a
    /// sound of ours, so they are 3 dB down; "ready" is alone, the quietest of all, and stands against a magnet that is louder on the bigger heads.
    /// </summary>
    private static (string Path, string Parameter, string Label, float Volume)? Game(Shot shot, string locks)
    {
        float volume = shot.Name != SoundRules.GameReady ? .7f : shot.Kind switch { CableKind.Light => 1f, CableKind.Medium => 1.25f, _ => 1.6f };
        return locks switch
        {
            "MagneticPlate" => ("event:/SFX/Block/LandingGear", "ready_lock_unlock", shot.Name switch { SoundRules.GameReady => "ready", SoundRules.GameLock => "lock", _ => "unlock" }, volume),
            "Connector" => ("event:/SFX/Block/Connector", "Connector", shot.Name switch { SoundRules.GameReady => "alligned", SoundRules.GameLock => "lock", _ => "unlock" }, volume),
            _ => null,
        };
    }

    /// <summary>All of it fades away: the game is paused, the world is left, or the sound is switched off.</summary>
    public void Silence(float fade)
    {
        foreach (var w in _winches.Values)
            for (int l = 0; l < w.Loops.Length; l++) Quiet(ref w.Loops[l], fade);
        foreach (var s in _singles)
            if (s.Channel.hasHandle()) FmodSounds.FadeOut(s.Channel, fade); else s.Event.stop(STOP_MODE.ALLOWFADEOUT);
        _singles.Clear();
        _winches.Clear();
    }

    /// <summary>The sound system they were made with is gone (<see cref="FmodSounds.Renewed"/>): nothing of it is touched any more.</summary>
    public void Forget()
    {
        _winches.Clear();
        _singles.Clear();
        _load.Clear();
        _loaded.Clear();
    }

    public bool Loaded => _loaded.Count > 0;

    /// <summary>Frees the files; they load again when a winch is there. Only after <see cref="Silence"/> has faded.</summary>
    public int Unload()
    {
        _load.Clear();
        _loaded.Clear();
        return files.Unload();
    }

    private static void Quiet(ref Channel channel, float fade)
    {
        if (channel.hasHandle()) FmodSounds.FadeOut(channel, fade);
        channel = default;
    }

    private static VECTOR Seen(Vector3D at, WorldTransform listener) { var p = WorldTransform.TransformInv(at, listener); return new VECTOR { x = (float)p.X, y = (float)p.Y, z = (float)p.Z }; }
    private static double Far(VECTOR p) => Math.Sqrt((double)p.x * p.x + (double)p.y * p.y + (double)p.z * p.z);
}
