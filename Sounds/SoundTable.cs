using System.Text.Json;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Sounds;

/// <summary>Where a sound comes from.</summary>
internal enum Place { Winch, Head, Tense, Contact, Break }

/// <summary>One sound file: how loud, how long, and from how near to how far it is heard, m.</summary>
internal sealed record SoundFile(string Name, float Volume, float Near, float Far, double Seconds, Place From);

/// <summary>tools/sound/sounds.json, which is written together with the files and built into the plugin.</summary>
internal sealed class SoundTable
{
    private readonly Dictionary<(string Sound, CableKind Kind), SoundFile[]> _files = [];

    public SoundTable(string json)
    {
        using var all = JsonDocument.Parse(json);
        foreach (var sound in all.RootElement.EnumerateObject().GroupBy(x => (x.Value.GetProperty("sound").GetString()!, Enum.Parse<CableKind>(x.Value.GetProperty("cls").GetString()!, true))))
            _files[sound.Key] = [.. sound.Select(x => new SoundFile(x.Name, x.Value.GetProperty("volume").GetSingle(), x.Value.GetProperty("near").GetSingle(), x.Value.GetProperty("far").GetSingle(), x.Value.GetProperty("seconds").GetDouble(),
                x.Value.GetProperty("source").GetString() switch { "winch" => Place.Winch, "head" => Place.Head, "cable contact" => Place.Contact, "breaking point" => Place.Break, "cable, most tense place" => Place.Tense, var other => throw new FormatException($"unknown place '{other}' of {x.Name}") }))];
    }

    public static SoundTable Built()
    {
        using var stream = typeof(SoundTable).Assembly.GetManifestResourceStream("sounds.json") ?? throw new InvalidOperationException("sounds.json is not in the plugin");
        return new(new StreamReader(stream).ReadToEnd());
    }

    /// <summary>All takes of a sound; none if it is not one of the plugin's.</summary>
    public SoundFile[] Takes(string sound, CableKind kind) => _files.TryGetValue((sound, kind), out var files) ? files : [];
    public IEnumerable<string> Of(CableKind kind) => _files.Where(x => x.Key.Kind == kind).SelectMany(x => x.Value).Select(x => x.Name);
    public int Count => _files.Values.Sum(x => x.Length);

    /// <summary>What is left of a sound at this distance: as FMOD's tapered inverse rolloff has it.</summary>
    public static double Away(double distance, double near, double far) => distance >= far ? 0 : Math.Min(1, near / Math.Max(distance, 1e-3)) * (1 - Math.Pow(Math.Max(0, (distance - near) / (far - near)), 4));
}
