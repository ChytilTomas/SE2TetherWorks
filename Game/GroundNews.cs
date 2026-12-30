using Keen.VRage.Core;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Game;

/// <summary>
/// Where the ground has changed. The game tells it for every planet, asteroid and boulder, after each change of a piece's shape and when a piece comes or goes
/// (VoxelPhysicsComponent.OnVoxelPhysicsChunkChanged, 4.1.1.97), whoever dug or built there. One place listens, for all who have to know: the surfaces that cables lie on
/// (<see cref="Lands"/>), and heads that hold on to ground (<see cref="Magnet"/>). It says which piece, not which triangles: who hears it looks again.
/// Only engine types: the bench compiles this file too.
/// </summary>
/// <param name="whole">The planet or asteroid a piece belongs to, if that can say when a piece changes.</param>
/// <param name="listens">Calls back with where it changed, in the world, from any thread. Null: it cannot.</param>
internal sealed class GroundNews(Func<DEntityContext, object?> whole, Func<object, Action<BoundingBoxD>, IDisposable?> listens)
{
    private readonly Dictionary<object, IDisposable> _heard = [];
    private readonly List<BoundingBoxD> _coming = [], _fresh = [];

    /// <summary>What has changed since the last tick, as boxes in the world.</summary>
    public IReadOnlyList<BoundingBoxD> Fresh => _fresh;
    /// <summary>For the readings: how many changes were told so far, how many planets and asteroids are listened to, and how many pieces belong to nothing that tells.</summary>
    public int Told { get; private set; }
    public int Listening => _heard.Count;
    public int Silent { get; private set; }

    /// <summary>Listens to what this piece of ground belongs to. False: nobody will say when it changes, and who uses it has to look again now and then.</summary>
    public bool Follow(DEntityContext piece)
    {
        if (whole(piece) is { } of)
        {
            if (_heard.ContainsKey(of)) return true;
            if (listens(of, where => { lock (_coming) if (!_coming.Contains(where)) _coming.Add(where); }) is { } told) { _heard[of] = told; return true; }
        }
        Silent++;
        return false;
    }

    /// <summary>Once per tick, before anybody asks.</summary>
    public void Next()
    {
        _fresh.Clear();
        lock (_coming) { _fresh.AddRange(_coming); _coming.Clear(); }
        Told += _fresh.Count;
    }

    /// <summary>Now and then: nobody listens any longer to a planet or an asteroid of which no piece is in use, and those that are gone are let go.</summary>
    /// <param name="used">The pieces of ground that are in use, all alive.</param>
    public void Tidy(IEnumerable<DEntityContext> used)
    {
        var of = new HashSet<object>();
        foreach (var piece in used) if (whole(piece) is { } one) of.Add(one);
        foreach (var (one, told) in _heard)
            if (!of.Contains(one)) { told.Dispose(); _heard.Remove(one); }
    }

    /// <summary>Has the ground in this box changed in this tick?</summary>
    public bool Changed(in Vector3D min, in Vector3D max)
    {
        foreach (var b in _fresh)
            if (b.Min.X <= max.X && b.Min.Y <= max.Y && b.Min.Z <= max.Z && b.Max.X >= min.X && b.Max.Y >= min.Y && b.Max.Z >= min.Z) return true;
        return false;
    }

    /// <summary>Nobody uses any ground: no longer listens.</summary>
    public void Forget()
    {
        foreach (var t in _heard.Values) t.Dispose();
        _heard.Clear(); _fresh.Clear();
        lock (_coming) _coming.Clear();
    }
}
