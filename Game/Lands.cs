using System.Runtime.InteropServices;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.GameSystems.Queries;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Colliders;
using Keen.VRage.Physics.Queries;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// The ground: planets, asteroids and boulders are all made of the same pieces, 31 m apart, each a body of its own that never moves. Everything that is turned
/// the same way is read as one surface, across the borders of the pieces, in cells of a few metres, and kept for all cables together. The engine is asked again
/// only for the cells of a piece that somebody has dug in; and what is the same there as before stays the same object, so a cable next to a hole does not notice.
/// Only engine types: the bench compiles this file too.
/// </summary>
/// <param name="news">Says where the ground has changed. What it knows nothing of is read anew twice a second.</param>
internal sealed class Lands(Scene scene, IPhysics physics, GroundNews? news = null)
{
    private const double Cell = 4;
    /// <summary>A triangle has its corners in cells of 1 m that touch: its neighbours reach no further than this past it, m.</summary>
    private const double Beside = 2.05;
    /// <summary>What no cable was near for so many ticks is forgotten.</summary>
    private const int Forgets = 600;
    private const int Stale = 30;
    /// <summary>So many known cells are read again in a tick at most.</summary>
    private const int MostAgain = 24;

    internal sealed class Piece
    {
        public required DEntity Body;
        public required IVoxelCollider Shape;
        public required WorldTransform Place;
        public required Land Of;
        /// <summary>Where its own coordinates begin in those of the whole surface, and how far it reaches there.</summary>
        public Vector3D At, Min, Max;
        public int Used;
        /// <summary>Somebody says when it changes.</summary>
        public bool Told;
    }

    /// <summary>All pieces that are turned the same way.</summary>
    internal sealed class Land(Lands all, in WorldTransform place) : IShapes
    {
        private sealed class Part { public Hull[] Hulls = []; public ulong Raw; public int Until, Used; public bool Read; }
        public readonly Vector3D Origin = place.Position, X = Way(new(1, 0, 0), place), Y = Way(new(0, 1, 0), place), Z = Way(new(0, 0, 1), place);
        public readonly List<Piece> Pieces = [];
        private readonly Dictionary<(int, int, int), Part> _cells = [];
        private readonly Dictionary<ulong, Hull> _known = [];
        private static Vector3D Way(Vector3 v, in WorldTransform place) => (Vector3D)WorldTransform.TransformDirection(v, place);
        public Vector3D In(in Vector3D p) { var d = p - Origin; return new(Vector3D.Dot(d, X), Vector3D.Dot(d, Y), Vector3D.Dot(d, Z)); }
        public bool Fits(in WorldTransform p) => Vector3D.Dot(X, Way(new(1, 0, 0), p)) > 1 - 1e-12 && Vector3D.Dot(Y, Way(new(0, 1, 0), p)) > 1 - 1e-12;

        public int Version { get; private set; }
        public bool Near(in Vector3D min, in Vector3D max, List<Hull> into)
        {
            long stamp = ++all._stamp;
            bool final = true;
            for (int x = (int)Math.Floor(min.X / Cell); x <= (int)Math.Floor(max.X / Cell); x++)
                for (int y = (int)Math.Floor(min.Y / Cell); y <= (int)Math.Floor(max.Y / Cell); y++)
                    for (int z = (int)Math.Floor(min.Z / Cell); z <= (int)Math.Floor(max.Z / Cell); z++)
                    {
                        ref var part = ref CollectionsMarshal.GetValueRefOrAddDefault(_cells, (x, y, z), out _);
                        part ??= new();
                        part.Used = all._tick;
                        // What is not known yet is needed now. What has changed can wait for a few ticks if it is much: one hole makes all of a piece's cells due.
                        if (all._tick >= part.Until && (!part.Read || all._again++ < MostAgain)) Fetch(part, new Vector3D(x, y, z) * Cell, (x * 7 + y * 13 + z * 29) & 15);
                        final &= part.Until == int.MaxValue;
                        foreach (var hull in part.Hulls)
                            if (hull.Seen != stamp && hull.Min.X <= max.X && hull.Min.Y <= max.Y && hull.Min.Z <= max.Z && hull.Max.X >= min.X && hull.Max.Y >= min.Y && hull.Max.Z >= min.Z) { hull.Seen = stamp; into.Add(hull); }
                    }
            return final;
        }

        private void Fetch(Part part, in Vector3D corner, int turn)
        {
            all.Fetched++;
            Vector3D end = corner + new Vector3D(Cell), room = new(Beside), min = corner - room, max = end + room;
            var raw = all._raw;
            raw.Clear();
            bool told = true, gone = false;
            foreach (var piece in Pieces)
            {
                if (piece.Max.X < min.X || piece.Min.X > max.X || piece.Max.Y < min.Y || piece.Min.Y > max.Y || piece.Max.Z < min.Z || piece.Min.Z > max.Z) continue;
                if (!all.Here(piece)) { gone = true; continue; }        // the game throws the shape away with the piece: asking it then would end the process
                told &= piece.Told;
                using var keys = new Buffer<SubColliderKey>(256, Allocator.Heap, "SE2TetherWorks.Land");
                piece.Shape.QueryAabb(keys, new BoundingBox((Vector3)(min - piece.At), (Vector3)(max - piece.At)), CollisionPreset.Default);
                foreach (var key in keys)
                {
                    if (!piece.Shape.GetSubColliderOrTriangle(key, out _, out var t, out _)) continue;
                    Vector3D a = piece.At + (Vector3D)t.V0, b = piece.At + (Vector3D)t.V1, c = piece.At + (Vector3D)t.V2;
                    raw.Add((a, b, c));
                    if (t.IsQuad) raw.Add((a, c, piece.At + (Vector3D)t.V3));
                }
            }
            part.Until = gone ? all._tick + 1 : told ? int.MaxValue : all._tick + Stale + turn;      // not all in the same tick, where nobody says when something changes
            ulong sum = 14695981039346656037 + (ulong)raw.Count;
            foreach (ref readonly var x in MemoryMarshal.Cast<(Vector3D, Vector3D, Vector3D), ulong>(CollectionsMarshal.AsSpan(raw))) { sum = (sum ^ x) * 1099511628211; sum ^= sum >> 32; }
            if (part.Read && part.Raw == sum) return;
            (part.Read, part.Raw) = (true, sum);
            all.Made++;
            var land = all._land;
            land.Clear();
            foreach (var (a, b, c) in raw) land.Add(a, b, c);
            var found = new List<Hull>();
            for (int i = 0; i < land.Count; i++)
            {
                if (!land.Touches(i, corner, end)) continue;
                ref var hull = ref CollectionsMarshal.GetValueRefOrAddDefault(_known, land.Id(i), out _);
                found.Add(hull ??= land.Make(i));
            }
            part.Hulls = [.. found];
        }

        /// <summary>Something is different there: ask the engine again before it is used the next time.</summary>
        public void Changed(in Vector3D min, in Vector3D max)
        {
            bool any = false;
            foreach (var ((x, y, z), part) in _cells)
            {
                Vector3D low = new Vector3D(x, y, z) * Cell - new Vector3D(Beside), high = low + new Vector3D(Cell + 2 * Beside);
                if (low.X <= max.X && low.Y <= max.Y && low.Z <= max.Z && high.X >= min.X && high.Y >= min.Y && high.Z >= min.Z) (part.Until, any) = (0, true);
            }
            if (any) Version++;     // else somebody digs far away, and every cable on this ground would gather all anew
        }

        public void Tidy()
        {
            int before = _cells.Count;
            foreach (var (at, part) in _cells) if (all._tick - part.Used > Forgets) _cells.Remove(at);
            if (_cells.Count == before && _known.Count < 4 * before * 64) return;
            var used = new HashSet<Hull>();
            foreach (var part in _cells.Values) used.UnionWith(part.Hulls);
            foreach (var (id, hull) in _known) if (!used.Contains(hull)) _known.Remove(id);
        }
    }

    private readonly Dictionary<DEntity, Piece> _pieces = [];
    private readonly List<Land> _lands = [];
    private readonly List<(Vector3D, Vector3D, Vector3D)> _raw = [];
    private readonly Hull.Land _land = new();
    private int _tick, _again;
    private long _stamp;
    /// <summary>For the readings: cells asked of the engine so far, those of them that were new or different, and pieces of ground known now.</summary>
    public int Fetched { get; private set; }
    public int Made { get; private set; }
    public int Known => _pieces.Count;
    public GroundNews? News => news;
    /// <summary>Has the ground in this box changed in this tick? Who looks for pieces only now and then has to look at once.</summary>
    public bool Changed(in Vector3D min, in Vector3D max) => news?.Changed(min, max) == true;

    /// <summary>Once per tick, before the cables.</summary>
    public void Next(int tick)
    {
        (_tick, _again) = (tick, 0);
        news?.Next();
        if (news is { Fresh.Count: > 0 })
        {
            foreach (var (_, piece) in _pieces)
                if (!Here(piece)) Drop(piece);
            foreach (var where in news.Fresh)
                foreach (var land in _lands)
                {   // a box in the world, however the ground is turned
                    var middle = land.In(where.Center);
                    var half = where.HalfExtents;
                    Vector3D Along(in Vector3D x) => new(Math.Abs(x.X), Math.Abs(x.Y), Math.Abs(x.Z));
                    var reach = new Vector3D(Vector3D.Dot(Along(land.X), half), Vector3D.Dot(Along(land.Y), half), Vector3D.Dot(Along(land.Z), half));
                    land.Changed(middle - reach, middle + reach);
                }
        }
        if (tick % 60 != 0) return;
        foreach (var (body, piece) in _pieces)
            if (tick - piece.Used > Forgets || !Here(piece)) Drop(piece);
        foreach (var land in _lands) land.Tidy();
        _lands.RemoveAll(l => l.Pieces.Count == 0);
        if (_pieces.Count == 0) news?.Forget(); else news?.Tidy(_pieces.Keys.Select(p => new DEntityContext(scene, p)));
    }

    public void Forget()
    {
        news?.Forget();
        _pieces.Clear(); _lands.Clear();
    }

    private bool Here(Piece p)
    {
        if (!scene.Lives(p.Body)) return false;
        try { if (!ReferenceEquals(physics.GetBodyCollider(p.Body), p.Shape)) return false; }
        catch (Exception) { return false; }     // the body is gone and its entity not yet: the engine only knows a failed check for that (GetBodyCollider, 4.1.1.97)
        return new DEntityContext(scene, p.Body).Get<WorldTransform>().Position == p.Place.Position;
    }

    private void Drop(Piece p)
    {
        _pieces.Remove(p.Body);
        p.Of.Pieces.Remove(p);
        p.Of.Changed(p.Min, p.Max);
    }

    /// <summary>The pieces of ground that may be in this box. Asked of the engine: now and then, and when something has changed.</summary>
    public void Find(in BoundingBoxD box, List<Piece> into)
    {
        using var bodies = new Buffer<DEntity>(16, Allocator.Heap, "SE2TetherWorks.Lands");
        Search(physics, box, bodies);
        foreach (var body in bodies)
        {
            if (!scene.Lives(body) || !new DEntityContext(scene, body).Has<WorldTransform>() || physics.GetBodyCollider(body) is not IVoxelCollider shape) continue;
            if (_pieces.TryGetValue(body, out var piece) && !Here(piece)) { Drop(piece); piece = null; }
            piece ??= Add(body, shape);
            if (!into.Contains(piece)) into.Add(piece);
        }
    }

    /// <summary>
    /// The triangles in this box as they are in this tick, for who asks seldom: a magnet that looks for ground, and a head that has to know whether its ground is still there.
    /// The pieces found count as used, and are listened to from then on.
    /// </summary>
    /// <param name="of">Which of the pieces each triangle belongs to.</param>
    public void Read(in BoundingBoxD box, Soil into, List<Piece> of, List<Piece> pieces)
    {
        into.Clear(); of.Clear(); pieces.Clear();
        Find(box, pieces);
        foreach (var piece in pieces)
        {
            piece.Used = _tick;
            Triangles(piece.Shape, piece.Place, box, (_, a, b, c) => { int before = into.Count; into.Add(a, b, c); if (into.Count > before) of.Add(piece); });
        }
    }

    /// <summary>The triangles of a piece near a box in the world, in the world.</summary>
    public static void Triangles(IVoxelCollider shape, WorldTransform place, in BoundingBoxD box, Action<SubColliderKey, Vector3D, Vector3D, Vector3D> found)
    {
        var middle = (Vector3)WorldTransform.TransformInv(box.Center, place);
        var half = new Vector3((float)box.HalfExtents.Length());        // turned any way
        using var keys = new Buffer<SubColliderKey>(64, Allocator.Heap, "SE2TetherWorks.Terrain");
        shape.QueryAabb(keys, new BoundingBox(middle - half, middle + half), CollisionPreset.Default);
        foreach (var key in keys)
        {
            if (!shape.GetSubColliderOrTriangle(key, out _, out var t, out _)) continue;
            Vector3D At(Vector3 corner) => WorldTransform.Transform((Vector3D)corner, place);
            found(key, At(t.V0), At(t.V1), At(t.V2));
            if (t.IsQuad) found(key, At(t.V0), At(t.V2), At(t.V3));
        }
    }

    /// <summary>
    /// The bodies whose bounds are in a box. The engine's plain search in a box (IPhysics.QueryAABB) forgets that a body is turned if nothing moves near it, and
    /// then misses three of four places on a turned asteroid; its search around a point does not see ground at all. A box that is moved a little finds all
    /// (4.1.1.97, test LandFound).
    /// </summary>
    public static void Search(IPhysics physics, in BoundingBoxD box, BufferReference<DEntity> bodies)
    {
        var way = new Vector3(0, 0.01f, 0);
        physics.CastAABB(bodies, new AABBCastArgs(box, way) { BoundingBox = box, Direction = way }, CollisionPreset.Default);
    }

    private Piece Add(DEntity body, IVoxelCollider shape)
    {
        var context = new DEntityContext(scene, body);
        var place = context.Get<WorldTransform>();
        Land? land = null;
        foreach (var l in _lands) if (l.Fits(place)) { land = l; break; }
        if (land == null) _lands.Add(land = new Land(this, place));
        var at = land.In(place.Position);
        var half = new Vector3D((shape.Size / 2.0 + 1) * shape.Scale);
        var piece = new Piece { Body = body, Shape = shape, Place = place, Of = land, At = at, Min = at - half, Max = at + half };
        piece.Told = news?.Follow(context) == true;
        land.Pieces.Add(piece);
        land.Pieces.Sort((a, b) => a.At.X != b.At.X ? a.At.X.CompareTo(b.At.X) : a.At.Y != b.At.Y ? a.At.Y.CompareTo(b.At.Y) : a.At.Z.CompareTo(b.At.Z));      // the same triangles always in the same order
        land.Changed(piece.Min, piece.Max);
        return _pieces[body] = piece;
    }

    /// <summary>Is this piece still there? Then it counts as used.</summary>
    public bool Use(Piece p)
    {
        if (p.Used == _tick) return true;
        if (!Here(p)) { if (_pieces.ContainsKey(p.Body)) Drop(p); return false; }
        p.Used = _tick;
        return true;
    }
}
