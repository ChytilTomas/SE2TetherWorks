using System.Diagnostics;
using Keen.VRage.Core;
using Keen.VRage.Core.Render;
using Keen.VRage.Core.Render.Data;
using Keen.VRage.Core.Render.Materials;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Utils;
using Keen.VRage.Render.Contracts;
using Keen.VRage.Render.Data;
using Keen.VRage.Render.Data.VertexFormat;
using Keen.VRage.Render.EngineComponents;
using SE2Core;
using SE2TetherWorks.Looks;

namespace SE2TetherWorks.Game;

/// <summary>
/// The steel ropes of all classes: a tube (<see cref="RopeMesh"/>) with the material Assets/Cable, given to the game as it draws its own throwing arc. A mesh is only made anew when the cable has
/// changed its shape or the eye its place by more than can be seen; a cable that travels, swings or turns is moved as a whole (<see cref="RopeFrame"/>), so the game knows its motion. Client thread. A picture only.
/// A far cable is drawn thicker than it is, or it could not be seen; its shadow is thrown by a second tube as thin as the real one.
/// </summary>
internal static class CableLook
{
    private static readonly Guid Steel = new("3ce596e6-c842-5efe-8b35-dec1401d609d");      // tools/rope/texture.py
    /// <summary>The eye may move by this share of its distance before the detail is dealt out anew; less on the ground, where the cable is drawn nearer to the eye.</summary>
    private const double EyeMoves = .04, EyeMovesOnGround = .012;

    private sealed class Rope
    {
        public RootEntity Root; public ModelEntity Entity, Shadow; public RuntimeModel Model, ShadowModel; public bool Made, Seen, Lifted;
        public RopeFrame Frame; public Vector3D[] Points = []; public int Count; public Vector3D Eye; public Vector3 Side, Asked; public double Nearest, Radius, Pixel; public int Triangles;      // points, eye and side as the model has them
    }
    private static readonly Dictionary<(int Id, int Part), Rope> Ropes = [];
    private static readonly List<(int, int)> Left = [];
    private static readonly RopeMesh Mesh = new();
    private static double[] _nearer = new double[64];
    private static Vector3D[] _local = new Vector3D[64];
    private static VertexFormatPositionUV0Packed[] _places = new VertexFormatPositionUV0Packed[4096];
    private static VertexFormatNormalTangentPacked[] _ways = new VertexFormatNormalTangentPacked[4096];
    private static MaterialDefinition? _steel;
    private static bool _noSteel;

    /// <summary>The ropes are drawn; without the material the lines are.</summary>
    public static bool Ready
    {
        get
        {
            if (_steel == null && !_noSteel)
            {
                if (Singleton<DefinitionManager>.Instance.TryGetDefinition<MaterialDefinition>(Steel, out var steel))
                {
                    _steel = steel;
                    return true;
                }
                _noSteel = true;
                Log.Write($"The material of the cables ({Steel}) is not there: they are drawn as lines");
            }
            return _steel != null;
        }
    }

    public static void Begin()
    {
        foreach (var rope in Ropes.Values)
            rope.Seen = false;
        var render = RenderEngineComponent.Instance.RenderContracts;
        double pixel = 2 * Math.Tan(render.GetSettings().CameraFov / 2) / Math.Max(1, render.GetRenderSystem().DisplaySettings.Resolution.Y);      // the angle up and down, although the renderer calls it FovH: its projection takes it for y
        Mesh.Pixel = pixel is > 1e-5 and < .01 ? pixel : .00117;
    }

    /// <param name="part">0 for a cable, from 1 for the parts of a broken one.</param>
    /// <param name="node">For each point the solver's node next to it; null when the points are the nodes.</param>
    /// <param name="side">Across the rope, turning with the head; null: as it was.</param>
    public static void Show(RenderContracts render, int id, int part, Vector3D[] points, int[]? node, Bumps.Place[] onGround, Bumps.Heights heights, double radius, Vector3? side, Vector3D eye)
    {
        if (points.Length < 2 || _steel == null)
            return;
        if (!Ropes.TryGetValue((id, part), out var rope))
            Ropes[(id, part)] = rope = new() { Side = new Vector3(0, 1, 0) };
        rope.Seen = true;
        var was = rope.Frame;
        rope.Frame.Follow(points);
        if (_local.Length < points.Length) _local = new Vector3D[points.Length * 2];
        var local = _local.AsSpan(0, points.Length);
        for (int i = 0; i < points.Length; i++) local[i] = rope.Frame.Into(points[i]);
        var eyeThere = rope.Frame.Into(eye); Vector3? across = side is { } s ? rope.Frame.Into(s) : null;
        if (rope.Made && Same(rope, local, radius, across, eyeThere))
        {
            if (was.Origin != rope.Frame.Origin || was.Turn != rope.Frame.Turn)
                rope.Root.UpdateTransform(new WorldTransform(rope.Frame.Origin, rope.Frame.Turn));
            return;
        }
        long began = Stopwatch.GetTimestamp();

        // the ground as it is drawn may stand out of the real one (Bumps)
        bool lifted = false;
        if (onGround.Length > 0)
        {
            if (_nearer.Length < points.Length) _nearer = new double[points.Length * 2];
            for (int i = 0; i < points.Length; i++)
            {
                int k = node == null ? i : i < node.Length ? node[i] : -1;
                lifted |= (_nearer[i] = k >= 0 && k < onGround.Length ? Bumps.Nearer(points[i], onGround[k], eye, heights) : 0) > 0;
            }
        }
        rope.Side = across ?? rope.Side;
        Mesh.Build(local, lifted ? _nearer.AsSpan(0, points.Length) : [], radius, eyeThere, default, ref rope.Side);
        if (Mesh.IndexCount == 0)
        {
            rope.Seen = false;      // too short to be anything
            return;
        }
        int triangles = Mesh.IndexCount / 3;
        var model = Model(render);
        Mesh.Build(local, lifted ? _nearer.AsSpan(0, points.Length) : [], radius, eyeThere, default, ref rope.Side, real: true);
        Put(render, rope, model, Model(render));
        if (rope.Points.Length < points.Length) rope.Points = new Vector3D[points.Length * 2];
        local.CopyTo(rope.Points);
        (rope.Count, rope.Eye, rope.Radius, rope.Lifted, rope.Asked, rope.Nearest, rope.Pixel, rope.Triangles) = (points.Length, eyeThere, radius, lifted, across ?? default, Mesh.Nearest, Mesh.Pixel, triangles);
        double took = Stopwatch.GetElapsedTime(began).TotalMicroseconds;
        (_made, _all, _most) = (_made + 1, _all + took, Math.Max(_most, took));
    }

    private static bool Same(Rope rope, ReadOnlySpan<Vector3D> points, double radius, Vector3? side, Vector3D eye)
    {
        if (rope.Count != points.Length || rope.Radius != radius || ((side ?? default) - rope.Asked).LengthSquared() > 1e-4f || Math.Abs(Mesh.Pixel / rope.Pixel - 1) > EyeMoves)
            return false;
        double may = (rope.Lifted ? EyeMovesOnGround : EyeMoves) * rope.Nearest;
        if ((eye - rope.Eye).LengthSquared() > may * may)
            return false;
        double still = Math.Max(5e-5, .1 * Mesh.Pixel * rope.Nearest);
        still *= still;
        for (int i = 0; i < points.Length; i++)
            if ((points[i] - rope.Points[i]).LengthSquared() > still)
                return false;
        return true;
    }

    private static RuntimeModel Model(RenderContracts render)
    {
        int n = Mesh.VertexCount;
        if (_places.Length < n)
            (_places, _ways) = (new VertexFormatPositionUV0Packed[Mesh.Vertices.Length], new VertexFormatNormalTangentPacked[Mesh.Vertices.Length]);
        for (int i = 0; i < n; i++)
        {
            ref readonly var v = ref Mesh.Vertices[i];
            _places[i] = new(v.At, v.Uv);
            _ways[i] = new(v.Normal, new Vector4(v.Along.X, v.Along.Y, v.Along.Z, 1));
        }
        var mesh = new RuntimeMeshData<VertexFormatPositionUV0Packed, VertexFormatNormalTangentPacked, VertexFormatNull>("TetherWorks cable", n, Mesh.IndexCount);
        mesh.VertexStream0.AddRange(_places.AsSpan(0, n));
        mesh.VertexStream1.AddRange(_ways.AsSpan(0, n));
        mesh.Indices.AddRange(Mesh.Indices.AsSpan(0, Mesh.IndexCount));
        mesh.AABB = new BoundingBox(Mesh.Min, Mesh.Max);
        mesh.SubParts.Add(new IRuntimeMeshData.SubPart { Name = "SteelRope", IndexStart = 0, IndicesCount = Mesh.IndexCount, Material = _steel! });
        return render.CreateRuntimeModel(mesh, RenderRuntimeDataType.Unknown);      // the renderer frees the data when it has it
    }

    // The renderer leaves what has the character's flag out of the sun's shadow (the engineer has a small shadow map of his own): that is all it does here. The other one is seen by the sun only.
    private const RenderFlags NoShadow = RenderFlags.Visible | RenderFlags.ThirdPersonCharacter, OnlyShadow = RenderFlags.Visible | RenderFlags.HideInMainView;

    private static void Put(RenderContracts render, Rope rope, RuntimeModel model, RuntimeModel shadow)
    {
        var place = new WorldTransform(rope.Frame.Origin, rope.Frame.Turn);
        if (!rope.Made)
        {
            rope.Root = render.CreateRootEntity("TetherWorks cable", place);
            rope.Entity = render.CreateModelEntity("TetherWorks cable", model, RelativeTransform.Identity, rope.Root, NoShadow);
            rope.Shadow = render.CreateModelEntity("TetherWorks cable's shadow", shadow, RelativeTransform.Identity, rope.Root, OnlyShadow);
            rope.Made = true;
        }
        else
        {
            rope.Root.UpdateTransform(place);
            rope.Entity.UpdateModel(model);
            rope.Shadow.UpdateModel(shadow);
            rope.Model.Dispose();
            rope.ShadowModel.Dispose();
        }
        (rope.Model, rope.ShadowModel) = (model, shadow);
    }

    /// <summary>Takes away what was not shown since <see cref="Begin"/>.</summary>
    public static void End()
    {
        Left.Clear();
        foreach (var (key, rope) in Ropes)
            if (!rope.Seen)
                Left.Add(key);
        foreach (var key in Left)
            if (Ropes.Remove(key, out var rope))
                Remove(rope);
        Report();
    }

    public static void Clear()
    {
        (_steel, _noSteel) = (null, false);      // looked up again in the next world
        if (Ropes.Count == 0)
            return;
        foreach (var rope in Ropes.Values)
            try { Remove(rope); }
            catch (Exception ex) { Log.Write($"A cable could not be taken away: {ex.GetType().Name}: {ex.Message}"); }
        Ropes.Clear();
    }

    private static void Remove(Rope rope)
    {
        if (!rope.Made)
            return;
        rope.Made = false;
        rope.Entity.Dispose();
        rope.Shadow.Dispose();
        rope.Model.Dispose();
        rope.ShadowModel.Dispose();
        rope.Root.Dispose();
    }

    /// <summary>So far the winch as the game shows it is from where the cable begins: what is left of the two not being shown at the same moment.</summary>
    public static void Late(double metres) => (_shownTimes, _late, _latest) = (_shownTimes + 1, _late + metres, Math.Max(_latest, metres));
    private static int _shownTimes;
    private static double _late, _latest;

    private static int _made;
    private static double _all, _most;
    private static long _said;
    /// <summary>What the ropes cost, once a minute while any is made anew.</summary>
    private static void Report()
    {
        if (_said == 0) _said = Stopwatch.GetTimestamp();
        double seconds = Stopwatch.GetElapsedTime(_said).TotalSeconds;
        if (seconds < 60)
            return;
        if (_made > 0)
        {
            int triangles = 0;
            foreach (var rope in Ropes.Values) triangles += rope.Triangles;
            Log.Write(FormattableString.Invariant($"ROPES {Ropes.Count} drawn with {triangles} triangles; in {seconds:0} s made anew {_made} times, {_all / _made:0} us each, at most {_most:0} us; beside their winch by {1000 * _late / Math.Max(1, _shownTimes):0.0} mm, at most {1000 * _latest:0.0} mm"));
        }
        (_made, _all, _most, _said) = (0, 0, 0, Stopwatch.GetTimestamp());
        (_shownTimes, _late, _latest) = (0, 0, 0);
    }
}
