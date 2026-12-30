using Keen.VRage.Core;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Collections;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Constraints.Data;
using Keen.VRage.Physics.Data;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// Reads rigid bodies for the solver, fresh every tick from the game's own data. Grids that the game moves as one (docked connector, landing gear,
/// locked hinge or piston: "shared motion") become one body with the mass, centre and inertia the engine calculates for all of them.
/// Only engine types: the bench compiles this file too.
/// </summary>
internal sealed class BodyReader(Scene scene, IPhysics physics)
{
    private readonly Dictionary<DEntity, int> _index = [];
    private readonly List<DEntity> _group = [];
    private BodyState[] _bodies = new BodyState[8];
    private int _count, _ground = -1;

    public Span<BodyState> Bodies => _bodies.AsSpan(0, _count);
    /// <summary>How fast the engine lets a body turn at most, rad/s; 0: not known.</summary>
    public double SpinMost { get; set; }

    private readonly List<int> _together = [];

    /// <summary>
    /// How this body falls: what the engine will add to its speed in this tick, and with how much of that it moves in the same tick already. "gravity": as for a single grid, m/s².
    /// For grids that move as one the engine gives it all before its step, and leaves out its own multiplier (MultiEntitySharedMotionSessionComponent.ApplyGravityImpulses, 4.1.1.97; test GroupFalls).
    /// </summary>
    public (Vector3D Gains, double Share) Falls(int body, Vector3D gravity, double h) =>
        _bodies[body].InvMass <= 0 ? default : _together.Contains(body) ? (gravity * (h / physics.GravityMultiplier), 1) : (gravity * h, Magnet.FallShare(physics));

    public void Clear() { _together.Clear(); _index.Clear(); _count = 0; _ground = -1; }

    public static bool IsBody(DEntityContext e) => e.Has<RigidBodyData>() && e.Has<RigidBodyMassProperties>() && e.Has<WorldTransform>();

    /// <summary>
    /// A character: a loose body like others, but the engine's controller keeps it upright and turns it as the player looks. So it has a mass and no turning, is pushed at its middle, and what
    /// the controller does to its speed shows in the next tick like any thrust.
    /// </summary>
    public static bool IsPerson(DEntityContext e) => e.Has<Keen.VRage.Physics.Character.CharacterPhysicsData>();

    /// <summary>Index of the body this grid belongs to, or -1 if it is none.</summary>
    public int Read(DEntityContext e)
    {
        if (_index.TryGetValue(e.Entity, out int known))
            return known;
        if (!IsBody(e))
            return -1;
        Collect(e.Entity);
        var transform = e.Get<WorldTransform>();
        var own = e.Get<RigidBodyMassProperties>();
        var mass = own;
        bool gives = Gives(e);
        if (_group.Count > 1)
        {
            using var parts = new Buffer<(RigidBodyMassProperties, RelativeTransform)>(_group.Count, Allocator.Heap, "SE2TetherWorks.Group");
            foreach (var member in _group)
            {
                var m = new DEntityContext(scene, member);
                gives &= Gives(m);
                parts.Add((m.Get<RigidBodyMassProperties>(), (RelativeTransform)WorldTransform.GetRelativeTransform(m.Get<WorldTransform>(), transform)));
            }
            if (gives)
                mass = physics.Colliders.ComputeTotalMass(parts.Data);
        }
        var motion = e.Get<RigidBodyData>();
        var body = new BodyState
        {
            Com = WorldTransform.Transform((Vector3D)mass.CenterOfMass, in transform),
            W = (Vector3D)motion.AngularVelocity,
        };
        // For grids that move as one the engine says after its step how fast the ORIGIN of each goes, not its centre of mass as for a grid alone (4.1.1.97; test GroupReads).
        body.V = (Vector3D)motion.LinearVelocity + body.W.Cross(body.Com - WorldTransform.Transform(_group.Count > 1 ? Vector3D.Zero : (Vector3D)own.CenterOfMass, in transform));
        if (gives && IsPerson(e)) (body.InvMass, body.V, body.W) = (mass.InvMass, (Vector3D)motion.LinearVelocity, default);
        else if (gives)
        {
            body.InvMass = mass.InvMass;
            body.SpinMost = SpinMost;
            Vector3D Axis(Vector3 unit, float inverse) => (Vector3D)WorldTransform.TransformDirection(Vector3.Transform(unit, mass.InertiaMajorAxisRotation), transform) * Math.Sqrt(Math.Max(0, inverse));
            body.I1 = Axis(new(1, 0, 0), mass.InvInertiaTensor.X);
            body.I2 = Axis(new(0, 1, 0), mass.InvInertiaTensor.Y);
            body.I3 = Axis(new(0, 0, 1), mass.InvInertiaTensor.Z);
        }
        foreach (var member in _group)
            _index[member] = _count;
        if (_group.Count > 1) _together.Add(_count);
        return Add(body);
    }

    /// <summary>All grids read so far, each of those that move as one by itself.</summary>
    public IEnumerable<DEntity> Read() => _index.Keys;

    /// <summary>A body that is no grid, like the free head of a cable. After all grids have been read.</summary>
    public int Add(in BodyState body)
    {
        if (_count == _bodies.Length)
            Array.Resize(ref _bodies, _count * 2);
        _bodies[_count] = body;
        return _count++;
    }

    /// <summary>For everything that never moves and is no body with a mass, like terrain.</summary>
    public int Ground() => _ground >= 0 ? _ground : _ground = Add(default);

    /// <summary>This one body, on its own. Null if it is none. Leaves <see cref="Bodies"/> alone: it is asked while a tick is being worked on, too.</summary>
    public BodyState? ReadAlone(DEntityContext e)
    {
        var alone = _alone ??= new(scene, physics);
        alone.Clear();
        int i = alone.Read(e);        // first read, then look: Bodies is as long as what has been read
        return i < 0 ? null : alone._bodies[i];
    }
    private BodyReader? _alone;

    private static bool Gives(DEntityContext e) => e.Has<DynamicTag>() && e.Get<RigidBodyMassProperties>().InvMass > 0 && !Led(e);

    /// <summary>
    /// A body that the engine moves along a given way whatever pushes it ("kinematic"): it has a mass and a speed, but no push changes them. The engine keeps the mark for that to itself, so it is asked for by
    /// name; without it (after an update of the game) such a body counts as a loose one, as before.
    /// </summary>
    private static bool Led(DEntityContext e) => LedTag != null && LedTag(ref e);
    private delegate bool Has(ref DEntityContext e);
    private static readonly Has? LedTag = FindLed();
    private static Has? FindLed()
    {
        try
        {
            return typeof(DynamicTag).Assembly.GetType("Keen.VRage.Physics.Data.KinematicTag") is { } tag
                ? typeof(DEntityContext).GetMethods().Single(m => m.Name == "Has" && m.IsGenericMethodDefinition && m.GetParameters().Length == 0).MakeGenericMethod(tag).CreateDelegate<Has>() : null;
        }
        catch (Exception e) when (e is InvalidOperationException or ArgumentException) { return null; }
    }
    /// <summary>Is that mark still there in this version of the game?</summary>
    public static bool KnowsLed => LedTag != null;

    private void Collect(DEntity first)
    {
        _group.Clear();
        _group.Add(first);
        for (int i = 0; i < _group.Count; i++)
        {
            using var next = new Buffer<DEntity>(8, Allocator.Heap, "SE2TetherWorks.Connected");
            physics.GetDirectlyConnectedBodies<ISharedMotionConstraint>(_group[i], next);
            foreach (var other in next)
                if (!other.Equals(default(DEntity)) && !_group.Contains(other) && IsBody(new DEntityContext(scene, other)))
                    _group.Add(other);
        }
    }

    /// <summary>Gives the grid the impulse, at that point, through the engine's own function.</summary>
    public static void Push(DEntityContext e, Vector3D point, Vector3D impulse)
    {
        if (impulse == Vector3D.Zero || !Gives(e))        // a zero would still wake a grid that is at rest
            return;
        var mass = e.Get<RigidBodyMassProperties>();
        if (IsPerson(e)) { e.GetWritePtr<RigidBodyData>().LinearVelocity += (Vector3)(impulse * mass.InvMass); return; }
        var transform = e.Get<WorldTransform>();
        e.GetWritePtr<RigidBodyData>().ApplyImpulseAt(in mass, in transform, point, (Vector3)impulse);
    }

    /// <summary>What the solver found for this cable goes to its two grids: pull and weight, friction sideways, and the turning reaction of each fixing.</summary>
    public static void Apply(Tether t, DEntityContext? a, DEntityContext? b)
    {
        if (t.State == TetherState.Released)
            return;
        if (a is { } near)       // else the loose end of a broken cable
        {
            Push(near, t.PointA, t.ImpulseOnA + t.SideOnA);
            Turn(near, t.TurnOnA);
        }
        if (b is not { } far)
            return;     // a head: it takes its result itself
        Push(far, t.PointB, t.ImpulseOnB - t.SideOnA);
        Turn(far, t.TurnOnB);
    }

    internal static void Turn(DEntityContext e, Vector3D impulse)
    {
        if (impulse == Vector3D.Zero || !Gives(e) || IsPerson(e))
            return;
        var mass = e.Get<RigidBodyMassProperties>();
        var transform = e.Get<WorldTransform>();
        e.GetWritePtr<RigidBodyData>().ApplyAngularImpulse(in mass, in transform, (Vector3)impulse);
    }
}
