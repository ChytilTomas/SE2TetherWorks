using Keen.VRage.Library.Mathematics;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Looks;

/// <summary>
/// Measures of one winch model, in the block's own space, along its way out (+z). The same numbers as tools/designs/sizes.py; tests/looks.sh compares them with the exported model.
/// </summary>
/// <param name="Axis">Middle of the block's cross-section: x and y of the way out.</param>
/// <param name="Mouth">Where the cable leaves when the carrier is out: the outlet of the solver.</param>
/// <param name="Home">Middle of the head's ball when it is docked.</param>
/// <param name="Reach">How much further inside than the middle of the head the point is where its cable goes into the ring, while the head stands in the housing.</param>
/// <param name="Neck">From the middle of the head to the rim of its neck, where the cable goes in.</param>
/// <param name="Nozzle">From the pivot to the tip of the nozzle that the cable comes out of.</param>
internal sealed record WinchShape(float Axis, float Mouth, float Home, float Reach, float Neck, float Nozzle)
{
    public static readonly WinchShape Light = new(.125f, .384f, .211f, .17725f, .13f, .0819f), Medium = new(.125f, .637f, .421f, .223f, .16f, .1092f), Heavy = new(.125f, 1.155f, .771f, .4075f, .25f, .273f);
    public static WinchShape Of(CableKind kind) => kind switch { CableKind.Light => Light, CableKind.Heavy => Heavy, _ => Medium };
    public Vector3 Outlet => new(Axis, Axis, Mouth);
    /// <summary>A head whose middle is further out than this is clear of the housing.</summary>
    /// <param name="radius">Of the head's ball (WinchSettings.HeadRadiusM).</param>
    public float Rim(double radius) => Mouth + (float)radius;
}

/// <summary>Where the four moving parts of a winch are drawn, in the block's space. Only a picture: nothing here is read by the solver.</summary>
/// <param name="Pivot">Carrier, ring and ball: the point where the cable leaves.</param>
/// <param name="Ring">Turns about x in the carrier.</param>
/// <param name="Ball">Turns about y in the ring.</param>
/// <param name="Head">Only while it is in the housing or on its way in or out; a free head hangs on the cable.</param>
internal readonly record struct WinchPose(Vector3 Pivot, Quaternion Ring, Quaternion Ball, Vector3? Head)
{
    /// <summary>Further than this the ring would touch its carrier. The cable itself may lean further, over the ball's rim.</summary>
    public const float MostTurn = 60 * MathF.PI / 180;

    /// <param name="guide">Below this length the head runs in the housing's guide (WinchSettings.GuideM).</param>
    /// <param name="along">Which way the cable leaves, in the block's space; any length. Not used while the head is guided.</param>
    public static WinchPose Of(WinchShape shape, HeadState head, bool finished, double length, double guide, Vector3 along)
    {
        bool guided = head is HeadState.Docked or HeadState.Undocking or HeadState.Docking;
        if (guided || !finished)
        {
            // the solver runs the head from the mouth outwards, the model from further inside: both are at the same place where the guide ends
            float share = head == HeadState.Docked || !guided || !(guide > 0) ? 0 : (float)Math.Clamp(length / guide, 0, 1), at = shape.Home + (shape.Mouth + (float)guide - shape.Home) * share;
            return new(new(shape.Axis, shape.Axis, Math.Min(shape.Mouth, at - shape.Reach)), Quaternion.Identity, Quaternion.Identity, finished ? new Vector3(shape.Axis, shape.Axis, at) : null);
        }
        var (ring, ball) = Turns(along);
        var x = Quaternion.CreateFromAxisAngle(new(1, 0, 0), ring);
        return new(shape.Outlet, x, x * Quaternion.CreateFromAxisAngle(new(0, 1, 0), ball), null);
    }

    /// <summary>The guide goes in with the head as it is drawn, not as the solver has it: a head that comes from the side is late, and the mouth would stand empty before it.</summary>
    public WinchPose Behind(WinchShape shape, Vector3 head) => this with { Pivot = new(shape.Axis, shape.Axis, Math.Min(shape.Mouth, head.Z - shape.Reach)) };

    /// <summary>The two angles that point +z along a direction: first about x, then about the y that turned with it.</summary>
    public static (float Ring, float Ball) Turns(Vector3 along)
    {
        float l = along.Length();
        if (!(l > 1e-6f)) return (0, 0);
        along /= l;
        // straight sideways the ring's angle means nothing: it stays where it is limited
        float ball = MathF.Asin(Math.Clamp(along.X, -1, 1)), ring = along.Y * along.Y + along.Z * along.Z < 1e-8f ? 0 : MathF.Atan2(-along.Y, along.Z);
        return (Math.Clamp(ring, -MostTurn, MostTurn), Math.Clamp(ball, -MostTurn, MostTurn));
    }

    /// <summary>
    /// How a head on the cable stands: its pad looks along <paramref name="facing"/> (its +z in the model), and it is turned about that as little as possible from the winch's own x,
    /// so that it does not spin when it swings.
    /// </summary>
    public static Quaternion HeadOn(Vector3 facing, Vector3 side)
    {
        facing = facing.LengthSquared() > 1e-8f ? Vector3.Normalize(facing) : new(0, 0, 1);
        var x = side - facing * Vector3.Dot(side, facing);
        if (x.LengthSquared() < 1e-4f) { var other = MathF.Abs(facing.Y) < .9f ? new Vector3(0, 1, 0) : new Vector3(0, 0, 1); x = Vector3.Cross(other, facing); }
        x = Vector3.Normalize(x); var y = Vector3.Cross(facing, x);
        return Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(new Matrix(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, facing.X, facing.Y, facing.Z, 0, 0, 0, 0, 1)));
    }
}

/// <summary>Something that comes to its place without a jump and without swinging past it: a spring that is just stiff enough.</summary>
internal static class Ease
{
    /// <param name="off">How far it still is from where it belongs.</param>
    /// <param name="speed">How fast that changes, per second.</param>
    /// <param name="stiff">1/s; after 6 / stiff seconds 2 % are left.</param>
    public static void Step(ref Vector3 off, ref Vector3 speed, float stiff, float seconds)
    {
        float left = MathF.Exp(-stiff * seconds); var a = (speed + off * stiff) * seconds;
        (off, speed) = ((off + a) * left, (speed - a * stiff) * left);
        if (off.LengthSquared() < 1e-9f && speed.LengthSquared() < 1e-6f) off = speed = default;
    }
    /// <summary>A rotation as axis times angle, the short way.</summary>
    public static Vector3 Turned(Quaternion q)
    {
        if (q.W < 0) q = Quaternion.Negate(q);
        var v = new Vector3(q.X, q.Y, q.Z); float sin = v.Length();
        return sin < 1e-7f ? default : v * (2 * MathF.Atan2(sin, q.W) / sin);
    }
    public static Quaternion Turn(Vector3 v) => v.Length() is var angle && angle < 1e-7f ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(v / angle, angle);
}

/// <summary>
/// Ring and ball follow the cable. Where the cable's direction changes at once (the head runs into its guide, a cable tears, the solver takes a new first piece) they get
/// there within a fifth of a second. Only the picture lags; the solver's outlet does not know of it.
/// </summary>
internal sealed class OutletLook
{
    private const float Stiff = 25;
    private Vector3 _at, _speed;        // x: ring, y: ball, rad
    private bool _known;

    /// <param name="along">Which way the cable leaves, in the block's space, any length.</param>
    public (Quaternion Ring, Quaternion Ball) To(Vector3 along, float seconds)
    {
        var (ring, ball) = WinchPose.Turns(along); var to = new Vector3(ring, ball, 0);
        if (!_known) (_at, _speed, _known) = (to, default, true);
        var off = _at - to; Ease.Step(ref off, ref _speed, Stiff, seconds); _at = to + off;
        var x = Quaternion.CreateFromAxisAngle(new(1, 0, 0), _at.X);
        return (x, x * Quaternion.CreateFromAxisAngle(new(0, 1, 0), _at.Y));
    }
    public void Forget() => (_known, _speed) = (false, default);
}

/// <summary>
/// Where one head was drawn last, so that it neither spins nor jumps: when it swings, when it locks into an anchor, when it runs into its guide or out of it. All of it in the
/// winch block's own space: seen from there it makes no difference how fast the ship flies.
/// </summary>
internal sealed class HeadLook
{
    /// <summary>A small way is over quickly. A long one takes longer, so that the head never runs faster than this by itself: m/s and rad/s.</summary>
    private const float Stiff = 16, Slowest = 6, MostSpeed = 1.3f, MostWhirl = 1.8f;
    /// <summary>Never drawn going in faster than this, m/s: a head that had to wait before the mouth runs after its guide, at the Heavy winch over 70 cm.</summary>
    private const float Top = 2.4f;
    /// <summary>A head may be this far beside the middle when it enters the housing, m.</summary>
    public const float Play = .01f;
    private Vector3 _side;                  // the head's own x, in the world
    private Vector3 _at, _speed;            // where it was drawn, and how fast that moved
    private Quaternion _turn;
    private Vector3 _late, _lateSpeed, _lean, _leanSpeed;       // how far and how much turned it is drawn from where it belongs, since it last came into its guide or out of it
    private float _stiff = Stiff;
    private bool _guided, _known;

    /// <summary>On the cable, or held by a magnet.</summary>
    /// <param name="at">Where it is, in the block's space.</param>
    /// <param name="block">How the block stands in the world.</param>
    /// <param name="facing">Which way its pad looks, in the world. Zero: not known yet.</param>
    /// <param name="square">Held by a grid: one axis of that grid, in the world. An anchor's socket has eight sides, the head turns the short way into the nearest.</param>
    /// <returns>In the block's space.</returns>
    public (Vector3 At, Quaternion Turn) Out(Vector3 at, Quaternion block, Vector3 facing, Vector3? square, float seconds)
    {
        if (!_known) _side = Vector3.Transform(new Vector3(1, 0, 0), block);
        // a head that does not say where it looks stays as it was drawn; any other direction would be the world's, and the easing would carry that one wrong frame on
        if (!(facing.LengthSquared() > 1e-8f)) facing = Vector3.Transform(new Vector3(0, 0, 1), _known ? block * _turn : block);
        var turn = WinchPose.HeadOn(facing, _side); _side = Vector3.Transform(new Vector3(1, 0, 0), turn);
        if (square is { } axis)
        {
            // which of the grid's axes lies most in the plane does not matter: they are 90 degrees apart
            var z = Vector3.Transform(new Vector3(0, 0, 1), turn); var flat = axis - z * Vector3.Dot(axis, z);
            if (flat.LengthSquared() > .1f)
            {
                flat = Vector3.Normalize(flat); float angle = MathF.Atan2(Vector3.Dot(Vector3.Cross(_side, flat), z), Vector3.Dot(_side, flat)), step = MathF.PI / 4; angle -= step * MathF.Round(angle / step);
                turn = Quaternion.CreateFromAxisAngle(z, Math.Clamp(angle, -1.5f * seconds, 1.5f * seconds)) * turn; _side = Vector3.Transform(new Vector3(1, 0, 0), turn);
            }
        }
        return Draw(at, Quaternion.Normalize(Quaternion.Inverse(block) * turn), false, 0, seconds);
    }

    /// <summary>In the housing's guide: straight, but not at once. It comes in front of the mouth first and only then goes in, however it hung before.</summary>
    /// <param name="at">Where the guide has it, in the block's space.</param>
    /// <param name="rim">So far out (z) its middle has to stay until it is in front of the mouth.</param>
    public (Vector3 At, Quaternion Turn) Guided(Vector3 at, Quaternion block, float rim, float seconds)
    {
        var drawn = Draw(at, Quaternion.Identity, true, rim, seconds);
        _side = Vector3.Transform(new Vector3(1, 0, 0), block * drawn.Turn);
        return drawn;
    }

    private (Vector3 At, Quaternion Turn) Draw(Vector3 at, Quaternion turn, bool guided, float rim, float seconds)
    {
        if (!_known) (_late, _lateSpeed, _lean, _leanSpeed) = (default, default, default, default);
        else if (guided != _guided)
            // Drawn where it was, it goes on as it moved. Along the guide it is wound in as before, only what it swings sideways has to come to rest.
        {
            (_late, _lateSpeed, _lean, _leanSpeed) = (_at - at, guided ? new(_speed.X, _speed.Y, 0) : default, Ease.Turned(_turn * Quaternion.Inverse(turn)), default);
            // such a spring is fastest with way * stiffness / e
            _stiff = Math.Clamp(MathF.E * Math.Min(MostSpeed / Math.Max(_late.Length(), 1e-3f), MostWhirl / Math.Max(_lean.Length(), 1e-3f)), Slowest, Stiff);
        }
        Ease.Step(ref _late, ref _lateSpeed, _stiff, seconds); Ease.Step(ref _lean, ref _leanSpeed, _stiff, seconds);
        var now = at + _late;
        if (guided && _known && now.Z < rim && new Vector2(_late.X, _late.Y).Length() > Play)
        {
            now.Z = Math.Max(now.Z, Math.Min(_at.Z, rim));
            (_late.Z, _lateSpeed.Z) = (now.Z - at.Z, 0);
        }
        if (guided && _known && now.Z < _at.Z - Top * seconds) { now.Z = _at.Z - Top * seconds; _late.Z = now.Z - at.Z; }
        turn = Quaternion.Normalize(Ease.Turn(_lean) * turn);
        _speed = _known && seconds > 1e-4f ? (now - _at) / seconds : default;
        (_at, _turn, _guided, _known) = (now, turn, guided, true);
        return (now, turn);
    }

    public void Forget() => _known = false;
}
