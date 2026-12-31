using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.MechanicalBlocks;
using Keen.Game2.Simulation.WorldObjects.CubeGrids;
using Keen.VRage.Core;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Collections;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Memory;
using Keen.VRage.Physics;
using Keen.VRage.Physics.Constraints.Data;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// Which of the bodies in this tick hang on hinges, rotors and pistons, and on what. The engine goes on holding them; the solver only has to know, or it takes the part for a loose one (<see cref="Joints"/>).
/// A locked hinge or piston is no matter for this: the game then moves both grids as one, and <see cref="BodyReader"/> reads them as one body.
/// </summary>
/// <param name="moved">Told of a grid whose piston has moved its stages: they are shapes of that grid, and the game changes them without a word.</param>
/// <param name="turns">Told in every tick of a rotor or hinge, the bodies of its head and of what it stands on, and pivot and axis (<see cref="Solids.Close"/>).</param>
internal sealed class Hinges(Scene scene, IPhysics physics, Action<DEntity> moved, Action<object, DEntity, DEntity, Vector3D, Vector3D> turns)
{
    /// <summary>The blocks of a grid are looked through again when it is joined to more or fewer others, and when blocks came or went, but not before so many ticks: with a large grid it takes 16 ms (in the game, 2026-12-31).</summary>
    private const int Again = 600;
    private sealed class Known { public int Looked, Joined, Used, Version; public readonly List<(HingeComponent Block, DEntity Of)> Blocks = []; public readonly List<Ram> Rams = []; }
    private sealed class Ram(PistonComponent block) { public readonly PistonComponent Block = block; public readonly DEntity Of = block.Entity.DEntity; public float Told = block.CurrentPosition, Last = block.CurrentPosition; }
    /// <summary>The game moves the shapes of the stages in steps of 5 cm. They are looked at after half of one, m, and once more when the piston stands.</summary>
    private const float Step = .025f;

    private readonly Dictionary<DEntity, Known> _known = [];
    private readonly List<DEntity> _todo = [];
    private int _tick;

    public void Forget() => _known.Clear();

    /// <summary>A rotor at +1 rad/s turns its own grid by this about the Z of its pivot, against the other one (measured, test MotorWay).</summary>
    internal const double Way = -1;
    /// <summary>The engine lets a motor do its most in each of its small steps, and the game gives a server's tick 8 of them (WorldSessionComponent, MicroStepMultiplier; measured, test PieceHinges).</summary>
    private const int Steps = 8;
    /// <summary>
    /// How fast the motor of a hinge or rotor turns its grid, rad/s, and with what at most, N·m; nothing with the motor off. The solver took an arm on a running rotor for one that hangs there freely: it gave way to
    /// the cable, and the engine then put it back where it was, through the cable (the combined test in the game, step 7, 2026-12-28).
    /// </summary>
    private static (double Speed, double Most) Turns(HingeComponent hinge, double h)
    {
        if (hinge.Force <= 1e-5f || hinge.Entity.Data.Has<DisabledTag>()) return default;
        double speed = hinge.Velocity;
        // one with limits stops there by itself
        if ((hinge.LocalMinLimit != float.MinValue || hinge.LocalMaxLimit != float.MaxValue) && hinge.Entity.Data.TryGet<HingeComponent.HingeData>(out var now))
            speed = speed > 0 ? Math.Min(speed, Math.Max(0, hinge.LocalMaxLimit - now.CurrentAngle) / h) : Math.Max(speed, Math.Min(0, hinge.LocalMinLimit - now.CurrentAngle) / h);
        return (Way * speed, (double)hinge.Force * Steps);
    }

    /// <summary>After all bodies that cables can reach have been read. What they hang on is read as well, and what that hangs on.</summary>
    public void Find(BodyReader reader, Joints into, double h)
    {
        _tick++;
        into.All.Clear();
        _todo.Clear();
        _todo.AddRange(reader.Read());
        for (int i = 0; i < _todo.Count; i++)
        {
            var body = _todo[i];
            using var others = new Buffer<DEntity>(8, Allocator.Heap, "SE2TetherWorks.Hinges");
            physics.GetDirectlyConnectedBodies<IHingeConstraint>(body, others);
            physics.GetDirectlyConnectedBodies<IPrismaticConstraint>(body, others);
            if (others.Count == 0) { _known.Remove(body); continue; }       // looked through afresh when it is joined to something again
            foreach (var other in others)
                if (!_todo.Contains(other) && scene.Lives(other) && reader.Read(new DEntityContext(scene, other)) >= 0) _todo.Add(other);
            if (Entity.TryGetFromDataEntity(new DEntityContext(scene, body))?.TryGet<CubeGridComponent>() is not { } grid) continue;
            if (!_known.TryGetValue(body, out var known)) _known[body] = known = new Known { Looked = int.MinValue / 2 };
            known.Used = _tick;
            if (known.Joined != others.Count || known.Version != grid.CubeBlockStorage.Version && _tick - known.Looked >= Again)
            {
                (known.Looked, known.Joined, known.Version) = (_tick, others.Count, grid.CubeBlockStorage.Version);
                known.Blocks.Clear();
                var before = known.Rams.ToArray();
                known.Rams.Clear();
                foreach (CubeBlockComponent block in grid.CubeBlockStorage.EnumerateBlocks(grid.CubeBlockStorage.Boundary))
                {
                    if (block.Entity.TryGet<HingeComponent>() is { } hinge) known.Blocks.Add((hinge, hinge.Entity.DEntity));
                    if (block.Entity.TryGet<PistonComponent>() is { } piston) known.Rams.Add(before.FirstOrDefault(r => r.Block == piston) ?? new(piston));
                }
            }
            // A block that was ground off or destroyed changes the number of joints only if it was joined. Nothing of it may be read any more.
            known.Blocks.RemoveAll(h => !scene.Lives(h.Of));
            known.Rams.RemoveAll(r => !scene.Lives(r.Of));
            // of the two halves only the one with the motor: so each joint is told of once
            foreach (var (hinge, _) in known.Blocks) { var (speed, most) = Turns(hinge, h); Tell(hinge, false, false, speed, most); }
            foreach (var ram in known.Rams)
            {
                Tell(ram.Block, true, !ram.Block.Entity.Data.Has<DisabledTag>());
                float now = ram.Block.CurrentPosition;
                if (Math.Abs(now - ram.Told) > (now == ram.Last ? 0 : Step)) { ram.Told = now; moved(body); }
                ram.Last = now;
            }
            void Tell(MechanicalBlockComponent block, bool slides, bool driven, double speed = 0, double most = 0)
            {
                if (!block.IsConnected || block.ConnectedEntity == null) return;
                int a = reader.Read(block.RootEntity.Data), b = reader.Read(block.GetConnectedRoot().Data);
                if (a < 0 || b < 0 || a == b) return;
                var pivot = block.WorldSpacePivotTransform;
                Vector3D at = WorldTransform.Transform(Vector3D.Zero, in pivot), axis = (Vector3D)WorldTransform.TransformDirection(new Vector3(0, 0, 1), pivot);
                into.All.Add(new(a, b, at, axis, slides, driven, speed, most));
                if (!slides) turns(block, block.GetConnectedRoot().DEntity, block.RootEntity.DEntity, at, axis);
            }
        }
        if (_tick % 600 == 0)
            foreach (var (body, known) in _known.ToArray()) if (_tick - known.Used > 600) _known.Remove(body);
    }
}
