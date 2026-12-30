using System.Collections.Concurrent;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Annotations;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Serialization;
using Keen.VRage.Library.Utils.Cloning;
using SE2TetherWorks.Solver;
using Component = Keen.VRage.DCS.Components.Component;

namespace SE2TetherWorks.Game;

/// <summary>Only to read worlds from before Phase 8. An anchor has no settings and needs nothing saved.</summary>
[Serialize, Cloneable]
public partial class AnchorObjectBuilder
{
    /// <summary>Light, Medium or Heavy: set by the block's definition.</summary>
    public string Class = "Medium";
}

/// <summary>
/// A magnetic anchor: a plate with a socket for the head of the same class. Quite passive: no electricity, no panel, no connection of any kind. It only says where its socket is; everything that
/// happens there is the work of the winch's magnet (<see cref="Magnet"/>).
/// </summary>
public partial class AnchorBlockComponent : Component, IInSceneListener
{
    /// <summary>All anchors of this process, those of the client's scene too.</summary>
    internal static readonly ConcurrentDictionary<AnchorBlockComponent, byte> All = new();

    [Component] private readonly CubeBlockComponent _block;

    internal CableKind Kind { get; private set; } = CableKind.Medium;

    [Init]
    protected void Init() => Kind = WinchKinds.Of(_block.Definition.Guid);

    void IInSceneListener.OnAddedToScene() => All[this] = 0;
    void IInSceneListener.OnBeforeRemovedFromScene() => All.TryRemove(this, out _);

    internal bool IsIn(Scene scene) => ReferenceEquals(Data.Scene, scene);
    internal Entity Grid => _block.Grid.Entity;

    /// <summary>
    /// The middle of the socket's floor, and the way out of it, on the grid. The model opens to the block's Forward. A block with an even number of cells has its middle half a cell beside its
    /// origin (the game's way to place models; the content check compares this with the exported collision shape).
    /// </summary>
    internal static (Vector3 Floor, Vector3 Face) Socket(CableKind kind)
    {
        var shape = AnchorShape.Of(kind);
        static float Middle(double size) => (int)Math.Round(size / .25) % 2 == 0 ? .125f : 0;
        return (new(Middle(shape.Side), Middle(shape.Side), Middle(shape.Thick) - (float)shape.Floor), new(0, 0, -1));
    }
    internal (Vector3 Floor, Vector3 Face) OnGrid
    {
        get { var place = Data.GetRelativeTransform(); var (floor, face) = Socket(Kind); return (RelativeTransform.Transform(floor, place), RelativeTransform.TransformDirection(face, place)); }
    }

    /// <summary>
    /// Built up, and no piece of it broken off: with the first piece the game takes other collision shapes for the block, and those have no socket. A plate like that is held on to as a surface,
    /// but like all of an anchor, sides and back too, with no more than its class holds: a small one must not carry what is meant for a large one.
    /// </summary>
    internal bool Whole
    {
        get
        {
            if (_block.EffectiveBuildProgress < _block.Definition.MinFunctionalBuildProgress) return false;
            if (Entity.TryGet<BreakableBlockComponent>() is { } breakable)
                foreach (var piece in breakable.Definition.Fractures.Keys)
                    if (breakable.IsFractureDead(piece)) return false;
            return true;
        }
    }
}

/// <summary>The anchors of one scene, for the winches of one class. Only read; nothing on the anchor's grid is opened, and nobody is asked whose it is: the rule of the game's own magnetic plate.</summary>
internal sealed class AnchorsOf(Scene scene, CableKind kind, Func<CableKind, WinchSettings> settings) : IAnchors
{
    public void Near(Vector3D at, double reach, List<Anchor> found)
    {
        foreach (var (block, _) in AnchorBlockComponent.All)
        {
            if (block.Kind != kind || !block.IsIn(scene) || block.Grid is not { } grid) continue;
            var (floor, face) = block.OnGrid;
            var place = grid.Data.GetWorldTransform();
            var point = WorldTransform.Transform((Vector3D)floor, place);
            // the reach counts to the middle of a head that sits, a radius further out: here only what is surely too far is left out
            if ((point - at).LengthSquared() > (reach + 1) * (reach + 1) || !block.Whole) continue;
            found.Add(new(grid.Data, (grid, block.Entity), point, WorldTransform.TransformDirection(face, place)));
        }
    }

    public AnchorGrip Grip(object part) =>
        part is (Entity, Entity block) && block.TryGet<AnchorBlockComponent>() is { } anchor ? new(settings(anchor.Kind).MagnetHoldN, anchor.Kind == kind && anchor.Whole) : AnchorGrip.None;
}
