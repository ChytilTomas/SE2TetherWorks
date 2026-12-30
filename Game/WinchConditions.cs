using Keen.Game2.Simulation.GameSystems.Parameters;
using Keen.VRage.DCS.Components;

namespace SE2TetherWorks.Game;

/// <summary>
/// What an event controller of the game can watch at a winch, beside what it can watch at any block (switched on, works). The game finds these classes by their attribute in every assembly
/// it knows, the plugin's among them, and offers them for blocks that have the part named there; when a value crosses what the player set, it runs the actions in the controller's own
/// toolbar. There is nothing of an automation in here.
/// </summary>
public abstract class WinchCondition : EntityParameterBase
{
    private WinchBlockComponent? _winch;

    private protected abstract void Set(in WinchBlockComponent.Facts now);

    public override void OnAddedToScene(IEntityEvent entityEvent, Entity entity)
    {
        var winch = entity.Get<WinchBlockComponent>();
        Set(winch.Now);
        base.OnAddedToScene(entityEvent, entity);
        (_winch = winch).NowChanged += Changed;
    }

    public override void OnBeforeRemovedFromScene()
    {
        if (_winch != null) _winch.NowChanged -= Changed;
        _winch = null;
        base.OnBeforeRemovedFromScene();
    }

    private void Changed(WinchBlockComponent.Facts now) => Set(now);
}

/// <summary>The head holds on to a grid or to terrain.</summary>
[Parameter(ParameterValue.ValueType.Bool, "TW_IfLocked", false, true, typeof(WinchBlockComponent))]
public sealed class WinchLockedCondition : WinchCondition { private protected override void Set(in WinchBlockComponent.Facts now) => SetValue(now.Locked); }

/// <summary>The cable is broken and not repaired yet.</summary>
[Parameter(ParameterValue.ValueType.Bool, "TW_IfBroken", false, true, typeof(WinchBlockComponent))]
public sealed class WinchBrokenCondition : WinchCondition { private protected override void Set(in WinchBlockComponent.Facts now) => SetValue(now.Broken); }

/// <summary>Cable outside, m.</summary>
[Parameter(ParameterValue.ValueType.Float, "TW_IfLength", false, true, typeof(WinchBlockComponent))]
public sealed class WinchLengthCondition : WinchCondition { private protected override void Set(in WinchBlockComponent.Facts now) => SetValue(now.Length); }

/// <summary>The strongest pull in the cable, kN.</summary>
[Parameter(ParameterValue.ValueType.Float, "TW_IfTension", false, true, typeof(WinchBlockComponent))]
public sealed class WinchTensionCondition : WinchCondition { private protected override void Set(in WinchBlockComponent.Facts now) => SetValue(now.Tension); }
