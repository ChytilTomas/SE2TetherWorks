using Keen.Game2.Client.GameSystems.PlayerControl.PlayerInput.InputHandlers.BlockTools;
using Keen.Game2.Client.WorldObjects.CubeBlocks.Tools;
using Keen.Game2.Simulation.GameSystems.Toolbars.Actions;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.Tools;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Annotations;
using Keen.VRage.DCS.Annotations.Signals;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Signals;
using Keen.VRage.Library.Utils.Cloning;
using Keen.VRage.Multiplayer.Annotations;

namespace SE2TetherWorks.Game;

// "Control" in a seat's toolbar, made like the one of the game's piston: the seat holds a tool while the slot is selected; the tool sends the mouse
// buttons to the server. The game takes the tool away when another slot is selected, the player leaves the seat or the seat is gone.

/// <summary>The toolbar action. The game finds its tool, its icon and its text by this type's name.</summary>
[Cloneable]
public partial class WinchBlockToolAction : BlockToolActionBase;

// Declared by hand, not by the generator: client and server part are in one assembly here, and it cannot see its own results.
/// <summary>From client to server: the button for out is down, or up again.</summary>
public partial class WinchExtendSignal : SignalAttribute;
/// <summary>The same for in.</summary>
public partial class WinchRetractSignal : SignalAttribute;

/// <summary>Server: holds the winches of the slot (one, all of a kind, or a group) as long as a button is down.</summary>
public partial class WinchBlockToolComponent : Component, IInSceneListener
{
    [Component] private readonly BlockToolTargetsComponent _targets;
    private readonly List<WinchBlockComponent> _held = [];

    // never called here: they give this side of the tool its place for the signals
    [CustomSignal(Signal = typeof(WinchExtendSignal))] private partial void RequestExtend(bool active);
    [CustomSignal(Signal = typeof(WinchRetractSignal))] private partial void RequestRetract(bool active);

    [WinchExtendSignal, Server(null)] private void OnExtend(bool active) => Hold(active ? 1 : 0);
    [WinchRetractSignal, Server(null)] private void OnRetract(bool active) => Hold(active ? -1 : 0);

    void IInSceneListener.OnBeforeRemovedFromScene() => Hold(0);

    /// <summary>The button pressed last counts; letting go of either stops, like with the piston.</summary>
    private void Hold(int way)
    {
        foreach (var winch in _held)
            winch.Control.LetGo(this);
        _held.Clear();
        if (way == 0)
            return;
        _targets.EnumerateBlocks(block =>
        {
            if (block.TryGet<WinchBlockComponent>() is not { MayUse: true } winch)
                return;
            winch.Control.Hold(this, way);
            _held.Add(winch);
        });
    }
}

/// <summary>Client: what the mouse buttons mean.</summary>
public partial class WinchBlockToolControllableComponent : BlockToolControllableBaseComponent
{
    // the piston's settings. The game compares a component's settings with the type it names itself, and refuses the content if they differ
    [Definition] private readonly PistonBlockToolControllableDefinition _definition;

    [CustomSignal(Signal = typeof(WinchExtendSignal))] private partial void ActivateExtend(bool active);
    [CustomSignal(Signal = typeof(WinchRetractSignal))] private partial void ActivateRetract(bool active);

    public override void RequestActivatePrimaryAction(bool value) => ActivateExtend(value);
    public override void RequestActivateSecondaryAction(bool value) => ActivateRetract(value);
    public override void RequestActivateTertiaryAction(bool value) { }
}

/// <summary>Client: the game's own mouse input for tools in a seat, with the winch's name above the key hints.</summary>
public partial class BlockWinchToolInputHandlerComponent : BlockToolInputHandlerBaseComponent
{
    [Definition] private readonly BlockPistonToolInputHandlerDefinition _definition;
}
