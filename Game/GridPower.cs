using Keen.Game2.Simulation.GameSystems.Identities;
using Keen.Game2.Simulation.GameSystems.Ownership;
using Keen.Game2.Simulation.GameSystems.Permissions;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.ResourceDistribution.Resources;
using Keen.Game2.Simulation.WorldObjects.CubeGrids;
using Keen.Game2.Simulation.WorldObjects.CubeGrids.ResourceDistribution.Resources;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Accessors;
using Keen.VRage.DCS.Components;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Utils;

namespace SE2TetherWorks.Game;

/// <summary>
/// The electricity of one winch: a consumer of its own on the block it stands on, in the game's own distribution, like the one of every block that needs
/// power. It takes whatever part of its demand the grid can give. The game shares out in jobs after the plugin's part of the tick, so an answer comes a tick
/// after the question. Server thread only.
/// </summary>
internal sealed class GridPower(Session server, Entity grid, Entity block)
{
    private static readonly Guid Electricity = new("bcded093-f5c0-4997-af3a-a6fbd853ad66");
    /// <summary>What blocks have that are neither urgent nor unimportant.</summary>
    private const ushort Priority = 5;
    private static StringId? _type;

    private DEntityContext? _node;
    private double _asked;

    private static StringId Type => _type ??= Singleton<DefinitionManager>.Instance.TryGetDefinition<ResourceTypeDefinition>(Electricity, out var definition) ? definition.Name : throw new InvalidOperationException("the game no longer knows electricity by this number");

    /// <summary>The grid's main switch. The game's distribution does not look at it, each block does that for itself.</summary>
    public bool SwitchedOn => grid.TryGet<CubeGridComponent>() is { GridIsTurnedOn: true };

    /// <summary>
    /// There is something on this grid, or on one it is connected to, that can give electricity. A grid without any electric block has no network yet and
    /// cannot tell (it may be docked to one that has): then the first command shows it.
    /// </summary>
    public bool Available => SwitchedOn && (grid.TryGet<ResourceDistributorComponent>()?.TryGetResourceStats(Type) is not { } stats || stats.AvailableResources > FixedPoint.Zero);

    /// <summary>What the grid has given since the last tick, W.</summary>
    public double Given => SwitchedOn && Node is { } node && node.TryGet<ResourceFlow>(out var flow) ? Math.Max(0, (double)flow.CurrentFlow) * 1000 : 0;

    private DEntityContext? Node => _node is { } node && server.Scene.Lives(node.Entity) ? node : null;

    /// <summary>What it needs from now on, W. Every change makes the game share out anew: call it with a new value only when that matters.</summary>
    public void Ask(double watts)
    {
        if (!SwitchedOn)
            watts = 0;
        if (watts == _asked && (watts == 0 || Node != null))
            return;
        _asked = watts;
        var wanted = ResourceNode.CreateConsumer(Type, (FixedPoint)(watts / 1000), Priority, ResourceFlowType.Adaptive);
        if (Node is { } node)
            node.Set(wanted);
        else if (watts > 0)
            _node = wanted.AttachTo(block);
    }

    /// <summary>Before the block leaves the world, or when the winch is gone. The game does the same with the consumers of its blocks.</summary>
    public void Close()
    {
        if (Node is { } node)
            server.MarkEntityForClose(node.Entity);
        _node = null;
        _asked = 0;
    }

    /// <summary>For the tests: the game's own switch for the whole grid.</summary>
    public bool Toggle()
    {
        var cubes = grid.Get<CubeGridComponent>();
        cubes.SetGridPower(!cubes.GridIsTurnedOn);
        return cubes.GridIsTurnedOn;
    }
}

/// <summary>Who may use a winch: decided by the block it stands on, as for any other block. What hangs on the cable is never asked.</summary>
internal static class Access
{
    public static bool MayUse(Session server, Entity grid, Entity block)
    {
        if (block.TryGet<BlockPermissionsComponent>() == null)
            return MayBuild(server, grid);       // plain armour has no settings of its own
        var use = Singleton<DefinitionManager>.Instance.GetConfiguration<PermissionsConfiguration>().BasicUse;
        return server.Get<PermissionsSessionComponent>().CanUseBlockAction(block, grid, Me(server), use);
    }

    /// <summary>Putting a winch on a grid is building on it.</summary>
    public static bool MayBuild(Session server, Entity grid) => server.Get<PermissionsSessionComponent>().CanPlaceBlock(grid, Me(server));

    /// <summary>Single player: the keys are those of the player at this computer.</summary>
    internal static IdentityId Me(Session server) => server.Get<IdentitiesSessionComponent>().LocalIdentity;
}
