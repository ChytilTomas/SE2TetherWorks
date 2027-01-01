using System.Collections.ObjectModel;
using System.Reflection;
using Keen.Game2.Game.SessionComponents;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.Game2.Simulation.GameSystems.Parameters;
using Keen.Game2.Simulation.GameSystems.Toolbars;
using Keen.Game2.Simulation.GameSystems.Toolbars.Actions;
using Keen.Game2.Simulation.GameSystems.Toolbars.Targets;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.Toolbar;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks.Tools;
using Keen.Game2.Simulation.WorldObjects.CubeGrids;
using Keen.Game2.Simulation.StreamedUI.Categories;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Utils;
using Keen.VRage.DCS.Annotations;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.CoreData;
using Keen.VRage.DCS.ObjectBuilders;
using Keen.VRage.DCS.Serialization;
using SE2Core;
using SE2TetherWorks.Solver;
using Tools = Keen.VRage.Library.Collections.ListDictionary<Keen.VRage.Library.Utils.SubclassOf<Keen.Game2.Simulation.GameSystems.Toolbars.Actions.IToolbarAction>, Keen.Game2.Simulation.StreamedUI.Categories.BlockKindDefinition>;

namespace SE2TetherWorks.Game;

/// <summary>
/// What the plugin keeps in saves, blueprints and copies (docs/phase8-findings.md). A save that names a type of the plugin cannot be opened without it. So everything goes as text behind the
/// name of the entity, a field of the game (<see cref="SavedText"/>), and what the game itself would save of the plugin's types is put in the game's own words on the way out and back again.
/// </summary>
internal static class Saving
{
    /// <summary>What an event controller watches at a winch: the plain name of the class.</summary>
    internal sealed class SavedCondition { public string? Watches { get; set; } }

    /// <summary>The kinds of block a seat has already given a slot with the winch's Control. The game keeps them, so that a slot the player took out does not come back.</summary>
    internal sealed class SavedTools { public List<Guid> Given { get; set; } = []; }

    private static readonly Type[] Conditions = [typeof(WinchLockedCondition), typeof(WinchBrokenCondition), typeof(WinchLengthCondition), typeof(WinchTensionCondition)];
    private static PropertyInfo? _action;
    private static FieldInfo? _given;
    private static int _thread, _saved, _outside;       // the thread that saves a world now; 0: none does

    public static void Declare(Feature f)
    {
        f.Prefix(typeof(WorldSessionComponent), "Serialize", typeof(Saving), nameof(BeforeWorld), args: []);
        f.Postfix(typeof(WorldSessionComponent), "Serialize", typeof(Saving), nameof(AfterWorld), args: []);
        f.Postfix(typeof(GameEntitySerializer), nameof(GameEntitySerializer.Serialize), typeof(Saving), nameof(AfterEntity), args: [typeof(Entity), typeof(EntityObjectBuilder)]);
        f.Prefix(typeof(EOBUpdateContext), nameof(EOBUpdateContext.Migrate), typeof(Saving), nameof(BeforeMigration));
        f.Postfix(typeof(BlockToolbarServerComponent), "Serialize", typeof(Saving), nameof(AfterToolbar), args: [typeof(BlockToolbarServerObjectBuilder)]);
        // not the tile's own OnAddedToScene: it is so small that the precompiled game has it inside its caller, and a hook on it never runs (test in the game, 2026-12-30)
        f.Postfix(typeof(BlockToolbarServerComponent), typeof(IInSceneListener).FullName + "." + nameof(IInSceneListener.OnAddedToScene), typeof(Saving), nameof(AfterLoading));
        f.Prefix(typeof(BlockToolsComponent), "EquipToolImpl", typeof(Saving), nameof(BeforeControl));
        f.Postfix(typeof(EventControllerServerComponent), "Serialize", typeof(Saving), nameof(AfterController), args: [typeof(EventControllerObjectBuilder)]);
        f.Prefix(typeof(EventControllerServerComponent), "Init", typeof(Saving), nameof(BeforeController), args: [typeof(EventControllerObjectBuilder)]);
        f.Postfix(typeof(BlockToolsComponent), "Serialize", typeof(Saving), nameof(AfterTools), args: [typeof(BlockToolsObjectBuilder)]);
        f.Prefix(typeof(BlockToolsComponent), "Init", typeof(Saving), nameof(BeforeTools), args: [typeof(BlockToolsObjectBuilder)]);
        _given = f.NeedField(typeof(BlockToolsComponent), "_toolsAddedToToolbarAutomatically");
        _action = f.NeedProperty(typeof(ToolbarActionTile), nameof(ToolbarActionTile.Action));
    }

    // ---- a world is saved: only then the cables go with it. A copy or a blueprint has its winches docked

    private static void BeforeWorld() => (_thread, _saved, _outside) = (Environment.CurrentManagedThreadId, 0, 0);
    private static void AfterWorld()
    {
        _thread = 0;
        if (_saved > 0) Log.Write($"SAVED {_saved} winches with the world, {_outside} with their cable outside");
    }
    /// <summary>Should a save have failed half way.</summary>
    public static void NoWorld() { if (_thread == Environment.CurrentManagedThreadId) _thread = 0; }

    // ---- winches and event controllers: text behind the name

    private static void AfterEntity(Entity entity, EntityObjectBuilder? __result)
    {
        if (__result == null) return;
        if (_thread == Environment.CurrentManagedThreadId && entity.TryGet<BuildingInfoComponent>() != null)
        {
            foreach (var part in __result.ObjectBuilders)
                if (part is BuildingInfoComponentObjectBuilder info) ToGame(info);
        }
        else if (entity.TryGet<WinchBlockComponent>() is { } winch)
        {
            var saved = winch.ToSave();
            if (_thread == Environment.CurrentManagedThreadId)
            {
                _saved++;
                saved.FreeSpool = winch.Control.FreeSpool;
                try
                {
                    Tethers.Save(winch, saved);
                    __result.DebugName = SavedText.Join(__result.DebugName, saved);
                    if (saved.Out != null) _outside++;
                    return;
                }
                catch (Exception ex) { (saved.Out, saved.Holds) = (null, null); Log.Write($"NOT SAVED the cable of a winch, it will be docked: {ex}"); }       // its settings are saved all the same
            }
            __result.DebugName = SavedText.Join(__result.DebugName, saved);
        }
        else if (entity.TryGet<EventControllerServerComponent>()?.ParameterType is { } watched && Conditions.Contains(watched.Type))
            __result.DebugName = SavedText.Join(__result.DebugName, new SavedCondition { Watches = watched.Type.Name });
        else if (entity.TryGet<BlockToolsComponent>() is { } seat && Given(_given!.GetValue(seat) as Tools) is { } given)
            __result.DebugName = SavedText.Join(__result.DebugName, given);
    }

    /// <summary>
    /// A pasted grid keeps the block it was held by when it was copied. If that is one of ours, the game leaves out the WHOLE grid without the plugin. Nothing reads it in a grid that stands
    /// in the world, and the next copy sets it anew. Only in a world: a blueprint needs it to be placed.
    /// </summary>
    internal static void ToGame(BuildingInfoComponentObjectBuilder grid)
    {
        if (grid.PivotBlock is { } held && WinchKinds.Knows(held.Guid)) grid.PivotBlock = null;
    }

    /// <summary>What is saved behind the name of this entity, which then gets its plain name back. Null if there is nothing.</summary>
    public static T? Take<T>(Entity entity) where T : class
    {
        string name = entity.DebugName;
        if (!SavedText.Has(name)) return null;
        var saved = SavedText.Read<T>(name, out string? fault);
        if (fault != null) Log.Write($"NOT READ what was saved of {SavedText.Plain(name)}, it is as new: {fault}");
        try { entity.Data.Set<DebugName>(SavedText.Plain(name)); }
        catch (Exception ex) { Log.Write($"The name of {SavedText.Plain(name)} keeps what was saved: {ex.Message}"); }       // no harm: the next save takes only the plain part of it
        return saved;
    }

    /// <summary>Worlds from before Phase 8 hold two classes of the plugin. The game puts what the block has now in their place: nothing. What they said goes behind the name first.</summary>
    private static void BeforeMigration(EntityObjectBuilderObjectBuilder eobob)
    {
        for (int i = 0; i < eobob.ObjectBuilders.Count; i++)
            if (eobob.ObjectBuilders[i] is WinchObjectBuilder old)
                eobob.DebugName = SavedText.Join(eobob.DebugName, old.Now());
    }

    // ---- toolbars

    private static void AfterToolbar(BlockToolbarServerObjectBuilder ob) => ToGame(ob);
    /// <summary>These are copies: the toolbar itself stays as it is.</summary>
    internal static void ToGame(BlockToolbarServerObjectBuilder ob)
    {
        foreach (var page in ob.Tiles)
            foreach (var tile in page)
                if (tile is ToolbarActionTile { Action: WinchBlockToolAction } control)
                    _action!.SetValue(control, new PistonBlockToolAction());
                else if (tile is ToolbarActionTile { Action: DetailModelSetToolbarAction { Value: TetherAttachmentMode mode } set })
                    set.Value = (int)mode;
    }

    private static void AfterLoading(BlockToolbarServerComponent __instance)
    {
        int winches = 0;
        foreach (var page in __instance.Tiles)
            foreach (var tile in page)
                if (tile is ToolbarActionTile action && FromGame(action)) winches++;
        if (winches > 0) Log.Write($"RESTORED {winches} slot(s) with a winch's Control in the toolbar of {SavedText.Plain(__instance.Entity.DebugName)}");
    }
    /// <summary>The slot is selected in the seat: a group that was not there yet when the toolbar was loaded is now.</summary>
    private static void BeforeControl(BlockToolsComponent __instance, ToolbarSelection? tile)
    {
        if (tile is { } at && __instance.Toolbar?.TryGetTile(at) is ToolbarActionTile action) FromGame(action);
    }

    /// <summary>A piston's Control on a winch can only be the winch's own. In a group all have to be winches.</summary>
    /// <returns>It was one.</returns>
    internal static bool FromGame(ToolbarActionTile tile)
    {
        if (tile.Action is PistonBlockToolAction && tile.Reference switch
            {
                ToolbarActionBlock { Block: { } block } => block.TryGet<WinchBlockComponent>() != null,
                ToolbarActionBlock { Composite: { } kind } => kind.Types.Contains(typeof(WinchBlockComponent)),
                ToolbarActionTargetKind { Kind: { } kind } => kind.Guid == WinchKinds.Kind,
                ToolbarActionGroup { Group: { } group } => BlocksOf(group).ToArray() is { Length: > 0 } all && all.All(b => b.TryGet<WinchBlockComponent>() != null),
                _ => false,
            })
        {
            _action!.SetValue(tile, new WinchBlockToolAction());
            return true;
        }
        if (tile.Action is DetailModelSetToolbarAction { PropertyName: nameof(WinchBlockDetailModel.Attachment), Value: { } value and not TetherAttachmentMode } set && set.DetailModel == typeof(WinchBlockDetailModel))
            set.Value = Enum.TryParse<TetherAttachmentMode>(value.ToString(), out var mode) && Enum.IsDefined(mode) ? mode : TetherAttachmentMode.PreferAnchors;      // whichever kind of number the save made of it
        return false;
    }
    private static IEnumerable<Entity> BlocksOf(GridGroup group) => group.Blocks.Concat(group.SubGroups.SelectMany(BlocksOf));

    // ---- seats: which tools they have given a slot by themselves

    internal static SavedTools? Given(Tools? tools) => tools?.TryGet(typeof(WinchBlockToolAction), out var kinds) == true ? new() { Given = [.. kinds.Select(k => k.Guid)] } : null;

    private static void AfterTools(BlockToolsObjectBuilder ob) => ToGame(ob);
    /// <summary>The list is the seat's own, so the save gets another one without the winch's Control. The rest goes behind the seat's name (AfterEntity).</summary>
    internal static void ToGame(BlockToolsObjectBuilder ob)
    {
        if (ob.ToolsAddedToToolbarAutomatically?.ContainsKey(typeof(WinchBlockToolAction)) != true) return;
        var rest = new Tools();
        foreach (var (tool, kinds) in ob.ToolsAddedToToolbarAutomatically)
            if (tool != typeof(WinchBlockToolAction)) rest.AddRange(tool, kinds);
        ob.ToolsAddedToToolbarAutomatically = rest;
    }

    private static void BeforeTools(BlockToolsComponent __instance, BlockToolsObjectBuilder ob)
    {
        if (Take<SavedTools>(__instance.Entity)?.Given is not { } given) return;
        foreach (var id in given)
            if (Singleton<DefinitionManager>.Instance.TryGetDefinition<BlockKindDefinition>(id, out var kind))
                (ob.ToolsAddedToToolbarAutomatically ??= new()).Add(typeof(WinchBlockToolAction), kind);
    }

    // ---- event controllers

    private static void AfterController(EventControllerObjectBuilder ob) => ToGame(ob);
    internal static void ToGame(EventControllerObjectBuilder ob)
    {
        if (ob.ParameterType is { } watched && Conditions.Contains(watched.Type)) ob.ParameterType = null;       // its name goes behind the entity's (AfterEntity)
    }

    private static void BeforeController(EventControllerServerComponent __instance, EventControllerObjectBuilder ob)
    {
        if (Take<SavedCondition>(__instance.Entity)?.Watches is { } name && ob.ParameterType == null && Array.Find(Conditions, c => c.Name == name) is { } watched)
            ob.ParameterType = watched;
    }
}
