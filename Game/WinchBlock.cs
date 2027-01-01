using System.Collections.Concurrent;
using System.ComponentModel;
using Avalonia.Controls;
using Avalonia.Data;
using Keen.Game2.Client.UI.TerminalScreen.ControlPanel.BlockDetails;
using Keen.Game2.Simulation.StreamedUI.Terminal.ControlPanel.BlockDetails;
using Keen.Game2.Simulation.WorldObjects.CubeBlocks;
using Keen.VRage.Core;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Core.Game.Data;
using Keen.VRage.Core.Game.Systems;
using Keen.VRage.DCS.Annotations;
using Keen.VRage.DCS.Annotations.Signals;
using Keen.VRage.DCS.Components;
using Keen.VRage.DCS.Scenes;
using Keen.VRage.Library.Mathematics;
using Keen.VRage.Library.Reflection;
using Keen.VRage.Library.Serialization;
using Keen.VRage.Library.Serialization.Validation;
using Keen.VRage.Library.UI;
using Keen.VRage.Library.UI.PropertyInspector;
using Keen.VRage.Library.UI.PropertyInspector.Visibility;
using Keen.VRage.Library.Units;
using Keen.VRage.Library.Utils;
using Keen.VRage.Library.Utils.Cloning;
using Keen.VRage.Multiplayer.Annotations;
using SE2TetherWorks.Looks;
using SE2TetherWorks.Solver;
using Component = Keen.VRage.DCS.Components.Component;

namespace SE2TetherWorks.Game;

/// <summary>Only to read worlds from before Phase 8. Nothing of it is written any more: what is saved now is <see cref="SavedWinch"/>, as text (<see cref="Saving"/>).</summary>
[Serialize, Cloneable]
public partial class WinchObjectBuilder
{
    public float Velocity = 1;
    /// <summary>For the Control action. 0 in worlds from before it had one of its own: the same as <see cref="Velocity"/>, as it was then.</summary>
    public float ControlVelocity = 0;
    public float MinLength = 0;
    public float MaxLength = 250;
    /// <summary>The magnet's two settings. In worlds from before there were two the magnet was not saved: off, as it was then after loading.</summary>
    public bool Attraction = false;
    public bool AutoLock = false;
    /// <summary>A <see cref="TetherAttachmentMode"/>. Empty in worlds from before there were anchors: anchors first.</summary>
    public string Attachment = "";
    /// <summary>Light, Medium or Heavy: set by the block's definition. All values of a class are in tetherworks.json.</summary>
    public string Class = "Medium";
    public bool Broken = false;
    /// <summary>A <see cref="CableState"/>. Empty in worlds from before there was one.</summary>
    public string Cable = "";

    internal SavedWinch Now() => new() { Velocity = Velocity, ControlVelocity = ControlVelocity, MinLength = MinLength, MaxLength = MaxLength, Attraction = Attraction, AutoLock = AutoLock, Attachment = Attachment, Cable = Cable.Length == 0 && Broken ? nameof(CableState.Breaking) : Cable };
}

/// <summary>Which class a block is, by the id of its definition: so no save has to say it.</summary>
internal static class WinchKinds
{
    private static readonly Dictionary<Guid, CableKind> Kinds = new()
    {
        [new("79bc5471-312a-5ba0-9189-80c3d61f51d5")] = CableKind.Light, [new("4f32561e-66a9-5661-94be-5229285ce0f2")] = CableKind.Medium, [new("8cc1040b-d420-515e-b03f-0416a3027e80")] = CableKind.Heavy,
        [new("15860a47-64ad-5b8e-935e-075ff71ac806")] = CableKind.Light, [new("d855b670-ced1-56d5-b529-1f8e649a27ad")] = CableKind.Medium, [new("d8b2d15a-ac3c-560c-a220-3e7e39de4522")] = CableKind.Heavy,       // the anchors
    };
    /// <summary>The three winches in the build menu: what a seat's slot for "all winches" points at.</summary>
    public static readonly Guid Kind = new("3a98ac6b-affd-59c5-8e51-d96c80c730fe");
    /// <summary>tests/content.sh compares this with the blocks.</summary>
    public static bool Knows(Guid block) => Kinds.ContainsKey(block);
    public static CableKind Of(Guid block) => Kinds.TryGetValue(block, out var kind) ? kind : CableKind.Medium;
}

/// <summary>
/// The winch as a block. On the server it holds the player's settings and the commands (<see cref="WinchControl"/>) that panel, toolbar and Control
/// action give; <see cref="Tethers"/> finds it, runs its motor and brake and tells it what to show. It has no physics of its own.
/// </summary>
public partial class WinchBlockComponent : Component, IInSceneListener
{
    /// <summary>Where the cable leaves the block, in its own coordinates, and the way out.</summary>
    internal static (Vector3 At, Vector3 Way) OutletOf(CableKind kind) => (WinchShape.Of(kind).Outlet, new(0, 0, 1));

    /// <summary>All winch blocks of this process, those of the client's scene too.</summary>
    internal static readonly ConcurrentDictionary<WinchBlockComponent, byte> All = new();

    [Component] private readonly PowerableBlockComponent _block;

    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private float _velocity;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private float _controlVelocity;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private float _minLength;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private float _maxLength;
    /// <summary>Follows <see cref="WinchControl.FreeSpool"/>, which the winch and every command can end.</summary>
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private bool _freeSpool;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private bool _attraction;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private bool _autoLock;
    [SyncProperty(Flags = SyncPropertyFlags.PrivateSetter)] private TetherAttachmentMode _attachment;

    internal WinchControl Control { get; private set; } = new();
    /// <summary>This block stands for another one that a split grid lost, and takes over its running winch with everything that was asked of it.</summary>
    internal void TakeOver(WinchControl running) => Control = running;
    /// <summary>Which of the three winches it is.</summary>
    internal CableKind Kind { get; private set; } = CableKind.Medium;
    /// <summary>Kept here and with the world, not in the plugin's list of winches: only a block with all its parts in it has a cable.</summary>
    internal CableState Cable;
    /// <summary>Ticks to wait before the winch works again, after a fault.</summary>
    internal int Rest;

    /// <summary>The least a maximum length may be.</summary>
    internal const float LeastMaximum = 1;
    // never below the least value, whatever the settings file says: Math.Clamp would throw while the block loads
    internal static float FastestOf(CableKind kind) => SettingsFile.Current.Class(kind).Winch is var w ? (float)Math.Max(WinchControl.LeastVelocity, Math.Min(w.SpeedOut, w.SpeedIn)) : 0;
    internal static float LongestOf(CableKind kind) => Math.Max(LeastMaximum, (float)SettingsFile.Current.Class(kind).MaxLengthM);
    private float MostVelocity => FastestOf(Kind);
    private float MostLength => LongestOf(Kind);

    /// <summary>The cable that was outside when the world was saved, until <see cref="Tethers"/> has put it back.</summary>
    internal SavedWinch? Pending;
    /// <summary>Ticks it has waited for the ground, or for the grid its head held.</summary>
    internal int Waited;

    [Init]
    protected void Init()
    {
        Kind = WinchKinds.Of(_block.Definition.Guid);
        var saved = Saving.Take<SavedWinch>(Entity) ?? new();
        Cable = Enum.TryParse<CableState>(saved.Cable, out var cable) && Enum.IsDefined(cable) ? cable : CableState.Unfinished;
        static float Sound(float value, float otherwise) => float.IsFinite(value) ? value : otherwise;
        _maxLength = Math.Clamp(Sound(saved.MaxLength, 0) is > 0 and var most ? most : MostLength, LeastMaximum, MostLength);
        _minLength = Math.Clamp(Sound(saved.MinLength, 0), 0, _maxLength);
        _velocity = Math.Clamp(Sound(saved.Velocity, 1), (float)WinchControl.LeastVelocity, MostVelocity);
        _controlVelocity = Sound(saved.ControlVelocity, 0) is > 0 and var own ? Math.Clamp(own, (float)WinchControl.LeastVelocity, MostVelocity) : _velocity;
        (_attraction, _autoLock) = (saved.Attraction, saved.AutoLock);
        _attachment = Enum.TryParse<TetherAttachmentMode>(saved.Attachment, ignoreCase: true, out var mode) && Enum.IsDefined(mode) ? mode : TetherAttachmentMode.PreferAnchors;
        Control.FreeSpool = _freeSpool = saved.FreeSpool;
        Pending = saved.Out != null ? saved : null;
        // before the first event controller asks: else it sees a winch that is not locked, then one that is, and runs its actions for both
        Now = new(Pending?.Out!.Locked == true && Cable == CableState.Whole, Cable == CableState.Broken, MathF.Round((float)Sound((float)(Pending?.Out!.Length ?? 0), 0), 2), Pending?.Out!.Pull is { Length: > 0 } pull ? MathF.Round(Sound((float)(pull.Max() / 1000), 0), 2) : 0);
        Tell(loading: true);
    }

    /// <summary>Settings and state for a save, a copy or a blueprint. Where the cable is, and whether the drum runs free, is added by <see cref="Saving"/> for a world alone.</summary>
    internal SavedWinch ToSave() => new() { Velocity = Velocity, ControlVelocity = ControlVelocity, MinLength = MinLength, MaxLength = MaxLength, Attraction = Attraction, AutoLock = AutoLock, Attachment = Attachment.ToString(), Cable = Cable.ToString() };

    void IInSceneListener.OnAddedToScene() => All[this] = 0;
    void IInSceneListener.OnBeforeRemovedFromScene() { Control.Stop(); All.TryRemove(this, out _); }

    // ---- its parts, as the game counts them: for the block's cost, the welder and the grinder

    /// <summary>
    /// All parts of the block. The first ones are the winch without a cable, alike in every class; the rest are the cable's. Where the game says "critical" is another matter: like
    /// its own blocks a winch works from about 70 % on, so part of the bigger cables is critical too. tests/content.sh compares both with the recipes.
    /// </summary>
    private const long PartsOfWinch = 20;
    internal long Parts => (long)(double)_block.Definition.TotalItemAmount;
    internal long PartsOfCable => Math.Max(0, Parts - PartsOfWinch);
    private long PartsAt(float progress) => (long)(double)_block.Definition.GetItemPresenceForCurrentBuildProgress(progress);
    internal long PartsInside => PartsAt(_block.EffectiveBuildProgress);
    /// <summary>None of its parts has been ground out. Damage does not count here: whether a damaged block works is the game's decision.</summary>
    internal bool Built => PartsAt(_block.BuildProgress) >= Parts;

    /// <summary>What the state of the block means for its cable. A break is turned into damage here.</summary>
    internal CableStep LookAfterCable()
    {
        var step = CableParts.Next(ref Cable, Parts, PartsOfCable, PartsInside, PartsAt(_block.BuildProgress));
        if (step == CableStep.Damage)
        {
            Damage();
            CableParts.Next(ref Cable, Parts, PartsOfCable, PartsInside, PartsAt(_block.BuildProgress));
        }
        return step;
    }

    /// <summary>For the log.</summary>
    internal string Health => FormattableString.Invariant($"health {_block.HealthIntegrity:0.000}, built {_block.BuildProgress:0.000}, works {_block.Functional}");

    /// <summary>The health at which the block has lost the parts of its cable and no others.</summary>
    internal float HealthWithoutCable
    {
        get
        {
            float least = _block.Definition.DestructionThreshold;       // at this health the game counts no parts any more, and below it the block is destroyed
            return least + (_block.HealthIntegrity - least) * (float)(CableParts.WithoutCable(Parts, PartsOfCable) / _block.EffectiveBuildProgress);
        }
    }

    /// <summary>
    /// Takes the cable's parts out of the block by the game's own damage. Every piece of the block gets the same share of it: the usual way kills one piece after
    /// the other, and with them goes what is fastened to them. So no piece dies, nothing comes off, and what is lost is exactly the cable.
    /// </summary>
    private void Damage()
    {
        float health = _block.HealthIntegrity, after = HealthWithoutCable;
        if (Entity.TryGet<BreakableBlockComponent>() is { } breakable)
        {
            foreach (var piece in breakable.Definition.Fractures.Keys)
                if (!breakable.IsFractureDead(piece))
                    breakable.SetFractureIntegrity(piece, breakable.GetFractureIntegrity(piece) * after / health);
        }
        else
            _block.DealDamage(new BlockDamageInfo { AbsoluteDamage = (health - after) * _block.Definition.MaxHealth });
    }

    internal Entity Grid => _block.Grid.Entity;
    /// <summary>Built, not broken, switched on.</summary>
    internal bool Working => _block.Working;
    internal bool Functional => _block.Functional;
    internal bool Supplied => _block.Supplied;
    internal bool Enabled { get => _block.Enabled; set => _block.Enabled = value; }
    internal bool IsIn(Scene scene) => ReferenceEquals(Data.Scene, scene);
    internal (Vector3 At, Vector3 Way) OnGrid
    {
        get { var place = Data.GetRelativeTransform(); var (at, way) = OutletOf(Kind); return (RelativeTransform.Transform(at, place), RelativeTransform.TransformDirection(way, place)); }
    }

    /// <summary>The game lets everybody use panel and toolbar of a block. A winch asks whether the player may use it. Stopping is always allowed.</summary>
    internal bool MayUse
    {
        get
        {
            bool may = Access.MayUse(this.GetSession(), Grid, Entity);
            if (!may) { Tethers.Say("You have no access to that winch"); Notices.Warn("You have no access to this winch"); }
            return may;
        }
    }

    internal void SetVelocity(float value) { Velocity = Math.Clamp(value, (float)WinchControl.LeastVelocity, MostVelocity); Tell(); }
    internal void SetControlVelocity(float value) { ControlVelocity = Math.Clamp(value, (float)WinchControl.LeastVelocity, MostVelocity); Tell(); }
    // One limit pushes the other along. Clipping the one being moved would leave its slider at a value that does not count:
    // the game never sends a corrected value back to the player who wrote it.
    internal void SetMinLength(float value)
    {
        value = Math.Clamp(value, 0, MostLength);
        if (MaxLength < value) MaxLength = value;
        MinLength = value;
        Tell();
    }

    internal void SetMaxLength(float value)
    {
        value = Math.Clamp(value, LeastMaximum, MostLength);
        if (MinLength > value) MinLength = value;
        MaxLength = value;
        Tell();
    }

    /// <summary>What already stands so is only an open panel that says it once more: meanwhile a command may have ended it.</summary>
    internal void SetFreeSpool(bool on)
    {
        if (FreeSpool == on) return;
        WinchCommands.Add(this, on ? "Free Spool on" : "Free Spool off");
        Control.FreeSpool = on;
        FollowFreeSpool();
    }
    /// <summary>In every tick: panel and toolbar show what is so.</summary>
    internal void FollowFreeSpool() { if (FreeSpool != Control.FreeSpool) FreeSpool = Control.FreeSpool; }

    internal void SetAttraction(bool on) { Attraction = on; Tell(); }
    internal void SetAutoLock(bool on) { AutoLock = on; Tell(); }
    internal void SetAttachment(TetherAttachmentMode mode) { if (Enum.IsDefined(mode)) Attachment = mode; Tell(); }

    [VelocityProperty, Server("LocalOnly")] private void OnVelocity(float value) => _velocity = value;
    [ControlVelocityProperty, Server("LocalOnly")] private void OnControlVelocity(float value) => _controlVelocity = value;
    [MinLengthProperty, Server("LocalOnly")] private void OnMinLength(float value) => _minLength = value;
    [MaxLengthProperty, Server("LocalOnly")] private void OnMaxLength(float value) => _maxLength = value;
    [FreeSpoolProperty, Server("LocalOnly")] private void OnFreeSpool(bool value) => _freeSpool = value;
    [AttractionProperty, Server("LocalOnly")] private void OnAttraction(bool value) => _attraction = value;
    [AutoLockProperty, Server("LocalOnly")] private void OnAutoLock(bool value) => _autoLock = value;
    [AttachmentProperty, Server("LocalOnly")] private void OnAttachment(TetherAttachmentMode value) => _attachment = value;

    private void Tell(bool loading = false)
    {
        // noted here, where a change really reaches the winch: an open panel follows a toolbar's change and would say the same once more
        if (!loading && Control.Attraction != _attraction) WinchCommands.Add(this, _attraction ? "Attraction on" : "Attraction off");
        if (!loading && Control.AutoLock != _autoLock) WinchCommands.Add(this, _autoLock ? "Auto Lock on" : "Auto Lock off");
        Control.MinLength = 0;      // else the old pair could clip the new one
        Control.MaxLength = _maxLength;
        Control.MinLength = _minLength;
        Control.Velocity = _velocity;
        Control.HeldVelocity = _controlVelocity;
        Control.Attraction = _attraction;
        Control.AutoLock = _autoLock;
        Control.Mode = _attachment;
    }

    /// <summary>What event controllers can ask of this winch. Told ten times a second, on the thread of the game's own simulation.</summary>
    internal readonly record struct Facts(bool Locked, bool Broken, float Length, float Tension);
    internal Facts Now { get; private set; }
    internal event Action<Facts>? NowChanged;
    internal void Tell(in Facts now) { if (now == Now) return; Now = now; NowChanged?.Invoke(now); }

    /// <summary>What the panel shows now; somebody listens only while a panel or toolbar uses this winch.</summary>
    internal string Status { get; private set; } = "";
    internal event Action? StatusChanged;
    internal bool Listened => StatusChanged != null;
    internal void Show(string status)
    {
        if (status == Status)
            return;
        Status = status;
        StatusChanged?.Invoke();
    }
}

/// <summary>The winch in the control panel. The game makes the sliders and buttons from it, and the toolbar actions as well.</summary>
[Replicate, BlockDetailDisplayMode(DisplayMode.Controls | DisplayMode.StatusInfo), Cloneable, Serialize]
public partial class WinchBlockDetailModel : BlockDetailModel
{
    // The ends of the sliders, from the class. The client gets them as values: the game follows an end only when that value itself changes.
    // Until they arrive the widest of all classes counts, so that no setting is cut.
    [Notify, InheritAllToProperty, HideInInspector, NoToolbarAction] private float _velocityMax = Enum.GetValues<CableKind>().Max(WinchBlockComponent.FastestOf);
    [Notify, InheritAllToProperty, HideInInspector, NoToolbarAction] private float _lengthMax = Enum.GetValues<CableKind>().Max(WinchBlockComponent.LongestOf);

    [Notify, Slider(null), Range<float>("VelocityMin", "VelocityMax", RangeMode.InIn), Speed, Label("TW_Velocity"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.VelocityProperty, float>>]
    private float _velocity;
    // the speed of the Control action, apart from the other one as at the game's pistons, rotors and hinges
    [Notify, Slider(null), Range<float>("VelocityMin", "VelocityMax", RangeMode.InIn), Speed, Label("TW_ControlVelocity"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.ControlVelocityProperty, float>>]
    private float _controlVelocity;
    [Notify, Slider(null), Range<float>(0f, "LengthMax", RangeMode.InIn), Length, Label("TW_MinLength"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.MinLengthProperty, float>>]
    private float _minLength;
    [Notify, Slider(null), Range<float>("LengthLeastMax", "LengthMax", RangeMode.InIn), Length, Label("TW_MaxLength"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.MaxLengthProperty, float>>]
    private float _maxLength;

    // Switches. The game makes three things of each for the toolbar: Switch, and Set to on or to off.
    [Notify, Label("TW_FreeSpool"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.FreeSpoolProperty, bool>>]
    private bool _freeSpool;
    [Notify, Label("TW_Attraction"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.AttractionProperty, bool>>]
    private bool _attraction;
    [Notify, Label("TW_AutoLock"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.AutoLockProperty, bool>>]
    private bool _autoLock;
    // A choice: the panel gets a selector, the toolbar one Set for each, and so do timers and event controllers.
    [Notify, Label("TW_Attachment"), InheritAllToProperty, SyncFromClients(null), Bind<Prop<WinchBlockComponent.AttachmentProperty, TetherAttachmentMode>>]
    private TetherAttachmentMode _attachment;

    // A button on the client turns its flag over; the server sees the change. The way of the game's own magnetic plate.
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _extend;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _retract;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _reverse;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _stop;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _lock;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _unlock;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _switchLock;
    [Notify, SyncFromClients(null), InheritAllToProperty, HideInInspector, NoToolbarAction] private bool _resetCable;

    [Notify, InheritAllToProperty, HideInInspector] private string _status = "";

    [HideInInspector] public float VelocityMin => (float)WinchControl.LeastVelocity;
    [HideInInspector] public float LengthLeastMax => WinchBlockComponent.LeastMaximum;

    [Label("TW_Extend"), Button(null)] public void ExtendButton() => Extend = !Extend;
    [Label("TW_Retract"), Button(null)] public void RetractButton() => Retract = !Retract;
    [Label("TW_Reverse"), Button(null)] public void ReverseButton() => Reverse = !Reverse;
    [Label("TW_Stop"), Button(null)] public void StopButton() => Stop = !Stop;
    // the magnet in the head, with the words of the game's magnetic plate
    [Label("TW_Lock"), Button(null)] public void LockButton() => Lock = !Lock;
    [Label("TW_Unlock"), Button(null)] public void UnlockButton() => Unlock = !Unlock;
    [Label("TW_SwitchLock"), Button(null)] public void SwitchLockButton() => SwitchLock = !SwitchLock;
    [Label("TW_ResetCable"), Button(null)] public void ResetCableButton() => ResetCable = !ResetCable;
}

[BlockDetailProvider, Cloneable]
internal partial class WinchBlockDetailModelServer : WinchBlockDetailModel, IDisposable
{
    [Component] private readonly WinchBlockComponent _winch;

    public WinchBlockDetailModelServer()
    {
        VelocityMax = WinchBlockComponent.FastestOf(_winch.Kind);
        LengthMax = WinchBlockComponent.LongestOf(_winch.Kind);
        Status = _winch.Status;
        _winch.StatusChanged += OnStatus;
        PropertyChanged += OnPropertyChanged;
    }

    public void Dispose()
    {
        _winch.StatusChanged -= OnStatus;
        PropertyChanged -= OnPropertyChanged;
    }

    private void OnStatus() => Status = _winch.Status;

    private void OnPropertyChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName is nameof(Stop))
        {
            _winch.Control.Stop();
            return;
        }
        if (e.PropertyName is not (nameof(Velocity) or nameof(ControlVelocity) or nameof(MinLength) or nameof(MaxLength) or nameof(Extend) or nameof(Retract) or nameof(Reverse) or nameof(Lock) or nameof(Unlock) or nameof(SwitchLock) or nameof(FreeSpool) or nameof(Attraction) or nameof(AutoLock) or nameof(Attachment) or nameof(ResetCable)) || !_winch.MayUse)
            return;
        switch (e.PropertyName)
        {
            case nameof(Velocity): _winch.SetVelocity(Velocity); break;
            case nameof(ControlVelocity): _winch.SetControlVelocity(ControlVelocity); break;
            case nameof(MinLength): _winch.SetMinLength(MinLength); break;
            case nameof(MaxLength): _winch.SetMaxLength(MaxLength); break;
            case nameof(Extend): _winch.Control.Extend(); break;
            case nameof(Retract): _winch.Control.Retract(); break;
            case nameof(Reverse): _winch.Control.Reverse(); break;
            case nameof(Lock): WinchCommands.Add(_winch, "Lock"); _winch.Control.Lock(); break;
            case nameof(Unlock): WinchCommands.Add(_winch, "Unlock"); _winch.Control.Unlock(); break;
            case nameof(SwitchLock): WinchCommands.Add(_winch, "Switch lock"); _winch.Control.SwitchLock(); break;
            case nameof(FreeSpool): _winch.SetFreeSpool(FreeSpool); break;
            case nameof(Attraction): _winch.SetAttraction(Attraction); break;
            case nameof(AutoLock): _winch.SetAutoLock(AutoLock); break;
            case nameof(Attachment): _winch.SetAttachment(Attachment); break;
            case nameof(ResetCable): _winch.Control.ResetCable(); break;
        }
    }
}

/// <summary>The readings in the panel's status area.</summary>
[BlockDetailView(typeof(WinchBlockDetailModel), DisplayMode.StatusInfo)]
public class WinchStatusView : UserControl
{
    public WinchStatusView()
    {
        var text = new TextBlock { TextWrapping = Avalonia.Media.TextWrapping.Wrap, TextTrimming = Avalonia.Media.TextTrimming.None };      // the game's own style cuts long lines off
        text[!TextBlock.TextProperty] = new Binding(nameof(WinchBlockDetailModel.Status));
        text.Bind(TextBlock.FontSizeProperty, text.GetResourceObservable("Text-Size-Medium"));       // the size of the game's own readings
        Content = text;
    }
}
