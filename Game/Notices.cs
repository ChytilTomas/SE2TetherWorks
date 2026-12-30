using System.Diagnostics;
using Avalonia.Threading;
using Keen.Game2.Client.UI.HUD.Notification;
using Keen.Game2.Client.UI.InGame;
using Keen.Game2.Client.UI.Library;
using Keen.VRage.Core.Game.Components;
using Keen.VRage.Library.Definitions;
using Keen.VRage.Library.Localization;
using Keen.VRage.Library.Utils;
using SE2Core;

namespace SE2TetherWorks.Game;

/// <summary>
/// The few things a player has to know at once, as the game's own notifications: they look like them, go by themselves and hide with the HUD. Everything else is in the panel, on the lamps and in the log.
/// The same way as the game's BehaviorTreeNotificationSessionComponent (4.1.1). Any thread.
/// </summary>
internal static class Notices
{
    private const double Quiet = 5;      // seconds in which the same words are not said again
    private static readonly Dictionary<string, long> Said = [];
    private static Feature _notices = null!;

    public static void Declare() => _notices = Feature.Define("Notifications", _ => { });

    public static void Warn(string text)
    {
        lock (Said)
        {
            long now = Stopwatch.GetTimestamp();
            if (Said.TryGetValue(text, out long before) && Stopwatch.GetElapsedTime(before, now).TotalSeconds < Quiet)
                return;
            if (Said.Count > 50) Said.Clear();
            Said[text] = now;
        }
        _notices.Run(() => Dispatcher.UIThread.Post(() => _notices.Run(() => Show(text))));
    }

    private static void Show(string text)
    {
        if (Sessions.Client is not { IsUnloading: false } client || client.TryGet<InGameUI>() is not { } ui)
            return;
        var icon = Singleton<DefinitionManager>.Instance.GetConfiguration<IconsConfiguration>().CrossIcon;
        ui.ShowNotification(HudNotification.CreateTextNotification(icon, LocKey.FromString(text), NotificationPriority.Normal, NotificationType.Error));
    }
}
