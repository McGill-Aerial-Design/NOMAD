// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // The operator must not get an enabled command without its warnings, and the map menu must open.
    private static void FailedGoToWarnings()
    {
        using (var flight = new FlyingCommand(false))
        using (var item = new ToolStripMenuItem("Fly to here"))
        {
            var player = flight.Player;
            var goTo = GetField<PlannedGoToController>(player, "_goTo");
            WaitUi(() => EmbeddedVideoPlayer.FlightReady.IsCompleted, "the flight display");
            SetField(flight.Plugin, "_goToItem", item);
            // The refusal reads the pose of the frame last, so a fault from there is only in the warnings.
            bool broken = false;
            void Open()
            {
                ShowReadyFrame(flight, () => { if (broken) { SetField(goTo, "_output", null); } });
                typeof(NOMADPlugin).GetMethod("UpdateGoToItem", Private).Invoke(flight.Plugin,
                    new object[] { null, new System.ComponentModel.CancelEventArgs() });
            }
            Open();
            Check(item.Enabled, "The fixture is not ready to fly: " + item.Text);
            broken = true;
            Exception escaped = null;
            try { Open(); }
            catch (TargetInvocationException error) { escaped = error.InnerException; }
            finally { SetField(goTo, "_output", flight.Follow); }
            Check(escaped == null && !item.Enabled && item.Text.Contains("blocked: preflight failed"),
                "Failed warnings leave the command: " + item.Text + "; " + escaped);
        }
    }

    // Depth, a scan and a frame with a camera pose: fly to here can start. read: runs when NOMAD reads the pose.
    private static void ShowReadyFrame(FlyingCommand flight, Action read = null)
    {
        var epoch = GetField<object>(flight, "_epoch");
        flight.Peer.Position(45, 0, 150, 100);
        long now = Stopwatch.GetTimestamp();
        SetField(GetField<VideoSession>(flight.Player, "_session"), "_depthEnabled", true);
        flight.Follow.ObstacleTicks = now; SetField(flight.Player, "_scanSeconds", .1); SetField(flight.Player, "_lastDepthCaptured", now);
        SetField(flight.Player, "_displayedVideoFrame", new VideoFrame(SolidVideoImage(Color.Red), null, 1, 0, now, DateTime.UtcNow, "",
            motion: new VideoMotionSnapshot(epoch, null, seconds => { read?.Invoke(); return true; }, FollowCamera(epoch, now))));
    }

    // Before the start, NOMAD sends nothing. After it, NOMAD stops the go-to, and the operator reads the cause and the hold.
    private static void GoToStartErrors()
    {
        const string cause = "Injected start fault";
        var goal = GoToGoal(60, 0);
        foreach (string when in new[] { "before the start", "before the start, in flight", "after the start", "in the stop" })
        {
            var previous = NotificationService.Shared;
            var service = NotificationService.Shared = new NotificationService();
            try
            {
                using (var flight = new FlyingCommand(false))
                {
                    var goTo = GetField<PlannedGoToController>(flight.Player, "_goTo");
                    WaitUi(() => EmbeddedVideoPlayer.FlightReady.IsCompleted, "the flight display");
                    bool flying = when != "before the start";
                    if (flying)
                    {
                        // The aircraft flies an earlier go-to when the operator starts a new one.
                        flight.Start(); flight.Update();
                        flight.Peer.Until(() => flight.Wire.Any(value => value.vx > 1), () => "the first go-to: " + flight.Sent);
                    }
                    if (when.StartsWith("before the start"))
                    {
                        ShowReadyFrame(flight); SetField(goTo, "_output", null);
                        string refused;
                        try { refused = flight.Player.StartGoTo(goal.Latitude, goal.Longitude); }
                        finally { SetField(goTo, "_output", flight.Follow); }
                        flight.Peer.Pump(300);
                        var told = service.Notifications.Single();
                        Check(refused == null && told.Title == "Fly to here did not start" && !goTo.Active &&
                            told.Message.EndsWith(" NOMAD stopped the earlier fly to here.") == flying &&
                            (flying ? flight.Wire.Last().vx == 0 : flight.Wire.IsEmpty),
                            "An error " + when + ": " + refused + "; " + told.Title + ": " + told.Message + "; " + flight.Sent);
                        if (flying) { continue; }
                        service.ClearAll();
                        // Without a Mission Planner host, the click fails before it reaches the player.
                        typeof(NOMADPlugin).GetMethod("ConfirmGoTo", Private).Invoke(flight.Plugin, null);
                        Check(service.Notifications.Single().Title == "Fly to here did not start" && flight.Wire.IsEmpty,
                            "An error in the confirmation: " + service.Notifications.Single().Title);
                        continue;
                    }
                    ShowReadyFrame(flight);
                    // An aircraft that possibly still flies an earlier command: the end of the new one must not hide its alert.
                    const string red = "Take over by radio if it flies on";
                    var link = flight.Command.Target;
                    service.ShowFailure("Flight command end " + link.System + "." + link.Component + " " +
                        System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(link.Connection), red, "earlier", NotificationSeverity.Critical);
                    LatestSender output = null;
                    EventHandler fault = (sender, args) =>
                    {
                        if (!goTo.Active) { return; }
                        if (when == "in the stop")
                        { output = GetField<LatestSender>(flight.Command, "_output"); SetField(flight.Command, "_output", null); }
                        throw new InvalidOperationException(cause);
                    };
                    var label = GetField<System.Windows.Controls.TextBlock>(flight.Player, "_lblVisionStatus");
                    var text = System.ComponentModel.DependencyPropertyDescriptor.FromProperty(
                        System.Windows.Controls.TextBlock.TextProperty, typeof(System.Windows.Controls.TextBlock));
                    label.Text = "Before the start"; text.AddValueChanged(label, fault);
                    string shown;
                    try { shown = flight.Player.StartGoTo(goal.Latitude, goal.Longitude); }
                    finally { text.RemoveValueChanged(label, fault); output?.Release(); }
                    Check(!goTo.Active, "The go-to flies on after an error " + when + ": " + flight.Status);
                    if (when == "in the stop")
                    {
                        Check(shown == null && service.Notifications.Any(note => note.Title == red && note.Severity == NotificationSeverity.Critical &&
                            note.Message.StartsWith("Fly to here stopped after an error: " + cause)), "The stop hid the first cause: " + shown + "; " +
                            string.Join("; ", service.Notifications.Select(note => note.Message)));
                        continue;
                    }
                    string end = "GO TO stopped after an error: " + cause + FlightCommand.HoldWritten + ".";
                    flight.Peer.Until(() => service.Notifications.Any(note => note.Message == end),
                        () => "the end after an error: " + flight.Status + "; " + string.Join("; ", service.Notifications.Select(note => note.Message)));
                    flight.Peer.Pump(300);
                    Check(service.Notifications.Any(note => note.Message == "earlier"), "The new command removed the alert of the earlier flight.");
                    Check(shown == null && service.Notifications.Single(note => note.Message == end).Title == "NOMAD command stopped after an error" &&
                        flight.Status == end && flight.Wire.Last().vx == 0 && flight.Wire.Last().vy == 0,
                        "After an error the aircraft has: " + flight.Sent + "; " + shown);
                }
            }
            finally { NotificationService.Shared = previous; }
        }
    }

    // An operator who stops a command knows it. After an error of NOMAD, the hold on the link is not enough.
    private static void CommandUpdateErrors()
    {
        ForBoth(flight => CommandError(flight, false));
        ForBoth(flight => CommandError(flight, true));
    }

    // view: the error is in the video view, not in the update of the command.
    private static void CommandError(FlyingCommand flight, bool view)
    {
        var previous = NotificationService.Shared;
        var service = NotificationService.Shared = new NotificationService();
        try
        {
            flight.Fly(false);
            if (view)
            {
                typeof(EmbeddedVideoPlayer).GetMethod("Guarded", Private).Invoke(flight.Player,
                    new object[] { new Action(() => throw new InvalidOperationException("Injected view fault")) });
            }
            // An obstacle memory without its cells: the planner throws inside the update.
            var broken = new ObstacleMemory();
            SetField(broken, "_epoch", GetField<object>(flight.Follow.Map, "_epoch")); SetField(broken, "_cells", null);
            flight.Follow.Map = broken;
            if (view) { }
            else if (flight.Name == "fly to here") { flight.Update(); }
            else
            {
                flight.Peer.Pump(100); flight.Peer.Position(45, 0, 150, 100);
                var camera = FollowCamera(GetField<object>(flight, "_epoch"), Stopwatch.GetTimestamp());
                flight.Follow.ObstacleTicks = Stopwatch.GetTimestamp();
                typeof(EmbeddedVideoPlayer).GetMethod("UpdateFollow", Private).Invoke(flight.Player,
                    new object[] { true, 0.0, new System.Drawing.Size(640, 480), ContactNorth(camera, 60), camera, null });
            }
            flight.Peer.Until(() => service.Notifications.Count == 1 && service.Notifications[0].Message == flight.Status,
                () => "the end of " + flight.Name + " after an error: " + flight.Status + "; " +
                    string.Join("; ", service.Notifications.Select(note => note.Message)));
            flight.CheckHold(1, "An error in the update");
            var shown = service.Notifications[0];
            Check(shown.Title == "NOMAD command stopped after an error" && shown.Severity == NotificationSeverity.Warning &&
                shown.Message.Contains(view ? "the video view failed (InvalidOperationException" : "fault in the "), "The notification is wrong: " + shown.Severity + ", " + shown.Title + ": " + shown.Message);
        }
        finally { NotificationService.Shared = previous; }
    }
}
