// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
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
            SetField(GetField<VideoSession>(player, "_session"), "_depthEnabled", true);
            SetField(flight.Plugin, "_goToItem", item);
            // The refusal reads the pose of the frame last, so a fault from there is only in the warnings.
            bool broken = false;
            var epoch = new object();
            void Open()
            {
                flight.Peer.Position(45, 0, 150, 100);
                long now = Stopwatch.GetTimestamp();
                flight.Follow.ObstacleTicks = now; SetField(player, "_scanSeconds", .1); SetField(player, "_lastDepthCaptured", now);
                SetField(player, "_displayedVideoFrame", new VideoFrame(SolidVideoImage(Color.Red), null, 1, 0, now,
                    DateTime.UtcNow, "", motion: new VideoMotionSnapshot(epoch, null, seconds =>
                    {
                        if (broken) { SetField(goTo, "_output", null); }
                        return true;
                    }, FollowCamera(epoch, now))));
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
}
