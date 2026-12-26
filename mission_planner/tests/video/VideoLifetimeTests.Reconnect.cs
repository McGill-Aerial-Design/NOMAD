// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void HudReconnect() => CheckReconnect(create =>
    {
        var hud = new PictureBox();
        var video = new HudVideoPlayer(hud, frame => hud.Image = frame, () => hud.Image, create);
        return new ReconnectView
        {
            Start = () => video.Start("fake"), Stop = video.Dispose, Tick = () => Tick(video),
            Picture = () => hud.Image != null, Trying = () => video.IsActive,
            Dispose = () => { video.Dispose(); hud.Dispose(); }
        };
    });

    private static void PlayerReconnect() => CheckReconnect(create =>
    {
        var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Lost", Url = OwnAddress() }, true,
            CancellationToken.None, create);
        var label = GetField<System.Windows.Controls.TextBlock>(player, "_lblStatus");
        return new ReconnectView
        {
            Start = player.StartStream, Stop = player.StopStream, Tick = () => Tick(player),
            Picture = () => player.DisplayedVideoFrame != null, Trying = () => label.Text == VideoReconnect.Lost,
            Dispose = player.Dispose
        };
    });

    private sealed class ReconnectView
    {
        internal Action Start, Stop, Tick, Dispose;
        internal Func<bool> Picture, Trying;
    }

    private static void CheckReconnect(Func<Func<IVideoPipeline>, ReconnectView> open)
    {
        var pipelines = new List<FakeVideoPipeline>();
        Func<int> count = () => { lock (pipelines) { return pipelines.Count; } };
        Func<IVideoPipeline> create = () =>
        {
            var next = new FakeVideoPipeline();
            lock (pipelines) { pipelines.Add(next); }
            return next;
        };
        Action<int> started = number =>
            WaitUi(() => count() == number && pipelines[number - 1].ReadEntered.IsSet, "start " + number);
        Action<double> pass = seconds =>
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            WaitUi(() => clock.Elapsed > TimeSpan.FromSeconds(seconds), "the time of the next start");
        };

        // This address gives no picture: the operator must see the error, not new starts.
        var view = open(create);
        view.Start(); started(1);
        pipelines[0].Frames.CompleteAdding(); // The next read fails.
        pass(0.3); view.Tick(); pass(1.5);
        Check(count() == 1 && !view.Trying(), "A video that never played started again");
        view.Dispose();

        view = open(create);
        view.Start();
        // Start 3 has no operator action before it.
        for (int number = 2; number <= 3; ++number)
        {
            started(number);
            pipelines[number - 1].Frames.Add(new Bitmap(2, 2));
            WaitUi(() => { view.Tick(); return view.Picture(); }, "the picture of start " + number);
            pipelines[number - 1].Frames.CompleteAdding();
            WaitUi(() => { view.Tick(); return !view.Picture(); }, "the end of start " + number);
            Check(view.Trying(), "The lost video does not say that it starts again");
        }
        view.Stop(); pass(2.5);
        Check(count() == 3, "A stopped video started again");
        view.Dispose();
        pipelines.ForEach(CheckClean);
    }

    private static void ReconnectRules()
    {
        using (var session = new VideoSession(() => new FakeVideoPipeline { FailStartup = true }))
        {
            session.Start("fake"); Wait(session.Completion, "the failed start");
            var reconnect = new VideoReconnect();
            Check(reconnect.NextWait(session) == null, "A video without a picture starts again");
            reconnect.OnPicture();
            var waits = Enumerable.Range(0, 5).Select(index => reconnect.NextWait(session)?.TotalSeconds).ToArray();
            Check(waits.SequenceEqual(new double?[] { 1, 2, 5, 10, 10 }), "Wrong waits: " + string.Join(", ", waits));
        }
        // The operator must change the lens or the computer first, or the worker already used its restarts.
        foreach (var error in new Exception[] { new InvalidOperationException(MediaWire.LensAspectMismatch),
            new MediaWorkerException() })
        {
            using (var session = new VideoSession(() => throw error))
            {
                session.Start("fake"); Wait(session.Completion, "the end by " + error.GetType().Name);
                var reconnect = new VideoReconnect(); reconnect.OnPicture();
                Check(reconnect.NextWait(session) == null, "This error starts the video again: " + error.Message);
            }
        }
    }
}
