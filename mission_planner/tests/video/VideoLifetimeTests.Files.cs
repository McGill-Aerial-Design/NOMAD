// SPDX-License-Identifier: Apache-2.0
using System;
using System.ComponentModel;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using NOMAD.MissionPlanner;
using Label = System.Windows.Controls.TextBlock;

internal static partial class VideoLifetimeTests
{
    // The operator gets the cause of a file that was not written, the log gets the full error, and no part of a file stays.
    private static void FailedPictureFiles()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Files-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        var logPath = typeof(Log).GetField("_logPath", BindingFlags.Static | BindingFlags.NonPublic);
        var previous = logPath.GetValue(null); string log = Path.Combine(directory, "files.log");
        // A file in the place of the output folder.
        string blocked = Path.Combine(directory, "blocked"); File.WriteAllText(blocked, "");
        string Windows(int code) => new Win32Exception(code).Message;
        Log.Flush(5000); logPath.SetValue(null, log);
        var shared = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        bool Shows(string title, string message) => service.Notifications.Any(item => item.Title == title && item.Message == message);
        try
        {
            var pipeline = new FakeVideoPipeline();
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Files", Url = OwnAddress() }, true,
                CancellationToken.None, () => pipeline))
            {
                player.StartStream(); Wait(pipeline.ReadEntered, "file test source");
                PlayerVisionFrame(player, pipeline, Color.Red);
                player.ObservationDirectory = blocked;
                Check(WaitUi(player.SaveObservationAsync(), "failed observation") == null &&
                    player.TrackingStatus == "Observation could not be saved: " + Windows(183) &&
                    Shows("Observation failed", Windows(183)),
                    "The operator does not get the cause of a failed observation: " + player.TrackingStatus);
                long before = System.Diagnostics.Stopwatch.GetTimestamp();
                Check(SaveSnapshot(player, blocked) == null, "A snapshot in a blocked folder claimed success");
                // The next pictures must not replace the text for 3 s. A slow computer needs longer for the next one.
                Check(GetField<long>(player, "_savedStatusUntil") >= before + 3 * System.Diagnostics.Stopwatch.Frequency,
                    "The next picture replaces the text of a failed snapshot");
                SetField(player, "_savedStatusUntil", long.MaxValue);
                PlayerVisionFrame(player, pipeline, Color.Blue);
                string status = GetField<Label>(player, "_lblStatus").Text;
                Check(status == "Snapshot could not be saved" && Shows("Snapshot failed", Windows(3)),
                    "The operator does not get the cause of a failed snapshot: " + status + "; " + string.Join("; ",
                        service.Notifications.Select(item => item.Title + ": " + item.Message)));

                string output = Path.Combine(directory, "output"), picture = Path.Combine(output, "observation.png");
                Exception cause = null;
                try
                {
                    typeof(EmbeddedVideoPlayer).GetMethod("WriteObservation", BindingFlags.Static | BindingFlags.NonPublic)
                        .Invoke(null, new object[] { player.DisplayedVideoFrame, new BrokenMetadata(), picture,
                            Path.ChangeExtension(picture, ".json") });
                }
                catch (TargetInvocationException error) { cause = error.GetBaseException(); }
                Check(cause?.Message == "Broken metadata" && Directory.GetFiles(output).Length == 0,
                    "A failed observation hides its cause or leaves a file: " + cause);
            }
            string part = Path.Combine(directory, "part.png");
            string failure = null;
            try { NewFile.Write(part, stream => { stream.WriteByte(1); throw new IOException("Fixture disk"); }); }
            catch (IOException error) { failure = NewFile.Cause(error); }
            Check(failure == "Fixture disk" && !File.Exists(part), "A partial file stays, or its cause is lost: " + failure);
            Check(Log.Flush(30000), "The log did not finish");
            string text = File.ReadAllText(log);
            Check(text.Contains("Observation failed") && text.Contains("Snapshot failed") &&
                text.Contains("DirectoryNotFoundException"), "The log does not have the full errors: " + text);
        }
        finally { NotificationService.Shared = shared; Log.Flush(5000); logPath.SetValue(null, previous); Directory.Delete(directory, true); }
    }

    private static string SaveSnapshot(EmbeddedVideoPlayer player, string directory) =>
        WaitUi(player.SaveSnapshotAsync(directory), "the snapshot");

    // A snapshot has the picture on screen, and its name has the time of that picture.
    private static void CheckSnapshot(EmbeddedVideoPlayer player, string directory, DateTime receivedUtc, Color color)
    {
        string path = SaveSnapshot(player, directory);
        Check(path != null && Path.GetFileName(path).StartsWith("NOMAD_" + receivedUtc.ToLocalTime().ToString("yyyyMMdd_HHmmss_fff_")),
            "The snapshot of " + receivedUtc.ToLocalTime().ToString("HH:mm:ss.fff") + " has the name " + path);
        using (var picture = new Bitmap(path))
        {
            var pixel = picture.GetPixel(5, 5);
            Check(Math.Abs(pixel.R - color.R) + Math.Abs(pixel.G - color.G) + Math.Abs(pixel.B - color.B) < 60,
                "The snapshot does not have the picture on screen: " + pixel);
        }
        File.Delete(path);
    }

    private static void TrueSnapshotAndTexts()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Snapshot-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        try
        {
            var pipeline = new FakeVideoPipeline();
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "First", Url = OwnAddress() }, true,
                CancellationToken.None, () => pipeline))
            {
                var label = GetField<Label>(player, "_lblStatus");
                player.StartStream(); Wait(pipeline.ReadEntered, "snapshot source");
                PlayerVisionFrame(player, pipeline, Color.Red);
                Thread.Sleep(700);
                CheckSnapshot(player, directory, player.DisplayedVideoFrame.ReceivedUtc, Color.Red);
                Tick(player);
                Check(label.Text.StartsWith("Video stale. Saved: NOMAD_"), "The result of an old picture is lost: " + label.Text);
                SetField(player, "_savedStatusUntil", 0L); Tick(player);
                Check(label.Text == "Video stale; waiting for frames", "Old video is not marked: " + label.Text);

                pipeline.Frames.CompleteAdding(); // The next read fails.
                WaitUi(() => { Tick(player); return label.Text.StartsWith("Error: "); }, "the error of the first input");
                player.UpdateInput(new VideoInputProfile { Name = "Second", Url = OwnAddress() });
                WaitUi(() => label.Text != "Stopping…", "the end of the first input");
                Check(label.Text == "Stopped", "The second input shows the error of the first: " + label.Text);
            }
            // The operator selects the second input, and then the first one fails while it closes.
            var closing = new FakeVideoPipeline { CloseFault = new InvalidOperationException("late fault") };
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "First", Url = OwnAddress() }, true,
                CancellationToken.None, () => closing))
            {
                player.StartStream(); Wait(closing.ReadEntered, "the source that fails at its end");
                var session = GetField<VideoSession>(player, "_session"); var first = session.Completion;
                closing.ReleaseClose.Reset();
                player.StopStream();
                player.UpdateInput(new VideoInputProfile { Name = "Second", Url = OwnAddress() });
                Check(!first.IsCompleted, "The first input closed too early for this case");
                closing.ReleaseClose.Set();
                Wait(first, "the close of the first input");
                Check(closing.Disposals == 1 && session.Error == null, "A late error of the first input: " + session.Error);
                WaitUi(() => GetField<Label>(player, "_lblStatus").Text == "Stopped", "the second input without an error");
            }
            using (var session = new VideoSession(MediaWorkerPipeline.Create))
            {
                SetField(session, "_state", VideoState.Streaming);
                typeof(VideoSession).GetMethod("OnMediaWorkerFailed", Private).Invoke(session, null);
                Check(session.VisionError?.Contains("depth are off") == true, "No text of the media worker: " + session.VisionError);
                session.ConfigureDepth(false);
                Check(session.VisionError != null, "Depth off removed the text of the media worker");
                session.ConfigureDepth(true);
                Check(session.VisionError == null, "Depth is on, and the text says: " + session.VisionError);
                SetField(session, "_state", VideoState.Stopped);
            }
        }
        finally { Directory.Delete(directory, true); }
    }

    // The trackers are not real, because a real one starts a media worker that these cases do not need.
    // The disk does not answer: the UI thread goes on, and the file or its error comes later.
    private static void SlowDisk()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Disk-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        var shared = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        using var disk = new ManualResetEventSlim();
        FileQueue files = null, geoFiles = null;
        try
        {
            var pipeline = new FakeVideoPipeline();
            System.Threading.Tasks.Task<string> saved, failed;
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Slow disk", Url = OwnAddress() }, true,
                CancellationToken.None, () => pipeline, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                player.StartStream(); Wait(pipeline.ReadEntered, "slow disk source");
                PlayerVisionFrame(player, pipeline, Color.Red);
                files = GetField<FileQueue>(player, "_pictures"); geoFiles = GetField<FileQueue>(player, "_files");
                _ = files.Run(disk.Wait);
                saved = player.SaveSnapshotAsync(directory);
                failed = player.SaveSnapshotAsync(Path.Combine(directory, "none"));
                PlayerVisionFrame(player, pipeline, Color.Blue);
                using (var viewer = new MapViewer(new ObstacleMemory(), new GroundGrid(), () => null, files))
                {
                    string map = Path.Combine(directory, "map.ply"), held = Path.Combine(directory, "held.ply");
                    using (File.Create(held))
                    {
                        var status = GetField<Label>(viewer, "_saveStatus");
                        var written = viewer.SaveObstacles(map);
                        Check(status.Text == "Saving…", "The map does not say that it saves: " + status.Text);
                        var refused = viewer.SaveObstacles(held);
                        Check(!saved.IsCompleted && !failed.IsCompleted && !written.IsCompleted && Directory.GetFiles(directory).Length == 1,
                            "A write did not wait for the disk");
                        disk.Set();
                        WaitUi(() => service.Notifications.Any(note => note.Title == "Save of the obstacles failed"), "the error of a held file");
                        WaitUi(refused, "the end of the save of a held file");
                        Check(status.Text.StartsWith("Not saved: "), "The map does not say that the save failed: " + status.Text);
                        Check(written.Status == System.Threading.Tasks.TaskStatus.RanToCompletion && File.ReadAllText(map).EndsWith("end_header\n"),
                            "The obstacles are not in the file");
                    }
                }
                string path = WaitUi(saved, "the snapshot");
                Check(WaitUi(failed, "the failed snapshot") == null && service.Notifications.Any(note => note.Title == "Snapshot failed"),
                    "A snapshot without a folder gave no error");
                using (var picture = new Bitmap(path))
                { Check(picture.GetPixel(0, 0).R > 200 && picture.GetPixel(0, 0).B < 50, "The snapshot has a later picture: " + picture.GetPixel(0, 0)); }
                // Many clicks on a slow disk must not take the memory of the video. The geo files do not wait for this disk.
                service.ClearAll(); disk.Reset(); _ = files.Run(disk.Wait);
                var waiting = Enumerable.Range(0, 3).Select(index => player.SaveSnapshotAsync(directory)).ToList();
                Check(WaitUi(player.SaveSnapshotAsync(directory), "the fourth snapshot") == null && service.Notifications.Any(note =>
                    note.Title == "Snapshot failed" && note.Message.Contains("The last snapshots are not saved yet")), "A fourth snapshot waits too");
                bool geo = false;
                WaitUi(geoFiles.Run(() => geo = true), "a geo file during a slow snapshot");
                Check(geo && waiting.All(task => !task.IsCompleted), "A geo file waited for the folder of the snapshots");
                // The video fails during the write: its text stays.
                var label = GetField<Label>(player, "_lblStatus");
                pipeline.Frames.CompleteAdding(); // The next read fails.
                WaitUi(() => { Tick(player); return label.Text.StartsWith("Error: "); }, "the error of the stream");
                string stopped = label.Text;
                disk.Set();
                foreach (var task in waiting) { Check(File.Exists(WaitUi(task, "a waiting snapshot")), "A waiting snapshot has no file"); }
                Check(label.Text == stopped, "The snapshot replaced \"" + stopped + "\" with: " + label.Text);
                pipeline = new FakeVideoPipeline(); player.StartStream(); WaitUi(() => pipeline.ReadEntered.IsSet, "the second start"); PlayerVisionFrame(player, pipeline, Color.Red);
                // The window closes while the disk is slow. It does not wait, and a failure still arrives.
                service.ClearAll(); disk.Reset(); _ = files.Run(disk.Wait);
                saved = player.SaveSnapshotAsync(directory);
                failed = player.SaveSnapshotAsync("");
            }
            Check(!saved.IsCompleted && !failed.IsCompleted, "The close of a window waited for the disk");
            disk.Set();
            Check(File.Exists(WaitUi(saved, "the snapshot of a closed window")), "The close of a window lost a snapshot");
            Check(WaitUi(failed, "the failed snapshot of a closed window") == null &&
                service.Notifications.Any(note => note.Title == "Snapshot failed"), "A closed window hid the failure of its snapshot");
        }
        finally
        {
            disk.Set(); NotificationService.Shared = shared;
            // A write that still runs would keep the folder, and its error would hide the failed check.
            files?.Wait(10000); geoFiles?.Wait(10000);
            Directory.Delete(directory, true);
        }
    }

    // The operator saves other classes for the built-in model while the detection is on. The read of this file is in the load.
    private static void DetectionReadsItsModelLater()
    {
        var pipeline = new FakeVideoPipeline(); string loaded = null;
        string file = new VisionModelCatalog().BuiltinPath;
        Check(!File.Exists(file), "The test does not start without a saved model");
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Model", Url = OwnAddress() }, true, CancellationToken.None,
            () => pipeline, createTracker: (token, mode) => new FakeVisualTracker(), createDetector: (path, token) => { Volatile.Write(ref loaded, path); return new FakeDetector(); }))
        {
            player.StartStream(); Wait(pipeline.ReadEntered, "model source");
            player.EnableDetection(true);
            Directory.CreateDirectory(Path.GetDirectoryName(file)); File.WriteAllText(file, "{}");
            try
            {
                PlayerVisionFrame(player, pipeline, Color.Red);
                WaitUi(() => Volatile.Read(ref loaded) != null, "the detector");
                Check(loaded == file, "The file check of the model runs in the click: " + loaded);
            }
            finally { File.Delete(file); }
        }
    }

    private sealed class BrokenMetadata { public string Value => throw new InvalidOperationException("Broken metadata"); }
}
