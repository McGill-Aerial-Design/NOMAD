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
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Files", Url = "udp://@:5600" }, true,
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
                Check(player.TakeSnapshot(blocked) == null, "A snapshot in a blocked folder claimed success");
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

    private sealed class BrokenMetadata { public string Value => throw new InvalidOperationException("Broken metadata"); }
}
