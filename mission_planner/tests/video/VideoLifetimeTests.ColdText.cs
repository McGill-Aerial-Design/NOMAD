// SPDX-License-Identifier: Apache-2.0
// SCRATCH, not for a merge: the first text in the boxes of the geo snapshots with an empty Windows file cache.
using System;
using System.Diagnostics;
using System.Drawing;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    [DllImport("ntdll.dll")] private static extern int NtSetSystemInformation(int kind, ref int command, int bytes);
    [DllImport("ntdll.dll")] private static extern int RtlAdjustPrivilege(int right, bool on, bool thread, out bool before);

    // Writes text two times in a box of a window that is never shown, on its own thread.
    private static long LoadText()
    {
        var clock = Stopwatch.StartNew();
        Exception failure = null;
        var thread = new Thread(() =>
        {
            try
            {
                var box = new System.Windows.Controls.TextBox { Text = "0", Width = 100 };
                using (var window = new System.Windows.Interop.HwndSource(new System.Windows.Interop.HwndSourceParameters("NOMAD text",
                    100, 40) { WindowStyle = unchecked((int)0x80000000) }) { RootVisual = box })
                {
                    box.UpdateLayout(); box.Text = "12"; box.Text = "34"; box.SelectAll();
                    System.Windows.Input.TextCompositionManager.StartComposition(new System.Windows.Input.TextComposition(
                        System.Windows.Input.InputManager.Current, box, "5"));
                    box.UpdateLayout();
                }
                System.Windows.Threading.Dispatcher.CurrentDispatcher.InvokeShutdown();
            }
            catch (Exception error) { failure = error; }
        });
        thread.SetApartmentState(ApartmentState.STA); thread.Start(); thread.Join();
        if (failure != null) { throw new InvalidOperationException("The load failed: " + failure.Message, failure); }
        return clock.ElapsedMilliseconds;
    }

    private static void ColdText()
    {
        string mode = Environment.GetEnvironmentVariable("NOMAD_COLD_TEXT");
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Text", Url = OwnAddress() }, true,
            CancellationToken.None, () => new FakeVideoPipeline(), new NOMADConfig(),
            createTracker: (token, kind) => new FakeVisualTracker()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); player.BeginGeo(); player.UpdateLayout();
            var ready = Stopwatch.StartNew();
            while (!EmbeddedVideoPlayer.FlightReady.IsCompleted && ready.ElapsedMilliseconds < 60000)
            { Application.DoEvents(); Thread.Sleep(5); }
            var box = player.VideoControls.GeoTargetHeight;
            if (mode.Contains("no undo")) { box.IsUndoEnabled = false; }
            if (mode.Contains("no input method")) { System.Windows.Input.InputMethod.SetIsInputMethodEnabled(box, false); }
            if (mode.Contains("loaded first")) { Console.WriteLine("  loaded in " + LoadText() + " ms on its own thread"); }
            // Pages that no program holds leave the memory. This slows all programs of the computer, so only a machine
            // of GitHub does it.
            int right = -1, written = -1, emptied = -1, flush = 3, purge = 4;
            if (Environment.GetEnvironmentVariable("GITHUB_ACTIONS") == "true")
            {
                right = RtlAdjustPrivilege(13, true, false, out _);
                written = NtSetSystemInformation(80, ref flush, 4); emptied = NtSetSystemInformation(80, ref purge, 4);
            }
            var clock = new Stopwatch();
            string line = "";
            void Step(string name, Action work)
            {
                clock.Restart(); work(); player.UpdateLayout();
                line += "; " + name + " " + clock.Elapsed.TotalMilliseconds.ToString("F1") + " ms";
            }
            void Type(string text) => System.Windows.Input.TextCompositionManager.StartComposition(
                new System.Windows.Input.TextComposition(System.Windows.Input.InputManager.Current, box, text));
            if (mode.StartsWith("code"))
            { Step("first text", () => box.Text = "12"); Step("second text", () => box.Text = "34"); }
            else
            {
                Step("focus", () => box.Focus()); Step("select all", box.SelectAll);
                Step("first key", () => Type("1")); Step("second key", () => Type("2"));
            }
            Console.WriteLine("COLDTEXT " + mode + ", emptied " + (right == 0 && written == 0 && emptied == 0) + line +
                "; text now " + box.Text);
        }
    }
}
