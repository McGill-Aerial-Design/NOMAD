// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private const string FirstUseArgument = "--first-use";
    // Processor time of the UI thread for the first use, as a multiple of a later one. Not wall time: a computer that
    // stops does not change it, and a fast one changes both. Measured on 2026-12-22: 1.1 to 2.1, and 8 without the load.
    private const double FirstUseLimit = 4;

    [DllImport("kernel32.dll")] private static extern IntPtr GetCurrentThread();
    [DllImport("kernel32.dll")] private static extern bool QueryThreadCycleTime(IntPtr thread, out ulong cycles);

    // A first use happens one time in a program, so a new program measures it.
    private static void FirstUseInNewProgram(string references)
    {
        var start = new ProcessStartInfo(Assembly.GetExecutingAssembly().Location,
            "\"" + references + "\" " + FirstUseArgument)
        { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
        using (var program = Process.Start(start))
        {
            var errors = program.StandardError.ReadToEndAsync();
            var output = program.StandardOutput.ReadToEndAsync();
            if (!program.WaitForExit(120000)) { program.Kill(); program.WaitForExit(); }
            string all = output.GetAwaiter().GetResult() + errors.GetAwaiter().GetResult();
            Console.WriteLine(all);
            Check(program.ExitCode == 0, "The first use of a flight command failed in a new program, exit " +
                program.ExitCode + ": the lines above say which");
        }
    }

    private static ulong ThreadCycles() { QueryThreadCycleTime(GetCurrentThread(), out ulong cycles); return cycles; }

    // A player opens, loads its flight display, and then draws each flight command for the first time.
    private static void FirstUseOfFlightCommand()
    {
        var clock = Stopwatch.StartNew();
        ulong before = ThreadCycles();
        while (clock.ElapsedMilliseconds < 50) { }
        double cyclesPerMs = (ThreadCycles() - before) / clock.Elapsed.TotalMilliseconds;
        var slow = new List<string>();
        (double Wall, double Cpu) Time(Action work)
        {
            ulong from = ThreadCycles();
            clock.Restart(); work(); double wall = clock.Elapsed.TotalMilliseconds;
            return (wall, (ThreadCycles() - from) / cyclesPerMs);
        }
        void FirstUse(string name, Action prepare, Action work)
        {
            var times = new List<(double Wall, double Cpu)>();
            // The collection comes before the first use, so that none runs in it.
            for (int turn = 0; turn < 6; turn++) { prepare(); if (turn == 0) { GC.Collect(); } times.Add(Time(work)); }
            double later = times.Skip(1).Select(time => time.Cpu).OrderBy(cpu => cpu).ElementAt(2);
            string line = "  first " + name + ": " + times[0].Wall.ToString("F1") + " ms, processor " +
                times[0].Cpu.ToString("F1") + " ms; later " + later.ToString("F1") + " ms";
            Console.WriteLine(line);
            if (times[0].Cpu > FirstUseLimit * later) { slow.Add(line.Trim()); }
        }
        // The compile of this method's own small parts is not a part of the measurement.
        Time(() => { });
        using (var scene = new OverlayScene())
        {
            clock.Restart();
            scene.Peer.Until(() => EmbeddedVideoPlayer.FlightReady.IsCompleted, "the flight display of the player");
            Console.WriteLine("  flight display ready " + clock.ElapsedMilliseconds + " ms after the page opened");
            var follow = GetField<TargetFollowController>(scene.Player, "_flightFollow");
            var goTo = GetField<PlannedGoToController>(scene.Player, "_goTo");
            var surface = new VideoSurface(scene.Player);
            surface.Measure(new System.Windows.Size(1280, 720));
            surface.Arrange(new System.Windows.Rect(0, 0, 1280, 720));
            void Paint()
            {
                using (var graphics = new System.Windows.Media.DrawingVisual().RenderOpen())
                { scene.Player.RenderVideo(surface, graphics); }
            }
            scene.Show(OverlayFrame(false), "Following: target 30 m");
            var command = GetField<FlightCommand>(follow, "_command");
            // The picture without a flight command comes first, as for the operator.
            SetField(follow, "_command", null); Paint();
            SetField(follow, "_command", command);
            FirstUse("fly follow badge, path and obstacle columns", scene.Refresh, Paint);
            SetField(follow, "_command", null);
            var goal = GoToGoal(25, 2);
            SetField(goTo, "_goalLatitude", goal.Latitude); SetField(goTo, "_goalLongitude", goal.Longitude);
            SetField(goTo, "_status", "GO TO: yawing to course, 40° to turn, 25 m");
            SetField(goTo, "_command", command);
            FirstUse("fly to here badge and goal", scene.Refresh, Paint);
            SetField(goTo, "_command", null);

            // A fault ends a command: the stop, the log, then its cause in the status line, which cuts this text. One step, as
            // for the operator: a later fault alone needs 0.02 ms, and this measurement cannot compare with so short a time.
            // A command without an aircraft faults at once and sends nothing.
            var broken = new PlannedGoToController(scene.Peer.Config, null);
            var status = GetField<System.Windows.Controls.TextBlock>(scene.Player, "_lblVisionStatus");
            var probe = Stopwatch.StartNew();
            (double Fault, double Text) Turn()
            {
                SetField(broken, "_command", new FlightCommand(null, "fly to here", "GO TO stopped: ", .5, null, null, null));
                status.Text = "Short"; status.UpdateLayout();
                probe.Restart(); broken.Update(null, 0, 0, FollowLens); double fault = probe.Elapsed.TotalMilliseconds;
                probe.Restart(); status.Text = broken.Status; status.UpdateLayout();
                return (fault, probe.Elapsed.TotalMilliseconds);
            }
            // Pages that no program holds leave the memory: what the load did not use must come from the disk.
            // This slows all programs of the computer, so only a machine of GitHub does it.
            int right = -1, written = -1, emptied = -1, flush = 3, purge = 4;
            if (Environment.GetEnvironmentVariable("GITHUB_ACTIONS") == "true")
            {
                right = RtlAdjustPrivilege(13, true, false, out _);
                written = NtSetSystemInformation(80, ref flush, 4); emptied = NtSetSystemInformation(80, ref purge, 4);
            }
            var one = Turn(); var two = Turn();
            Console.WriteLine("COLD skip [" + Environment.GetEnvironmentVariable("NOMAD_SKIP") + "] emptied " +
                (right == 0 && written == 0 && emptied == 0) + " (" + right.ToString("X") + " " + written.ToString("X") + " " +
                emptied.ToString("X") + "): first fault " + one.Fault.ToString("F1") + " ms, first cut text " +
                one.Text.ToString("F1") + " ms; second " + two.Fault.ToString("F1") + " and " + two.Text.ToString("F1") + " ms");
            return;
        }
    }

    [DllImport("ntdll.dll")] private static extern int NtSetSystemInformation(int kind, ref int command, int bytes);
    [DllImport("ntdll.dll")] private static extern int RtlAdjustPrivilege(int right, bool on, bool thread, out bool before);

    private static void OldRest(string unused)
    {
        var slow = new List<string>();
        using (var scene = new OverlayScene())
        {
            var broken = new PlannedGoToController(scene.Peer.Config, null);
            var status = GetField<System.Windows.Controls.TextBlock>(scene.Player, "_lblVisionStatus");
            Check(broken.Status.Contains("fault in the go-to update (NullReferenceException"), "The update did not fault: " +
                broken.Status);
            var whole = new System.Windows.Controls.TextBlock { Text = status.Text, FontFamily = status.FontFamily,
                FontSize = status.FontSize };
            whole.Measure(new System.Windows.Size(double.PositiveInfinity, double.PositiveInfinity));
            Check(status.ActualWidth > 0 && whole.DesiredSize.Width > status.ActualWidth, "The status line did not cut " +
                "its text: " + whole.DesiredSize.Width + " of " + status.ActualWidth);
        }
        Check(slow.Count == 0, "The first use costs the UI thread more than " + FirstUseLimit +
            " times a later one:\n" + string.Join("\n", slow));
    }
}
