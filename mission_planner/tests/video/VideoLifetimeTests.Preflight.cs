// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static FollowPreflightInput ReadyPreflight() => new FollowPreflightInput
    {
        Tracking = true, Calibrated = true, DepthOn = true, DepthScanSeconds = .1, Connected = true, ArduCopter = true,
        Armed = true,
        Mode = FollowPreflight.CopterGuided, ProximityType = 2, AvoidEnable = 3, GuidedTimeout = .5,
    };

    private static PreflightItem PreflightRow(FollowPreflightInput input, string name)
    {
        var item = FollowPreflight.Check(input).SingleOrDefault(row => row.Name == name);
        Check(item != null, "The preflight has no " + name + " row");
        return item;
    }

    private static void ExpectPreflight(Action<FollowPreflightInput> change, string name, PreflightState state)
    {
        var input = ReadyPreflight();
        change(input);
        var items = FollowPreflight.Check(input);
        var item = PreflightRow(input, name);
        Check(item.State == state, name + " is " + item.State + ", not " + state + " (current " + item.Current + ")");
        Check(!string.IsNullOrWhiteSpace(item.Fix) && !string.IsNullOrWhiteSpace(item.Required) &&
            !string.IsNullOrWhiteSpace(item.Current), name + " row has an empty field");
        if (state == PreflightState.Fail || state == PreflightState.Unknown)
        {
            Check(FollowPreflight.Refusal(items) == items.First(row => row.State == PreflightState.Fail ||
                row.State == PreflightState.Unknown).Fix, "The refusal is not the first failing item's fix for " + name);
        }
        if (state == PreflightState.Warn)
        { Check(FollowPreflight.Refusal(items) == null, "The advice item " + name + " refused the start: " + item.Fix); }
    }

    private static string PreflightMarkFor(PreflightState state) => state == PreflightState.Pass ? "\u2713" :
        state == PreflightState.Fail ? "\u2717" : state == PreflightState.Warn ? "!" : "?";

    // Every preflight item passes, fails and (heartbeat and parameters) waits; GUID_TIMEOUT boundaries; the start
    // refusal is the first failing item, and a parameter not received is Unknown, not Fail. The proximity parameters
    // and another proximity sensor only advise: NOMAD's planner is the only avoidance on its own commands.
    private static void FollowPreflightItems()
    {
        var ready = FollowPreflight.Check(ReadyPreflight());
        Check(ready.Count == 12 && ready.All(row => row.State == PreflightState.Pass ||
            row.Name == "Obstacle avoidance" && row.State == PreflightState.Warn && row.Fix == FollowPreflight.Division) &&
            FollowPreflight.Refusal(ready) == null, "A ready aircraft must pass eleven items and state the avoidance " +
            "division: " + string.Join("; ", ready.Select(row => row.Name + " " + row.State)));
        Check(FollowPreflight.Division == "During fly follow and fly to here, NOMAD's planner is the only obstacle " +
            "avoidance. ArduPilot avoidance acts when NOMAD does not command.", "The division text changed");
        ExpectPreflight(input => input.Tracking = false, "Gimbal tracking", PreflightState.Fail);
        ExpectPreflight(input => input.Calibrated = false, "Camera calibration", PreflightState.Fail);
        ExpectPreflight(input => input.DepthOn = false, "Depth", PreflightState.Fail);
        // CPU depth (one frame every 0.65 s) is refused; the slowest benched rate passes; no rate yet waits.
        foreach (var (seconds, state) in new[] { ((double?)FollowPreflight.MaximumDepthScanSeconds, PreflightState.Pass),
            (FollowPreflight.MaximumDepthScanSeconds + .01, PreflightState.Fail), (.65, PreflightState.Fail),
            (null, PreflightState.Unknown), (double.NaN, PreflightState.Unknown) })
        { ExpectPreflight(input => input.DepthScanSeconds = seconds, "Depth scan rate", state); }
        // Start-up intervals do not read as a slow computer: no rate before 3 intervals, then the median.
        Check(double.IsNaN(EmbeddedVideoPlayer.ScanSeconds(new[] { 1.37 })) &&
            double.IsNaN(EmbeddedVideoPlayer.ScanSeconds(new[] { 1.37, .033 })) &&
            EmbeddedVideoPlayer.ScanSeconds(new[] { 1.37, .033, .033 }) == .033 &&
            EmbeddedVideoPlayer.ScanSeconds(new[] { .65, .66, .64, .65, .67 }) == .65,
            "The depth scan rate counted start-up intervals or lost a steady slow rate");
        Check(PreflightRow(new FollowPreflightInput { DepthOn = false, DepthScanSeconds = 9 }, "Depth") != null &&
            FollowPreflight.Check(new FollowPreflightInput { DepthOn = false, DepthScanSeconds = 9 })
            .All(row => row.Name != "Depth scan rate"), "Depth off must not add a scan rate row");
        ExpectPreflight(input => input.Connected = false, "Aircraft link", PreflightState.Fail);
        ExpectPreflight(input => input.ArduCopter = null, "Aircraft link", PreflightState.Fail);
        foreach (string name in new[] { "Vehicle", "Armed", "Flight mode" })
        {
            ExpectPreflight(input => { input.ArduCopter = null; input.Armed = null; input.Mode = null; }, name,
                PreflightState.Unknown);
        }
        ExpectPreflight(input => input.ArduCopter = false, "Vehicle", PreflightState.Fail);
        ExpectPreflight(input => input.Armed = false, "Armed", PreflightState.Fail);
        ExpectPreflight(input => input.Mode = 5, "Flight mode", PreflightState.Fail);
        void Delay(FollowPreflightInput input, int milliseconds, string problem)
        { input.CameraDelayMs = milliseconds; input.CameraDelayText = milliseconds + " ms"; input.CameraDelayProblem = problem; }
        ExpectPreflight(input => Delay(input, 499, null), "Camera delay", PreflightState.Pass);
        ExpectPreflight(input => Delay(input, 0, "The camera delay is not measured."), "Camera delay", PreflightState.Warn);
        ExpectPreflight(input => Delay(input, 500, null), "Camera delay", PreflightState.Fail);
        ExpectPreflight(input => input.ProximityType = 0, "PRX1_TYPE", PreflightState.Warn);
        ExpectPreflight(input => input.ProximityType = null, "PRX1_TYPE", PreflightState.Warn);
        ExpectPreflight(input => input.AvoidEnable = 1, "AVOID_ENABLE", PreflightState.Warn);
        ExpectPreflight(input => input.AvoidEnable = 2, "AVOID_ENABLE", PreflightState.Pass);
        ExpectPreflight(input => input.AvoidEnable = double.NaN, "AVOID_ENABLE", PreflightState.Warn);
        ExpectPreflight(input => input.AvoidEnable = null, "AVOID_ENABLE", PreflightState.Warn);
        Check(PreflightRow(ReadyPreflight(), "PRX1_TYPE").Fix.StartsWith("ArduPilot brakes for NOMAD's obstacle points " +
            "when you fly manually", StringComparison.Ordinal), "The PRX1_TYPE advice must say what it protects");
        Check(FollowPreflight.Check(ReadyPreflight()).All(row => row.Name != "Other proximity sensor"),
            "Without another proximity sensor there is no such row");
        ExpectPreflight(input => { input.OtherProximity = "PRX2_TYPE = 5"; input.AvoidMargin = 5; },
            "Other proximity sensor", PreflightState.Warn);
        var other = ReadyPreflight();
        other.OtherProximity = "PRX2_TYPE = 5"; other.AvoidMargin = 5;
        Check(PreflightRow(other, "Other proximity sensor").Fix == "ArduPilot has a proximity sensor that NOMAD does " +
            "not control (PRX2_TYPE = 5). It also brakes at its own margin (5 m) during NOMAD's commands: narrow " +
            "gaps will hold.", "The other proximity warning: " + PreflightRow(other, "Other proximity sensor").Fix);
        ExpectPreflight(input => input.GuidedTimeout = null, "GUID_TIMEOUT", PreflightState.Unknown);
        foreach (var (seconds, state) in new[] { (.1, PreflightState.Pass), (30.0, PreflightState.Pass),
            (.09, PreflightState.Fail), (30.1, PreflightState.Fail), (double.NaN, PreflightState.Fail),
            (0.0, PreflightState.Fail) })
        { ExpectPreflight(input => input.GuidedTimeout = seconds, "GUID_TIMEOUT", state); }
        // Not received is not a wrong value: the fix asks for a refresh, never a new value.
        var missing = PreflightRow(new FollowPreflightInput { Connected = true }, "GUID_TIMEOUT");
        Check(missing.Current == "not received" && missing.Fix.Contains("Refresh the aircraft parameters"),
            "A parameter not received must ask for a refresh: " + missing.Current + "; " + missing.Fix);
        var mode = PreflightRow(new FollowPreflightInput { Connected = true, ArduCopter = true, Mode = 5 }, "Flight mode");
        Check(mode.Current == "LOITER" && mode.Fix == "Select GUIDED in Mission Planner." &&
            FollowPreflight.ModeName(4) == "GUIDED" && FollowPreflight.ModeName(999) == "mode 999",
            "The mode row must show the Mission Planner mode name, the number only as a fallback: " + mode.Current +
            "; " + mode.Fix);

        // The follow controller refuses with the first failing item of the aircraft it reads.
        using (var peer = new TrackingPeer())
        {
            var follow = new TargetFollowController(peer.Config) { Map = new ObstacleMemory() };
            string none = follow.Start();
            Check(none == "GUID_TIMEOUT not received. Refresh the aircraft parameters in Mission Planner.",
                "Without parameters the start refusal was: " + none);
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 0.0), ("AVOID_ENABLE", 0.0), ("GUID_TIMEOUT", .05),
                ("PRX2_TYPE", 5.0), ("PRX3_TYPE", 2.0) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            var target = OutputController.CaptureTarget(peer.Config);
            string refusal = follow.Start();
            Check(!follow.Active && refusal == FollowPreflight.Refusal(TargetFollowController.Preflight(target)) &&
                refusal.StartsWith("Fly follow needs GUID_TIMEOUT from 0.1 s to 30 s: it is the backstop",
                StringComparison.Ordinal), "GUID_TIMEOUT 0.05 s must refuse with the first failing item: " + refusal);
            var items = TargetFollowController.Preflight(target);
            Check(items.Single(row => row.Name == "Other proximity sensor").Current == "PRX2_TYPE = 5" &&
                items.Single(row => row.Name == "PRX1_TYPE").State == PreflightState.Warn &&
                TargetFollowController.AvoidanceAdvice(target) == items.Single(row => row.Name == "PRX1_TYPE").Fix,
                "The aircraft's other proximity sensor or the advice is wrong: " +
                string.Join("; ", items.Select(row => row.Name + " " + row.State + " " + row.Current)));
        }
    }

    // The preflight card in three states: all pass, one fail, parameters not received. Each row shows a mark that is
    // a symbol, not only a colour; a row that does not pass shows its fix. NOMAD_PREFLIGHT_PNG names a folder for
    // the rendered cards.
    private static void FollowPreflightCard()
    {
        var notReceived = ReadyPreflight();
        notReceived.ProximityType = notReceived.AvoidEnable = notReceived.GuidedTimeout = null;
        var oneFail = ReadyPreflight();
        oneFail.Mode = 5;
        var unmeasured = ReadyPreflight();
        unmeasured.CameraDelayMs = 0; unmeasured.CameraDelayText = "not measured";
        unmeasured.CameraDelayProblem = "The camera delay is not measured.";
        foreach (var (name, input, summary, mark) in new[]
        {
            ("all-pass", ReadyPreflight(), "Ready", "\u2713"),
            ("one-fail", oneFail, "Blocked: Select GUIDED in Mission Planner.", "\u2717"),
            ("camera-delay", unmeasured, "Check: The camera delay is not measured. With a wrong camera delay, obstacles " +
                "and the target are in a wrong place while the aircraft moves. Click More → Measure delay.", "!"),
            ("not-received", notReceived,
                "Blocked: GUID_TIMEOUT not received. Refresh the aircraft parameters in Mission Planner.", "?"),
        })
        {
            var controls = new VideoToolbarView();
            var items = FollowPreflight.Check(input);
            string shown = EmbeddedVideoPlayer.ShowPreflight(controls, items);
            Check(shown == summary && controls.PreflightMark.Text == mark, name + ": summary " + shown + ", mark " +
                controls.PreflightMark.Text);
            var cells = controls.PreflightRows.Children.OfType<System.Windows.Controls.TextBlock>().ToList();
            int failing = items.Count(item => item.State != PreflightState.Pass);
            Check(cells.Count == 3 + items.Count * 4 + failing, name + ": " + cells.Count + " cells for " + items.Count +
                " items and " + failing + " fixes");
            foreach (var item in items)
            {
                var row = cells.First(cell => cell.Text == item.Name);
                var marked = cells.First(cell => System.Windows.Controls.Grid.GetRow(cell) ==
                    System.Windows.Controls.Grid.GetRow(row) && System.Windows.Controls.Grid.GetColumn(cell) == 0);
                string expected = PreflightMarkFor(item.State);
                Check(marked.Text == expected, name + ": " + item.Name + " mark " + marked.Text);
                Check(cells.Any(cell => cell.Text == item.Fix) == (item.State != PreflightState.Pass),
                    name + ": " + item.Name + " fix shown only when it does not pass");
            }
            var card = controls.PreflightCard;
            card.Measure(new System.Windows.Size(double.PositiveInfinity, double.PositiveInfinity));
            card.Arrange(new System.Windows.Rect(card.DesiredSize));
            Check(card.DesiredSize.Height > items.Count * 12 && card.DesiredSize.Width <= 562,
                name + ": card size " + card.DesiredSize);
            string folder = Environment.GetEnvironmentVariable("NOMAD_PREFLIGHT_PNG");
            if (string.IsNullOrEmpty(folder)) { continue; }
            var bitmap = new System.Windows.Media.Imaging.RenderTargetBitmap((int)Math.Ceiling(card.ActualWidth),
                (int)Math.Ceiling(card.ActualHeight), 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
            bitmap.Render(card);
            var encoder = new System.Windows.Media.Imaging.PngBitmapEncoder();
            encoder.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(bitmap));
            System.IO.Directory.CreateDirectory(folder);
            using (var file = System.IO.File.Create(System.IO.Path.Combine(folder, "preflight-" + name + ".png")))
            { encoder.Save(file); }
        }
        // On a 300 px high video the tallest card stays inside the top half and its rows scroll.
        var small = new VideoToolbarView();
        EmbeddedVideoPlayer.ShowPreflight(small, FollowPreflight.Check(notReceived));
        small.PreflightCard.MaxHeight = EmbeddedVideoPlayer.PreflightCardHeight(300);
        var scroll = (System.Windows.Controls.ScrollViewer)small.PreflightRows.Parent;
        scroll.ApplyTemplate();
        small.PreflightCard.Measure(new System.Windows.Size(double.PositiveInfinity, double.PositiveInfinity));
        small.PreflightCard.Arrange(new System.Windows.Rect(small.PreflightCard.DesiredSize));
        small.PreflightCard.UpdateLayout();
        Check(small.PreflightCard.ActualHeight <= 142 && scroll.ExtentHeight > scroll.ViewportHeight,
            "A capped card must stay 142 px high and scroll: card " + small.PreflightCard.ActualHeight + ", rows " +
            scroll.ExtentHeight + " in " + scroll.ViewportHeight);
    }

    // In a live player without an aircraft, the Fly follow tooltip names the first fix, the mark is a cross and the
    // mark opens the card.
    private static void FollowPreflightInPlayer()
    {
        var pipeline = new FakeVideoPipeline();
        using (var form = new System.Windows.Forms.Form { ShowInTaskbar = false,
            StartPosition = System.Windows.Forms.FormStartPosition.Manual, Location = new Point(-2000, -2000),
            ClientSize = new Size(900, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Preflight", Url = "udp://@:5600" },
            true, System.Threading.CancellationToken.None, () => pipeline,
            createTracker: (token, mode) => new FakeVisualTracker()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); System.Windows.Forms.Application.DoEvents();
            var controls = player.VideoControls;
            string expected = "Blocked: Fly follow needs active gimbal tracking of a verified target.";
            WaitUi(() => { Tick(player); return (controls.FlyFollowButton.ToolTip as string)?.StartsWith(expected,
                StringComparison.Ordinal) == true; }, "the Fly follow tooltip names the first preflight fix");
            Check(controls.PreflightMark.Text == "\u2717" && controls.PreflightRows.Children.Count > 0,
                "The preflight mark or card is empty: " + controls.PreflightMark.Text);
            ClickVideoButton(controls.PreflightButton);
            Check(controls.PreflightFlyout.IsOpen, "The preflight mark did not open the card");
            controls.PreflightFlyout.IsOpen = false;
        }
    }
}
