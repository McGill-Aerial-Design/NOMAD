// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Comms;
using MissionPlanner.Utilities;
using NOMAD.MissionPlanner;

internal static class NativeTerminationTests
{
    private static string HostRoot;
    private const BindingFlags HiddenStatic = BindingFlags.Static | BindingFlags.NonPublic;
    private const BindingFlags HiddenInstance = BindingFlags.Instance | BindingFlags.NonPublic;
    private static Type Output, Controller;
    private static string LastFault;

    [STAThread]
    private static int Main(string[] args)
    {
        HostRoot = args[0];
        AppDomain.CurrentDomain.FirstChanceException += (sender, args2) =>
        {
            if (args2.Exception is InvalidOperationException || args2.Exception is TimeoutException)
            { LastFault = args2.Exception.GetType().Name + ": " + args2.Exception.Message + " at " +
                new StackTrace(args2.Exception).GetFrame(0)?.GetMethod()?.Name; }
        };
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string path = Path.Combine(HostRoot, name == "MissionPlanner" ? name + ".exe" : name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        try { Run(args[1]); return 0; }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Run(string directory)
    {
        Output = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.OutputController", true);
        Controller = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationController", true);
        Settings.CustomUserDataDirectory = directory;
        Settings.AppConfigName = "NOMAD-Termination-Test-" + Guid.NewGuid().ToString("N");
        Settings.FileName = Path.Combine(directory, "host.xml");
        string metadata = Settings.GetDataDirectory();
        Directory.CreateDirectory(metadata);
        // Native mode decoding must use synthetic metadata, never download into the operator's shared cache.
        foreach (string vehicle in new[] { "SITL", "AP_Periph", "ArduSub", "Rover", "ArduCopter",
            "ArduPlane", "AntennaTracker", "Blimp", "Heli" })
        {
            File.WriteAllText(Path.Combine(metadata, vehicle + ".apm.pdef.xml"),
                "<paramfile><vehicles><parameters name=\"" + vehicle + "\"><param name=\"" + vehicle +
                ":FLTMODE1\"><values><value code=\"0\">Stabilize</value><value code=\"9\">Land</value>" +
                "</values></param></parameters></vehicles></paramfile>");
        }
        var log = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true);
        log.GetField("_logPath", HiddenStatic).SetValue(null, Path.Combine(directory, "nomad.log"));
        try
        {
            using (var peer = new Peer())
            {
                Require(peer.CanRequest, "Valid advertised native contract was unavailable");
                Require(string.Join(",", peer.DiscoveryIndices) == "1,2,3",
                    "Connection did not automatically discover the complete indexed list before operator input");
                Require(peer.ParameterReads == 3 && peer.ModeCommands == 0,
                    "Connection discovery did not read the three native settings without activation");
                peer.TrailingNameBytes = true;
                Require(peer.CheckSupport() && peer.CanRequest,
                    "Bytes after the first mode-name NUL prevented native C-string discovery");
                peer.TrailingNameBytes = false;
                peer.ModeProperties = (uint)MAVLink.MAV_MODE_PROPERTY.ADVANCED;
                Require(peer.CheckSupport() && peer.CanRequest, "Advanced selectable TERMINATE was rejected");
                peer.ModeProperties = 0;
                peer.Announce = false;
                Require(!peer.CheckSupport() && !peer.CanRequest && !peer.Status.Contains("supported"),
                    "Missing fresh advertisement reused previous eligibility or claimed support");
                peer.Announce = true;
                peer.AfterAck = true;
                bool afterAck = peer.CheckSupport();
                Require(afterAck && peer.CanRequest, "Advertisement after ACK was lost: " + afterAck + "; " + peer.Status + "; " + LastFault +
                    "; hostbusy=" + peer.Connection.giveComport + "; payloadbusy=" + Output.GetField("_payloadBusy", HiddenStatic).GetValue(null));
                peer.Selectable = false;
                peer.SendMode(); peer.Pump(100);
                Require(!peer.CanRequest, "Later nonselectable advertisement retained activation eligibility");
                Require(!peer.CheckSupport(), "Nonselectable mode passed support check");
                peer.Selectable = true;
                peer.Mode = 16777217;
                Require(!peer.CheckSupport(), "Inexact float mode ID passed discovery");
                Require(!peer.CheckConfiguration(), "Inexact float mode ID exposed configuration");
                peer.Mode = 29;
                peer.Mode = 256;
                Require(!peer.CheckSupport(), "Mode ID overflowed native uint8 mode API");
                Require(!peer.CheckConfiguration(), "Overflowed mode ID exposed configuration");
                peer.Mode = 29;
                peer.Rate = float.NaN;
                Require(!peer.CheckSupport(), "NaN native rate passed support check");
                peer.Rate = 2;
                Require(peer.CheckSupport(), "Inclusive two m/s support boundary was rejected");
                peer.Accept = false;
                string denied = peer.Request();
                Require(denied.Contains("not accepted") && peer.ModeCommands == 1,
                    "Native rejection was retried by the application or claimed accepted");
                peer.Accept = true;
                string accepted = peer.Request();
                Require(accepted.Contains("Command accepted") && peer.ModeCommands == 2 &&
                    !peer.Status.Contains("TERMINATE observed"), "ACK alone became observed mode or completion");
                Require(peer.LastCommandMode == 29 && peer.LastCommandFlags == 1 && peer.FlightTerminationCommands == 0,
                    "Numeric discovery/DO_SET_MODE changed or stock flight-termination fallback was sent");
                peer.SendHeartbeat(29); peer.Pump(100);
                Require(peer.Status.Contains("TERMINATE observed") && peer.Connection.MAV.cs.mode == "TERMINATE",
                    "Real subscription/core heartbeat order lost the native mode name");
                peer.SendHeartbeat(29); peer.Pump(100);
                peer.SendHeartbeat(0); peer.Pump(100);
                Require(peer.Connection.MAV.cs.mode == "Stabilize", "Return to prior known mode kept a stale name");
                peer.SendHeartbeat(29); peer.Pump(100);
                peer.Rate = 1;
                Require(!peer.CheckSupport(), "Changed rate retained command eligibility");
                peer.SendHeartbeat(29); peer.Pump(100);
                Require(peer.Connection.MAV.cs.mode == "TERMINATE", "Parameter edit erased verified mode naming");
                peer.SendHeartbeat(9); peer.Pump(100);
                Require(peer.Connection.MAV.cs.mode == "Land", "Known native mode naming was not restored");
                peer.Rate = 2;
                Require(peer.CheckSupport(), "Support did not recover after corrected native readback");
                object[] capture = peer.Capture();
                Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
                Require(peer.Request(capture).Contains("no termination sent") && peer.ModeCommands == 2,
                    "Retired confirmation dispatched into a new profile generation");
                string knownMode = peer.Connection.MAV.cs.mode;
                peer.DisposeController();
                peer.SendHeartbeat(29); peer.Pump(100);
                Require(peer.Connection.MAV.cs.mode == knownMode, "Disposed observer still changed native mode naming");
            }
            NegativeScenarios();
            PayloadSafeScenarios();
            TerminationWaitScenarios();
            IndexedDiscoveryScenarios();
            ConfigurationDiscoveryScenarios();
            ConnectionDiscoveryScenarios();
            DiscoveryBusyScenarios();
            WidgetReviewScenarios();
            InstalledScenarios();
            PageCloseScenario();
            HostSubscriptionScenario();
            TwoSessionsScenario();
            OtherLinkScenario();
            Console.WriteLine("PASS actual MP discovery/readback/ACK/observation/name/lifecycle loopback checks");
        }
        finally
        {
            Output.GetMethod("Shutdown", HiddenStatic).Invoke(null, null);
            string expectedParent = Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData);
            if (string.Equals(Directory.GetParent(metadata.TrimEnd(Path.DirectorySeparatorChar)).FullName,
                expectedParent, StringComparison.OrdinalIgnoreCase) &&
                Path.GetFileName(metadata.TrimEnd(Path.DirectorySeparatorChar)).StartsWith("NOMAD-Termination-Test-"))
            { Directory.Delete(metadata, true); }
        }
    }

    private static void Require(bool condition, string diagnostic)
    { if (!condition) { throw new InvalidOperationException(diagnostic); } }

    // No payload command holds the link, so a termination goes out at the first gesture.
    private static void PayloadSafeScenarios()
    {
        using (var peer = new Peer(initial => initial.Config.ActuatorDefinitions = Newtonsoft.Json.Linq.JArray.Parse(
            "[{id:'a',name:'a',behavior:'ServoToggle',channel:9,safe_pwm:1000,hazardous:false,confirmation_count:0}," +
            "{id:'b',name:'b',behavior:'ServoToggle',channel:10,safe_pwm:1000,hazardous:false,confirmation_count:0}]")))
        {
            var payload = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.PayloadController", true);
            payload.GetMethod("ApplyProfile", HiddenStatic).Invoke(null, new object[] { peer.Config });
            object owner = payload.GetProperty("Current", HiddenStatic).GetValue(null);
            Task<string> Act(string id, string operation) => (Task<string>)payload.GetMethod("ActAsync", HiddenInstance)
                .Invoke(owner, new object[] { id, operation, null, "ui", null, null });
            var captured = peer.Capture();
            // The aircraft answers no servo command.
            var activation = Act("a", "activate");
            Require(peer.ServoSeen.Wait(5000), "The activation did not go out");
            var first = Act("a", "safe");
            var second = Act("b", "safe");
            string outcome = peer.Request(captured);
            Require(outcome.Contains("Command accepted") && peer.ModeCommands == 1 && !first.IsCompleted && !second.IsCompleted,
                "An activation and two Safes without an answer held the first termination: " + outcome);
            // The aircraft answers only the second payload. Neither its ACKs nor that of the termination confirm the first Safe.
            peer.AnswerServo = channel => channel == 10;
            var wait = Stopwatch.StartNew();
            while (peer.ServoAnswers[10] == 0 && wait.ElapsedMilliseconds < 12000) { peer.Pump(10); }
            peer.Pump(1000);
            Require(peer.ServoAnswers[10] > 0 && !first.IsCompleted && peer.ServoAnswers[9] == 0,
                "The ACK of a different command confirmed the first Safe: " + peer.ServoAnswers[10]);
            // A Safe goes on until its own answer, also after a termination.
            peer.AnswerServo = channel => true;
            // Each ACK can be that of a frame without an answer before, so the certain answers take some time.
            wait.Restart();
            while (!(first.IsCompleted && second.IsCompleted) && wait.ElapsedMilliseconds < 40000) { peer.Pump(10); }
            Require(peer.Complete(first).Contains("Safe accepted") && peer.Complete(second).Contains("Safe accepted") &&
                peer.ServoAnswers[9] > 0, "The termination ended a payload Safe: " + first.Result + " | " + second.Result);
            Require(peer.Complete(activation) != null, "The activation did not end");
            payload.GetMethod("Shutdown", HiddenStatic).Invoke(null, null);
        }
        Console.WriteLine("PASS termination goes out at once during payload commands without an answer");
    }

    private const string Busy = "Mission Planner is busy; no termination sent. Use the radio path if the aircraft must stop now.";
    // A NOMAD request uses the link while this is true.
    private static void HoldLink(bool held) => Output.GetField("_payloadBusy", HiddenStatic).SetValue(null, held);

    private static void TerminationWaitScenarios()
    {
        // Each change below comes in the wait, also on a slow PC.
        var limit = Output.GetField("TerminationWaitMs", HiddenStatic);
        Require((int)limit.GetValue(null) == 2000, "The wait limit is not the 2 s that the card shows");
        limit.SetValue(null, 60000);
        try { TerminationWaits(); }
        finally { limit.SetValue(null, 2000); }
    }

    private static void TerminationWaits()
    {
        const string text = "Termination waits for a NOMAD request, 2 s at most. Nothing sent yet.";
        // The confirmation was for the state before the wait, so each change in the wait refuses the request.
        var changes = new (string Name, Action<Peer> Change)[]
        {
            ("none", peer => { }),
            ("aircraft", peer => peer.Connection.sysidcurrent = 202),
            ("link", peer => peer.ReplaceStream()),
            ("mode", peer => { peer.SendHeartbeat(29); peer.Pump(50); }),
            ("advertised mode", peer => { peer.Mode = 30; peer.SendMode(); peer.Pump(50); }),
            ("arm state", peer => { peer.SendHeartbeat(0, false); peer.Pump(50); }),
            ("parameter", peer => { peer.SendParameter("AFS_ENABLE", 0); peer.Pump(50); }),
            ("profile", peer => Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config })),
            ("binding", peer => Controller.GetMethod("RetireConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null)),
        };
        foreach (var item in changes)
        {
            using var peer = new Peer();
            var captured = peer.Capture();
            HoldLink(true);
            try
            {
                var pending = peer.BeginRequest(captured);
                Require(!pending.IsCompleted && peer.Status == text, "The status did not show the wait at once: " + peer.Status);
                Require(!(bool)Controller.GetMethod("TryCaptureRequest", HiddenInstance).Invoke(peer.ControllerInstance,
                    new object[] { 0L, 0U }), "A second gesture was possible during the wait");
                Require(peer.Request(captured).Contains("no termination sent"), "A second request was queued during the wait");
                Require(!pending.IsCompleted && peer.Status == text, "The second request changed the first: " + peer.Status);
                item.Change(peer);
                Require(!pending.IsCompleted, "The wait ended before the end of the NOMAD request");
                HoldLink(false);
                string outcome = peer.Complete(pending);
                Require(item.Name == "none" ? outcome.Contains("Command accepted") && peer.ModeCommands == 1 :
                    outcome == "Aircraft, support or input changed; no termination sent." && peer.ModeCommands == 0,
                    "Wrong result after a change of " + item.Name + " in the wait: " + outcome);
                Require(peer.Status != text, "The status kept the wait after its end");
            }
            finally { HoldLink(false); }
        }
        Console.WriteLine("PASS termination wait is busy, visible and ends on each change");

        var widgetType = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationWidget", true);
        using (var peer = new Peer())
        {
            SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
            int confirmations = 0;
            using var widget = (IDisposable)Activator.CreateInstance(widgetType, HiddenInstance, null, new object[] { peer.ControllerInstance,
                CancellationToken.None, (Func<bool>)(() => true),
                (Func<IWin32Window, string, DialogResult>)((owner, target) => { confirmations++; return DialogResult.OK; }) }, null);
            var status = (System.Windows.Controls.TextBlock)widgetType.GetField("_status", HiddenInstance).GetValue(widget);
            void Update(bool left, bool right, long now) => widgetType.GetMethod("SampleState", HiddenInstance)
                .Invoke(widget, new object[] { true, left, right, now });
            void Gesture(long now) { Update(false, false, now); Update(true, false, now + 10); Update(true, true, now + 20); Update(false, false, now + 30); }
            RefreshHeartbeat(peer, "OK");
            HoldLink(true);
            try
            {
                Gesture(0);
                var review = (Task)widgetType.GetProperty("PendingReview", HiddenInstance).GetValue(widget);
                Require(!review.IsCompleted && status.Text == text, "The card did not show the wait: " + status.Text);
                Gesture(100);
                Require(confirmations == 1 && status.Text == text, "A second gesture opened a second confirmation during the wait");
                // The NOMAD request ends and the native termination request takes the link.
                peer.HoldModeAck = true;
                HoldLink(false);
                Require(peer.ModeSeen.Wait(5000), "The termination did not follow the NOMAD request");
                widgetType.GetMethod("Sample", HiddenInstance).Invoke(widget, new object[] { null, EventArgs.Empty });
                Require(status.Text == "Request pending", "The card said \"nothing sent\" after the write: " + status.Text);
                peer.ReleaseModeAck.Set();
                FinishWidget(peer, review);
                Require(peer.ModeCommands == 1 && status.Text != text, "The card kept the wait after its end: " + status.Text);
            }
            finally { HoldLink(false); }
        }
        Console.WriteLine("PASS Dashboard card shows the termination wait and accepts no second gesture");
    }

    private static void NegativeScenarios()
    {
        using (var peer = new Peer())
        {
            peer.Enabled = 0;
            Require(!peer.CheckSupport(), "Disabled AFS passed support check");
            peer.Enabled = 1; peer.Action = 42;
            Require(!peer.CheckSupport(), "Stock termination action passed support check");
            peer.Action = 44; peer.DiscoveryAccepted = false;
            Require(!peer.CheckSupport(), "Rejected discovery passed support check");
            peer.DiscoveryAccepted = true; peer.MissingRate = true;
            Require(!peer.CheckSupport(), "Absent extension parameter passed support check");
            peer.MissingRate = false;
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.CheckSupport(), "Negative fixture did not establish support");
            var captured = peer.Capture();
            peer.SendHeartbeat(0, false); peer.Pump(100);
            Require(!peer.CanRequest && peer.Status.Contains("not armed") &&
                peer.Request(captured).Contains("no termination sent"), "Unarmed activation was admitted");
            peer.Pump(3600);
            peer.SendHeartbeat(0, true, 202); peer.Pump(100);
            Require(!peer.CanRequest && peer.Status.Contains("No fresh"), "Other aircraft renewed stale heartbeat");
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.CanRequest, "Fresh selected heartbeat did not restore eligibility");
            // Only a NOMAD request is worth a wait: nobody knows how long a request of Mission Planner takes.
            peer.Connection.giveComport = true;
            var refused = peer.BeginRequest(captured);
            Require(refused.IsCompleted && refused.Result == Busy, "Native busy request was dispatched or waited for");
            peer.Connection.giveComport = false;
            var busy = Output.GetField("_payloadBusy", HiddenStatic);
            try
            {
                busy.SetValue(null, true);
                string outcome = peer.Request(captured);
                Require(outcome == Busy && peer.ModeCommands == 0,
                    "Known pre-dispatch contention reported uncertainty or sent termination");
            }
            finally { busy.SetValue(null, false); }
            peer.Connection.ReadOnly = true;
            Require(peer.Request(captured).Contains("no termination sent") && peer.ModeCommands == 0,
                "ReadOnly/invalid contract/unarmed/stale input emitted an activation");
        }
        using (var peer = new Peer())
        {
            Require(peer.CheckSupport(), "Pending fixture did not establish support");
            peer.HoldModeAck = true;
            var pending = peer.BeginRequest(peer.Capture());
            Require(peer.ModeSeen.Wait(2000), "Original request did not reach peer");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.ReleaseModeAck.Set();
            Require(peer.Complete(pending).Contains("uncertain") && peer.ModeCommands == 1,
                "Late ACK became current success or caused application replay");
        }
        using (var peer = new Peer())
        {
            peer.HoldRate = true;
            var pending = peer.BeginCheck();
            Require(peer.RateSeen.Wait(2000), "Parameter readback did not reach peer");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.ReleaseRate.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest && peer.ModeCommands == 0,
                "Retired parameter readback published eligibility or activation");
        }
    }

    private static void IndexedDiscoveryScenarios()
    {
        foreach (string scenario in new[] { "Missing", "Conflict", "WrongIndex", "ChangedCount", "ZeroCount", "Index255" })
        {
            using var peer = new Peer();
            peer.MissingMode = scenario == "Missing";
            peer.ConflictingMode = scenario == "Conflict";
            peer.WrongIndex = scenario == "WrongIndex";
            peer.ChangedCount = scenario == "ChangedCount";
            peer.ZeroCount = scenario == "ZeroCount";
            peer.InvalidIndex = scenario == "Index255" ? (byte)255 : (byte)0;
            Require(!peer.CheckSupport() && !peer.CanRequest && peer.ModeCommands == 0,
                "Invalid indexed discovery passed: " + scenario);
            Require(!peer.CheckConfiguration() && !peer.CanConfigure,
                "Invalid indexed discovery exposed configuration: " + scenario);
            Require(!peer.DiscoveryIndices.Contains(0), "Indexed discovery used the incomplete all-modes request");
        }
        using (var peer = new Peer())
        {
            peer.HoldDiscovery = true;
            var pending = peer.BeginCheck();
            Require(peer.DiscoverySeen.Wait(2000), "Indexed request did not reach the held second record");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.ReleaseDiscovery.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest && peer.ModeCommands == 0,
                "Retired indexed discovery published support or activation");
        }
        foreach (bool previouslyChecked in new[] { false, true })
        {
            using var peer = new Peer();
            if (previouslyChecked) { Require(peer.CheckSupport(), "Unsolicited conflict fixture lacked support"); }
            peer.HoldDiscovery = true;
            var pending = peer.BeginCheck();
            Require(peer.DiscoverySeen.Wait(2000), "Conflict check did not reach its pending index");
            peer.ConflictingMode = true;
            peer.SendModeRecord(3);
            peer.ConflictingMode = false;
            peer.ReleaseDiscovery.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest,
                "Out-of-order conflicting TERMINATE retained support");
        }
        using (var peer = new Peer(initial =>
            { initial.InvalidFirstMode = initial.ConflictingMode = true; initial.Mode = 28; }))
        {
            Require(!peer.CheckSupport() && !peer.CanRequest && !peer.DiscoveryIndices.Contains(3),
                "Invalid TERMINATE was overwritten by a later valid TERMINATE");
        }
        using (var peer = new Peer())
        {
            peer.Announce = false;
            var pending = peer.BeginCheck();
            peer.Pump(100);
            peer.ObserveStaleMode();
            Require(!peer.Complete(pending) && !peer.CanRequest,
                "Stale AVAILABLE_MODES record established discovery");
        }
        Console.WriteLine("PASS indexed discovery missing/conflict/index/count/retirement guards");
    }

    private static void ConfigurationDiscoveryScenarios()
    {
        using (var peer = new Peer())
        {
            peer.Enabled = 0;
            peer.Action = 42;
            peer.Rate = 1.9f;
            peer.Selectable = false;
            peer.SendHeartbeat(0, false); peer.Pump(100);
            Require(peer.CheckConfiguration() && peer.CanConfigure && !peer.CanRequest,
                "Disabled native extension could not be commissioned while safely disarmed");
            Require(!peer.CheckSupport() && peer.CanConfigure && !peer.CanRequest,
                "Configuration support became activation authority");
            peer.SendHeartbeat(0, true); peer.Pump(100);
            Require(!peer.CanConfigure && !peer.CanRequest, "Armed nonselectable capability allowed configuration or activation");
            peer.SendHeartbeat(29, false); peer.Pump(100);
            Require(!peer.CanConfigure, "Observed TERMINATE allowed configuration");
        }
        using (var peer = new Peer())
        {
            Require(peer.CheckSupport(), "Missing-name fixture did not establish its initial capability");
            peer.MissingMode = true;
            Require(!peer.CheckConfiguration() && !peer.CanConfigure && !peer.CanRequest,
                "Retained mode ID substituted for TERMINATE missing from the current enumeration");
        }
        using (var peer = new Peer())
        {
            peer.ConflictingMode = peer.SameTerminationMode = peer.FirstNonselectable = true;
            peer.SendHeartbeat(0, false); peer.Pump(100);
            Require(!peer.CheckSupport() && !peer.CanRequest && peer.CheckConfiguration() && peer.CanConfigure,
                "Later selectable duplicate overrode a nonselectable TERMINATE or blocked commissioning");
        }
        Console.WriteLine("PASS native capability commissioning without activation authority");
    }

    private static void DiscoveryBusyScenarios()
    {
        using var peer = new Peer();
        object target = Controller.GetField("_target", HiddenInstance).GetValue(peer.ControllerInstance);
        var read = target.GetType().GetMethod("ReadParameterAsync", HiddenInstance);
        var retry = Controller.GetMethod("ReadWhenAvailableAsync", HiddenInstance).MakeGenericMethod(typeof(float));
        var busy = Output.GetField("_payloadBusy", HiddenStatic);
        int attempts = 0, reads = peer.ParameterReads;
        Func<Task<float>> request = async () =>
        {
            attempts++;
            if (attempts == 1) { busy.SetValue(null, true); }
            try { return await (Task<float>)read.Invoke(target, new object[] { "AFS_ENABLE" }); }
            finally { if (attempts == 1) { busy.SetValue(null, false); } }
        };
        float result = peer.Complete((Task<float>)retry.Invoke(peer.ControllerInstance,
            new object[] { target, request, Stopwatch.StartNew() }));
        Require(result == 1 && attempts == 2 && peer.ParameterReads == reads + 1 && peer.ModeCommands == 0,
            "Pre-dispatch native contention failed recovery or replayed an already sent parameter request");
        attempts = 0;
        request = () => { attempts++; return Task.FromException<float>(new InvalidOperationException("Native read failed")); };
        bool failed = false;
        try { peer.Complete((Task<float>)retry.Invoke(peer.ControllerInstance,
            new object[] { target, request, Stopwatch.StartNew() })); }
        catch (InvalidOperationException) { failed = true; }
        Require(failed && attempts == 1 && peer.ParameterReads == reads + 1 && peer.ModeCommands == 0,
            "A failure after native admission was retried as pre-dispatch busy");
        Console.WriteLine("PASS known pre-dispatch busy recovery; no replay of admitted or uncertain native operations");
    }

    private static void ConnectionDiscoveryScenarios()
    {
        using (var peer = new Peer(initial => { initial.ModeCount = 40; initial.DiscoveryDelayMilliseconds = 250; }))
        {
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 40 && peer.ParameterReads == 3,
                "A complete connection-time mode list was cut off by the former action-time discovery budget");
        }
        using (var peer = new Peer())
        {
            var captured = peer.Capture();
            int reads = peer.ParameterReads, discoveries = peer.DiscoveryIndices.Count;
            peer.SendParameter("AFS_ENABLE", 0); peer.Pump(100);
            Require(!peer.CanRequest && peer.Request(captured).Contains("no termination sent"),
                "A cached native configuration change retained termination authority");
            peer.SendParameter("AFS_ENABLE", 1); peer.Pump(100);
            peer.SendParameter("AFS_TERM_RATE", float.NaN); peer.Pump(100);
            Require(!peer.CanRequest && peer.ModeCommands == 0 && peer.ParameterReads == reads &&
                peer.DiscoveryIndices.Count == discoveries,
                "Invalid cached configuration admitted a request or started request-time discovery");
        }
        using (var peer = new Peer())
        {
            var captured = peer.Capture();
            Controller.GetMethod("RetireConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            Controller.GetMethod("RefreshConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.Request(captured).Contains("no termination sent") && peer.ModeCommands == 0,
                "A pre-configuration confirmation became valid after automatic rediscovery");
        }
        using (var peer = new Peer(initial =>
            { initial.StartBusy = true; initial.SendBoundHeartbeat = false; }, waitForDiscovery: false))
        {
            peer.Pump(150);
            Require(peer.DiscoveryIndices.Count == 0 && !peer.CanRequest,
                "Connection discovery used the native port before startup completed");
            peer.Connection.giveComport = false;
            peer.Pump(150);
            Require(peer.DiscoveryIndices.Count == 0 && !peer.CanRequest,
                "Connection discovery started before the selected aircraft heartbeat");
            var check = peer.BeginCheck();
            Require(SpinWait.SpinUntil(() => check.IsCompleted, 1000) && !check.GetAwaiter().GetResult(),
                "Explicit Check waited indefinitely for the first aircraft heartbeat");
            var settings = (Task)Controller.GetMethod("WaitForDiscoveryAsync", HiddenInstance)
                .Invoke(peer.ControllerInstance, null);
            Require(SpinWait.SpinUntil(() => settings.IsCompleted, 1000),
                "Explicit settings read waited indefinitely for the first aircraft heartbeat");
            bool rejected = false;
            try { settings.GetAwaiter().GetResult(); }
            catch (InvalidOperationException error) { rejected = error.Message.Contains("heartbeat"); }
            Require(rejected && peer.DiscoveryIndices.Count == 0 && peer.ParameterReads == 0,
                "Missing-heartbeat actions sent native requests or did not explain the unavailable read");
            peer.SendHeartbeat(0);
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 3 && peer.ParameterReads == 3,
                "Delayed heartbeat/native startup prevented automatic discovery");
        }
        using (var peer = new Peer(initial => initial.HoldDiscovery = true, waitForDiscovery: false))
        {
            Require(peer.DiscoverySeen.Wait(2000), "Automatic binding scan did not reach the held second index");
            for (int repeat = 0; repeat < 10; repeat++) { peer.UpdateBinding(); }
            var concurrent = peer.BeginCheck();
            Require(!concurrent.IsCompleted && !peer.CanRequest,
                "Concurrent Check bypassed the pending automatic discovery");
            peer.ReleaseDiscovery.Set();
            Require(peer.Complete(concurrent), "Concurrent Check did not join automatic connection discovery");
            peer.WaitDiscovery();
            Require(string.Join(",", peer.DiscoveryIndices) == "1,2,3" && peer.ParameterReads == 3,
                "Binding updates or concurrent Check duplicated automatic capability discovery");
        }
        foreach (bool changeTarget in new[] { false, true })
        {
            using var peer = new Peer();
            var original = peer.Capture();
            peer.HoldDiscovery = true;
            if (changeTarget)
            {
                peer.SendHeartbeat(0, true, 202); peer.Pump(100);
                peer.System = 202;
                peer.Connection.sysidcurrent = 202;
            }
            else { peer.ReplaceStream(); }
            peer.UpdateBinding();
            Require(!peer.CanRequest, "A replacement stream/selected target inherited activation support");
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.DiscoverySeen.Wait(2000), "New binding did not automatically rediscover its target");
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 6 && peer.ParameterReads == 6,
                "New binding did not complete exactly one independent capability/configuration scan");
            Require(peer.Request(original).Contains("no termination sent") && peer.ModeCommands == 0,
                "A new binding inherited the original captured confirmation");
        }
        using (var peer = new Peer(initial => initial.HoldRate = true, waitForDiscovery: false))
        {
            Require(peer.RateSeen.Wait(2000), "Automatic scan did not reach held parameter readback");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.UpdateBinding();
            Require(!peer.CanRequest, "New generation inherited an unfinished scan");
            peer.ReleaseRate.Set();
            peer.SendHeartbeat(0);
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 6 && peer.ParameterReads == 6 &&
                peer.ModeCommands == 0, "Retired readback overlapped, replaced or prevented the new binding scan");
        }
        using (var peer = new Peer())
        {
            var original = peer.Capture();
            peer.SendBootTime(uint.MaxValue - 1000); peer.Pump(50);
            peer.SendBootTime(500); peer.Pump(50);
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 3,
                "Normal unsigned uptime wrap was treated as a firmware reboot");
            peer.SendBootTime(60000); peer.Pump(100);
            peer.HoldDiscovery = true;
            peer.SendBootTime(100); peer.Pump(100);
            Require(!peer.CanRequest, "Detected firmware reboot retained cached support");
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.DiscoverySeen.Wait(2000), "Same-stream reboot did not schedule fresh capability discovery");
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 6 && peer.ParameterReads == 6,
                "Same-stream firmware reboot did not rediscover support");
            Require(peer.Request(original).Contains("no termination sent") && peer.ModeCommands == 0,
                "A pre-reboot captured confirmation became valid after rediscovery");
            peer.Rate = 1;
            Controller.GetMethod("RetireConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            Controller.GetMethod("RefreshConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            peer.WaitDiscovery();
            Require(!peer.CanRequest && peer.DiscoveryIndices.Count == 9 && peer.ParameterReads == 9,
                "Configuration writes did not automatically revalidate and reject unsupported settings");
        }
        Console.WriteLine("PASS automatic discovery; startup, duplicate/join, stream/target/generation/boot/config retirement");
    }

    private static bool CanReview(string scenario) => scenario != "Unsupported" && scenario != "Disarmed" &&
        scenario != "Unknown" && scenario != "Stale";
    // The first card starts WPF. On a slow PC, that takes longer than the 3.5 s in which a heartbeat is fresh.
    private static void RefreshHeartbeat(Peer peer, string scenario)
    {
        if (scenario != "Stale") { peer.SendHeartbeat(0, scenario != "Disarmed"); }
        var clock = Stopwatch.StartNew();
        do { peer.Pump(100); }
        while (peer.CanRequest != CanReview(scenario) && clock.ElapsedMilliseconds < 3000);
        Require(peer.CanRequest == CanReview(scenario), "Support was wrong before the gesture: " + scenario + "; " + peer.Status);
    }

    private static void WidgetReviewScenarios()
    {
        var widgetType = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationWidget", true);
        foreach (string scenario in new[] { "Cancel", "OK", "NoPrecheck", "Unsupported", "Disarmed", "Unknown",
            "FocusLoss", "ReleaseFocusLoss", "Retired", "SessionEnded", "Stale" })
        {
            using var peer = new Peer(initial =>
            {
                initial.Selectable = scenario != "Unsupported";
                initial.Armed = scenario != "Disarmed";
                initial.Announce = scenario != "Unknown";
            });
            using var shutdown = new CancellationTokenSource();
            if (scenario == "Stale") { peer.Pump(3600); }
            Require(peer.CanRequest == CanReview(scenario), "Automatic widget fixture support was wrong: " + scenario + "; " + peer.Status);
            int discoveries = peer.DiscoveryIndices.Count, reads = peer.ParameterReads;
            bool eligible = true;
            int confirmations = 0;
            Func<IWin32Window, string, DialogResult> confirm = (owner, target) =>
            {
                confirmations++;
                Require(target.Contains("Synthetic loopback") && target.Contains("201") && target.Contains("42"),
                    "Widget confirmation did not identify its captured aircraft");
                if (scenario == "Retired")
                { Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config }); }
                if (scenario == "SessionEnded") { shutdown.Cancel(); }
                return scenario == "Cancel" ? DialogResult.Cancel : DialogResult.OK;
            };
            // Mission Planner's message loop gives the UI thread this context; the WPF card builds no control to add it.
            SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
            using var widget = (IDisposable)Activator.CreateInstance(widgetType, HiddenInstance, null,
                new object[] { peer.ControllerInstance, shutdown.Token, (Func<bool>)(() => eligible), confirm }, null);
            var sample = widgetType.GetMethod("SampleState", HiddenInstance);
            Action<bool, bool, bool, long> update = (active, left, right, now) =>
                sample.Invoke(widget, new object[] { active, left, right, now });
            var pending = widgetType.GetProperty("PendingReview", HiddenInstance);
            RefreshHeartbeat(peer, scenario);
            update(true, false, false, 0);
            update(true, true, false, 10);
            update(true, true, true, 20);
            if (scenario == "FocusLoss")
            {
                eligible = false;
                update(false, true, true, 30);
            }
            FinishWidget(peer, (Task)pending.GetValue(widget));
            Require(peer.ModeCommands == 0 && confirmations == 0, "Widget dispatched or confirmed before key release");
            if (scenario == "ReleaseFocusLoss")
            {
                eligible = false;
                update(false, true, true, 35);
                eligible = true;
            }
            update(eligible, false, false, 40);
            FinishWidget(peer, (Task)pending.GetValue(widget));
            bool blocked = scenario == "FocusLoss" || scenario == "ReleaseFocusLoss" ||
                scenario == "Unsupported" || scenario == "Disarmed" || scenario == "Unknown" || scenario == "Stale";
            Require(confirmations == (blocked ? 0 : 1), "Widget confirmation count was wrong: " + scenario);
            Require(peer.ModeCommands == (scenario == "OK" || scenario == "NoPrecheck" ? 1 : 0),
                "Widget command count was wrong: " + scenario);
            update(eligible, true, true, 50);
            FinishWidget(peer, (Task)pending.GetValue(widget));
            Require(peer.ModeCommands <= 1, "Held/repeated widget input replayed termination");
            Require(peer.DiscoveryIndices.Count == discoveries && peer.ParameterReads == reads,
                "Gesture/confirmation/request performed capability or parameter discovery: " + scenario);
            if (scenario == "Cancel")
            {
                peer.SendHeartbeat(0, false); peer.Pump(100);
                widgetType.GetMethod("RefreshStatus", HiddenInstance).Invoke(widget, null);
                var status = (System.Windows.Controls.TextBlock)widgetType.GetField("_status", HiddenInstance).GetValue(widget);
                Require(status.Text.Contains("Supported") && status.Text.Contains("disarmed"),
                    "Verified disarmed support still looked unavailable in the Dashboard widget");
            }
        }
        Console.WriteLine("PASS Dashboard cached support only; unknown/unsupported/disarmed/stale, release/focus/target/session gates");
    }

    private static void Pump(Peer peer, int milliseconds, bool armed)
    { for (int elapsed = 0; elapsed < milliseconds; elapsed += 50) { peer.SendHeartbeat(0, armed); peer.Pump(50); } }

    // The card is on the Dashboard only for an aircraft that advertises the TERMINATE mode.
    private static void InstalledScenarios()
    {
        var widgetType = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationWidget", true);
        Func<Peer, IDisposable> card = peer => (IDisposable)Activator.CreateInstance(widgetType, HiddenInstance, null,
            new object[] { peer.ControllerInstance, CancellationToken.None, null, null }, null);
        // Refresh the same card: the Dashboard keeps one card while the aircraft state changes.
        Func<IDisposable, bool> shown = widget =>
        {
            widgetType.GetMethod("RefreshStatus", HiddenInstance).Invoke(widget, null);
            return ((System.Windows.UIElement)widget).Visibility == System.Windows.Visibility.Visible;
        };
        using (var peer = new Peer(initial => initial.MissingMode = true))
        using (var widget = card(peer))
        {
            Require(!shown(widget), "Stock firmware showed the termination card");
            int requests = peer.DiscoveryIndices.Count; peer.Pump(5600);
            Require(!shown(widget) && peer.DiscoveryIndices.Count == requests, "A complete mode list without termination was read again");
        }
        using (var peer = new Peer(initial => initial.DiscoveryAccepted = false))
        using (var widget = card(peer))
        {
            Require(!shown(widget), "Firmware that rejects the mode list showed the termination card");
            int requests = peer.DiscoveryIndices.Count;
            Pump(peer, 5600, armed: false);
            Require(peer.DiscoveryIndices.Count == requests, "A rejected mode list was requested again");
        }
        using (var peer = new Peer(initial => initial.HoldDiscovery = true, waitForDiscovery: false))
        using (var widget = card(peer))
        {
            Require(peer.DiscoverySeen.Wait(5000), "Startup discovery did not reach its held record");
            Require(!shown(widget), "The termination card showed before discovery finished");
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(shown(widget), "The termination card stayed hidden after discovery");
        }
        foreach (bool afterAck in new[] { false, true })
        {
            using var peer = new Peer(initial => { initial.LoseRecords = 2; initial.AfterAck = afterAck; });
            using var widget = card(peer);
            Require(string.Join(",", peer.DiscoveryIndices) == "1,2,2,2,3" && peer.CanRequest && shown(widget),
                "A lost mode record hid installed termination: " + string.Join(",", peer.DiscoveryIndices));
        }
        using (var peer = new Peer(initial => initial.LoseRecords = 3))
        using (var widget = card(peer))
        {
            Require(string.Join(",", peer.DiscoveryIndices) == "1,2,2,2" && !peer.CanRequest && !shown(widget),
                "An unread mode list showed the termination card: " + string.Join(",", peer.DiscoveryIndices));
            var wait = System.Diagnostics.Stopwatch.StartNew();
            Pump(peer, 5600, armed: true);
            Require(peer.DiscoveryIndices.Count == 4, "The mode list was read again while the aircraft was armed");
            // The aircraft arms during the next scan, after its first request.
            peer.LoseRecords = 3; peer.LostRecord = 1;
            while (peer.DiscoveryIndices.Count == 4 && wait.ElapsedMilliseconds < 24000) { Pump(peer, 50, armed: false); }
            Pump(peer, 3500, armed: true);
            Require(string.Join(",", peer.DiscoveryIndices) == "1,2,2,2,1",
                "A new scan continued on an armed aircraft: " + string.Join(",", peer.DiscoveryIndices));
            peer.LoseRecords = 0; wait.Restart();
            while (!shown(widget) && wait.ElapsedMilliseconds < 60000) { Pump(peer, 50, armed: false); }
            peer.WaitDiscovery(); Pump(peer, 100, armed: true);
            Require(shown(widget) && peer.CanRequest && string.Join(",", peer.DiscoveryIndices) == "1,2,2,2,1,1,2,3",
                "Installed termination stayed hidden after a weak link: " + string.Join(",", peer.DiscoveryIndices));
        }
        using (var peer = new Peer(initial => { initial.LoseRecords = 3; initial.LostRecord = 3; }))
        using (var widget = card(peer))
        {
            Require(shown(widget) && !peer.CanRequest, "A record that was lost after the termination record hid the card, or it allowed a request");
            peer.Connection.sysidcurrent = 202; peer.UpdateBinding();
            int requests = peer.DiscoveryIndices.Count; peer.Pump(5600);
            Require(!shown(widget) && peer.DiscoveryIndices.Count == requests, "The mode list of the previous aircraft was read again");
        }
        using (var peer = new Peer(initial => initial.Enabled = 0))
        using (var widget = card(peer))
        {
            Require(!peer.CanRequest && shown(widget), "Installed but disabled termination was hidden");
            peer.DiscoveryAccepted = false;
            Require(!peer.CheckSupport() && shown(widget), "A failed check hid installed termination");
            peer.Pump(3600);
            Require(peer.Status.Contains("No fresh") && shown(widget), "A lost link hid installed termination");
            peer.Connection.Close();
            Output.GetMethod("RefreshConnection", HiddenStatic).Invoke(null, null);
            Require(!shown(widget), "A disconnected aircraft kept the termination card");
        }
        using (var peer = new Peer())
        using (var widget = card(peer))
        {
            Require(shown(widget), "The aircraft switch fixture did not show the termination card");
            peer.Connection.sysidcurrent = 202;
            peer.UpdateBinding();
            Require(!shown(widget), "Another aircraft inherited the termination card");
        }
        using (var peer = new Peer())
        using (var widget = card(peer))
        {
            peer.SendBootTime(60000); peer.Pump(100);
            Require(shown(widget), "The reboot fixture did not show the termination card");
            peer.MissingMode = true;
            peer.SendBootTime(100); peer.Pump(100);
            peer.SendHeartbeat(0); peer.Pump(100);
            peer.WaitDiscovery();
            Require(!shown(widget), "A restart without the firmware kept the termination card");
        }
        // A repeated request can give a second record after the scan. It must not undo a nonselectable record.
        using (var peer = new Peer())
        {
            peer.ConflictingMode = peer.SameTerminationMode = peer.FirstNonselectable = peer.HoldRate = true;
            var pending = peer.BeginCheck();
            var deadline = Stopwatch.StartNew();
            while (!peer.RateSeen.IsSet && deadline.ElapsedMilliseconds < 5000) { peer.Pump(10); }
            Require(peer.RateSeen.IsSet, "The late record fixture did not reach the parameter reads");
            peer.SendMode(3); peer.Pump(200);
            peer.ReleaseRate.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest, "A late record made nonselectable termination available");
        }
        Console.WriteLine("PASS termination card shows only for installed firmware; lost records, failed check, lost link");
    }

    private static object Session(Peer peer, string name) => Activator.CreateInstance(
        typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner." + name, true), HiddenInstance, null,
        new object[] { peer.Config }, null);
    private static bool Responding(object session) =>
        (bool)session.GetType().BaseType.GetProperty("Responding", HiddenInstance).GetValue(session);

    // Mission Planner gives the same id to each subscriber of one message, and it removes the oldest one. So the end of a
    // page stopped the heartbeats of the termination until the next connection.
    private static void PageCloseScenario()
    {
        foreach (string page in new[] { "FenceParameters", "ControlMappingSession" })
        {
            using var peer = new Peer();
            Require(peer.CanRequest, "The fixture for a closed page was not ready: " + peer.Status);
            ((IDisposable)Session(peer, page)).Dispose();
            Pump(peer, 4000, armed: true);
            Require(peer.CanRequest, "The end of " + page + " stopped the heartbeats of the termination: " + peer.Status);
        }
        Console.WriteLine("PASS a page that closes does not stop the termination");
    }

    // Mission Planner ends subscriptions of its own.
    private static void HostSubscriptionScenario()
    {
        foreach (var message in new[] { MAVLink.MAVLINK_MSG_ID.HEARTBEAT, MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES,
            MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME })
        {
            using var peer = new Peer();
            peer.SendBootTime(60000); peer.Pump(100);
            peer.Connection.UnSubscribeToPacketType(peer.Connection.SubscribeToPacketType(message, packet => true, 201, 42));
            if (message == MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { Pump(peer, 4000, armed: true); }
            Require(peer.CanRequest, "Mission Planner stopped the heartbeats of the termination: " + peer.Status);
            Require(peer.CheckSupport(), "Mission Planner stopped the mode list of the termination: " + peer.Status);
            peer.SendBootTime(100); peer.Pump(100);
            Require(!peer.CanRequest, "Mission Planner stopped the boot time of the termination");
            peer.SendHeartbeat(0); peer.Pump(100);
            peer.WaitDiscovery();
        }
        Console.WriteLine("PASS the end of a subscription in Mission Planner does not stop the termination");
    }

    private static void TwoSessionsScenario()
    {
        using var peer = new Peer();
        peer.DisposeController();
        object first = Session(peer, "FenceParameters"), second = Session(peer, "ControlMappingSession");
        ((IDisposable)second).Dispose();
        Pump(peer, 4000, armed: false);
        Require(Responding(first), "The end of one page stopped the heartbeats of a different page");
        ((IDisposable)first).Dispose();
        Pump(peer, 4000, armed: false);
        Require(!Responding(first), "A closed page still read heartbeats");
        Console.WriteLine("PASS one of two pages that closes does not stop the other one");
    }

    // The readers get the packets of each link. An aircraft with the same ids on a different link is not this aircraft.
    private static void OtherLinkScenario()
    {
        using var peer = new Peer();
        object page = Session(peer, "FenceParameters");
        Pump(peer, 100, armed: true);
        Require(peer.CanRequest && Responding(page), "The fixture for a second link was not ready: " + peer.Status);
        var packets = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.LinkPackets", true);
        var other = new MAVLinkInterface();
        for (int elapsed = 0; elapsed < 4000; elapsed += 50)
        {
            var readers = (Action<MAVLinkInterface, MAVLink.MAVLinkMessage>)packets.GetField("Received", HiddenStatic).GetValue(null);
            readers(other, new MAVLink.MAVLinkMessage(new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(
                MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t {
                    autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, base_mode = 129 }, false, 201, 42), DateTime.UtcNow));
            peer.Pump(50);
        }
        Require(!peer.CanRequest && !Responding(page), "A heartbeat of a different link counted for this aircraft");
        ((IDisposable)page).Dispose();
        Console.WriteLine("PASS a different link with the same ids does not count");
    }

    private static void FinishWidget(Peer peer, Task task)
    {
        var deadline = Stopwatch.StartNew();
        while (!task.IsCompleted && deadline.ElapsedMilliseconds < 12000) { peer.Pump(10); Application.DoEvents(); }
        Require(task.IsCompleted, "Widget review deadline");
        task.GetAwaiter().GetResult();
    }

    private sealed class Peer : IDisposable
    {
        internal readonly NOMADConfig Config = new NOMADConfig { AircraftName = "Synthetic loopback" };
        internal readonly MAVLinkInterface Connection = new MAVLinkInterface();
        private readonly TcpListener _listener = new TcpListener(IPAddress.Loopback, 0);
        private TcpClient _server;
        private Thread _worker;
        private readonly object _sendGate = new object();
        private readonly MAVLink.MavlinkParse _encoder = new MAVLink.MavlinkParse();
        private TcpSerial _serial = new TcpSerial { autoReconnect = false };
        private volatile bool _stopping;
        private Exception _failure;
        private object _controller;
        internal bool Announce = true, Selectable = true, AfterAck, Accept = true, DiscoveryAccepted = true;
        internal bool MissingRate, HoldModeAck, HoldRate;
        internal bool MissingMode, ConflictingMode, WrongIndex, ChangedCount, ZeroCount, HoldDiscovery, InvalidFirstMode;
        internal bool TrailingNameBytes, Armed = true;
        internal bool SameTerminationMode, FirstNonselectable;
        internal bool StartBusy, SendBoundHeartbeat = true;
        internal byte ModeCount = 3;
        internal int DiscoveryDelayMilliseconds;
        internal int LoseRecords, LostRecord = 2;
        internal byte InvalidIndex;
        internal uint ModeProperties;
        internal readonly List<int> DiscoveryIndices = new List<int>();
        internal float Enabled = 1, Action = 44;
        internal readonly ManualResetEventSlim ModeSeen = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim ReleaseModeAck = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim RateSeen = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim ReleaseRate = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim DiscoverySeen = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim ReleaseDiscovery = new ManualResetEventSlim();
        internal volatile Func<int, bool> AnswerServo = channel => false;
        internal readonly int[] ServoAnswers = new int[17];
        internal readonly ManualResetEventSlim ServoSeen = new ManualResetEventSlim();
        internal uint Mode = 29;
        internal byte System = 201;
        internal float Rate = 2.2f;
        internal int ModeCommands, FlightTerminationCommands, ParameterReads;
        internal float LastCommandMode, LastCommandFlags;

        internal Peer(Action<Peer> configure = null, bool waitForDiscovery = true)
        {
            configure?.Invoke(this);
            _listener.Start();
            _serial.client = new TcpClient("127.0.0.1", ((IPEndPoint)_listener.LocalEndpoint).Port);
            _server = _listener.AcceptTcpClient();
            Connection.BaseStream = _serial;
            Connection.sysidcurrent = System;
            // Avoid MP's unrelated camera/gimbal auto-discovery for component 1 in this focused synthetic peer.
            Connection.compidcurrent = 42;
            _server.ReceiveTimeout = 100;
            _worker = new Thread(Respond) { IsBackground = true };
            _worker.Start();
            SendHeartbeat(0, Armed); Pump(100);
            Output.GetField("CurrentConnection", HiddenStatic).SetValue(null, new Func<MAVLinkInterface>(() => Connection));
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { Config });
            Connection.giveComport = StartBusy;
            _controller = Activator.CreateInstance(Controller, HiddenInstance, null, new object[] { Config }, null);
            if (SendBoundHeartbeat) { SendHeartbeat(0, Armed); }
            Pump(100);
            if (waitForDiscovery) { WaitDiscovery(); }
        }

        internal object ControllerInstance => _controller;
        internal void ReplaceStream()
        {
            _stopping = true;
            _server.Close();
            Require(_worker.Join(2000), "Old stream peer did not stop");
            var replacement = new TcpSerial { autoReconnect = false,
                client = new TcpClient("127.0.0.1", ((IPEndPoint)_listener.LocalEndpoint).Port) };
            _server = _listener.AcceptTcpClient();
            _server.ReceiveTimeout = 100;
            Connection.BaseStream = replacement;
            _serial = replacement;
            _stopping = false;
            _worker = new Thread(Respond) { IsBackground = true };
            _worker.Start();
        }
        internal void UpdateBinding() => Controller.GetMethod("UpdateBinding", HiddenInstance).Invoke(_controller, null);
        internal void WaitDiscovery() => FinishWidget(this, (Task)Controller.GetField("_bindingDiscovery", HiddenInstance)
            .GetValue(_controller));
        internal bool CanRequest => (bool)Controller.GetProperty("CanRequest", HiddenInstance).GetValue(_controller);
        internal string Status => (string)Controller.GetProperty("Status", HiddenInstance).GetValue(_controller);
        internal bool CheckSupport() => Finish((Task<bool>)Controller.GetMethod("CheckAsync", HiddenInstance)
            .Invoke(_controller, null));
        internal Task<bool> BeginCheck() => (Task<bool>)Controller.GetMethod("CheckAsync", HiddenInstance).Invoke(_controller, null);
        internal bool CheckConfiguration() => Finish((Task<bool>)Controller.GetMethod("CheckConfigurationAsync", HiddenInstance)
            .Invoke(_controller, null));
        internal bool CanConfigure => (bool)Controller.GetMethod("CanConfigure", HiddenInstance).Invoke(_controller,
            new[] { Output.GetProperty("Generation", HiddenStatic).GetValue(null) });
        internal object[] Capture()
        {
            var args = new object[] { 0L, 0U };
            Require((bool)Controller.GetMethod("TryCaptureRequest", HiddenInstance).Invoke(_controller, args),
                "Fixture could not capture a request");
            return args;
        }
        internal string Request(object[] capture = null) => Finish((Task<string>)Controller.GetMethod("RequestAsync",
            HiddenInstance).Invoke(_controller, capture ?? Capture()));
        internal Task<string> BeginRequest(object[] capture) =>
            (Task<string>)Controller.GetMethod("RequestAsync", HiddenInstance).Invoke(_controller, capture);
        internal T Complete<T>(Task<T> task) => Finish(task);

        private T Finish<T>(Task<T> task)
        {
            var deadline = Stopwatch.StartNew();
            while (!task.IsCompleted && deadline.ElapsedMilliseconds < 12000) { Pump(10); }
            Require(task.IsCompleted, "Native helper fixture deadline exceeded");
            return task.GetAwaiter().GetResult();
        }

        internal void Pump(int milliseconds)
        {
            var clock = Stopwatch.StartNew();
            while (clock.ElapsedMilliseconds < milliseconds)
            {
                if (!Connection.giveComport && _serial.BytesToRead > 0) { Connection.readPacket(); }
                else { Thread.Sleep(1); }
                if (_failure != null) { throw new InvalidOperationException("Loopback peer failed", _failure); }
            }
        }

        private void Respond()
        {
            var parser = new MAVLink.MavlinkParse();
            while (!_stopping)
            {
                try
                {
                    var packet = parser.ReadPacket(_server.GetStream());
                    if (packet == null) { continue; }
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_REQUEST_READ)
                    {
                        Interlocked.Increment(ref ParameterReads);
                        var request = packet.ToStructure<MAVLink.mavlink_param_request_read_t>();
                        string name = Encoding.ASCII.GetString(request.param_id).TrimEnd('\0');
                        if (name == "AFS_TERM_RATE" && MissingRate) { continue; }
                        if (name == "AFS_TERM_RATE" && HoldRate)
                        { RateSeen.Set(); Require(ReleaseRate.Wait(5000), "Held native parameter deadline"); }
                        Send(MAVLink.MAVLINK_MSG_ID.PARAM_VALUE, new MAVLink.mavlink_param_value_t
                        {
                            param_id = Encoding.ASCII.GetBytes(name.PadRight(16, '\0')),
                            param_value = name == "AFS_ENABLE" ? Enabled : name == "AFS_TERM_ACTION" ? Action : Rate,
                            param_count = 3, param_index = 0, param_type = 9,
                        });
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG)
                    {
                        var command = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                        bool discovery = command.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && command.param1 == 435;
                        bool setMode = command.command == (ushort)MAVLink.MAV_CMD.DO_SET_MODE;
                        if (command.command == (ushort)MAVLink.MAV_CMD.DO_SET_SERVO)
                        {
                            ServoSeen.Set();
                            // The answers are lost, not the aircraft.
                            SendHeartbeat(0, Armed);
                            if (AnswerServo((int)command.param1))
                            {
                                Interlocked.Increment(ref ServoAnswers[(int)command.param1]);
                                Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t { command = command.command });
                            }
                        }
                        if (!discovery && !setMode && command.command != 185) { continue; }
                        Require(command.target_system == System && command.target_component == 42,
                            $"Wrong synthetic target: command {command.command}, system {command.target_system}, component {command.target_component}");
                        if (discovery)
                        {
                            Require(command.param2 >= 0 && command.param2 <= 255 && command.param2 == (int)command.param2,
                                "Discovery index was outside native uint8 range");
                            DiscoveryIndices.Add((int)command.param2);
                            if (HoldDiscovery && command.param2 == 2)
                            { DiscoverySeen.Set(); Require(ReleaseDiscovery.Wait(5000), "Held indexed discovery deadline"); }
                        }
                        bool lost = discovery && command.param2 == LostRecord && LoseRecords > 0;
                        if (lost) { LoseRecords--; }
                        if (discovery && Announce && !AfterAck && !lost) { SendModeRecord((byte)command.param2); }
                        if (command.command == (ushort)MAVLink.MAV_CMD.DO_SET_MODE)
                        {
                            ModeCommands++;
                            LastCommandMode = command.param2;
                            LastCommandFlags = command.param1;
                            ModeSeen.Set();
                            if (HoldModeAck) { Require(ReleaseModeAck.Wait(5000), "Held ACK deadline"); }
                        }
                        if (command.command == 185) { FlightTerminationCommands++; }
                        Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
                        { command = command.command, result = (byte)((discovery ? DiscoveryAccepted : Accept) ? 0 : 2) });
                        if (discovery && Announce && AfterAck && !lost) { SendModeRecord((byte)command.param2); }
                        SendHeartbeat(0, Armed);
                    }
                }
                catch (IOException) { }
                catch (ObjectDisposedException) { }
                catch (SocketException) { }
                catch (Exception error) { _failure = error; return; }
            }
        }

        internal void SendMode(byte index = 2) => SendModeRecord(index);
        internal void SendBootTime(uint milliseconds) => Send(MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME,
            new MAVLink.mavlink_system_time_t { time_boot_ms = milliseconds });

        internal void SendModeRecord(byte requestedIndex)
        {
            if (DiscoveryDelayMilliseconds > 0)
            { Thread.Sleep(DiscoveryDelayMilliseconds); SendHeartbeat(0, Armed); }
            // Match the pinned firmware: index zero emits only the first, non-TERMINATE record.
            byte index = requestedIndex == 0 ? (byte)1 : requestedIndex;
            bool terminate = (index == 2 && !MissingMode) || (index == 3 && ConflictingMode);
            byte responseIndex = InvalidIndex != 0 ? InvalidIndex : WrongIndex ? (byte)(index + 1) : index;
            Send(MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES, new MAVLink.mavlink_available_modes_t
            {
                custom_mode = InvalidFirstMode && index == 2 ? 256U :
                    terminate ? (index == 3 && !SameTerminationMode ? Mode + 1 : Mode) : index == 1 ? 27U : 9U,
                mode_index = responseIndex,
                number_modes = ZeroCount ? (byte)0 : ChangedCount && index == 2 ? (byte)4 : ModeCount,
                properties = ModeProperties | (terminate && (!Selectable || (FirstNonselectable && index == 2)) ?
                    (uint)MAVLink.MAV_MODE_PROPERTY.NOT_USER_SELECTABLE : 0U),
                mode_name = Encoding.ASCII.GetBytes((terminate ?
                    (TrailingNameBytes ? "TERMINATE\0TERM\0\0Controlled terminat" : "TERMINATE") :
                    index == 1 ? "Auto RTL" : "Land")
                    .PadRight(35, '\0')),
            });
        }

        internal void ObserveStaleMode()
        {
            byte[] bytes;
            lock (_sendGate)
            {
                bytes = _encoder.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES,
                    new MAVLink.mavlink_available_modes_t { custom_mode = 29, mode_index = 1, number_modes = 1,
                        mode_name = Encoding.ASCII.GetBytes("TERMINATE".PadRight(35, '\0')) }, false, 201, 42, -1);
            }
            var packet = new MAVLink.MAVLinkMessage(bytes, DateTime.UtcNow.AddSeconds(-4));
            var target = Controller.GetField("_target", HiddenInstance).GetValue(_controller);
            Controller.GetMethod("Observe", HiddenInstance).Invoke(_controller,
                new object[] { target, Connection.MAV, packet });
        }

        internal void SendHeartbeat(uint mode, bool armed = true, byte system = 0)
        {
            if (system == 0 || system == System) { Armed = armed; }
            Send(MAVLink.MAVLINK_MSG_ID.HEARTBEAT,
            new MAVLink.mavlink_heartbeat_t { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA,
                type = (byte)MAVLink.MAV_TYPE.QUADROTOR, base_mode = (byte)(armed ? 129 : 1), custom_mode = mode,
                mavlink_version = 3 }, system);
        }

        internal void SendParameter(string name, float value) => Send(MAVLink.MAVLINK_MSG_ID.PARAM_VALUE,
            new MAVLink.mavlink_param_value_t
            {
                param_id = Encoding.ASCII.GetBytes(name.PadRight(16, '\0')), param_value = value,
                param_count = 3, param_index = 0, param_type = 9,
            });

        private void Send(MAVLink.MAVLINK_MSG_ID id, object payload, byte system = 0)
        {
            lock (_sendGate)
            {
                byte[] bytes = _encoder.GenerateMAVLinkPacket20(id, payload, false, system == 0 ? System : system, 42, -1);
                _server.GetStream().Write(bytes, 0, bytes.Length);
            }
        }

        internal void DisposeController()
        {
            (_controller as IDisposable)?.Dispose();
            _controller = null;
        }

        public void Dispose()
        {
            DisposeController();
            _stopping = true;
            ReleaseModeAck.Set(); ReleaseRate.Set(); ReleaseDiscovery.Set();
            _server.Close();
            Connection.Close();
            Require(_worker.Join(2000), "Loopback peer did not stop");
            _listener.Stop();
            ModeSeen.Dispose(); ReleaseModeAck.Dispose(); RateSeen.Dispose(); ReleaseRate.Dispose();
            DiscoverySeen.Dispose(); ReleaseDiscovery.Dispose();
        }
    }
}
