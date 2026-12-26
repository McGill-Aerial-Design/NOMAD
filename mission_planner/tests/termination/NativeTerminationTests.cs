// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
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

internal static partial class NativeTerminationTests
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
            FirstFrameScenarios();
            using (var peer = new Peer())
            {
                Require(peer.CanRequest, "Valid advertised native contract was unavailable");
                Require(peer.AskedRecords == "1,2,3",
                    "Connection did not automatically discover the complete indexed list before operator input");
                Require(CopterSettings.All(peer.Asked.Contains) && peer.ModeCommands == 0,
                    "Connection discovery did not read each setting that the firmware tests: " + string.Join(",", peer.Asked));
                peer.TrailingNameBytes = true;
                Require(peer.CheckSupport() && peer.CanRequest,
                    "Bytes after the first mode-name NUL prevented native C-string discovery");
                peer.TrailingNameBytes = false;
                peer.ModeProperties = (uint)MAVLink.MAV_MODE_PROPERTY.ADVANCED;
                Require(peer.CheckSupport() && peer.CanRequest, "Advanced selectable TERMINATE was rejected");
                peer.ModeProperties = 0;
                peer.Announce = false;
                Require(peer.CheckSupport() && peer.CanRequest,
                    "A check without an answer took back what the aircraft said: " + peer.Status);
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
                Require(peer.Request() == Seen && peer.ModeCommands == 1, "A lossless request did not end with one frame");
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
                peer.SendHeartbeat(0); peer.Pump(100);
                object[] capture = peer.Capture();
                Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
                Require(peer.Request(capture).Contains("No TERMINATE sent") && peer.ModeCommands == 1,
                    "Retired confirmation dispatched into a new profile generation");
                string knownMode = peer.Connection.MAV.cs.mode;
                peer.DisposeController();
                peer.SendHeartbeat(29); peer.Pump(100);
                Require(peer.Connection.MAV.cs.mode == knownMode, "Disposed observer still changed native mode naming");
            }
            NegativeScenarios();
            RequestScenarios();
            PayloadSafeScenarios();
            IndexedDiscoveryScenarios();
            ConfigurationDiscoveryScenarios();
            ConnectionDiscoveryScenarios();
            DiscoveryBusyScenarios();
            SlowLogScenario();
            LockedParametersScenario();
            WidgetReviewScenarios();
            InstalledScenarios();
            UnreadSettingsScenarios();
            BlockedWriteScenario();
            LatePacketScenario();
            PageCloseScenario();
            HostSubscriptionScenario();
            TwoSessionsScenario();
            OtherLinkScenario();
            ReaderCountScenario();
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

    // Two payloads on channels 9 and 10. The aircraft gets no payload command until AnswerServo is set.
    private static readonly Type Payload = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.PayloadController", true);
    private static Func<string, string, Task<string>> Payloads(Peer peer)
    {
        peer.Config.ActuatorDefinitions = Newtonsoft.Json.Linq.JArray.Parse(
            "[{id:'a',name:'a',behavior:'ServoToggle',channel:9,safe_pwm:1000,hazardous:false,confirmation_count:0}," +
            "{id:'b',name:'b',behavior:'ServoToggle',channel:10,safe_pwm:1000,hazardous:false,confirmation_count:0}]");
        Payload.GetMethod("ApplyProfile", HiddenStatic).Invoke(null, new object[] { peer.Config });
        object owner = Payload.GetProperty("Current", HiddenStatic).GetValue(null);
        return (id, operation) => (Task<string>)Payload.GetMethod("ActAsync", HiddenInstance)
            .Invoke(owner, new object[] { id, operation, null, "ui", null, null });
    }

    // A termination does not wait for payload commands without an answer, and they go on after it.
    private static void PayloadSafeScenarios()
    {
        using (var peer = new Peer())
        {
            var Act = Payloads(peer);
            var captured = peer.Capture();
            var activation = Act("b", "activate");
            Require(peer.ServoSeen.Wait(5000), "The activation did not go out");
            var safe = Act("a", "safe");
            string outcome = peer.Request(captured);
            Require(outcome == Seen && peer.ModeCommands == 1 && !activation.IsCompleted && !safe.IsCompleted,
                "An activation without an answer and a Safe held the termination: " + outcome);
            peer.AnswerServo = true;
            Require(peer.Complete(activation).Contains("Command confirmed") && peer.Complete(safe).Contains("Safe confirmed"),
                "The termination changed a payload command: " + activation.Result + " | " + safe.Result);
            Payload.GetMethod("Shutdown", HiddenStatic).Invoke(null, null);
        }
        // The Safe waits for the link before the operator confirms the termination. Then both can go out.
        using (var peer = new Peer(initial => initial.AnswerServo = true))
        {
            var Act = Payloads(peer);
            var captured = peer.Capture();
            Task<string> safe, request;
            using (new Held(peer.Connection.writelock))
            {
                safe = Act("a", "safe");
                Thread.Sleep(200);
                request = peer.BeginRequest(captured);
                Thread.Sleep(200);
            }
            Require(Fly(peer, request) == Seen && peer.Complete(safe).Contains("Safe confirmed") && !peer.ServoFirst,
                "A payload Safe went out before the termination, or did not end: " + request.Result + " | " + safe.Result);
            Payload.GetMethod("Shutdown", HiddenStatic).Invoke(null, null);
        }
        Console.WriteLine("PASS termination goes out at once during payload commands without an answer, and before a waiting Safe");
    }

    private static void NegativeScenarios()
    {
        using (var peer = new Peer())
        {
            peer.Enabled = 0;
            Require(!peer.CheckSupport(), "Disabled AFS passed support check");
            peer.Enabled = 1; peer.Action = 42;
            Require(!peer.CheckSupport(), "Stock termination action passed support check");
            peer.Action = 44;
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.CheckSupport(), "Negative fixture did not establish support");
            var captured = peer.Capture();
            peer.SendHeartbeat(0, false); peer.Pump(100);
            Require(!peer.CanRequest && peer.Status.Contains("not armed") &&
                peer.Request(captured).Contains("No TERMINATE sent"), "Unarmed activation was admitted");
            peer.Pump(3600);
            peer.SendHeartbeat(0, true, 202); peer.Pump(100);
            Require(peer.Status.Contains("No fresh"), "Other aircraft renewed stale heartbeat");
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.CanRequest, "Fresh selected heartbeat did not restore eligibility");
            peer.Connection.ReadOnly = true;
            Require(peer.Request(captured).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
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
            string retired = peer.Complete(pending);
            Require(retired.Contains("sent (1 time), not confirmed") && retired.Contains(Changed) && peer.ModeCommands == 1,
                "A request of a retired profile claimed a result or went out again: " + retired);
        }
        using (var peer = new Peer())
        {
            peer.HoldRate = true;
            var pending = peer.BeginCheck();
            Require(peer.Sees(peer.RateSeen), "Parameter readback did not reach peer");
            var captured = peer.Capture();
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.ReleaseRate.Set();
            Require(!peer.Complete(pending) && peer.Request(captured).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
                "Retired parameter readback published eligibility or activation");
        }
    }

    private static void IndexedDiscoveryScenarios()
    {
        foreach (string scenario in new[] { "Missing", "Conflict" })
        {
            using var peer = new Peer();
            peer.MissingMode = scenario == "Missing";
            peer.ConflictingMode = scenario == "Conflict";
            Require(!peer.CheckSupport() && !peer.CanRequest && peer.ModeCommands == 0,
                "Invalid indexed discovery passed: " + scenario);
            Require(!peer.CheckConfiguration() && !peer.CanConfigure,
                "Invalid indexed discovery exposed configuration: " + scenario);
            Require(!peer.DiscoveryIndices.Contains(0), "Indexed discovery used the incomplete all-modes request");
        }
        // Records with a wrong index, or with an index that is not in their own list. The TERMINATE mode never comes.
        foreach (string scenario in new[] { "WrongIndex", "ZeroCount", "Index255" })
        {
            using var peer = new Peer(initial =>
            {
                initial.WrongIndex = scenario == "WrongIndex"; initial.ZeroCount = scenario == "ZeroCount";
                initial.InvalidIndex = scenario == "Index255" ? (byte)255 : (byte)0;
            });
            Require(!peer.CanRequest && !peer.CanConfigure && peer.ModeCommands == 0,
                "An invalid record established support: " + scenario);
        }
        // The length of the list changes in each round, but the aircraft gave its TERMINATE mode. The requests must pause.
        using (var peer = new Peer(initial => initial.ChangedCount = true))
        {
            Require(peer.CanRequest, "A fault in the list held the termination back: " + peer.Status);
            int requests = peer.DiscoveryIndices.Count;
            Pump(peer, 2000, armed: true);
            Require(peer.DiscoveryIndices.Count == requests, "The check did not pause for a list that changes");
        }
        using (var peer = new Peer())
        {
            peer.HoldDiscovery = true;
            var pending = peer.BeginCheck();
            Require(peer.Sees(peer.DiscoverySeen), "Indexed request did not reach the held second record");
            var captured = peer.Capture();
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.ReleaseDiscovery.Set();
            Require(!peer.Complete(pending) && peer.Request(captured).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
                "Retired indexed discovery published support or activation");
        }
        foreach (bool previouslyChecked in new[] { false, true })
        {
            using var peer = new Peer();
            if (previouslyChecked) { Require(peer.CheckSupport(), "Unsolicited conflict fixture lacked support"); }
            peer.HoldDiscovery = true;
            var pending = peer.BeginCheck();
            Require(peer.Sees(peer.DiscoverySeen), "Conflict check did not reach its pending index");
            peer.ConflictingMode = true;
            peer.SendModeRecord(3);
            peer.ReleaseDiscovery.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest,
                "Out-of-order conflicting TERMINATE retained support");
        }
        using (var peer = new Peer(initial =>
            { initial.InvalidFirstMode = initial.ConflictingMode = true; initial.Mode = 28; }))
        {
            Require(!peer.CheckSupport() && !peer.CanRequest,
                "Invalid TERMINATE was overwritten by a later valid TERMINATE");
        }
        using (var peer = new Peer(initial => initial.Announce = false))
        {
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

    private static readonly string[] CopterSettings = { "AFS_ENABLE", "AFS_TERM_ACTION", "AFS_TERM_RATE", "AFS_RC", "AFS_GEOFENCE",
        "AFS_RC_FAIL_TIME", "WP_SPD_DN" };

    // At each connection, Mission Planner asks for a camera and a gimbal. These requests clear its busy flag, so its packet
    // reader takes the answers from a request that runs. A flag can also stay set after a fault.
    private static void DiscoveryBusyScenarios()
    {
        foreach (bool stays in new[] { false, true })
        {
            using var peer = new Peer(initial => initial.StartBusy = stays, waitForDiscovery: false);
            using var stop = new CancellationTokenSource();
            var other = new Thread(() => { while (!stop.IsCancellationRequested) { peer.Connection.giveComport = stays; Thread.Sleep(1); } });
            // A long request of Mission Planner reads all packets itself while the flag is set.
            peer.AlwaysReads = true;
            other.Start();
            try
            {
                var wait = Stopwatch.StartNew();
                while (!peer.CanRequest && wait.ElapsedMilliseconds < 12000) { Pump(peer, 50, armed: true); }
                Require(peer.CanRequest && peer.ModeCommands == 0,
                    "A busy flag that " + (stays ? "stays set" : "is cleared") + " held the termination check: " + peer.Status);
                Console.WriteLine("Busy flag " + (stays ? "stays set" : "cleared") + ": ready after " + wait.ElapsedMilliseconds + " ms");
            }
            finally { stop.Cancel(); other.Join(); peer.Connection.giveComport = false; }
        }
        Console.WriteLine("PASS the termination check gets its answers whichever request of Mission Planner runs");
    }

    // Mission Planner writes its log file while it holds the list of subscriptions. A slow disk must not hold the lock that
    // each NOMAD command needs.
    private static void SlowLogScenario()
    {
        using var peer = new Peer();
        object target = Controller.GetField("_target", HiddenInstance).GetValue(peer.ControllerInstance);
        object list = typeof(MAVLinkInterface).GetField("Subscriptions", HiddenInstance).GetValue(peer.Connection);
        peer.ReplaceStream();
        using var held = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        var disk = new Thread(() => { lock (list) { held.Set(); release.Wait(); } });
        disk.Start();
        try
        {
            Require(held.Wait(5000), "The fixture did not get the list of subscriptions");
            // A command for the old stream finds the change while it holds the lock.
            var command = Task.Run(() => (Task)target.GetType().GetMethod("SendAsync", HiddenInstance).Invoke(target,
                new object[] { MAVLink.MAV_CMD.DO_SET_SERVO, 9F, 1000F, 0F, 0F, null }));
            Require(((IAsyncResult)command).AsyncWaitHandle.WaitOne(5000), "A slow log file held the lock of each NOMAD command");
            Require(command.IsFaulted && command.Exception.InnerException.Message.Contains("changed"), "A command went out on a changed stream");
        }
        finally { release.Set(); disk.Join(); }
        Console.WriteLine("PASS a slow log file does not hold the lock of the commands");
    }

    // Mission Planner locks its parameter list while it writes the list to the disk. A termination that the operator
    // confirmed must not wait for that, and it must not be refused.
    private static void LockedParametersScenario()
    {
        using var peer = new Peer();
        Require(peer.CheckSupport(), "The fixture for the parameter list did not establish support");
        var capture = peer.Capture();
        var list = peer.Connection.MAV.param;
        var locker = (ReaderWriterLock)list.GetType().GetField("locker", HiddenInstance).GetValue(list);
        using var held = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        var disk = new Thread(() =>
        {
            locker.AcquireWriterLock(5000); held.Set(); release.Wait(); locker.ReleaseWriterLock();
        });
        disk.Start();
        Task<string> pending;
        try
        {
            Require(held.Wait(5000), "The fixture did not lock the parameter list");
            pending = Task.Run(() => peer.BeginRequest(capture));
            Require(peer.ModeSeen.Wait(5000), "A locked parameter list held or refused a confirmed termination: " + peer.Status);
        }
        finally { release.Set(); disk.Join(); }
        Require(peer.Complete(pending) == Seen, "The termination with a locked parameter list did not end");
        Console.WriteLine("PASS a locked parameter list does not refuse a confirmed termination");
    }

    private static void ConnectionDiscoveryScenarios()
    {
        using (var peer = new Peer(initial => { initial.ModeCount = 40; initial.DiscoveryDelayMilliseconds = 250; }))
        {
            Require(peer.CanRequest && peer.DiscoveryIndices.Distinct().Count() == 40,
                "A complete connection-time mode list was cut off by the former action-time discovery budget");
        }
        using (var peer = new Peer())
        {
            var captured = peer.Capture();
            int reads = peer.ParameterReads, discoveries = peer.DiscoveryIndices.Count;
            peer.SendParameter("AFS_RC", 0); peer.Pump(100);
            Require(!peer.CanRequest && peer.Request(captured).Contains("No TERMINATE sent"),
                "A cached native configuration change retained termination authority");
            peer.SendParameter("AFS_RC", 1); peer.Pump(100);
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
            Require(peer.CanRequest && peer.Request(captured).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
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
            Require(peer.CanRequest && peer.AskedRecords == "1,2,3",
                "Delayed heartbeat/native startup prevented automatic discovery");
        }
        using (var peer = new Peer(initial => initial.HoldDiscovery = true, waitForDiscovery: false))
        {
            Require(peer.Sees(peer.DiscoverySeen), "Automatic binding scan did not reach the held second index");
            for (int repeat = 0; repeat < 10; repeat++) { peer.UpdateBinding(); }
            var concurrent = peer.BeginCheck();
            Require(!concurrent.IsCompleted && !peer.CanRequest,
                "Concurrent Check bypassed the pending automatic discovery");
            peer.ReleaseDiscovery.Set();
            Require(peer.Complete(concurrent), "Concurrent Check did not join automatic connection discovery");
            peer.WaitDiscovery();
            // A slow PC can make one check ask two times. A new check for each update would ask 11 times.
            Require(peer.AskedRecords == "1,2,3" && peer.DiscoveryIndices.Count(index => index == 1) <= 2,
                "Binding updates or concurrent Check duplicated automatic capability discovery");
        }
        foreach (bool changeTarget in new[] { false, true })
        {
            using var peer = new Peer();
            var original = peer.Capture();
            peer.HoldDiscovery = true;
            peer.DiscoveryIndices.Clear();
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
            Require(peer.Sees(peer.DiscoverySeen), "New binding did not automatically rediscover its target");
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.AskedRecords == "1,2,3",
                "New binding did not complete its own capability scan: " + peer.Status);
            Require(peer.Request(original).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
                "A new binding inherited the original captured confirmation");
        }
        using (var peer = new Peer(initial => initial.HoldRate = true, waitForDiscovery: false))
        {
            Require(peer.Sees(peer.RateSeen), "Automatic scan did not reach held parameter readback");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.UpdateBinding();
            Require(!peer.CanRequest, "New generation inherited an unfinished scan");
            peer.ReleaseRate.Set();
            peer.SendHeartbeat(0);
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.ModeCommands == 0, "A retired readback prevented the scan of the new binding: " + peer.Status);
        }
        // The old check waits 60 s for its answer. The new one must not wait for that.
        With("AnswerWaitMs", 60000, () =>
        {
            using var peer = new Peer(initial => initial.Announce = false, waitForDiscovery: false);
            var clock = Stopwatch.StartNew();
            while (peer.DiscoveryIndices.Count == 0 && clock.ElapsedMilliseconds < 5000) { peer.Pump(5); }
            Require(peer.DiscoveryIndices.Count > 0, "The first binding asked for no record");
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            peer.DiscoveryIndices.Clear(); peer.Announce = true;
            peer.UpdateBinding(); peer.SendHeartbeat(0);
            clock.Restart();
            peer.WaitFor(() => peer.DiscoveryIndices.Count > 0, 30000, "The check of the new binding waited for the old one: ");
            Console.WriteLine("New binding: first request after " + clock.ElapsedMilliseconds + " ms");
        });
        using (var peer = new Peer())
        {
            var original = peer.Capture();
            peer.DiscoveryIndices.Clear();
            peer.SendBootTime(uint.MaxValue - 1000); peer.Pump(50);
            peer.SendBootTime(500); peer.Pump(50);
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 0,
                "Normal unsigned uptime wrap was treated as a firmware reboot");
            peer.SendBootTime(60000); peer.Pump(100);
            peer.HoldDiscovery = true;
            peer.SendBootTime(100); peer.Pump(100);
            Require(!peer.CanRequest, "Detected firmware reboot retained cached support");
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(peer.Sees(peer.DiscoverySeen), "Same-stream reboot did not schedule fresh capability discovery");
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(peer.CanRequest && peer.AskedRecords == "1,2,3",
                "Same-stream firmware reboot did not rediscover support");
            Require(peer.Request(original).Contains("No TERMINATE sent") && peer.ModeCommands == 0,
                "A pre-reboot captured confirmation became valid after rediscovery");
            peer.Rate = 1;
            peer.DiscoveryIndices.Clear();
            Controller.GetMethod("RetireConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            Controller.GetMethod("RefreshConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null);
            peer.WaitDiscovery();
            Require(!peer.CanRequest && peer.AskedRecords == "1,2,3",
                "Configuration writes did not automatically revalidate and reject unsupported settings");
        }
        Console.WriteLine("PASS automatic discovery; startup, duplicate/join, stream/target/generation/boot/config retirement");
    }

    private static bool CanReview(string scenario) => scenario != "Unsupported" && scenario != "Disarmed" &&
        scenario != "Unknown";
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
                Require(target.Contains("last heartbeat") == (scenario == "Stale"), "The review gave a wrong heartbeat age: " + target);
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
            Require(!Field<bool>(Controller, "_reviewing", peer.ControllerInstance), "The end of the review did not stop its watch: " + scenario);
            bool blocked = scenario == "FocusLoss" || scenario == "ReleaseFocusLoss" ||
                scenario == "Unsupported" || scenario == "Disarmed" || scenario == "Unknown";
            Require(confirmations == (blocked ? 0 : 1), "Widget confirmation count was wrong: " + scenario);
            Require(peer.ModeCommands == (scenario == "OK" || scenario == "NoPrecheck" || scenario == "Stale" ? 1 : 0),
                "Widget command count was wrong: " + scenario);
            update(eligible, true, true, 50);
            FinishWidget(peer, (Task)pending.GetValue(widget));
            Require(peer.ModeCommands <= 1, "Held/repeated widget input replayed termination");
            // The check of an aircraft that does not answer, or that refuses, goes on by itself.
            Require(scenario == "Unknown" || scenario == "Unsupported" || (peer.DiscoveryIndices.Count == discoveries && peer.ParameterReads == reads),
                "Gesture/confirmation/request performed capability or parameter discovery: " + scenario);
            if (scenario == "Cancel")
            {
                peer.SendHeartbeat(0, false); peer.Pump(100);
                widgetType.GetMethod("RefreshStatus", HiddenInstance).Invoke(widget, null);
                var status = (System.Windows.Controls.TextBlock)widgetType.GetField("_status", HiddenInstance).GetValue(widget);
                Require(status.Text == "Supported · only while armed",
                    "Verified disarmed support still looked unavailable in the Dashboard widget: " + status.Text);
            }
        }
        Console.WriteLine("PASS Dashboard cached support only; unknown/unsupported/disarmed/stale, release/focus/target/session gates");
    }

    private static void Pump(Peer peer, int milliseconds, bool armed)
    { for (int elapsed = 0; elapsed < milliseconds; elapsed += 50) { peer.SendHeartbeat(0, armed); peer.Pump(50); } }

    private static readonly Type Widget = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationWidget", true);
    private static IDisposable Card(Peer peer, Func<IWin32Window, string, DialogResult> confirm = null) => (IDisposable)Activator.CreateInstance(
        Widget, HiddenInstance, null, new object[] { peer.ControllerInstance, CancellationToken.None, (Func<bool>)(() => true), confirm }, null);

    // The card is on the Dashboard only for an aircraft that has the TERMINATE mode, or that did not say yet if it has it.
    private static void InstalledScenarios()
    {
        using (var peer = new Peer(initial => initial.MissingMode = true))
        using (var widget = Card(peer))
        {
            Require(CardText(widget) == null, "Stock firmware showed the termination card: " + CardText(widget));
            int requests = peer.DiscoveryIndices.Count;
            With("RefusedPauseMs", 500, () => Pump(peer, 12000, armed: true));
            Require(CardText(widget) == null && peer.DiscoveryIndices.Count == requests, "A complete mode list without termination was read again");
            // A different station asked, and the aircraft gives its TERMINATE mode.
            peer.MissingMode = false;
            peer.SendMode(); peer.Pump(100);
            WaitCard(peer, widget);
            Require(CopterSettings.All(peer.Asked.Contains), "A TERMINATE mode after the end of the check did not start it again");
        }
        using (var peer = new Peer(initial => initial.DiscoveryAccepted = false))
        using (var widget = Card(peer))
        {
            Require(CardText(widget) == NotReady, "One refused check hid the card: " + CardText(widget));
            Require(!peer.CheckSupport() && CardText(widget) == null, "The card stayed for firmware that refuses its mode list two times: " + CardText(widget));
        }
        // The refusals can belong to requests of Mission Planner, which uses the same station id. They are not final.
        With("RefusedPauseMs", 500, () =>
        {
            using var peer = new Peer(initial => { initial.DiscoveryAccepted = false; initial.AckTarget = MAVLinkInterface.gcssysid; });
            using var widget = Card(peer);
            Require(!peer.CheckSupport() && CardText(widget) == null, "The fixture did not hide the card: " + CardText(widget));
            peer.DiscoveryAccepted = true;
            // Refusals alone must not hide the termination for ever.
            WaitCard(peer, widget);
        });
        // The refusals of requests from a different station: they say nothing about this check.
        using (var peer = new Peer(initial => { initial.DiscoveryAccepted = false; initial.AckTarget = (byte)(MAVLinkInterface.gcssysid - 1); }))
        using (var widget = Card(peer))
        {
            Require(!peer.CheckSupport() && CardText(widget) == NotReady, "Refusals for a different station hid the card");
            peer.DiscoveryAccepted = true;
            WaitReady(peer);
            Require(peer.CanRequest, "The aircraft answered, but termination is not available: " + peer.Status);
        }
        using (var peer = new Peer(initial => initial.HoldDiscovery = true, waitForDiscovery: false))
        using (var widget = Card(peer))
        {
            Require(peer.Sees(peer.DiscoverySeen), "Startup discovery did not reach its held record");
            Require(CardText(widget) == "Checking support…", "The card did not show that the check still runs: " + CardText(widget));
            peer.ReleaseDiscovery.Set();
            peer.WaitDiscovery();
            Require(CardText(widget) == Ready, "The card was not ready after discovery: " + CardText(widget));
        }
        foreach (bool afterAck in new[] { false, true })
        {
            using var peer = new Peer(initial => { initial.LoseRecords = 2; initial.AfterAck = afterAck; });
            using var widget = Card(peer);
            Require(peer.AskedRecords == "1,2,3" && peer.CanRequest && CardText(widget) == Ready,
                "A lost mode record made termination unavailable: " + string.Join(",", peer.DiscoveryIndices));
        }
        // Four lost answers: the check makes a pause. It asks only for the missing record after it.
        foreach (bool check in new[] { false, true })
        {
            using var peer = new Peer(initial => initial.LoseRecords = 4);
            using var widget = Card(peer);
            Require(!peer.CanRequest && CardText(widget) == NotReady && peer.LoseRecords == 0,
                "The card did not show a mode that did not arrive: " + CardText(widget) + "; " + string.Join(",", peer.DiscoveryIndices));
            peer.DiscoveryIndices.Clear();
            if (check) { Require(peer.CheckSupport(), "Check between two automatic checks did not find the mode: " + peer.Status); }
            else { WaitReady(peer); }
            Require(peer.AskedRecords == "2" && peer.CanRequest && peer.ModeCommands == 0,
                "The check did not go on at the lost record: " + string.Join(",", peer.DiscoveryIndices));
        }
        using (var peer = new Peer(initial => { initial.LoseRecords = 5; initial.LostRecord = 3; }))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && CardText(widget) == Ready && peer.LoseRecords == 0,
                "A record after the TERMINATE mode held the termination back: " + CardText(widget));
            peer.Connection.sysidcurrent = 202; peer.UpdateBinding();
            int requests = peer.DiscoveryIndices.Count;
            Pump(peer, 5600, armed: true);
            Require(CardText(widget) == null && peer.DiscoveryIndices.Count == requests, "The mode list of the previous aircraft was read again");
        }
        using (var peer = new Peer(initial => initial.Enabled = 0))
        using (var widget = Card(peer))
        {
            Require(!peer.CanRequest && CardText(widget) == Disabled, "Installed but disabled termination was hidden: " + CardText(widget));
            peer.DiscoveryAccepted = false;
            for (int check = 0; check < 3; check++)
            { Require(!peer.CheckSupport() && CardText(widget) == Disabled, "A refused check hid installed termination: " + CardText(widget)); }
            peer.Pump(3600);
            Require(peer.Status.Contains("No fresh") && CardText(widget) == "Unavailable · no heartbeat",
                "A lost link hid installed termination: " + CardText(widget));
            peer.Connection.Close();
            Output.GetMethod("RefreshConnection", HiddenStatic).Invoke(null, null);
            Require(CardText(widget) == "Not connected" && !peer.CanRequest, "The card of a closed connection did not say why: " + CardText(widget));
        }
        // Mission Planner changes the link of an aircraft in flight.
        using (var peer = new Peer())
        using (var widget = Card(peer))
        {
            peer.HoldDiscovery = true;
            peer.ReplaceStream(); peer.UpdateBinding();
            peer.SendHeartbeat(0); peer.Pump(100);
            Require(CardText(widget) == "Checking support…" && !peer.CanRequest, "The card did not show the check of the new link: " + CardText(widget));
            peer.ReleaseDiscovery.Set();
            WaitCard(peer, widget);
        }
        using (var peer = new Peer())
        using (var widget = Card(peer))
        {
            Require(CardText(widget) == Ready, "The aircraft switch fixture did not show the termination card");
            peer.Connection.sysidcurrent = 202;
            peer.UpdateBinding();
            Require(CardText(widget) == null, "Another aircraft inherited the termination card");
        }
        using (var peer = new Peer())
        using (var widget = Card(peer))
        {
            peer.SendBootTime(60000); peer.Pump(100);
            Require(CardText(widget) == Ready, "The reboot fixture did not show the termination card");
            peer.MissingMode = true;
            peer.SendBootTime(100); peer.Pump(100);
            peer.WaitFor(() => CardText(widget) == null, 20000, "A restart without the firmware kept the termination card: ");
        }
        // A later selectable record of the same mode must not undo a nonselectable one.
        using (var peer = new Peer())
        {
            peer.ConflictingMode = peer.SameTerminationMode = peer.FirstNonselectable = peer.HoldRate = true;
            var pending = peer.BeginCheck();
            Require(peer.Sees(peer.RateSeen), "The late record fixture did not reach the parameter reads");
            peer.SendMode(3); peer.Pump(200);
            peer.ReleaseRate.Set();
            Require(!peer.Complete(pending) && !peer.CanRequest, "A late record made nonselectable termination available");
        }
        Console.WriteLine("PASS the card shows installed or unknown termination; lost records, refusals, lost and changed link");
    }

    private const string NotReady = "Not ready · NOMAD tries again", Ready = "Hover · press/release both Shifts to review",
        Disabled = "Unavailable · AFS_ENABLE is 0";
    // Changes a time of the check, so that a case depends neither on the speed of the PC nor on a pause that ends by itself.
    private static void With(string time, int milliseconds, Action test)
    {
        var field = Controller.GetField(time, HiddenStatic);
        object usual = field.GetValue(null);
        field.SetValue(null, milliseconds);
        try { test(); }
        finally { field.SetValue(null, usual); }
    }
    // The mode is there first, then the settings. The card names a setting until its answer comes.
    private static void WaitCard(Peer peer, IDisposable widget)
    {
        WaitReady(peer);
        Require(peer.CanRequest, "Termination was not available with the mode of the aircraft: " + peer.Status);
        peer.WaitFor(() => CardText(widget) == Ready, 30000, "The settings did not come after the mode: ");
    }
    // Null while the Dashboard does not show the card.
    private static string CardText(IDisposable widget)
    {
        widget.GetType().GetMethod("RefreshStatus", HiddenInstance).Invoke(widget, null);
        return ((System.Windows.UIElement)widget).Visibility != System.Windows.Visibility.Visible ? null :
            ((System.Windows.Controls.TextBlock)widget.GetType().GetField("_status", HiddenInstance).GetValue(widget)).Text;
    }

    private static void WaitReady(Peer peer)
    {
        var supported = Controller.GetProperty("Supported", HiddenInstance);
        peer.WaitFor(() => (bool)supported.GetValue(peer.ControllerInstance), 30000, "The termination check did not start again by itself: ");
    }

    // Only something that the aircraft said can refuse a termination. An answer that did not come is a warning with its name.
    private static void UnreadSettingsScenarios()
    {
        string Unread(Peer peer) => (string)Controller.GetProperty("Unread", HiddenInstance).GetValue(peer.ControllerInstance);
        using (var peer = new Peer(initial => initial.MissingRate = true))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && CardText(widget) == "AFS_TERM_RATE not read · press/release both Shifts to review",
                "A lost setting held the termination back, or the card did not name it: " + CardText(widget) + "; " + peer.Status);
            peer.Asked.Clear(); peer.DiscoveryIndices.Clear();
            peer.MissingRate = false;
            peer.WaitFor(() => Unread(peer) == null, 20000, "The check did not ask for the lost setting again: ");
            Require(peer.Asked.All(name => name == "AFS_TERM_RATE") && peer.DiscoveryIndices.Count == 0 && CardText(widget) == Ready,
                "The check asked again for answers that it had: " + string.Join(",", peer.Asked));
        }
        // Each setting loses its first answer. Each answer counts, so no setting needs many requests, also on a slow PC.
        using (var peer = new Peer(initial => { foreach (string name in CopterSettings) { initial.LoseOnce.Add(name); } }))
        {
            Require(peer.CanRequest && Unread(peer) == null &&
                CopterSettings.All(name => peer.Asked.Count(asked => asked == name) >= 2 && peer.Asked.Count(asked => asked == name) <= 4),
                "The check lost answers that it had: " + string.Join(",", peer.Asked));
        }
        // A setting that never comes. The requests for it must pause, and they must not start the other ones again.
        using (var peer = new Peer(initial => initial.Silent.Add("AFS_RC")))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && CardText(widget).StartsWith("AFS_RC not read"), "A setting that never comes held the termination back: " + CardText(widget));
            peer.Asked.Clear();
            Pump(peer, 9000, armed: true);
            Require(peer.CanRequest && peer.Asked.All(name => name == "AFS_RC") && peer.Asked.Count > 0 && peer.Asked.Count <= 6,
                "The requests for one setting did not pause: " + string.Join(",", peer.Asked));
        }
        // Q_MAV_TYPE can give a QuadPlane the type of a copter. It has no WP_SPD_DN.
        using (var peer = new Peer(initial => { initial.QuadPlane = true; initial.Others["AHRS_OPTIONS"] = 0; }))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && Unread(peer) == null && CardText(widget) ==
                "Refused in vertical flight · AHRS_OPTIONS is 0, without bit 1. Both Shifts to review",
                "A QuadPlane with the type of a copter was not recognized: " + CardText(widget) + "; " + peer.Status);
        }
        // The aircraft answered: termination is not configured. Copter then says that the mode is not selectable. The
        // correction can come later, also from Mission Planner. The check must read the record again at once.
        foreach (string name in new[] { "AFS_ENABLE", "AFS_TERM_ACTION" })
        With("FirstPauseMs", 60000, () => With("ShortPauseMs", 60000, () =>
        {
            using var peer = new Peer(initial => { if (name == "AFS_ENABLE") { initial.Enabled = 0; } else { initial.Action = 42; } });
            using var widget = Card(peer);
            Require(!peer.CanRequest && CardText(widget) == (name == "AFS_ENABLE" ? Disabled : "Unavailable · AFS_TERM_ACTION is 42, not 44"),
                "The card did not name the setting to correct: " + CardText(widget));
            peer.DiscoveryIndices.Clear();
            peer.Enabled = 1; peer.Action = 44;
            peer.SendParameter(name, name == "AFS_ENABLE" ? 1 : 44);
            // The limit is below each pause of the check.
            peer.WaitFor(() => peer.CanRequest, 20000, "The corrected " + name + " did not make termination available: ");
            Require(CardText(widget) == Ready && peer.AskedRecords == "2" && peer.ModeCommands == 0,
                "The check did not read only the TERMINATE record again: " + peer.AskedRecords + "; " + CardText(widget));
        }));
        // One setting never comes, so the check makes a long pause. In it, the aircraft refuses, and the message about the
        // correction is lost. The check must not wait for the end of the long pause.
        foreach (string cause in new[] { "AFS_RC", "mode" })
        With("FirstPauseMs", 60000, () => With("ShortPauseMs", 1000, () =>
        {
            using var peer = new Peer(initial => initial.Silent.Add("AFS_GEOFENCE"));
            using var widget = Card(peer);
            Require(peer.CanRequest && CardText(widget).StartsWith("AFS_GEOFENCE not read"), "The fixture had no lost setting: " + CardText(widget));
            if (cause == "mode") { peer.Selectable = false; peer.SendMode(); } else { peer.SendParameter(cause, 0); }
            peer.Pump(100);
            Require(!peer.CanRequest, "The aircraft refused, but termination stayed available: " + CardText(widget));
            peer.Selectable = true;
            WaitReady(peer);
            Require(peer.CanRequest, "The check did not find the correction of " + cause + ": " + peer.Status);
        }));
        // The same, and a different setting changes again and again. This must not start the pause again.
        With("FirstPauseMs", 60000, () => With("ShortPauseMs", 3000, () =>
        {
            using var peer = new Peer(initial => initial.Silent.Add("AFS_GEOFENCE"));
            peer.SendParameter("AFS_RC", 0); peer.Pump(100);
            Require(!peer.CanRequest, "The aircraft refused, but termination stayed available: " + peer.Status);
            var clock = Stopwatch.StartNew();
            long next = 0; float timeout = 4;
            peer.WaitFor(() =>
            {
                if (clock.ElapsedMilliseconds >= next) { next += 1000; timeout = 7 - timeout; peer.SendParameter("AFS_RC_FAIL_TIME", timeout); }
                return peer.CanRequest;
            }, 20000, "A setting that changes held the check of a different one back: ");
        }));
        // The aircraft refuses, and the message about the correction does not arrive. The check asks again, also when armed,
        // and only for what refuses.
        foreach (string cause in new[] { "AFS_RC", "mode" })
        {
            using var peer = new Peer(initial => { if (cause == "mode") { initial.Selectable = false; } else { initial.Others[cause] = 0; } });
            using var widget = Card(peer);
            Require(!peer.CanRequest && CardText(widget) == "Unavailable · " + (cause == "mode" ? "the mode is not selectable" : "AFS_RC is 0"),
                "The card did not give the reason of the aircraft: " + CardText(widget));
            peer.DiscoveryIndices.Clear(); peer.Asked.Clear();
            Pump(peer, 6000, armed: true);
            peer.Selectable = true; peer.Others["AFS_RC"] = 1;
            WaitReady(peer);
            Require(peer.CanRequest && peer.AskedRecords == (cause == "mode" ? "2" : "") && peer.Asked.All(name => name == cause),
                "The check did not ask only for what refused: " + peer.AskedRecords + "; " + string.Join(",", peer.Asked));
            peer.WaitDiscovery(); peer.DiscoveryIndices.Clear(); peer.Asked.Clear();
            Pump(peer, 11000, armed: true);
            Require(peer.CanRequest && peer.DiscoveryIndices.Count == 0 && peer.Asked.Count == 0, "A complete and good check asked again");
        }
        // The firmware uses the descent limit without its sign.
        foreach (bool plane in new[] { false, true })
        {
            using var peer = new Peer(initial => { initial.QuadPlane = plane; initial.Others["WP_SPD_DN"] = initial.Others["Q_WP_SPD_DN"] = -3; });
            using var widget = Card(peer);
            Require(peer.CanRequest && CardText(widget) == Ready, "A negative descent limit refused the termination: " + CardText(widget));
        }
        // The values of Mission Planner can be from before a reboot, or from a different aircraft with this id. Here the
        // aircraft does not answer for two of them. A bad one must not refuse, and a good one must not hide the lost answer.
        using (var peer = new Peer(initial =>
        {
            initial.Listed["AFS_TERM_RATE"] = 5; initial.Listed["AFS_RC"] = 1;
            initial.MissingRate = true; initial.Silent.Add("AFS_RC");
        }))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && CardText(widget) == "AFS_TERM_RATE and 1 more not read · press/release both Shifts to review",
                "A value that the aircraft did not give counted: " + CardText(widget) + "; " + peer.Status);
        }
        using (var peer = new Peer(initial =>
        {
            foreach (string name in CopterSettings) { initial.Listed[name] = initial.Others.TryGetValue(name, out float value) ? value : 0; }
            initial.Listed["AFS_ENABLE"] = 1; initial.Listed["AFS_TERM_ACTION"] = 44; initial.Listed["AFS_TERM_RATE"] = 2.2f;
            initial.Listed["Q_WP_SPD_DN"] = 3; initial.Listed["AHRS_OPTIONS"] = 0;
            initial.Others["AFS_RC"] = 0;
        }))
        using (var widget = Card(peer))
        {
            Require(!peer.CanRequest && CardText(widget) == "Unavailable · AFS_RC is 0",
                "An old setting of Mission Planner made termination available: " + CardText(widget));
            Require(CopterSettings.All(peer.Asked.Contains) && !peer.Asked.Contains("AHRS_OPTIONS"),
                "An old setting of Mission Planner made a plane of a copter, or it was not read: " + string.Join(",", peer.Asked));
        }
        // Half of all requests and half of all answers are lost, the same ones in each run.
        foreach (int seed in new[] { 1, 2 })
        {
            using var peer = new Peer(initial => { initial.ModeCount = 10; initial.Loss = seed; }, waitForDiscovery: false);
            var clock = Stopwatch.StartNew();
            peer.WaitFor(() => peer.CanRequest, 120000, "Termination did not get ready with 50 % loss: ");
            long ready = clock.ElapsedMilliseconds;
            peer.WaitFor(() => Unread(peer) == null, 120000, "The settings did not come with 50 % loss: ");
            Console.WriteLine("50 % loss, seed " + seed + ": available after " + ready + " ms, all settings after " + clock.ElapsedMilliseconds + " ms");
        }
        // A setting that changes in flight can make the aircraft refuse TERMINATE. The card must not say that it is ready.
        foreach (var change in new (string Name, float Value, string Text)[] { ("WP_SPD_DN", 1.5f, "WP_SPD_DN is 1.5, below AFS_TERM_RATE 2.2"),
            ("AFS_RC", 0, "AFS_RC is 0"), ("AFS_GEOFENCE", 0, "AFS_GEOFENCE is 0"), ("AFS_RC_FAIL_TIME", 5, "AFS_RC_FAIL_TIME is 5, above 4.5"),
            ("AFS_TERM_RATE", 1.5f, "AFS_TERM_RATE is 1.5, below 2"), ("AFS_TERM_RATE", 1.9999999f, "AFS_TERM_RATE is 1.99999988, below 2") })
        {
            using var peer = new Peer();
            using var widget = Card(peer);
            Require(peer.CanRequest, "The settings fixture was not ready");
            float before = change.Name == "AFS_TERM_RATE" ? peer.Rate : peer.Others[change.Name];
            peer.SendParameter(change.Name, change.Value); peer.Pump(100);
            Require(!peer.CanRequest && CardText(widget) == "Unavailable · " + change.Text &&
                peer.Status == "The aircraft refuses TERMINATE: " + change.Text + ".",
                "The card did not show a setting that stops the termination: " + CardText(widget) + "; " + peer.Status);
            peer.SendParameter(change.Name, before); peer.Pump(100);
            Require(peer.CanRequest, "The termination did not get ready again after " + change.Name + ": " + CardText(widget));
        }
        // In forward flight a QuadPlane does not test the vertical descent, so NOMAD must not hold the request back.
        using (var peer = new Peer(initial => { initial.QuadPlane = true; initial.Vehicle = MAVLink.MAV_TYPE.VTOL_TILTROTOR; }))
        using (var widget = Card(peer))
        {
            Require(peer.CanRequest && peer.Asked.Contains("Q_WP_SPD_DN") && peer.Asked.Contains("AHRS_OPTIONS") && !peer.Asked.Contains("WP_SPD_DN"),
                "The QuadPlane fixture was not ready: " + peer.Status);
            const string limit = "Refused in vertical flight · Q_WP_SPD_DN is 1.5, below AFS_TERM_RATE 2.2";
            peer.SendParameter("Q_WP_SPD_DN", 1.5f); peer.Pump(100);
            Require(peer.CanRequest && CardText(widget) == limit + ". Both Shifts to review",
                "The card did not show the limit of the vertical response: " + CardText(widget));
            peer.SendHeartbeat(0, false); peer.Pump(100);
            Require(CardText(widget) == "Only while armed · " + limit, "The card of a disarmed QuadPlane hid the limit: " + CardText(widget));
        }
        using (var peer = new Peer(initial => { initial.QuadPlane = true; initial.Others["AHRS_OPTIONS"] = 0; initial.Silent.Add("AFS_RC"); }))
        using (var widget = Card(peer))
        {
            string card = CardText(widget), detail = (string)((System.Windows.FrameworkElement)widget).ToolTip;
            Require(card == "Refused in vertical flight by AHRS_OPTIONS · 1 not read. Both Shifts to review" &&
                detail.Contains("AHRS_OPTIONS is 0, without bit 1") && detail.Contains("AFS_RC not read"),
                "The vertical refusal hid a setting that did not come: " + card + "; " + detail);
        }
        // The aircraft starts again while the check waits for a setting.
        using (var peer = new Peer(initial => initial.HoldRate = true, waitForDiscovery: false))
        {
            peer.SendBootTime(60000);
            Require(peer.Sees(peer.RateSeen), "The reboot fixture did not reach the settings");
            peer.SendBootTime(100); peer.Pump(100);
            Require(!peer.CanRequest, "A mode from before the reboot stayed available");
            peer.ReleaseRate.Set();
            WaitReady(peer); peer.WaitDiscovery();
            Require(peer.CanRequest && Unread(peer) == null, "The check did not complete after a reboot: " + peer.Status);
        }
        Console.WriteLine("PASS a missing setting is a warning with its name, a wrong one refuses until its correction");
    }

    // A link that takes no data holds each write without a limit. The gesture and the review must still be possible.
    private static void BlockedWriteScenario()
    {
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        int confirmations = 0;
        using var peer = new Peer();
        using var widget = Card(peer, (owner, target) => { confirmations++; return DialogResult.Cancel; });
        Task check = null;
        void Blocked(Action test)
        {
            using var held = new ManualResetEventSlim();
            using var release = new ManualResetEventSlim();
            var other = new Thread(() => { lock (peer.Connection.writelock) { held.Set(); release.Wait(); } });
            other.Start();
            try
            {
                Require(held.Wait(5000), "The fixture did not lock the link");
                check = (Task)Widget.GetMethod("CheckSupportAsync", HiddenInstance).Invoke(widget, null);
                test();
            }
            finally { release.Set(); other.Join(); }
        }
        // The check does not end in the time of this part, also on a slow PC.
        With("WriteWaitMs", 60000, () => Blocked(() =>
        {
            peer.SendHeartbeat(0); peer.Pump(200);
            Require(!check.IsCompleted && CardText(widget) == Ready, "A check without a write held the card: " + CardText(widget));
            var sample = Widget.GetMethod("SampleState", HiddenInstance);
            long time = 0;
            foreach (var (left, right) in new[] { (false, false), (true, false), (true, true), (false, false) })
            { sample.Invoke(widget, new object[] { true, left, right, time += 100 }); }
            FinishWidget(peer, (Task)Widget.GetProperty("PendingReview", HiddenInstance).GetValue(widget));
            Require(confirmations == 1 && !check.IsCompleted, "A check without a write blocked the gesture: " + CardText(widget));
        }));
        peer.WaitFor(() => { Application.DoEvents(); return check.IsCompleted; }, 20000, "The check did not end after the link was free: ");
        Blocked(() =>
        {
            var clock = Stopwatch.StartNew();
            peer.WaitFor(() => { Application.DoEvents(); return check.IsCompleted; }, 20000, "A write that does not return held the check: ");
            Console.WriteLine("Blocked link: the check ended after " + clock.ElapsedMilliseconds + " ms");
            Require(peer.CanRequest, "A blocked link took back what the aircraft said: " + peer.Status);
        });
        Require(peer.CheckSupport(), "The check did not go on after the link was free: " + peer.Status);
        Console.WriteLine("PASS a write that does not return holds neither the card nor the gesture");
    }

    // After a change of the route, packets of the old route can come late. That is not a reboot, so it must not end a request.
    private static void LatePacketScenario()
    {
        using var peer = new Peer();
        peer.SendBootTime(60000); peer.Pump(100);
        var captured = peer.Capture();
        foreach (uint time in new uint[] { 57500, 60500, 58000 })
        {
            peer.SendBootTime(time); peer.Pump(100);
            Require(peer.CanRequest, "A packet that came late was a reboot: " + time + "; " + peer.Status);
        }
        Require(peer.Request(captured) == Seen && peer.ModeCommands == 1, "A packet that came late ended the confirmation: " + peer.Status);
        peer.SendBootTime(57000); peer.Pump(100);
        Require(!peer.CanRequest && !peer.Status.Contains("observed"), "A reboot in small steps was not found: " + peer.Status);
        Console.WriteLine("PASS a packet that comes late is no reboot");
    }

    private static object Session(Peer peer, string name) => Activator.CreateInstance(
        typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner." + name, true), HiddenInstance, null,
        new object[] { peer.Config }, null);
    private static bool Responding(object session) =>
        (bool)session.GetType().BaseType.GetProperty("Responding", HiddenInstance).GetValue(session);

    // Mission Planner gives the same id to each subscriber of one message, and it removes the oldest one. So the end of a
    // page stopped the heartbeats of the termination until the next connection.
    private static bool Heard(Peer peer) => (bool)Controller.GetProperty("Heard", HiddenInstance).GetValue(peer.ControllerInstance);
    private static void PageCloseScenario()
    {
        foreach (string page in new[] { "FenceParameters", "ControlMappingSession" })
        {
            using var peer = new Peer();
            Require(peer.CanRequest, "The fixture for a closed page was not ready: " + peer.Status);
            ((IDisposable)Session(peer, page)).Dispose();
            Pump(peer, 4000, armed: true);
            Require(peer.CanRequest && Heard(peer), "The end of " + page + " stopped the heartbeats of the termination: " + peer.Status);
        }
        Console.WriteLine("PASS a page that closes does not stop the termination");
    }

    // Mission Planner ends subscriptions of its own: after each parameter write and each parameter download.
    private static void HostSubscriptionScenario()
    {
        foreach (var message in new[] { MAVLink.MAVLINK_MSG_ID.HEARTBEAT, MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES,
            MAVLink.MAVLINK_MSG_ID.PARAM_VALUE, MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME })
        {
            using var peer = new Peer();
            peer.SendBootTime(60000); peer.Pump(100);
            peer.Connection.UnSubscribeToPacketType(peer.Connection.SubscribeToPacketType(message, packet => true, 201, 42));
            if (message == MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { Pump(peer, 4000, armed: true); }
            Require(peer.CanRequest && Heard(peer), "Mission Planner stopped the heartbeats of the termination: " + peer.Status);
            Require(peer.CheckSupport(), "Mission Planner stopped the mode list of the termination: " + peer.Status);
            peer.SendParameter("AFS_RC", 0); peer.Pump(100);
            Require(!peer.CanRequest, "Mission Planner stopped the settings of the termination");
            peer.SendParameter("AFS_RC", 1); peer.Pump(100);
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

    private static Delegate Received() => (Delegate)typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.LinkPackets", true)
        .GetField("Received", HiddenStatic).GetValue(null);

    // A reader that stays holds its aircraft and its controller for ever, and it gets each packet.
    private static void ReaderCountScenario()
    {
        Func<int> readers = () => Received()?.GetInvocationList().Length ?? 0;
        int first = readers();
        using var peer = new Peer();
        Require(readers() == first + 1, "One controller has " + (readers() - first) + " readers");
        ((IDisposable)Session(peer, "FenceParameters")).Dispose();
        Require(readers() == first + 1, "A closed page left its reader");
        // The timer of the plugin and a check can bind at the same time.
        for (int round = 0; round < 40; round++)
        {
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config });
            using var start = new Barrier(4);
            var bindings = new Thread[4];
            for (int item = 0; item < bindings.Length; item++)
            {
                bindings[item] = new Thread(() => { start.SignalAndWait(); peer.UpdateBinding(); });
                bindings[item].Start();
            }
            foreach (var binding in bindings) { Require(binding.Join(5000), "A binding did not end"); }
            Require(readers() == first + 1, "A new binding left " + (readers() - first) + " readers in round " + round);
        }
        peer.DisposeController();
        Require(readers() == first, "A disposed controller left its reader");
        Console.WriteLine("PASS each binding, page and controller removes its reader");
    }

    // The readers get the packets of each link. An aircraft with the same ids on a different link is not this aircraft.
    private static void OtherLinkScenario()
    {
        using var peer = new Peer();
        object page = Session(peer, "FenceParameters");
        var other = new MAVLinkInterface();
        Action<MAVLinkInterface> heartbeat = link => ((Action<MAVLinkInterface, MAVLink.MAVLinkMessage>)Received())(link,
            new MAVLink.MAVLinkMessage(new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT,
                new MAVLink.mavlink_heartbeat_t { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, base_mode = 129 },
                false, 201, 42), DateTime.UtcNow));
        peer.Pump(4000);
        Require(!Heard(peer) && !Responding(page), "The fixture for a second link still had a heartbeat");
        heartbeat(peer.Connection);
        Require(Heard(peer) && Responding(page), "The heartbeat of this link did not count: " + peer.Status);
        for (int elapsed = 0; elapsed < 4000; elapsed += 50) { heartbeat(other); peer.Pump(50); }
        Require(!Heard(peer) && !Responding(page), "A heartbeat of a different link counted for this aircraft");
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

    // The aircraft adds to it on its own thread while the test reads it.
    private sealed class Record<T> : IEnumerable<T>
    {
        private readonly List<T> _items = new List<T>();
        internal int Count { get { lock (_items) { return _items.Count; } } }
        internal void Add(T item) { lock (_items) { _items.Add(item); } }
        internal void Clear() { lock (_items) { _items.Clear(); } }
        public IEnumerator<T> GetEnumerator() { lock (_items) { return ((IEnumerable<T>)_items.ToArray()).GetEnumerator(); } }
        System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
    }

    // The link of Mission Planner to the synthetic aircraft. It checks each write. A termination frame can stall or fail.
    private sealed class PeerSerial : TcpSerial, ICommsSerial
    {
        internal Peer Peer;
        // The time when the link took the first termination frame.
        internal long FirstTermination;
        internal volatile int Faults;
        internal readonly ManualResetEventSlim Flows = new ManualResetEventSlim(true), Stalled = new ManualResetEventSlim();
        // Reset: the driver does not tell how many bytes wait.
        internal readonly ManualResetEventSlim Answers = new ManualResetEventSlim(true);
        int ICommsSerial.BytesToRead { get { Answers.Wait(); return BytesToRead; } }
        void ICommsSerial.Write(byte[] data, int offset, int length)
        {
            Peer?.CheckWriter();
            // COMMAND_LONG with DO_SET_MODE.
            int header = data[offset] == 0xFD ? 10 : 6, id = data[offset + (header == 10 ? 7 : 5)];
            bool termination = id == 76 && (data[offset + header + 28] | data[offset + header + 29] << 8) == 176;
            if (termination && Faults > 0) { Faults--; throw new IOException("Synthetic fault of the link"); }
            if (termination && !Flows.IsSet) { Stalled.Set(); Flows.Wait(); }
            Write(data, offset, length);
            if (termination && FirstTermination == 0) { FirstTermination = Stopwatch.GetTimestamp(); }
        }
    }

    private sealed class Peer : IDisposable
    {
        internal readonly NOMADConfig Config = new NOMADConfig { AircraftName = "Synthetic loopback" };
        internal readonly MAVLinkInterface Connection = new MAVLinkInterface();
        private readonly TcpListener _listener = new TcpListener(IPAddress.Loopback, 0);
        private TcpClient _server;
        private Thread _worker;
        private readonly Thread _reader;
        private readonly object _sendGate = new object(), _readGate = new object();
        // Since when the reader writes its heartbeat. Zero: it does not write.
        private long _readerWrites;
        private volatile bool _ended;
        // Reset: the reader waits for a write to a different link that stalls. The lock of this link is free.
        internal readonly ManualResetEventSlim OtherLink = new ManualResetEventSlim(true);
        // False: the reader writes no heartbeat, so it reads also while a write holds the link.
        internal volatile bool ReaderWrites = true;
        private readonly MAVLink.MavlinkParse _encoder = new MAVLink.MavlinkParse();
        private PeerSerial _serial = new PeerSerial { autoReconnect = false };
        private volatile bool _stopping;
        private long _sent, _received;
        private Exception _failure;
        private object _controller;
        internal bool Announce = true, Selectable = true, AfterAck, Accept = true, DiscoveryAccepted = true;
        internal bool MissingRate, HoldModeAck, HoldRate;
        internal bool MissingMode, ConflictingMode, WrongIndex, ChangedCount, ZeroCount, HoldDiscovery, InvalidFirstMode;
        internal bool TrailingNameBytes, Armed = true;
        internal bool SameTerminationMode, FirstNonselectable;
        internal bool StartBusy, SendBoundHeartbeat = true, AlwaysReads;
        internal byte ModeCount = 3;
        internal int DiscoveryDelayMilliseconds;
        internal volatile int LoseRecords;
        internal int LostRecord = 2;
        // Settings that never get an answer, and settings that lose their first answer.
        internal readonly HashSet<string> Silent = new HashSet<string>(), LoseOnce = new HashSet<string>();
        // The list of Mission Planner before the controller starts.
        internal readonly Dictionary<string, float> Listed = new Dictionary<string, float>();
        // Loses half of the requests and half of the answers. This is the seed, or null for no loss. Each different packet has its
        // own sequence of losses. One sequence for all gave other losses in each run, because the order depends on the time.
        internal int? Loss;
        private readonly Dictionary<uint, Random> _losses = new Dictionary<uint, Random>();
        private bool Lost(uint id, object payload)
        {
            if (Loss == null) { return false; }
            uint key = 2166136261;
            foreach (byte part in BitConverter.GetBytes(Loss.Value).Concat(BitConverter.GetBytes(id))
                .Concat(MavlinkUtil.StructureToByteArray(payload)))
            { key = unchecked((key ^ part) * 16777619); }
            lock (_losses)
            {
                if (!_losses.TryGetValue(key, out var losses)) { _losses[key] = losses = new Random((int)(key & int.MaxValue)); }
                return losses.Next(2) == 0;
            }
        }
        // Only a QuadPlane has the Q_ limit, and it does not have the limit of a copter.
        internal bool QuadPlane;
        // The station that the ACK of a mode request names. Zero: none.
        internal byte AckTarget;
        internal byte InvalidIndex;
        internal uint ModeProperties;
        internal readonly Record<int> DiscoveryIndices = new Record<int>();
        internal readonly Record<string> Asked = new Record<string>();
        internal string AskedRecords => string.Join(",", DiscoveryIndices.Distinct().OrderBy(index => index));
        internal float Enabled = 1, Action = 44;
        internal readonly Dictionary<string, float> Others = new Dictionary<string, float> { ["AFS_RC"] = 1, ["AFS_GEOFENCE"] = 1,
            ["AFS_RC_FAIL_TIME"] = 4, ["WP_SPD_DN"] = 3, ["Q_WP_SPD_DN"] = 3, ["AHRS_OPTIONS"] = 2 };
        internal MAVLink.MAV_TYPE Vehicle = MAVLink.MAV_TYPE.QUADROTOR;
        internal readonly ManualResetEventSlim ModeSeen = new ManualResetEventSlim();
        // The times of the mode commands that arrived, and how many the link loses before the aircraft gets one.
        internal readonly Record<long> ModeTimes = new Record<long>();
        internal volatile int LoseModes;
        // The aircraft enters TERMINATE with the next mode command that it gets.
        internal volatile bool Enters = true;
        // The mode in each heartbeat.
        internal volatile uint Flying;
        internal readonly ManualResetEventSlim ReleaseModeAck = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim RateSeen = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim ReleaseRate = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim DiscoverySeen = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim ReleaseDiscovery = new ManualResetEventSlim();
        // The aircraft gets the payload commands and answers them.
        internal volatile bool AnswerServo;
        // A payload command came before the first termination.
        internal volatile bool ServoFirst;
        private readonly ushort[] _servos = new ushort[17];
        private readonly Stopwatch _boot = Stopwatch.StartNew();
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
            Connection.OnPacketReceived += (sender, packet) => Interlocked.Increment(ref _received);
            _serial.Peer = this;
            Connection.sysidcurrent = System;
            // Avoid MP's unrelated camera/gimbal auto-discovery for component 1 in this focused synthetic peer.
            Connection.compidcurrent = 42;
            _server.ReceiveTimeout = 100;
            _worker = new Thread(Respond) { IsBackground = true };
            _worker.Start();
            _reader = new Thread(ReadLink) { IsBackground = true };
            _reader.Start();
            SendState(); Pump(100);
            Output.GetField("CurrentConnection", HiddenStatic).SetValue(null, new Func<MAVLinkInterface>(() => Connection));
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { Config });
            Connection.giveComport = StartBusy;
            foreach (var item in Listed)
            { Connection.MAV.param.Add(new MAVLink.MAVLinkParam(item.Key, item.Value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
            _controller = Activator.CreateInstance(Controller, HiddenInstance, null, new object[] { Config }, null);
            if (SendBoundHeartbeat) { SendState(); }
            Pump(100);
            if (waitForDiscovery) { WaitDiscovery(); }
        }

        internal object ControllerInstance => _controller;
        // The controller and the profile of a different fixture use this link.
        internal void Use(Peer owner)
        {
            DisposeController();
            _controller = owner._controller;
            Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { owner.Config });
            UpdateBinding(); SendHeartbeat(0);
            WaitFor(() => CanRequest, 30000, "The new link did not get ready: ");
        }
        internal void ReleaseController() => _controller = null;
        internal PeerSerial Serial => _serial;
        internal void ReplaceStream()
        {
            _stopping = true;
            _server.Close();
            Require(_worker.Join(2000), "Old stream peer did not stop");
            var replacement = new PeerSerial { autoReconnect = false,
                client = new TcpClient("127.0.0.1", ((IPEndPoint)_listener.LocalEndpoint).Port) };
            _server = _listener.AcceptTcpClient();
            _server.ReceiveTimeout = 100;
            replacement.Peer = this;
            lock (_readGate)
            {
                Connection.BaseStream = replacement;
                // The packets that the old stream still had do not come.
                Interlocked.Exchange(ref _received, Interlocked.Read(ref _sent));
                _serial = replacement;
            }
            _stopping = false;
            _worker = new Thread(Respond) { IsBackground = true };
            _worker.Start();
        }
        internal void UpdateBinding() => Controller.GetMethod("UpdateBinding", HiddenInstance).Invoke(_controller, null);
        // Until the check is complete or makes a pause.
        internal void WaitDiscovery()
        {
            var checking = Controller.GetProperty("Checking", HiddenInstance);
            WaitFor(() => !(bool)checking.GetValue(_controller), 40000, "The check did not end: ");
        }
        // The aircraft sends a heartbeat each 500 ms while the test waits.
        internal void WaitFor(Func<bool> condition, int milliseconds, string diagnostic)
        {
            var clock = Stopwatch.StartNew();
            for (long next = 0; !condition();)
            {
                Require(clock.ElapsedMilliseconds < milliseconds, diagnostic + Status);
                if (clock.ElapsedMilliseconds >= next) { SendState(); next = clock.ElapsedMilliseconds + 500; }
                Pump(10);
            }
        }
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
            // The operator reads the review. In this time NOMAD finds out if data waits unread.
            Pump(200);
            return args;
        }
        internal string Request(object[] capture = null)
        {
            string outcome = Finish(BeginRequest(capture ?? Capture()));
            Require(outcome.StartsWith("No second request") || !FirstFrameWaits, "A request ended, but payload writes still wait for it: " + outcome);
            return outcome;
        }
        internal Task<string> BeginRequest(object[] capture) =>
            (Task<string>)Controller.GetMethod("RequestAsync", HiddenInstance).Invoke(_controller, capture);
        internal T Complete<T>(Task<T> task) => Finish(task);

        private T Finish<T>(Task<T> task)
        {
            var deadline = Stopwatch.StartNew();
            for (long next = 500; !task.IsCompleted && deadline.ElapsedMilliseconds < 40000;)
            {
                if (deadline.ElapsedMilliseconds >= next) { SendState(); next += 500; }
                Pump(10);
            }
            Require(task.IsCompleted, "Native helper fixture deadline exceeded");
            return task.GetAwaiter().GetResult();
        }

        // The check gets its answers from the packets that Mission Planner reads.
        internal bool Sees(ManualResetEventSlim seen)
        {
            var clock = Stopwatch.StartNew();
            while (!seen.IsSet && clock.ElapsedMilliseconds < 5000) { Pump(10); }
            return seen.IsSet;
        }

        // As in Mission Planner, one thread reads the packets and also writes the heartbeat of the station each second. So it
        // reads nothing while a different write holds the link.
        private void ReadLink()
        {
            var clock = Stopwatch.StartNew();
            for (long next = 0; !_ended;)
            {
                bool read = false;
                try
                {
                    if (clock.ElapsedMilliseconds >= next && ReaderWrites || !OtherLink.IsSet)
                    {
                        next = clock.ElapsedMilliseconds + 1000;
                        Interlocked.Exchange(ref _readerWrites, Stopwatch.GetTimestamp());
                        OtherLink.Wait();
                        Connection.sendPacket(new MAVLink.mavlink_heartbeat_t { type = (byte)MAVLink.MAV_TYPE.GCS,
                            autopilot = (byte)MAVLink.MAV_AUTOPILOT.INVALID, mavlink_version = 3 }, System, 42);
                    }
                    Interlocked.Exchange(ref _readerWrites, 0);
                    lock (_readGate)
                    {
                        read = (AlwaysReads || !Connection.giveComport) && _serial.BytesToRead > 0;
                        if (read) { Connection.readPacket(); }
                    }
                }
                // The test closed or replaced the link.
                catch (Exception) { Interlocked.Exchange(ref _readerWrites, 0); }
                if (!read) { Thread.Sleep(1); }
            }
        }

        internal bool ReaderBlocked
        {
            get
            {
                long since = Interlocked.Read(ref _readerWrites);
                return since != 0 && Stopwatch.GetTimestamp() - since > Stopwatch.Frequency / 10;
            }
        }

        // Runs for this time, and until Mission Planner has each packet that the aircraft sent before the call. On a slow PC,
        // this can take longer than the time, and the test then looked at the state from before a change.
        internal void Pump(int milliseconds)
        {
            var clock = Stopwatch.StartNew(); long sent = Interlocked.Read(ref _sent);
            bool Waiting() => !Connection.giveComport && !ReaderBlocked && Interlocked.Read(ref _received) < sent &&
                clock.ElapsedMilliseconds < milliseconds + 5000;
            while (clock.ElapsedMilliseconds < milliseconds || Waiting())
            {
                Thread.Sleep(1);
                if (_failure != null) { throw new InvalidOperationException("Loopback peer failed", _failure); }
                Require(WriteFault == null, WriteFault);
            }
            // Mission Planner and NOMAD possibly still work on the last packet.
            if (Monitor.TryEnter(_readGate, 1000)) { Monitor.Exit(_readGate); }
        }

        private void Respond()
        {
            var parser = new MAVLink.MavlinkParse();
            while (!_stopping)
            {
                try
                {
                    var packet = parser.ReadPacket(_server.GetStream());
                    if (packet == null || Lost(packet.msgid, packet.data)) { continue; }
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_REQUEST_READ)
                    {
                        Interlocked.Increment(ref ParameterReads);
                        var request = packet.ToStructure<MAVLink.mavlink_param_request_read_t>();
                        string name = Encoding.ASCII.GetString(request.param_id).TrimEnd('\0');
                        Asked.Add(name);
                        if ((name == "AFS_TERM_RATE" && MissingRate) || name == (QuadPlane ? "WP_SPD_DN" : "Q_WP_SPD_DN") ||
                            Silent.Contains(name) || LoseOnce.Remove(name)) { continue; }
                        if (name == "AFS_TERM_RATE" && HoldRate)
                        { RateSeen.Set(); Require(ReleaseRate.Wait(5000), "Held native parameter deadline"); }
                        Send(MAVLink.MAVLINK_MSG_ID.PARAM_VALUE, new MAVLink.mavlink_param_value_t
                        {
                            param_id = Encoding.ASCII.GetBytes(name.PadRight(16, '\0')),
                            param_value = name == "AFS_ENABLE" ? Enabled : name == "AFS_TERM_ACTION" ? Action :
                                name == "AFS_TERM_RATE" ? Rate : Others.TryGetValue(name, out float value) ? value : 0,
                            param_count = 3, param_index = 0, param_type = 9,
                        });
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.TIMESYNC && AnswerServo)
                    {
                        Send(MAVLink.MAVLINK_MSG_ID.TIMESYNC, new MAVLink.mavlink_timesync_t
                        { tc1 = _boot.ElapsedMilliseconds * 1000000 + 1, ts1 = packet.ToStructure<MAVLink.mavlink_timesync_t>().ts1 });
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG)
                    {
                        var command = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                        if (command.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && AnswerServo &&
                            command.param1 == (float)MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW)
                        {
                            Send(MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW, new MAVLink.mavlink_servo_output_raw_t
                            { time_usec = (uint)(_boot.ElapsedMilliseconds * 1000), servo9_raw = _servos[9], servo10_raw = _servos[10] });
                        }
                        if (command.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && AnswerServo &&
                            command.param1 == (float)MAVLink.MAVLINK_MSG_ID.SYS_STATUS)
                        {
                            Send(MAVLink.MAVLINK_MSG_ID.SYS_STATUS, new MAVLink.mavlink_sys_status_t
                            { onboard_control_sensors_enabled = (uint)MAVLink.MAV_SYS_STATUS_SENSOR.MOTOR_OUTPUTS });
                        }
                        bool discovery = command.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && command.param1 == 435;
                        bool setMode = command.command == (ushort)MAVLink.MAV_CMD.DO_SET_MODE;
                        if (command.command == (ushort)MAVLink.MAV_CMD.DO_SET_SERVO)
                        {
                            if (ModeCommands == 0) { ServoFirst = true; }
                            ServoSeen.Set();
                            // The answers are lost, not the aircraft.
                            SendState();
                            if (AnswerServo)
                            {
                                _servos[(int)command.param1] = (ushort)command.param2;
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
                        if (discovery && DiscoveryAccepted && Announce && !AfterAck && !lost) { SendModeRecord((byte)command.param2); }
                        if (command.command == (ushort)MAVLink.MAV_CMD.DO_SET_MODE)
                        {
                            ModeCommands++;
                            ModeTimes.Add(Stopwatch.GetTimestamp());
                            LastCommandMode = command.param2;
                            LastCommandFlags = command.param1;
                            ModeSeen.Set();
                            if (HoldModeAck) { Require(ReleaseModeAck.Wait(5000), "Held ACK deadline"); }
                            if (LoseModes > 0) { LoseModes--; continue; }
                            if (Accept && Enters) { lock (_sendGate) { Flying = Mode; } }
                        }
                        if (command.command == 185) { FlightTerminationCommands++; }
                        Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
                        { command = command.command, result = (byte)((discovery ? DiscoveryAccepted : Accept) ? 0 : 2),
                            target_system = discovery ? AckTarget : (byte)0 });
                        if (discovery && DiscoveryAccepted && Announce && AfterAck && !lost) { SendModeRecord((byte)command.param2); }
                        SendState();
                    }
                }
                catch (IOException) { }
                catch (ObjectDisposedException) { }
                catch (SocketException) { }
                catch (Exception error) { _failure = error; return; }
            }
        }

        internal void SendMode(byte index = 2) => SendModeRecord(index);
        internal void SendModeRefusal(byte station) => Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
            { command = (ushort)MAVLink.MAV_CMD.DO_SET_MODE, result = 2, target_system = station });
        internal void SendBootTime(uint milliseconds) => Send(MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME,
            new MAVLink.mavlink_system_time_t { time_boot_ms = milliseconds });

        internal void SendModeRecord(byte requestedIndex)
        {
            if (DiscoveryDelayMilliseconds > 0)
            { Thread.Sleep(DiscoveryDelayMilliseconds); SendState(); }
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
                // Copter gives a mode that is not selectable while the termination is not configured. Plane does not.
                properties = ModeProperties | (terminate && (!Selectable || (FirstNonselectable && index == 2) ||
                    (!QuadPlane && (Enabled == 0 || Action != 44))) ?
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
                new object[] { target, Connection.MAV, packet, false });
        }

        // The state of now. The lock keeps an accepted TERMINATE from a change back to the mode before it.
        internal void SendState() { lock (_sendGate) { SendHeartbeat(Flying, Armed); } }

        internal void SendHeartbeat(uint mode, bool armed = true, byte system = 0)
        {
            if (system == 0 || system == System) { Armed = armed; Flying = mode; }
            Send(MAVLink.MAVLINK_MSG_ID.HEARTBEAT,
            new MAVLink.mavlink_heartbeat_t { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA,
                type = (byte)Vehicle, base_mode = (byte)(armed ? 129 : 1), custom_mode = mode,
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
            if (id != MAVLink.MAVLINK_MSG_ID.HEARTBEAT && Lost((uint)id, payload)) { return; }
            lock (_sendGate)
            {
                byte[] bytes = _encoder.GenerateMAVLinkPacket20(id, payload, false, system == 0 ? System : system, 42, -1);
                _server.GetStream().Write(bytes, 0, bytes.Length);
                Interlocked.Increment(ref _sent);
            }
        }

        // A write can wait for a stalled link, so a thread that writes must not hold a NOMAD lock.
        internal volatile string WriteFault;
        internal void CheckWriter()
        {
            string held = Monitor.IsEntered(Output.GetField("Gate", HiddenStatic).GetValue(null)) ? "OutputController.Gate" :
                _controller != null && Monitor.IsEntered(Controller.GetField("_gate", HiddenInstance).GetValue(_controller)) ?
                "the lock of TerminationController" : null;
            if (held != null) { WriteFault = "NOMAD wrote to the link under " + held + ": " + new StackTrace(); }
        }

        internal void DisposeController()
        {
            (_controller as IDisposable)?.Dispose();
            _controller = null;
        }

        public void Dispose()
        {
            DisposeController();
            _stopping = _ended = true;
            OtherLink.Set(); _serial.Answers.Set(); _serial.Flows.Set();
            ReleaseModeAck.Set(); ReleaseRate.Set(); ReleaseDiscovery.Set();
            _server.Close();
            Connection.Close();
            Require(_worker.Join(2000) && _reader.Join(5000), "Loopback peer did not stop");
            _listener.Stop();
            ModeSeen.Dispose(); ReleaseModeAck.Dispose(); RateSeen.Dispose(); ReleaseRate.Dispose();
            DiscoverySeen.Dispose(); ReleaseDiscovery.Dispose();
        }
    }
}
