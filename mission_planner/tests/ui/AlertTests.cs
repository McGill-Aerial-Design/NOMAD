// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Diagnostics;
using System.Linq;
using System.Runtime.Remoting.Messaging;
using System.Runtime.Remoting.Proxies;
using System.Threading;
using System.Windows.Forms;
using MissionPlanner.Comms;
using NOMAD.MissionPlanner;
using MessageId = MAVLink.MAVLINK_MSG_ID;

// The table in docs/operations.md is the rule for these cases. The fixture sends real messages through the packet event of
// Mission Planner, so Mission Planner stores the values itself.
internal static partial class PluginUiTests
{
    // A port without data. It accepts each call.
    private sealed class FakePort : RealProxy
    {
        internal bool Open = true;
        internal FakePort() : base(typeof(ICommsSerial)) { }

        public override IMessage Invoke(IMessage message)
        {
            var call = (IMethodCallMessage)message;
            var type = ((System.Reflection.MethodInfo)call.MethodBase).ReturnType;
            object result = call.MethodName == "get_IsOpen" ? Open :
                type.IsValueType && type != typeof(void) ? Activator.CreateInstance(type) : null;
            return new ReturnMessage(result, null, 0, call.LogicalCallContext, call);
        }
    }

    private sealed class Aircraft
    {
        private static readonly MAVLink.MavlinkParse Parse = new MAVLink.MavlinkParse();
        internal readonly FakePort Port = new FakePort();
        internal readonly global::MissionPlanner.MAVLinkInterface Link;
        private readonly byte _system, _component;
        internal bool Armed;

        internal Aircraft(byte system = 1, byte component = 1)
        {
            _system = system; _component = component;
            Link = new global::MissionPlanner.MAVLinkInterface { sysidcurrent = system, compidcurrent = component,
                BaseStream = (ICommsSerial)Port.GetTransparentProxy() };
        }

        internal void Send(MessageId id, object message)
        {
            var packet = new MAVLink.MAVLinkMessage(Parse.GenerateMAVLinkPacket20(id, message, false, _system, _component));
            var mav = Link.MAVlist[_system, _component];
            mav.addPacket(packet);
            ((EventHandler<MAVLink.MAVLinkMessage>)HiddenField(Link, "_OnPacketReceived"))?.Invoke(Link, packet);
            mav.lastvalidpacket = DateTime.UtcNow;
        }

        internal void Heartbeat() => Send(MessageId.HEARTBEAT, new MAVLink.mavlink_heartbeat_t { type = (byte)MAVLink.MAV_TYPE.QUADROTOR,
            autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, base_mode = (byte)(Armed ? 128 : 0), mavlink_version = 3 });
        internal void Ekf(int flags) => Send(MessageId.EKF_STATUS_REPORT, new MAVLink.mavlink_ekf_status_report_t { flags = (ushort)flags });
        internal void Gps(int fix, int satellites = 12) => Send(MessageId.GPS_RAW_INT, new MAVLink.mavlink_gps_raw_int_t
            { fix_type = (byte)fix, satellites_visible = (byte)satellites, eph = 100 });
        internal void Battery(double volts, int number = 1)
        {
            var cells = Enumerable.Repeat(ushort.MaxValue, 10).ToArray();
            cells[0] = (ushort)(volts * 1000);
            Send(MessageId.BATTERY_STATUS, new MAVLink.mavlink_battery_status_t { id = (byte)(number - 1), voltages = cells,
                voltages_ext = new ushort[4], current_consumed = -1 });
        }
    }

    // The selected aircraft of Mission Planner, and the check that the timer of the service runs each second.
    private sealed class Monitor : IDisposable
    {
        private readonly NotificationService _service;
        private readonly global::MissionPlanner.MAVLinkInterface _previous = global::MissionPlanner.MainV2.comPort;
        private readonly bool _sound = AudioAlerts.Enabled, _speech = AudioAlerts.SpeechEnabled;
        private readonly object _worker = Audio("_speechWorker").GetValue(null);
        private readonly ICollection _queue = (ICollection)Audio("_speechQueue").GetValue(null);

        private static System.Reflection.FieldInfo Audio(string name) => typeof(AudioAlerts).GetField(name, HiddenStatic);

        // The voice and the beep stay silent: the speech worker never starts, and the last beep is in the future.
        internal Monitor(NotificationService service, Aircraft aircraft)
        {
            _service = service;
            Audio("_speechWorker").SetValue(null, new Thread(() => { }));
            foreach (AlertKind kind in Enum.GetValues(typeof(AlertKind)))
            { ((IDictionary)Audio("_lastPlayed").GetValue(null))[kind] = Stopwatch.GetTimestamp() + 3600 * Stopwatch.Frequency; }
            AudioAlerts.Enabled = AudioAlerts.SpeechEnabled = true;
            Select(aircraft);
        }

        internal void Select(Aircraft aircraft)
        {
            global::MissionPlanner.MainV2.comPort = aircraft.Link;
            Tick();
        }

        internal void Tick() => CallHidden(_service, "MonitorTimer_Elapsed", null, null);

        // Each message, and then one check.
        internal void After(params Action[] messages) { foreach (var send in messages) { send(); } Tick(); }

        // In place of a wait. The cooldowns, the voice limits and the last packet get older.
        internal void Wait(int seconds)
        {
            long ticks = seconds * Stopwatch.Frequency;
            foreach (string name in new[] { "_lastNotificationTime", "_lastBatterySpeechTicks" })
            {
                var times = (IDictionary)HiddenField(_service, name);
                foreach (object key in times.Keys.Cast<object>().ToArray()) { times[key] = (long)times[key] - ticks; }
            }
            SetHidden(_service, "_observedTicks", (long)HiddenField(_service, "_observedTicks") - ticks);
            object messages = HiddenField(_service, "_messages");
            if (messages != null) { SetHidden(messages, "_lastTicks", (long)HiddenField(messages, "_lastTicks") - ticks); }
        }

        internal void Lose() { Wait(40); Tick(); }

        // The phrases for the voice since the last call.
        internal string Phrases()
        {
            string phrases = string.Join(" | ", _queue.Cast<object>().Select(item => item.GetType().GetField("Text").GetValue(item)));
            _queue.GetType().GetMethod("Clear").Invoke(_queue, null);
            return phrases;
        }

        public void Dispose()
        {
            AudioAlerts.Enabled = _sound; AudioAlerts.SpeechEnabled = _speech;
            Phrases();
            ((IDictionary)Audio("_lastPlayed").GetValue(null)).Clear();
            Audio("_speechWorker").SetValue(null, _worker);
            global::MissionPlanner.MainV2.comPort = _previous;
        }
    }

    // The rows of a category from the oldest to the newest.
    private static string AlertRows(NotificationService service, NotificationCategory category) => string.Join(" | ",
        service.Notifications.Reverse().Where(item => item.Category == category).Select(item => item.Severity + " " + item.Title));

    private static void SetBattery(Aircraft aircraft, int number = 1)
    {
        string prefix = number == 1 ? "BATT_" : "BATT2_";
        foreach (var (name, value) in new[] { ("MONITOR", 4.0), ("LOW_VOLT", 21.6), ("CRT_VOLT", 21.0) })
        { aircraft.Link.MAV.param.Add(new MAVLink.MAVLinkParam(prefix + name, value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
    }

    private const string EkfChanged = "EKF Position Validity Changed", EkfLost = "Critical EKF Position Unavailable";

    private static void FirstEkfReport(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.EKF);
        monitor.After(aircraft.Heartbeat); // Mission Planner has the flags 0 before the first report.
        monitor.After(() => aircraft.Ekf(0x18));
        Check(Rows() == "", "A connection to an aircraft with a position gave an alert: " + Rows());
        monitor.After(() => aircraft.Ekf(0x10));
        Check(Rows() == "Warning " + EkfChanged, "A part of the position that is lost gave no warning: " + Rows());
        monitor.After(() => aircraft.Ekf(0x18));
        Check(Rows() == "Info " + EkfChanged, "A position that is back gave a warning: " + Rows());
    }

    private static void EkfPositionLosses(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.EKF);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0x18));
        monitor.After(() => aircraft.Ekf(0)); monitor.After(() => aircraft.Ekf(0));
        Check(Rows() == EkfLost, "A lost position must give one alert: " + Rows());
        monitor.After(() => aircraft.Ekf(0x18)); monitor.After(() => aircraft.Ekf(0));
        Check(Rows() == "Info " + EkfChanged + " | " + EkfLost, "The second loss of the position is not the newest row: " + Rows());
    }

    // An EKF that changes each second tells each change, and does not push the other alerts out of the list.
    private static void FlappingEkf(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0x18));
        service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, "Fixture", "Oldest alert");
        int told = 0;
        service.NotificationAdded += (sender, args) => told += args.Notification.Category == NotificationCategory.EKF ? 1 : 0;
        for (int i = 0; i < 60; i++) { monitor.After(() => aircraft.Ekf(0)); monitor.After(() => aircraft.Ekf(0x18)); }
        Check(told == 120, "120 changes gave " + told + " notices.");
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost + " | Info " + EkfChanged && service.Notifications.Count == 3,
            "120 changes in the cooldown gave " + service.Notifications.Count + " rows.");
    }

    private static void EkfLostAtStart(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0)); monitor.After(() => aircraft.Ekf(0));
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost,
            "A connection to an armed aircraft without a position gave: " + AlertRows(service, NotificationCategory.EKF));
        service.ClearAll();
        var ground = new Aircraft();
        monitor.Select(ground);
        monitor.After(ground.Heartbeat, () => ground.Ekf(0));
        Check(service.Notifications.Count == 0, "A disarmed aircraft that starts gave an EKF alert.");
    }

    private const string FixWorse = "Warning GPS Fix Degraded", FixBetter = "Info GPS Fix Improved";

    private static void GpsFixLosses(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat);
        foreach (int fix in new[] { 3, 1, 3, 1, 1 }) { monitor.After(() => aircraft.Gps(fix)); }
        string rows = AlertRows(service, NotificationCategory.GPS);
        Check(rows == FixBetter + " | " + FixWorse && service.Notifications[0].Message == "GPS changed from 3D Fix to No Fix",
            "The second loss of the fix is not the newest row: " + rows);
    }

    private static void SmallFixChanges(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.GPS);
        void Fix(int fix) => monitor.After(aircraft.Heartbeat, () => aircraft.Gps(fix));
        Fix(6);
        int told = 0;
        service.NotificationAdded += (sender, args) => told++;
        for (int i = 0; i < 5; i++) { Fix(5); Fix(6); }
        Fix(5); Fix(5);
        Check(told == 2 && Rows() == FixWorse + " | " + FixBetter, "An RTK fix that changes each second repeats its alerts: " + told);
        monitor.Wait(31); Fix(5);
        Check(Rows() == FixWorse + " | " + FixBetter + " | " + FixWorse, "A change that the cooldown dropped was never told: " + Rows());
    }

    private static void SilentAircraft(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        int batteries = 0;
        service.NotificationAdded += (sender, args) => batteries += args.Notification.Category == NotificationCategory.Battery ? 1 : 0;
        monitor.Lose();
        Check(Rows() == "", "A port that never had an aircraft gave a loss: " + Rows());

        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        string phrases = monitor.Phrases();
        Check(batteries == 1 && phrases.StartsWith("Battery 1 critical"), "A critical battery gave no alert: " + phrases);
        monitor.Wait(3); monitor.Tick();
        Check(Rows() == "", "3 s without a packet are not a loss.");
        monitor.Lose(); monitor.Lose(); monitor.Lose();
        phrases = monitor.Phrases();
        Check(batteries == 1 && !phrases.Contains("Battery"), "The battery alarm repeats old values of a silent aircraft: " + phrases);
        Check(Rows() == "Critical Aircraft 1 Not Heard" && phrases == "Aircraft not heard.",
            "The loss of an armed aircraft must give one critical alert and one phrase: " + Rows() + " / " + phrases);

        monitor.After(aircraft.Heartbeat);
        Check(Rows() == "Critical Aircraft 1 Not Heard | Info Aircraft 1 Heard Again", "The return is not told, or the loss is gone: " + Rows());

        aircraft.Armed = false;
        monitor.After(aircraft.Heartbeat);
        monitor.Lose();
        Check(Rows().EndsWith(" | Warning Aircraft 1 Not Heard") && monitor.Phrases() == "",
            "An aircraft that is off after a landing must give one warning without a voice: " + Rows());
    }

    // Critical battery, power off, new battery: the first heartbeat comes before the first voltage.
    private static void BatteryChange(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(15));
        Check(Rows() == "Critical BATT1 Critical", "A critical battery gave no alert, or battery 2 has one without its message: " + Rows());
        monitor.Lose();
        service.ClearAll(); monitor.Phrases();
        monitor.After(aircraft.Heartbeat); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25.2, 2));
        Check(Rows() == "", "The voltage of the old battery gave an alert after the return: " + Rows());
        for (int i = 0; i < 5; i++) { monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25.2)); }
        Check(Rows() == "" && monitor.Phrases() == "", "A full battery gave an alert after the change: " + Rows());

        monitor.Lose();
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        Check(Rows() == "Critical BATT1 Critical" && monitor.Phrases().StartsWith("Battery 1 critical"),
            "An empty battery gave no alert after a return: " + Rows());
    }

    private static void CriticalBatteryVoice(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        void Volts(double volts)
        { for (int i = 0; i < 12; i++) { aircraft.Battery(volts); } monitor.After(aircraft.Heartbeat); } // The filter settles.
        Volts(21.3);
        Check(monitor.Phrases().StartsWith("Battery 1 low"), "A low battery gave no phrase.");
        monitor.Wait(3); Volts(20.5);
        string phrases = monitor.Phrases();
        Check(phrases.StartsWith("Battery 1 critical"), "3 s after the low phrase, the critical phrase did not come: '" + phrases + "'");
        monitor.Wait(4); Volts(20.5); monitor.Wait(4); Volts(20.5);
        Check(monitor.Phrases() == "", "The critical phrase repeats in less than 10 s.");
        monitor.Wait(3); Volts(20.5);
        Check(monitor.Phrases().StartsWith("Battery 1 critical"), "The critical phrase does not repeat after 10 s.");
    }

    private static void ClosedConnection(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        monitor.After(aircraft.Heartbeat);
        aircraft.Port.Open = false;
        monitor.Tick(); monitor.Tick();
        Check(Rows() == "Critical Aircraft 1 Not Heard" && monitor.Phrases() == "Aircraft not heard." &&
            service.Notifications[0].Message == "The connection closed while system 1 was armed.",
            "The connection closed in flight, and the rows are: " + Rows());
        aircraft.Port.Open = true;
        monitor.Tick(); monitor.After(aircraft.Heartbeat);
        Check(Rows().EndsWith(" | Info Aircraft 1 Heard Again"), "The new connection did not end the alert: " + Rows());

        service.ClearAll();
        aircraft.Armed = false;
        monitor.After(aircraft.Heartbeat);
        aircraft.Port.Open = false; monitor.Tick();
        Check(Rows() == "", "A disconnect of a disarmed aircraft gave an alert: " + Rows());

        // The operator selects a different aircraft. The connection of the first one stays open.
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2);
        monitor.Select(first); monitor.After(first.Heartbeat);
        monitor.Select(second);
        Check(Rows() == "", "A change of the selection gave an alert: " + Rows());

        var simulated = new Aircraft { Armed = true };
        var own = HiddenField(typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.NativeSimulationConnection", true), "OwnLinks");
        own.GetType().GetMethod("Add").Invoke(own, new object[] { simulated.Link, new object() });
        monitor.Select(simulated); monitor.After(simulated.Heartbeat);
        simulated.Port.Open = false; monitor.Tick();
        Check(Rows() == "" && monitor.Phrases() == "", "The end of a NOMAD simulation gave an alert: " + Rows());
    }

    private static void PowerCycle(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0x18), () => aircraft.Gps(3));
        monitor.Lose();
        service.ClearAll();
        monitor.After(aircraft.Heartbeat);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0), () => aircraft.Gps(1, 0));
        string alerts = string.Join(" | ", service.Notifications.Where(item => item.Category != NotificationCategory.Link).Select(item => item.Title));
        Check(alerts == "", "A power cycle on the ground gave: " + alerts);

        // In flight, only the link was lost, so a position that is lost after the return is a change.
        aircraft.Armed = true;
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0x18), () => aircraft.Gps(3));
        monitor.Lose();
        service.ClearAll();
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0), () => aircraft.Gps(1));
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost && AlertRows(service, NotificationCategory.GPS) == FixWorse,
            "A position that was lost during the silence gave no alert in flight.");
    }

    private static void SameSystemId(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft();
        using var monitor = new Monitor(service, first);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        monitor.After(first.Heartbeat);
        monitor.Lose();
        monitor.Select(second);
        monitor.After(second.Heartbeat);
        Check(Rows() == "Critical Aircraft 1 Not Heard", "A different aircraft with the same id ended the alert: " + Rows());
        monitor.Select(first);
        monitor.After(first.Heartbeat);
        Check(Rows().EndsWith("Info Aircraft 1 Heard Again"), "The lost aircraft came back, but the rows are: " + Rows());

        // An aircraft that was silent before the operator selected it.
        service.ClearAll();
        second.Armed = true; second.Heartbeat();
        monitor.Select(second);
        Check(Rows() == "", "The selection itself gave an alert: " + Rows());
        monitor.Lose();
        Check(Rows() == "Critical Aircraft 1 Not Heard", "A silent aircraft that was selected gave: " + Rows());
    }

    private static void LogPlayback(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        aircraft.Link.logreadmode = true;
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(15), () => aircraft.Ekf(0)); monitor.Tick();
        monitor.Lose();
        Check(service.Notifications.Count == 0, "The playback of a log gave a flight alert: " + service.Notifications.FirstOrDefault()?.Title);
    }

    // The order in which a new notice closes an old one: failed work, the oldest warning, the oldest critical alert.
    private static void NoticeOrder(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        string Open() => string.Join(" ", open.Cast<Form>().Select(toast => ((string)HiddenField(toast, "Key")).Replace("GPS_", "")));
        void Alert(string title, NotificationSeverity severity) =>
            service.AddNotification(severity, NotificationCategory.GPS, title, "Fixture", atOnce: true);
        const NotificationSeverity Critical = NotificationSeverity.Critical, Warning = NotificationSeverity.Warning;
        NotificationToast.Attach(service, owner);
        try
        {
            Alert("C1", Critical); Alert("W1", Warning); service.ShowFailure("Work", "Work failed", "Cause"); Alert("W2", Warning);
            Alert("W3", Warning);
            Check(Open() == "C1 W1 W2 W3", "Failed work did not close first: " + Open());
            Alert("W4", Warning);
            Check(Open() == "C1 W2 W3 W4", "A warning closed a critical alert, or not the oldest warning: " + Open());
            Alert("C2", Critical); Alert("C3", Critical); Alert("C4", Critical);
            Check(Open() == "C1 C2 C3 C4", "A critical alert did not close the warnings first: " + Open());
            Alert("W5", Warning); Alert("W6", Warning); Alert("C1", Warning);
            Check(Open() == "C1 C2 C3 C4 C1", "A warning closed a critical alert: " + Open());
            Alert("C5", Critical);
            Check(Open() == "C2 C3 C4 C5", "A critical alert did not close the oldest one: " + Open());
        }
        finally { NotificationToast.Detach(); }
    }
}
