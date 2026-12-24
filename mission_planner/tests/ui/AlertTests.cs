// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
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
        internal bool Open = true, Fails;
        internal FakePort() : base(typeof(ICommsSerial)) { }

        public override IMessage Invoke(IMessage message)
        {
            var call = (IMethodCallMessage)message;
            if (Fails) { return new ReturnMessage(new IOException("Fixture port"), call); }
            var type = ((System.Reflection.MethodInfo)call.MethodBase).ReturnType;
            object result = call.MethodName == "get_IsOpen" ? Open : call.MethodName == "get_PortName" ? "COM9" :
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

        // link: the link of another aircraft, for two aircraft on one radio.
        internal Aircraft(byte system = 1, byte component = 1, global::MissionPlanner.MAVLinkInterface link = null)
        {
            _system = system; _component = component;
            Link = link ?? new global::MissionPlanner.MAVLinkInterface { sysidcurrent = system, compidcurrent = component,
                BaseStream = (ICommsSerial)Port.GetTransparentProxy() };
        }

        // The selection of this aircraft in Mission Planner.
        internal void Choose()
        {
            Link.sysidcurrent = _system; Link.compidcurrent = _component;
            global::MissionPlanner.MainV2.comPort = Link;
        }

        internal void Send(MessageId id, object message)
        {
            var packet = new MAVLink.MAVLinkMessage(Parse.GenerateMAVLinkPacket20(id, message, false, _system, _component));
            var mav = Link.MAVlist[_system, _component];
            mav.addPacket(packet);
            Raise(packet);
            mav.lastvalidpacket = DateTime.UtcNow;
        }

        // The next packet on the link, from a different system. Then Mission Planner has stored the last message.
        internal void Next() => Raise(new MAVLink.MAVLinkMessage(Parse.GenerateMAVLinkPacket20(MessageId.SYSTEM_TIME,
            new MAVLink.mavlink_system_time_t(), false, 99, 1)));

        private void Raise(MAVLink.MAVLinkMessage packet) =>
            ((EventHandler<MAVLink.MAVLinkMessage>)HiddenField(Link, "_OnPacketReceived"))?.Invoke(Link, packet);

        internal void Heartbeat() => Send(MessageId.HEARTBEAT, new MAVLink.mavlink_heartbeat_t { type = (byte)MAVLink.MAV_TYPE.QUADROTOR,
            autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, base_mode = (byte)(Armed ? 128 : 0), mavlink_version = 3 });
        internal void Ekf(int flags) => Send(MessageId.EKF_STATUS_REPORT, new MAVLink.mavlink_ekf_status_report_t { flags = (ushort)flags });
        internal void Gps(int fix, int satellites = 12) => Send(MessageId.GPS_RAW_INT, new MAVLink.mavlink_gps_raw_int_t
            { fix_type = (byte)fix, satellites_visible = (byte)satellites, eph = 100 });
        internal void Battery(double volts, int number = 1, int usedMah = -1)
        {
            var cells = Enumerable.Repeat(ushort.MaxValue, 10).ToArray();
            if (volts > 0) { cells[0] = (ushort)(volts * 1000); }
            Send(MessageId.BATTERY_STATUS, new MAVLink.mavlink_battery_status_t { id = (byte)(number - 1), voltages = cells,
                voltages_ext = new ushort[4], current_consumed = usedMah });
        }
    }

    // The selected aircraft of Mission Planner, and the check that the timer of the service runs each second.
    private sealed class Monitor : IDisposable
    {
        private readonly NotificationService _service;
        private long _now = Stopwatch.GetTimestamp();
        private double _waiting; // Seconds of Wait before the next check.
        private Aircraft _selected;
        private readonly global::MissionPlanner.MAVLinkInterface _previous = global::MissionPlanner.MainV2.comPort;
        private readonly List<Aircraft> _added = new List<Aircraft>();
        private readonly bool _sound = AudioAlerts.Enabled, _speech = AudioAlerts.SpeechEnabled;
        private readonly object _worker = Audio("_speechWorker").GetValue(null);
        private readonly ICollection _queue = (ICollection)Audio("_speechQueue").GetValue(null);

        private static System.Reflection.FieldInfo Audio(string name) => typeof(AudioAlerts).GetField(name, HiddenStatic);

        // The voice and the beep stay silent: the speech worker never starts, and the last beep is in the future.
        internal Monitor(NotificationService service, Aircraft aircraft)
        {
            _service = service;
            service.Clock = () => _now;
            Audio("_speechWorker").SetValue(null, new Thread(() => { }));
            foreach (AlertKind kind in Enum.GetValues(typeof(AlertKind)))
            { ((IDictionary)Audio("_lastPlayed").GetValue(null))[kind] = Stopwatch.GetTimestamp() + 3600 * Stopwatch.Frequency; }
            AudioAlerts.Enabled = AudioAlerts.SpeechEnabled = true;
            Select(aircraft);
        }

        internal void Select(Aircraft aircraft)
        {
            _selected = aircraft;
            aircraft.Choose();
            Tick();
        }

        // An open link that Mission Planner has, but that is not selected.
        internal void Add(Aircraft aircraft)
        {
            global::MissionPlanner.MainV2.Comports.Add(aircraft.Link);
            _added.Add(aircraft);
            Tick();
        }

        // One check. All links were silent since the Wait before it.
        internal void Tick() { Advance(_waiting); CallHidden(_service, "MonitorTimer_Elapsed", null, null); }

        private void Advance(double seconds) { _now += (long)Math.Round(seconds * Stopwatch.Frequency); _waiting -= seconds; }

        // Each message, and then one check. The selected aircraft sent other data since the Wait before it.
        internal void After(params Action[] messages)
        {
            while (_waiting > 4) { Advance(4); _selected.Send(MessageId.SYSTEM_TIME, new MAVLink.mavlink_system_time_t()); }
            Advance(_waiting);
            _now++; // Two heartbeats never have the same time.
            foreach (var send in messages) { send(); }
            _selected.Next();
            Tick();
        }

        // The service has the clock of this fixture, so a stall of the computer changes nothing.
        internal void Wait(double seconds) => _waiting += seconds;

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
            _added.ForEach(aircraft => global::MissionPlanner.MainV2.Comports.Remove(aircraft.Link));
        }
    }

    // The rows of a category from the oldest to the newest.
    private static string AlertRows(NotificationService service, NotificationCategory category) => string.Join(" | ",
        service.Notifications.Reverse().Where(item => item.Category == category).Select(item => item.Severity + " " + item.Title));

    private static void SetBattery(Aircraft aircraft, int number = 1)
    {
        string prefix = number == 1 ? "BATT_" : "BATT2_";
        foreach (var (name, value) in new[]
            { ("MONITOR", 4.0), ("LOW_VOLT", 21.6), ("CRT_VOLT", 21.0), ("CAPACITY", 0), ("LOW_MAH", 0), ("CRT_MAH", 0) })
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
        Check(Rows() == "Info " + EkfChanged + " | " + EkfLost,
            "The second loss of the position is not the newest row: " + Rows());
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
        Check(told == 2 && Rows() == FixWorse + " | " + FixBetter,
            "An RTK fix that changes each second repeats its alerts: " + told);
        monitor.Wait(31); Fix(5);
        Check(Rows() == FixWorse + " | " + FixBetter + " | " + FixWorse,
            "A change that the cooldown dropped was never told: " + Rows());
    }

    private const string LostCritical = "Aircraft not heard. Last value of Battery 1 was critical. Land now.";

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
        monitor.Wait(4.9); monitor.Tick();
        Check(Rows() == "", "4.9 s without a packet are not a loss.");
        monitor.Wait(0.1); monitor.Tick();
        Check(Rows() == "Critical Aircraft 1 Not Heard", "5 s without a packet gave no loss: " + Rows());
        Check(service.Notifications[0].Message.Contains("on COM9"),
            "The loss does not name the link: " + service.Notifications[0].Message);
        phrases = monitor.Phrases();
        monitor.Lose();
        string again = monitor.Phrases();
        Check(batteries == 1, "The battery alarm repeats old values of a silent aircraft: " + batteries);
        Check(Rows() == "Critical Aircraft 1 Not Heard" && phrases == LostCritical && again == LostCritical,
            "The loss with a critical battery must give one row, and its phrase again after 30 s: " + Rows() + " / " + phrases +
            " / " + again);

        monitor.After(aircraft.Heartbeat); monitor.Wait(3); monitor.After(aircraft.Heartbeat);
        phrases = monitor.Phrases();
        Check(Rows() == "Critical Aircraft 1 Not Heard | Info Aircraft 1 Heard Again" &&
            phrases == "Battery 1, no data. Last value was critical. Land now." &&
            service.Notifications.Any(item => item.Message.StartsWith("LAND NOW. Battery 1: no data after the return.")),
            "The return is not told, or the loss is gone, or the critical battery waits: " + Rows() + " / " + phrases);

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
        Check(Rows() == "Critical BATT1 Critical",
            "A critical battery gave no alert, or battery 2 has one without its message: " + Rows());
        monitor.Wait(6); monitor.Tick(); // The change is faster than the 15 s after which each value is old.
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
        Check(phrases.StartsWith("Battery 1 critical"),
            "3 s after the low phrase, the critical phrase did not come: '" + phrases + "'");
        monitor.Wait(4); Volts(20.5); monitor.Wait(4); Volts(20.5);
        Check(monitor.Phrases() == "", "The critical phrase repeats in less than 10 s.");
        monitor.Wait(3); Volts(20.5);
        Check(monitor.Phrases().StartsWith("Battery 1 critical"), "The critical phrase does not repeat after 10 s.");
    }

    private const string NoData = "Warning BATT1 No Data", CriticalNoData = "Critical BATT1 No Data";

    private static void BatteryNoData(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        void Second() => monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25, 2));
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25), () => aircraft.Battery(25, 2));
        monitor.Wait(14.9); Second();
        Check(Rows() == "", "14.9 s without the message of battery 1 gave: " + Rows());
        monitor.Wait(0.1); Second();
        string phrases = monitor.Phrases();
        Check(Rows() == NoData && phrases == "Battery 1, no data." && service.Notifications[0].Message.Contains("Last value 25.0 V."),
            "15 s without the message of battery 1 gave: " + Rows() + " / " + phrases);
        for (int i = 0; i < 5; i++) { monitor.Wait(14); Second(); }
        Check(Rows() == NoData && monitor.Phrases() == "", "The alert repeats: " + Rows());
        monitor.After(() => aircraft.Battery(25));
        Check(Rows() == NoData + " | Info BATT1 Data Again", "The new data did not end the alert: " + Rows());

        // On the ground there is no alert. The next arming tells it.
        service.ClearAll();
        aircraft.Armed = false; Second();
        for (int i = 0; i < 3; i++) { monitor.Wait(14); Second(); }
        Check(Rows() == "", "A disarmed aircraft gave: " + Rows());
        aircraft.Armed = true; Second();
        Check(Rows() == NoData, "An arming without battery data gave: " + Rows());
    }

    // The alarm of a critical battery must not go quiet without a last word.
    private static void CriticalBatteryNoData(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        Check(monitor.Phrases().StartsWith("Battery 1 critical"), "A critical battery gave no phrase.");
        monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        string phrases = monitor.Phrases();
        var row = service.Notifications[0];
        Check(row.Severity + " " + row.Title == CriticalNoData && row.Message.StartsWith("LAND NOW. ") &&
            phrases == "Battery 1, no data. Last value was critical. Land now.",
            "A critical battery without data gave: " + row.Severity + " " + row.Title + " / " + phrases);
        monitor.Wait(29); monitor.After(aircraft.Heartbeat);
        Check(monitor.Phrases() == "", "The alarm repeats in less than 30 s.");
        for (int i = 0; i < 3; i++)
        {
            monitor.Wait(i == 0 ? 1 : 30); monitor.After(aircraft.Heartbeat);
            phrases = monitor.Phrases();
            Check(phrases == "Battery 1, no data. Last value was critical. Land now." &&
                service.Notifications.Count(item => item.Title == "BATT1 No Data") == 1,
                "Repeat " + (i + 1) + " of the alarm gave: '" + phrases + "', rows: " + AlertRows(service, NotificationCategory.Battery));
        }
        aircraft.Armed = false; monitor.After(aircraft.Heartbeat); monitor.Wait(60); monitor.After(aircraft.Heartbeat);
        Check(monitor.Phrases() == "", "The alarm repeats after the disarm.");
        aircraft.Armed = true; monitor.After(aircraft.Heartbeat); monitor.Phrases();

        for (int i = 0; i < 150; i++)
        { service.AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS, "Row " + i, "Fixture"); }
        using var panel = new NotificationPanel(service);
        var first = (Notification)((System.Windows.FrameworkElement)((System.Windows.Controls.Panel)
            HiddenField(panel, "_notificationListPanel")).Children[0]).Tag;
        Check(first.Title == "BATT1 No Data" && service.Notifications.Count == 100,
            "150 other alerts pushed the open alert out. The first row is " + first.Title);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        Check(monitor.Phrases().Contains("Battery 1 critical") && !service.Notifications.Any(item => item.Open),
            "The critical alarm did not come back with the data, or the old row is still open.");
    }

    // The button stops the voice and the notice of one event. Clear does not stop them.
    private static void AcknowledgeAlarm(NotificationService service, string log)
    {
        const string Voice = "Battery 1, no data. Last value was critical. Land now.";
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        using var panel = new NotificationPanel(service);
        var list = (System.Windows.Controls.Panel)HiddenField(panel, "_notificationListPanel");
        System.Windows.Controls.Button Button() => WpfTree(list).OfType<System.Windows.Controls.Button>().SingleOrDefault();
        void Click() => Button().RaiseEvent(
            new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
        string Next() { monitor.Wait(30); monitor.After(aircraft.Heartbeat); return monitor.Phrases(); }
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        Check(Next() == Voice && Button() != null, "The critical battery without data has no voice or no button.");
        service.ClearAll();
        Check(Next() == Voice && Button() != null, "Clear stopped the repeat.");

        int told = 0;
        service.NotificationAdded += (sender, args) => told++;
        Click();
        var row = service.Notifications.Single(item => item.Open);
        Check(row.Title == "BATT1 No Data" && row.Message.StartsWith("LAND NOW. ") && row.Message.Contains("Acknowledged at ") && Button() == null,
            "The row does not show the click: " + row.Title + " " + row.Message);
        service.ClearAll();
        string phrases = Next() + Next();
        Check(phrases == "" && told == 0, "After the click and Clear, there was: '" + phrases + "', notices: " + told);

        // The loss of the aircraft is a new event. Its button does not stop the voice after the return.
        monitor.Wait(5); monitor.Tick();
        phrases = monitor.Phrases();
        Check(phrases == LostCritical && Button() != null, "The loss after a click said: '" + phrases + "'");
        Click();
        monitor.Wait(60); monitor.Tick();
        Check(monitor.Phrases() == "", "The loss repeats after the click.");
        monitor.After(aircraft.Heartbeat);
        phrases = Next();
        Check(phrases == Voice, "The return did not start the voice again: '" + phrases + "'");

        Click();
        aircraft.Armed = false; monitor.After(aircraft.Heartbeat);
        aircraft.Armed = true; monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        phrases = monitor.Phrases();
        Check(phrases == Voice && Button() != null, "The new arming did not start the voice again: '" + phrases + "'");
    }

    // The operator acknowledged battery 1. Battery 2 is a new event, and one battery less is not.
    private static void AcknowledgeOneBattery(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20), () => aircraft.Battery(22, 2)); monitor.Phrases();
        string Silent(double seconds, double limit)
        {
            aircraft.Link.MAV.param["BATT2_CRT_VOLT"].Value = limit;
            monitor.Wait(seconds); monitor.Tick();
            return monitor.Phrases();
        }
        const string Title = "Aircraft 1 Not Heard";
        const string Both = "Aircraft not heard. Last value of Battery 1 and Battery 2 was critical. Land now.";
        Notification Row() => service.Notifications.Single(item => item.Open && item.Title == Title);
        Silent(5, 18); var old = Row(); service.Acknowledge(old);
        string quiet = Silent(40, 18), both = Silent(1, 23);
        // The button of the old row is possibly still on the screen.
        service.Acknowledge(old);
        string repeat = Silent(30, 23);
        Check(quiet == "" && both == Both && repeat == Both && Row().Repeats,
            "A second critical battery after the click said: '" + quiet + "', '" + both + "', '" + repeat + "'");
        service.Acknowledge(Row());
        string less = Silent(40, 18), again = Silent(1, 23);
        Check(less == "" && again == Both, "Battery 2 was good and critical again after the click: '" + less + "', '" + again + "'");
    }

    // The aircraft has a battery monitor, but its stream does not send the message (for example MAV1_EXTRA3 = 0).
    private static void BatteryNeverSent(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        monitor.After(aircraft.Heartbeat);
        for (int i = 0; i < 15; i++) { monitor.Wait(4); monitor.After(aircraft.Heartbeat); }
        aircraft.Armed = true; monitor.After(aircraft.Heartbeat);
        monitor.Wait(14); monitor.After(aircraft.Heartbeat);
        Check(Rows() == "", "The 15 s do not start at the arming: " + Rows());
        monitor.Wait(1); monitor.After(aircraft.Heartbeat);
        Check(Rows() == NoData, "A battery that never sent its data gave: " + Rows());
    }

    // The parameters are not loaded, so the battery monitor is not known.
    private static void BatteryUnknown(NotificationService service, string log)
    {
        Aircraft aircraft = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25));
        monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        Check(Rows() == NoData, "A battery that sent its data before gave: " + Rows());
        service.ClearAll();
        monitor.Select(second);
        monitor.After(second.Heartbeat); monitor.Wait(60); monitor.After(second.Heartbeat);
        Check(Rows() == "", "A battery that is not known and never sent its data gave: " + Rows());
    }

    // ArduPilot does not send a battery that has bit 8 of its options. Battery 2 is normal.
    private static void HiddenBattery(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        aircraft.Link.MAV.param.Add(new MAVLink.MAVLinkParam("BATT_OPTIONS", 256, MAVLink.MAV_PARAM_TYPE.REAL32));
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25, 2)); monitor.Wait(60); monitor.After(aircraft.Heartbeat);
        string rows = AlertRows(service, NotificationCategory.Battery);
        Check(rows == "Warning BATT2 No Data", "A hidden battery 1 and a normal battery 2 without data gave: " + rows);
    }

    // These monitors send 0 V, a fixed 1 V or the voltage of a sensor, for example for a fuel flow. Battery 2 is normal.
    private static void MonitorWithoutVoltage(NotificationService service, string log)
    {
        foreach (int volts in new[] { 0, 1 })
        {
            foreach (int type in new[] { 11, 12, 18, 24, 27, 31 })
            {
                service.ClearAll();
                var aircraft = new Aircraft { Armed = true };
                SetBattery(aircraft); SetBattery(aircraft, 2);
                foreach (var (name, value) in new[] { ("MONITOR", type), ("LOW_VOLT", 0), ("CRT_VOLT", 0) })
                { aircraft.Link.MAV.param["BATT_" + name].Value = value; }
                using var monitor = new Monitor(service, aircraft);
                monitor.After(aircraft.Heartbeat, () => aircraft.Battery(volts));
                for (int i = 0; i < 5; i++) { monitor.Wait(4); monitor.After(aircraft.Heartbeat); }
                string rows = AlertRows(service, NotificationCategory.Battery);
                Check(rows == "Warning BATT2 No Data", "Monitor type " + type + " that sent " + volts + " V one time gave: " + rows);
            }
        }
    }

    // A transfer makes the stream 4 times slower: each of two batteries comes after 20 s.
    private static void SlowTransfer(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        var packets = new (MessageId Id, object Message)[]
        {
            (MessageId.PARAM_VALUE, new MAVLink.mavlink_param_value_t { param_id = new byte[16] }),
            (MessageId.FILE_TRANSFER_PROTOCOL, new MAVLink.mavlink_file_transfer_protocol_t { payload = new byte[251] }),
            (MessageId.MISSION_REQUEST, new MAVLink.mavlink_mission_request_t()),
            (MessageId.MISSION_REQUEST_INT, new MAVLink.mavlink_mission_request_int_t()),
        };
        foreach (var packet in packets)
        {
            monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20), () => aircraft.Battery(25, 2));
            monitor.Phrases();
            for (int i = 0; i < 5; i++)
            { monitor.Wait(4); monitor.After(aircraft.Heartbeat, () => aircraft.Send(packet.Id, packet.Message)); }
            Check(!Rows().Contains("No Data"), "A battery message each 20 s during " + packet.Id + " gave: " + Rows());
            Check(monitor.Phrases().Contains("Battery 1 critical"), "The critical alarm stopped during " + packet.Id + ".");
        }
    }

    // After a transfer, the next battery message needs some seconds. A battery that stopped is told after 30 s.
    private static void EndOfTransfer(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        void Parameter() => aircraft.Send(MessageId.PARAM_VALUE, new MAVLink.mavlink_param_value_t { param_id = new byte[16] });
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25), () => aircraft.Battery(25, 2));
        for (int i = 0; i < 5; i++) { monitor.Wait(4); monitor.After(aircraft.Heartbeat, Parameter); }
        for (int i = 0; i < 7; i++) { monitor.Wait(1); monitor.After(aircraft.Heartbeat); }
        Check(Rows() == "", "7 s after a transfer, before the next battery message, there was: " + Rows());

        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25), () => aircraft.Battery(25, 2));
        for (int i = 0; i < 7; i++) { monitor.Wait(4); monitor.After(aircraft.Heartbeat, Parameter, () => aircraft.Battery(25, 2)); }
        monitor.Wait(1.9); monitor.After(aircraft.Heartbeat);
        Check(Rows() == "", "29.9 s after the last value, battery 1 gave: " + Rows());
        monitor.Wait(0.1); monitor.After(aircraft.Heartbeat);
        Check(Rows() == NoData, "A battery that stopped during a transfer gave: " + Rows());
    }

    // The termination check reads parameters by name in flight. This does not make the messages slow.
    private static void ReadByName(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        void Read() => aircraft.Send(MessageId.PARAM_VALUE,
            new MAVLink.mavlink_param_value_t { param_id = new byte[16], param_index = ushort.MaxValue });
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25), Read);
        monitor.Wait(5); monitor.After(aircraft.Heartbeat, Read);
        monitor.Wait(5); monitor.After(aircraft.Heartbeat, Read);
        Check(Rows() == "", "10 s after the last value, battery 1 gave: " + Rows());
        monitor.Wait(5); monitor.After(aircraft.Heartbeat, Read);
        Check(Rows() == NoData, "15 s after the last value, with a read by name each 5 s, battery 1 gave: " + Rows());
    }

    // A message that stops and comes back again and again: the rows follow it, but the voice speaks one time in 60 s.
    private static void NoDataVoice(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Stop()
        {
            monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25));
            monitor.Phrases();
            monitor.Wait(15); monitor.After(aircraft.Heartbeat);
            Check(service.Notifications[0].Title == "BATT1 No Data", "The newest row does not show the stop: " + service.Notifications[0].Title);
            return monitor.Phrases();
        }
        string phrases = string.Join("/", Stop(), Stop(), Stop(), Stop(), Stop());
        Check(phrases == "Battery 1, no data.////Battery 1, no data.", "5 stops in 75 s said: " + phrases);
    }

    // The filter still shows 22.3 V after a fall from 25.2 V to 18.0 V.
    private static void FastFall(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25.2)); monitor.After(() => aircraft.Battery(18));
        monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        var row = service.Notifications[0];
        Check(row.Severity + " " + row.Title == CriticalNoData && row.Message.Contains("Last value 18.0 V."),
            "A fast fall before the loss of the data gave: " + row.Severity + " " + row.Title + " " + row.Message);
    }

    private static void LossWithCriticalBattery(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20), () => aircraft.Battery(25, 2));
        monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases(), text = service.Notifications[0].Message;
        Check(phrases == "Aircraft not heard. Last value of Battery 1 was critical. Land now." &&
            text.StartsWith("LAND NOW. ") && text.EndsWith("Last critical value: Battery 1 20.0 V."), "The loss with a critical battery gave: " + phrases + " / " + text);
    }

    private static void ArmedWithoutFix(NotificationService service, string log)
    {
        Aircraft aircraft = new Aircraft { Armed = true }, ground = new Aircraft(2), good = new Aircraft(3) { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.GPS);
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(1)); monitor.After(() => aircraft.Gps(1));
        Check(Rows() == FixWorse && service.Notifications[0].Message == "The aircraft is armed, and its GPS has No Fix",
            "An armed aircraft without a fix gave: " + Rows());
        service.ClearAll();
        monitor.Select(ground); monitor.After(ground.Heartbeat, () => ground.Gps(1));
        monitor.Select(good); monitor.After(good.Heartbeat, () => good.Gps(6));
        Check(Rows() == "", "A disarmed aircraft, or an armed one with a fix, gave: " + Rows());
    }

    private static void NoHeartbeat(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        void Data(int seconds) { for (int i = 0; i < seconds; i++) { monitor.Wait(1); monitor.After(() => aircraft.Gps(3)); } }
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3));
        Data(15);
        Check(Rows() == "Warning Heartbeat No Data", "15 s of data without a heartbeat gave: " + Rows());
        monitor.Lose();
        service.ClearAll(); monitor.Phrases();
        Data(15);
        Check(Rows() == "", "The time without a heartbeat is too short: " + Rows());
        Data(1);
        Check(Rows() == "Critical Flight Alerts Off" && monitor.Phrases() == "Flight alerts are off.",
            "A return without a heartbeat gave: " + Rows());
        monitor.Lose();
        Check(Rows() == "Critical Flight Alerts Off | Critical Aircraft 1 Not Heard" && service.Notifications.Count(item => item.Open) == 1,
            "The aircraft is silent again after its data without a heartbeat: " + Rows());
        Data(16);
        service.ClearAll();
        monitor.After(aircraft.Heartbeat);
        Check(Rows() == "Info Aircraft 1 Heard Again", "One return must give one message: " + Rows());
        service.ClearAll();
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3)); Data(15); monitor.After(aircraft.Heartbeat);
        Check(Rows() == "Warning Heartbeat No Data | Info Heartbeat Data Again", "A heartbeat that came back without a loss gave: " + Rows());
    }

    // The packets do not reach NOMAD, but Mission Planner still gets them. This is not the loss of the aircraft. NOMAD adds
    // its lost handler again at the next check.
    private static void LostHandler(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        monitor.After(aircraft.Heartbeat);
        var second = new Aircraft(2);
        monitor.Add(second);
        foreach (var link in new[] { aircraft.Link, second.Link }) { SetHidden(link, "_OnPacketReceived", null); }
        int Own(Aircraft of) => ((Delegate)HiddenField(of.Link, "_OnPacketReceived"))?.GetInvocationList().Count(handler =>
            handler.Method.DeclaringType.Assembly == typeof(NOMADConfig).Assembly) ?? 0;
        var time = aircraft.Link.MAV.lastvalidpacket;
        // Mission Planner has no packet in second 15. A short pause is not a loss.
        for (int i = 1; i <= 20; i++)
        {
            if (i != 15) { aircraft.Link.MAV.lastvalidpacket = time.AddSeconds(i); }
            monitor.Wait(1); monitor.Tick();
            Check(Own(aircraft) == 1 && Own(second) == 1, "Check " + i + ": NOMAD did not add its lost handler one time on each link.");
        }
        Check(Rows() == "Critical Flight Alerts Off" && service.Notifications[0].Message.Contains("Restart Mission Planner"),
            "A lost handler of NOMAD gave: " + Rows());
        monitor.Phrases();
        void Arm(bool armed)
        {
            aircraft.Link.MAV.cs.armed = armed; monitor.Wait(1);
            aircraft.Link.MAV.lastvalidpacket = aircraft.Link.MAV.lastvalidpacket.AddSeconds(1); monitor.Tick();
        }
        Arm(false); Arm(true);
        Check(Rows() == "Critical Flight Alerts Off" && service.Notifications[0].Open && monitor.Phrases() == "",
            "An arming in the first 60 s must give the row without a voice: " + Rows());
        Arm(false); monitor.Wait(60); aircraft.Link.MAV.lastvalidpacket = aircraft.Link.MAV.lastvalidpacket.AddSeconds(1); Arm(true);
        Check(monitor.Phrases() == "Flight alerts are off.", "An arming without flight alerts gave no voice.");
    }

    private static void ReturnOnNewLink(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, again = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat);
        first.Port.Open = false; monitor.Tick();
        monitor.Select(again); monitor.After(again.Heartbeat);
        string rows = AlertRows(service, NotificationCategory.Link);
        Check(rows == "Critical Aircraft 1 Not Heard | Info Aircraft 1 Heard Again", "A return on a new link gave: " + rows);
        var silent = HiddenField(service, "_silentAircraft");
        Check((int)silent.GetType().GetProperty("Count").GetValue(silent) == 0, "NOMAD keeps a closed link that Mission Planner does not have.");
    }

    private static void ClosedRowsRefresh(NotificationService service, string log)
    {
        Aircraft aircraft = new Aircraft { Armed = true }, second = new Aircraft(2);
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat); monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        Check(service.Notifications.Count(item => item.Open) == 1, "The battery without data has no open row.");
        int refreshed = 0;
        service.NotificationsCleared += (sender, args) => refreshed++;
        monitor.Select(second);
        Check(refreshed == 1 && !service.Notifications.Any(item => item.Open), "The list did not get " + refreshed + " refresh for the closed row.");
    }

    // The service ends while a check waits, for example for a full log disk.
    private static void StopInCheck(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        using var waiting = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        service.NotificationAdded += (sender, args) =>
        { if (args.Notification.Category == NotificationCategory.GPS) { waiting.Set(); release.Wait(20000); } };
        aircraft.Heartbeat(); aircraft.Gps(3, 3); aircraft.Battery(15); aircraft.Next();
        var check = new Thread(monitor.Tick) { IsBackground = true };
        check.Start();
        bool blocked = waiting.Wait(10000);
        service.Dispose();
        release.Set();
        Check(blocked && check.Join(10000), "The check did not wait, or it did not end.");
        string rows = AlertRows(service, NotificationCategory.Battery), phrases = monitor.Phrases();
        Check(rows == "" && phrases == "", "The check went on after the end of the service: " + rows + " / " + phrases);
    }

    // All cells empty: the battery monitor has no voltage.
    private static void BatteryWithoutVoltage(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        void Volts(double volts) => monitor.After(aircraft.Heartbeat, () => aircraft.Battery(volts));
        Volts(25.2); Volts(0); Volts(25.2);
        Check(Rows() == "" && monitor.Phrases() == "",
            "A message without a voltage gave an alarm of a full battery: " + Rows());
        for (int i = 0; i < 4; i++) { monitor.Wait(4); Volts(0); }
        Check(Rows() == NoData, "16 s without a voltage gave: " + Rows());
    }

    private static void GpsAndEkfNoData(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.GPS) + " / " + AlertRows(service, NotificationCategory.EKF);
        monitor.After(aircraft.Heartbeat); monitor.Wait(60); monitor.After(aircraft.Heartbeat);
        Check(Rows() == " / ", "Messages that never came gave: " + Rows());
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3, 3), () => aircraft.Ekf(0x18));
        const string Few = "Critical GPS Critical";
        Check(Rows() == Few + " / ", "3 satellites gave: " + Rows());
        for (int i = 0; i < 5; i++) { monitor.Wait(15); monitor.After(aircraft.Heartbeat); }
        Check(Rows() == Few + " | Warning GPS No Data / Warning EKF No Data", "Stopped messages gave: " + Rows());
        string phrases = monitor.Phrases();
        Check(phrases == "GPS, no data. | EKF, no data.", "Stopped messages said: " + phrases);
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3), () => aircraft.Ekf(0x18));
        Check(Rows().EndsWith("Info GPS Data Again / Warning EKF No Data | Info EKF Data Again"),
            "The new messages gave: " + Rows());
    }

    // These two checks also wait for their own message, and stop with it.
    private static void RangefinderAndAltitude(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        var state = aircraft.Link.MAV.cs;
        void Values() { state.sonarrange = 150; state.alt = 55; }
        string Rows() => AlertRows(service, NotificationCategory.OpticalFlow);
        Values(); monitor.After(aircraft.Heartbeat);
        Check(Rows() == "" && (int)HiddenField(service, "_altBand") == -1,
            "Values without their message were used: " + Rows());
        monitor.After(aircraft.Heartbeat, () => aircraft.Send(MessageId.RANGEFINDER, new MAVLink.mavlink_rangefinder_t { distance = 150 }),
            () => aircraft.Send(MessageId.GLOBAL_POSITION_INT, new MAVLink.mavlink_global_position_int_t { relative_alt = 55000 }));
        Check(Rows() == "Warning Rangefinder Issue" && (int)HiddenField(service, "_altBand") != -1,
            "New values were not used: " + Rows());
        service.ClearAll();
        monitor.Wait(40); aircraft.Heartbeat(); monitor.After(aircraft.Heartbeat);
        Check(Rows() == "", "A rangefinder message that stopped gave: " + Rows());
    }

    // The next packet proves that Mission Planner stored the values of a message.
    private static void ValueNotStored(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat);
        aircraft.Gps(3, 3); monitor.Tick();
        Check(service.Notifications.Count == 0, "A check used a message before the next packet.");
        monitor.After();
        Check(AlertRows(service, NotificationCategory.GPS) == "Critical GPS Critical",
            "The next packet did not start the check.");
        aircraft.Ekf(0); monitor.Tick();
        Check(AlertRows(service, NotificationCategory.EKF) == "", "A check used the last message before the next packet.");
        monitor.Wait(1); monitor.Tick();
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost, "The last message before a silence was not used after 1 s.");
    }

    private static void ShortEkfLoss(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Ekf(0x18));
        monitor.After(() => aircraft.Ekf(0), () => aircraft.Ekf(0x18));
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost, "A loss between two checks was not told.");
        monitor.Tick();
        Check(AlertRows(service, NotificationCategory.EKF) == EkfLost + " | Info " + EkfChanged,
            "The return after a short loss was not told.");
    }

    // The connection closes in flight. Mission Planner makes a new aircraft object for the new connection.
    private static void ReconnectInFlight(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(6), () => aircraft.Ekf(0x18));
        aircraft.Port.Open = false; monitor.Tick();
        Reconnect(aircraft);
        aircraft.Port.Open = true; // The connection object keeps the system id.
        monitor.Tick();
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(1), () => aircraft.Ekf(0x10));
        Check(AlertRows(service, NotificationCategory.GPS) == FixWorse && AlertRows(service, NotificationCategory.EKF) == "Warning " + EkfChanged,
            "A new connection in flight forgot the state before: " + AlertRows(service, NotificationCategory.GPS) + " / " +
            AlertRows(service, NotificationCategory.EKF));
        Check((bool)HiddenField(service, "_gpsSeen"), "A new connection in flight forgot that the aircraft has a GPS.");
    }

    // Lost in flight, and it is on the ground when it comes back.
    private static void DisarmedReturn(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(6), () => aircraft.Ekf(0x18));
        monitor.Lose();
        aircraft.Armed = false;
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(1), () => aircraft.Ekf(0));
        string rows = string.Join(" | ", service.Notifications.Reverse().Select(item => item.Severity + " " + item.Title));
        Check(rows == "Critical Aircraft 1 Not Heard | Info Aircraft 1 Heard Again", "A disarmed return gave: " + rows);
    }

    private static void TwoSilentAircraft(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        using var monitor = new Monitor(service, first);
        SetBattery(first);
        monitor.After(first.Heartbeat, () => first.Battery(20)); monitor.Lose();
        monitor.Select(second); monitor.After(second.Heartbeat); monitor.Lose();
        monitor.Phrases();
        monitor.Select(first); monitor.Wait(4.9); monitor.Tick();
        Check(monitor.Phrases() == "", "The selection of a silent aircraft gave a voice in less than 5 s.");
        monitor.Wait(0.1); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical, "A silent aircraft with a critical battery that is selected again gave: '" + phrases + "'");
        monitor.After(first.Heartbeat);
        monitor.Select(second); monitor.After(second.Heartbeat);
        string rows = AlertRows(service, NotificationCategory.Link);
        Check(rows == "Critical Aircraft 1 Not Heard | Critical Aircraft 2 Not Heard | Critical Aircraft 1 Not Heard | " +
            "Info Aircraft 1 Heard Again | Info Aircraft 2 Heard Again", "Two silent aircraft gave: " + rows);
    }

    // A transfer makes the limit longer. A message that was old before the transfer is still old.
    private static void TransferAfterNoData(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25));
        monitor.Wait(15); monitor.After(aircraft.Heartbeat);
        monitor.Wait(1);
        monitor.After(aircraft.Heartbeat, () => aircraft.Send(MessageId.PARAM_VALUE,
            new MAVLink.mavlink_param_value_t { param_id = new byte[16] }));
        for (int i = 0; i < 40; i++) { monitor.Wait(1); monitor.After(aircraft.Heartbeat); }
        string rows = AlertRows(service, NotificationCategory.Battery);
        Check(rows == NoData, "A transfer after the loss of the data gave: " + rows);
        monitor.After(() => aircraft.Battery(24));
        rows = AlertRows(service, NotificationCategory.Battery);
        Check(rows == NoData + " | Info BATT1 Data Again", "The next message after a transfer gave: " + rows);
    }

    private static void ReconnectWithoutParameters(NotificationService service, string log)
    {
        const string Critical = "Battery 1, limits not loaded. Last value was critical. Land now.";
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Rows() => AlertRows(service, NotificationCategory.Battery);
        string Volts(double seconds)
        {
            monitor.Wait(seconds); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
            return monitor.Phrases();
        }
        Volts(0);
        aircraft.Port.Open = false; monitor.Tick();
        string closed = monitor.Phrases();
        monitor.Wait(30); monitor.Tick();
        string again = monitor.Phrases();
        Check(closed == LostCritical && again == LostCritical, "The closed connection of a critical battery said: " + closed + " / " + again);
        Reconnect(aircraft);
        aircraft.Port.Open = true; monitor.Tick();
        service.ClearAll();
        string first = Volts(0), early = Volts(10), next = Volts(10) + Volts(10);
        Check(first == Critical && early == "" && next == Critical && Rows() == "Critical BATT1 Limits Not Loaded",
            "A critical battery without its limits said: '" + first + "', '" + early + "', '" + next + "', rows: " + Rows());
        SetBattery(aircraft);
        string phrases = Volts(1);
        Check(phrases.StartsWith("Battery 1 critical") && Rows().Contains(" | Info BATT1 Limits Loaded") &&
            !service.Notifications.Any(item => item.Open), "The loaded limits gave: " + Rows() + " / " + phrases);

        // Some limits are not all limits. Mission Planner stores each parameter that comes.
        aircraft.Link.MAV.param.Remove(aircraft.Link.MAV.param["BATT_CRT_MAH"]);
        service.ClearAll(); Volts(1);
        Check(Rows().Contains("Critical BATT1 Limits Not Loaded"), "A battery without its mAh limit has all limits: " + Rows());

        // A different aircraft with a good battery: one alert, but not before or during the download.
        service.ClearAll();
        var second = new Aircraft(2) { Armed = true };
        monitor.Select(second);
        void Second(params Action[] more)
        { monitor.Wait(1); monitor.After(new Action[] { second.Heartbeat, () => second.Battery(25) }.Concat(more).ToArray()); }
        for (int i = 0; i < 40; i++)
        { Second(() => second.Send(MessageId.PARAM_VALUE, new MAVLink.mavlink_param_value_t { param_id = new byte[16] })); }
        Check(Rows() == "", "The download of the parameters gave: " + Rows());
        for (int i = 0; i < 80; i++) { Second(); }
        phrases = monitor.Phrases();
        Check(Rows() == "Warning BATT1 Limits Not Loaded" && phrases == "Battery 1, limits not loaded.",
            "Limits that are not loaded gave: " + Rows() + " / " + phrases);
    }

    // A flapping link tells each loss with its row. The voice speaks at most one time in 60 s.
    private static void LossVoice(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        string phrases = "";
        for (int i = 0; i < 7; i++)
        {
            monitor.After(aircraft.Heartbeat);
            Check(!service.Notifications.Any(item => item.Open), "The row of the loss stays open after the return.");
            monitor.Wait(10); monitor.Tick();
            Check(service.Notifications[0].Title == "Aircraft 1 Not Heard" && service.Notifications[0].Open,
                "Loss " + (i + 1) + " is not the open first row: " + service.Notifications[0].Title);
            phrases += monitor.Phrases() + "/";
        }
        Check(phrases == "Aircraft not heard.//////Aircraft not heard./", "7 losses in 70 s said: " + phrases);
    }

    // The battery of the first aircraft falls and stops while the second one is selected.
    private static void StoppedWhileNotSelected(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2);
        SetBattery(first);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat, () => first.Battery(25), () => first.Gps(3));
        monitor.Select(second); monitor.After(second.Heartbeat, () => first.Battery(20));
        for (int i = 0; i < 16; i++) { monitor.Wait(1); monitor.After(second.Heartbeat, first.Heartbeat); }
        service.ClearAll(); monitor.Phrases();
        monitor.Select(first);
        string rows = AlertRows(service, NotificationCategory.Battery) + " / " + AlertRows(service, NotificationCategory.GPS);
        string phrases = monitor.Phrases();
        Check(rows == CriticalNoData + " / Warning GPS No Data" &&
            phrases == "Battery 1, no data. Last value was critical. Land now. | GPS, no data.",
            "A battery that fell and stopped before the selection gave: " + rows + " / " + phrases);
    }

    // The battery of the first aircraft changes while the second one is selected, and then the first one is silent.
    private static void ChangedWhileNotSelected(NotificationService service, string log)
    {
        foreach (var (before, after, expected) in new[] { (25, 20, LostCritical), (20, 25, "Aircraft not heard.") })
        {
            Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2);
            SetBattery(first);
            using var monitor = new Monitor(service, first);
            monitor.After(first.Heartbeat, () => first.Battery(before));
            monitor.Select(second);
            for (int i = 0; i < 12; i++) { monitor.Wait(1); monitor.After(second.Heartbeat, first.Heartbeat, () => first.Battery(after)); }
            monitor.Wait(5); monitor.After(second.Heartbeat); monitor.Phrases();
            monitor.Select(first); monitor.Wait(5); monitor.Tick();
            string phrases = monitor.Phrases();
            Check(phrases == expected, before + " V, and " + after + " V while not selected, said: '" + phrases + "'");
        }
    }

    // Mission Planner makes a new aircraft object without parameters for each connection.
    private static void Reconnect(Aircraft aircraft)
    { aircraft.Link.MAVlist.Clear(); aircraft.Link.MAVlist.AddHiddenList(1, 1); }

    // The second radio of the same aircraft is silent, and Mission Planner has its old values: 24 V and disarmed.
    private static void SilentSecondRadio(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft();
        SetBattery(first); SetBattery(second);
        second.Heartbeat(); second.Battery(24);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat, () => first.Battery(20)); monitor.Phrases();
        first.Port.Open = false;
        monitor.Select(second);
        string lost = monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string silent = monitor.Phrases();
        monitor.Wait(30); monitor.Tick();
        string again = monitor.Phrases();
        Check(lost == LostCritical && silent == LostCritical && again == LostCritical,
            "A silent second radio with old values said: '" + lost + "', '" + silent + "', '" + again + "'");
    }

    // Mission Planner can add a link without a selection. The aircraft is critical and silent before its first selection.
    private static void NeverSelected(NotificationService service, string log)
    {
        Aircraft aircraft = new Aircraft { Armed = true }, second = new Aircraft(2);
        SetBattery(aircraft);
        using var monitor = new Monitor(service, second);
        monitor.Add(aircraft);
        monitor.After(second.Heartbeat, aircraft.Heartbeat, () => aircraft.Battery(25));
        monitor.After(second.Heartbeat, aircraft.Heartbeat, () => aircraft.Battery(20));
        monitor.Wait(5); monitor.After(second.Heartbeat);
        monitor.Select(aircraft); monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical, "The first selection of a silent aircraft said: '" + phrases + "'");
    }

    // The aircraft lands. Its second radio is late and still sends the flight.
    private static void LateHeartbeat(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, late = new Aircraft { Armed = true };
        SetBattery(first); SetBattery(late);
        using var monitor = new Monitor(service, first);
        monitor.Add(late);
        monitor.After(first.Heartbeat, () => first.Battery(20));
        first.Armed = false; monitor.After(first.Heartbeat);
        monitor.Wait(1); monitor.After(late.Heartbeat, () => late.Battery(20)); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string rows = AlertRows(service, NotificationCategory.Link), phrases = monitor.Phrases();
        Check(rows == "Warning Aircraft 1 Not Heard" && phrases == "",
            "A late heartbeat of a second radio armed an aircraft on the ground: " + rows + " / " + phrases);
        late.Heartbeat(); monitor.Tick();
        Check(monitor.Phrases() == "Aircraft not heard.", "The second radio does not count after the first one was silent for 5 s.");
    }

    // The limits are not loaded. The phrase of the warning must not delay the critical one.
    private static void WarningThenCritical(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        void Volts(double volts) => monitor.After(aircraft.Heartbeat, () => aircraft.Battery(volts));
        Volts(25);
        Reconnect(aircraft); monitor.Tick(); monitor.Phrases();
        for (int i = 0; i < 16; i++) { monitor.Wait(1); Volts(25); }
        string warning = monitor.Phrases();
        for (int i = 0; i < 3; i++) { monitor.Wait(1); Volts(12); }
        string critical = monitor.Phrases();
        Check(warning == "Battery 1, limits not loaded." &&
            critical == "Battery 1, limits not loaded. Last value was critical. Land now.",
            "A warning, and a critical battery 3 s later, said: '" + warning + "', '" + critical + "'");
    }

    // The port is open and silent after the playback. The aircraft of the log is not an aircraft.
    private static void EndOfPlayback(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        aircraft.Link.logreadmode = true;
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(15));
        aircraft.Link.logreadmode = false;
        monitor.Tick(); monitor.Lose(); monitor.Lose();
        string phrases = monitor.Phrases();
        Check(service.Notifications.Count == 0 && phrases == "",
            "The end of a log playback gave: " + service.Notifications.FirstOrDefault()?.Title + " / " + phrases);
    }

    private static void SlowGroundReconnect(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat);
        aircraft.Port.Open = false; monitor.Tick();
        Reconnect(aircraft);
        aircraft.Port.Open = true;
        for (int i = 0; i < 10; i++) { monitor.Tick(); monitor.Wait(1); }
        Check(service.Notifications.Count == 0,
            "10 s without a first packet on the ground gave: " + AlertRows(service, NotificationCategory.Link));
        monitor.After(aircraft.Heartbeat);
        Check(service.Notifications.Count == 0, "The first packet gave: " + AlertRows(service, NotificationCategory.Link));
    }

    // The critical alarm of a stopped battery uses the limits that the aircraft has now.
    private static void LimitsAfterStop(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        Notification Open(string title) => service.Notifications.SingleOrDefault(item => item.Title == title && item.Open);
        void Limit(string name, double value) => aircraft.Link.MAV.param["BATT_" + name].Value = value;
        void Stop()
        {
            monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
            monitor.Wait(15); monitor.After(aircraft.Heartbeat);
            Check(Open("BATT1 No Data")?.Severity == NotificationSeverity.Critical, "A critical battery that stopped has no critical row.");
            monitor.Phrases();
        }
        Stop();
        Limit("CRT_VOLT", 18);
        monitor.After(aircraft.Heartbeat); monitor.Wait(31); monitor.After(aircraft.Heartbeat);
        string phrases = monitor.Phrases();
        Check(Open("BATT1 No Data")?.Severity == NotificationSeverity.Warning && phrases == "",
            "20 V with a new critical limit of 18 V is still critical: " + Open("BATT1 No Data")?.Message + " / " + phrases);

        Limit("CRT_VOLT", 21); Stop();
        Limit("MONITOR", 0);
        monitor.After(aircraft.Heartbeat); monitor.Wait(31); monitor.After(aircraft.Heartbeat);
        phrases = monitor.Phrases();
        Check(Open("BATT1 No Data") == null && phrases == "",
            "A battery without a monitor is still critical: " + Open("BATT1 No Data")?.Message + " / " + phrases);

        Limit("MONITOR", 4); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string silent = monitor.Phrases();
        Limit("CRT_VOLT", 18); monitor.Wait(31); monitor.Tick();
        phrases = monitor.Phrases();
        Check(silent == LostCritical && phrases == "" && !Open("Aircraft 1 Not Heard").Message.Contains("LAND NOW"),
            "A silent aircraft at 20 V with a new limit of 18 V said: " + silent + " / " + phrases + " / " +
            Open("Aircraft 1 Not Heard").Message);
    }

    // The voltage moves around the critical limit while no check runs, but the data is live.
    private static void LiveBatteryInOutage(NotificationService service, string log)
    {
        // The selected radio is silent, and the second one is not.
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft { Armed = true };
        SetBattery(first);
        using (var monitor = new Monitor(service, first))
        {
            monitor.Add(second);
            monitor.After(first.Heartbeat, () => first.Battery(22));
            string Volts(params double[] values)
            {
                foreach (double volts in values)
                { monitor.Wait(1); second.Heartbeat(); second.Battery(volts); second.Next(); monitor.Tick(); }
                return monitor.Phrases();
            }
            string loss = Volts(22, 22, 22, 22, 22, 22, 22, 22), load = Volts(20.8, 22, 22, 20.8, 22, 22);
            Check(loss == "Aircraft not heard." && load == "", "One low value under load said: '" + loss + "', '" + load + "'");
            string low = Volts(20, 20, 20, 20, 20, 20);
            int told = 0;
            service.NotificationAdded += (sender, args) => told++;
            string around = Volts(25, 18, 25, 18, 25, 18, 25, 18, 25, 18);
            Check(low == LostCritical && around == "" && told == 0,
                "A voltage around the limit said: '" + low + "', '" + around + "', notices: " + told);
        }

        // The aircraft sends data without a heartbeat.
        service.ClearAll();
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using (var monitor = new Monitor(service, aircraft))
        {
            monitor.After(aircraft.Heartbeat, () => aircraft.Battery(22));
            monitor.Lose(); monitor.Phrases();
            for (int i = 0; i < 17; i++) { monitor.Wait(1); monitor.After(() => aircraft.Battery(22)); }
            string off = monitor.Phrases();
            monitor.Wait(1); monitor.After(() => aircraft.Battery(20.8));
            string load = monitor.Phrases();
            Check(off == "Flight alerts are off." && load == "",
                "One low value without a heartbeat said: '" + off + "', '" + load + "'");
        }
    }

    // The selected radio comes back without battery data. The battery changes on the second radio after that. A critical one is
    // told at once. If it is good again, the later alarm for no data does not tell the old critical value.
    private static void BatteryOfSecondRadio(NotificationService service, string log)
    {
        foreach (var (before, last, after, seconds, row, expected) in new[]
        {
            (22.0, 20.0, 20.0, 3, CriticalNoData, "Battery 1, no data. Last value was critical. Land now."),
            (20.9, 20.9, 24.0, 16, NoData, "Battery 1, no data."),
        })
        {
            Aircraft first = new Aircraft { Armed = true }, second = new Aircraft { Armed = true };
            SetBattery(first);
            using var monitor = new Monitor(service, first);
            monitor.Add(second);
            monitor.After(first.Heartbeat, () => first.Battery(before));
            void Second(double volts) { second.Heartbeat(); second.Battery(volts); second.Next(); }
            for (int i = 0; i < 8; i++) { monitor.Wait(1); Second(before); monitor.Tick(); }
            Second(last); monitor.After(first.Heartbeat); monitor.Phrases(); service.ClearAll();
            for (int i = 0; i < seconds; i++) { monitor.Wait(1); monitor.After(first.Heartbeat, () => Second(after)); }
            string rows = AlertRows(service, NotificationCategory.Battery), phrases = monitor.Phrases();
            Check(rows == row && phrases == expected,
                before + " V, and then " + after + " V on the second radio, gave: " + rows + " / " + phrases);
        }
    }

    // The selected radio has a good value from before. The second one brings the fall, and then both are silent.
    private static void SlowSelectedRadio(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft { Armed = true };
        SetBattery(first);
        using var monitor = new Monitor(service, first);
        monitor.Add(second);
        monitor.After(first.Heartbeat, () => first.Battery(22));
        for (int i = 1; i <= 12; i++)
        {
            monitor.Wait(1);
            monitor.After(first.Heartbeat, () => { if (i >= 6) { second.Heartbeat(); second.Battery(20); second.Next(); } });
        }
        monitor.Phrases(); monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical, "The loss after 20 V on the second radio said: '" + phrases + "'");
    }

    // The critical message comes before the arming, and no message comes after it.
    private static void ArmedAfterLastVoltage(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        aircraft.Armed = true; monitor.Wait(1); monitor.After(aircraft.Heartbeat); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical, "A loss just after the arming said: '" + phrases + "'");
    }

    // A failure while the first connection ends. The next check must start the checks of the new selection.
    private static void FailureAtSelection(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        SetBattery(second);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat);
        bool failed = false;
        service.NotificationAdded += (sender, args) =>
        { if (!failed && args.Notification.Title == "Aircraft 1 Not Heard") { failed = true; throw new IOException("Fixture"); } };
        first.Port.Open = false; monitor.Select(second);
        string phrases = monitor.Phrases();
        monitor.After(second.Heartbeat, () => second.Battery(15));
        Check(phrases == "Aircraft not heard.", "A failed reader of the alert took its phrase: '" + phrases + "'");
        Check(failed && service.Notifications.Any(item => item.Title == "BATT1 Critical"),
            "The checks stay off after a failure at the selection. Failure: " + failed);
    }

    // The state of the first port gives a failure at each check.
    private static void FailedPort(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        SetBattery(second);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat);
        first.Port.Fails = true; monitor.Select(second);
        monitor.After(second.Heartbeat, () => second.Battery(15));
        Check(service.Notifications.Any(item => item.Title == "BATT1 Critical"), "A failed port stops the checks of the next aircraft.");
    }

    // Battery 1 is spoken. Then only battery 2 is critical, then battery 1, and then battery 2 again.
    private static void ChangingCriticalSet(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20), () => aircraft.Battery(22, 2)); monitor.Phrases();
        string Silent(double seconds, int critical)
        {
            aircraft.Link.MAV.param["BATT_CRT_VOLT"].Value = critical == 1 ? 21 : 18;
            aircraft.Link.MAV.param["BATT2_CRT_VOLT"].Value = critical == 2 ? 23 : 18;
            monitor.Wait(seconds); monitor.Tick();
            return monitor.Phrases();
        }
        string first = Silent(5, 1), change = Silent(1, 2), back = Silent(9, 1), second = Silent(1, 2);
        Check(first == LostCritical && change + back == "" &&
            second == "Aircraft not heard. Last value of Battery 2 was critical. Land now.",
            "A critical battery that changes said: '" + string.Join("', '", first, change, back, second) + "'");
    }

    // The selected radio has 8400 mAh and 22 V. The second one has a newer and worse value: 8600 mAh, or 20 V before the arming.
    private static void WorstOfTwoRadios(NotificationService service, string log)
    {
        foreach (bool arms in new[] { false, true })
        {
            Aircraft first = new Aircraft { Armed = !arms }, second = new Aircraft { Armed = !arms };
            SetBattery(first);
            first.Link.MAV.param["BATT_CAPACITY"].Value = 10000; first.Link.MAV.param["BATT_CRT_MAH"].Value = 1500;
            using var monitor = new Monitor(service, first);
            monitor.Add(second);
            monitor.After(first.Heartbeat, () => first.Battery(22, 1, 8400), first.Next, second.Heartbeat,
                () => second.Battery(arms ? 20 : 22, 1, arms ? 8400 : 8600), second.Next);
            if (arms)
            {
                first.Armed = second.Armed = true;
                monitor.Wait(1); monitor.After(first.Heartbeat, second.Heartbeat, second.Next);
            }
            monitor.Phrases(); monitor.Wait(5); monitor.Tick();
            string phrases = monitor.Phrases();
            Check(phrases == LostCritical, "The worse value of the second radio is lost: '" + phrases + "', armed after it: " + arms);
        }
    }

    // The battery message comes 1 s after the return of an aircraft with a critical battery.
    private static void DataAfterReturn(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        monitor.Lose(); monitor.Phrases();
        monitor.After(aircraft.Heartbeat); monitor.Wait(1); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20));
        string phrases = monitor.Phrases();
        Check(phrases.StartsWith("Battery 1 critical") && !service.Notifications.Any(item => item.Title == "BATT1 No Data"),
            "Battery data 1 s after a return gave: '" + phrases + "', " + AlertRows(service, NotificationCategory.Battery));
    }

    // Battery 2 becomes critical 3 s after the phrase about battery 1.
    private static void SecondCriticalBattery(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft); SetBattery(aircraft, 2);
        using var monitor = new Monitor(service, aircraft);
        string Silent(double seconds) { monitor.Wait(seconds); monitor.Tick(); return monitor.Phrases(); }
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20), () => aircraft.Battery(22, 2)); monitor.Phrases();
        string first = Silent(5);
        aircraft.Link.MAV.param["BATT2_CRT_VOLT"].Value = 23;
        string early = Silent(3), row = service.Notifications[0].Message, both = Silent(7);
        Check(first == LostCritical && early == "" && row.Contains("Battery 2 22.0 V") &&
            both == "Aircraft not heard. Last value of Battery 1 and Battery 2 was critical. Land now.",
            "A second critical battery said: '" + first + "', '" + early + "', '" + both + "', row: " + row);
    }

    // With a critical battery: lost, then data without a heartbeat, then lost again.
    private static void CriticalOutages(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string lost = monitor.Phrases();
        for (int i = 0; i < 16; i++) { monitor.Wait(1); monitor.After(() => aircraft.Gps(3)); }
        string off = monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string again = monitor.Phrases();
        Check(lost == LostCritical && off == "Flight alerts are off. Last value of Battery 1 was critical. Land now." &&
            again == LostCritical && service.Notifications.Count(item => item.Open) == 1,
            "Lost, data without a heartbeat, and lost said: '" + lost + "', '" + off + "', '" + again + "'");
    }

    // The last value of the selected radio is low. The second radio has good live data.
    private static void GoodSecondRadio(NotificationService service, string log)
    {
        foreach (bool closes in new[] { true, false })
        {
            Aircraft first = new Aircraft { Armed = true }, second = new Aircraft { Armed = true };
            SetBattery(first);
            using var monitor = new Monitor(service, first);
            monitor.Add(second);
            void Second() { second.Heartbeat(); second.Battery(22); second.Next(); }
            monitor.After(first.Heartbeat, () => first.Battery(22), Second);
            monitor.After(first.Heartbeat, () => first.Battery(20.8), Second); monitor.Phrases();
            if (closes) { first.Port.Open = false; monitor.Tick(); }
            for (int i = 0; i < 8; i++) { monitor.Wait(1); Second(); monitor.Tick(); }
            string phrases = monitor.Phrases();
            Check(phrases == "Aircraft not heard.",
                "A low last value, and good data on the second radio, said: '" + phrases + "', closed: " + closes);
        }
    }

    // The second loss comes 6 s after the critical phrase of the first one. Its phrase waits until 10 s.
    private static void DelayedCriticalVoice(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Silent(double seconds) { monitor.Wait(seconds); monitor.Tick(); return monitor.Phrases(); }
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        string first = Silent(5);
        monitor.Wait(1); monitor.After(aircraft.Heartbeat); monitor.Phrases();
        string early = Silent(5);
        bool open = service.Notifications.Any(item => item.Title == "Aircraft 1 Not Heard" && item.Open);
        string late = Silent(4), next = Silent(29), again = Silent(1);
        Check(first == LostCritical && early == "" && open && late == LostCritical && next == "" && again == LostCritical,
            "Two losses in 6 s said: '" + string.Join("', '", first, early, late, next, again) + "', row: " + open);
    }

    private static void Capacity(NotificationService service, int capacity, int used, string expected)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        aircraft.Link.MAV.param["BATT_CAPACITY"].Value = capacity; aircraft.Link.MAV.param["BATT_CRT_MAH"].Value = 2000;
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25, 1, used)); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == expected, used + " mAh of " + capacity + " mAh said: '" + phrases + "'");
    }

    // The voltage is good, but the used capacity is critical.
    private static void CriticalCapacity(NotificationService service, string log)
    {
        Capacity(service, 10000, 8500, LostCritical);
        Capacity(service, 10000, 7500, "Aircraft not heard.");
    }

    private static void UnknownCapacity(NotificationService service, string log) => Capacity(service, 1000, -1, "Aircraft not heard.");

    // One radio brings two aircraft. Each one has its own battery.
    private static void TwoAircraftOnOneLink(NotificationService service, string log)
    {
        var first = new Aircraft { Armed = true };
        SetBattery(first);
        var second = new Aircraft(2, 1, first.Link) { Armed = true };
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat, () => first.Battery(25), second.Heartbeat, () => second.Battery(25));
        monitor.Select(second);
        for (int i = 0; i < 3; i++)
        { monitor.Wait(1); monitor.After(first.Heartbeat, () => first.Battery(20), second.Heartbeat, () => second.Battery(25)); }
        monitor.Phrases(); monitor.Wait(5); monitor.Tick();
        string good = monitor.Phrases();
        monitor.Select(first); monitor.Wait(5); monitor.Tick();
        string critical = monitor.Phrases();
        Check(good == "Aircraft not heard." && critical == LostCritical,
            "Two aircraft on one link said: '" + good + "', '" + critical + "'");
    }

    private static Aircraft Simulated()
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        var own = HiddenField(typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.NativeSimulationConnection", true), "OwnLinks");
        own.GetType().GetMethod("Add").Invoke(own, new object[] { aircraft.Link, new object() });
        return aircraft;
    }

    // The simulator of NOMAD ends while a different aircraft is selected. A real aircraft can have the same system id.
    private static void SimulationNotSelected(NotificationService service, string log)
    {
        Aircraft simulated = Simulated(), other = new Aircraft(2), real = new Aircraft();
        using var monitor = new Monitor(service, simulated);
        monitor.After(simulated.Heartbeat);
        monitor.Select(other); monitor.After(other.Heartbeat);
        simulated.Port.Open = false; monitor.Tick();
        monitor.Select(real); monitor.Lose();
        Check(service.Notifications.Count == 0 && monitor.Phrases() == "",
            "A silent port after a simulation gave: " + AlertRows(service, NotificationCategory.Link));
    }

    // The simulator of NOMAD runs, so its aircraft keeps its record.
    private static void RunningSimulation(NotificationService service, string log)
    {
        Aircraft simulated = Simulated(), other = new Aircraft(2);
        using var monitor = new Monitor(service, simulated);
        monitor.After(simulated.Heartbeat, () => simulated.Battery(20));
        monitor.Select(other); monitor.After(other.Heartbeat); monitor.Wait(5); monitor.After(other.Heartbeat); monitor.Phrases();
        monitor.Select(simulated); monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical, "A silent simulator that still runs said: '" + phrases + "'");
    }

    // The aircraft was heard for 60 s before its first selection. Mission Planner then needs time for its parameters.
    private static void HeardBeforeSelection(NotificationService service, string log)
    {
        Aircraft aircraft = new Aircraft { Armed = true }, second = new Aircraft(2);
        using var monitor = new Monitor(service, second);
        monitor.Add(aircraft);
        void Seconds(int seconds, Action other)
        {
            for (int i = 0; i < seconds; i++)
            {
                monitor.Wait(1);
                monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25), () => aircraft.Ekf(0x18), () => aircraft.Gps(3), other);
            }
        }
        string Rows() => string.Join(" | ", service.Notifications.Select(item => item.Severity + " " + item.Title));
        Seconds(30, () => aircraft.Ekf(0)); Seconds(30, second.Heartbeat);
        monitor.Select(aircraft); Seconds(14, aircraft.Heartbeat);
        Check(Rows() == "", "The first 14 s after the selection gave: " + Rows());
        Seconds(2, aircraft.Heartbeat);
        Check(Rows() == "Warning BATT1 Limits Not Loaded", "16 s after the selection, there was: " + Rows());
    }

    // The handler of NOMAD is lost. The aircraft lands, gets a new battery and arms again.
    private static void NewBatteryWithoutHandler(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(20)); monitor.Phrases();
        SetHidden(aircraft.Link, "_OnPacketReceived", null);
        var mav = aircraft.Link.MAV;
        string Seconds(int seconds)
        {
            for (int i = 0; i < seconds; i++)
            { mav.lastvalidpacket = mav.lastvalidpacket.AddSeconds(1); monitor.Wait(1); monitor.Tick(); }
            return monitor.Phrases();
        }
        string flight = Seconds(20);
        mav.cs.armed = false;
        string ground = Seconds(60);
        mav.cs.armed = true;
        string next = Seconds(60);
        Check(flight == "Flight alerts are off. Last value of Battery 1 was critical. Land now." && ground == "" &&
            next == "Flight alerts are off.",
            "A new battery without the handler said: '" + flight + "', '" + ground + "', '" + next + "'");
    }

    // The critical voltage comes after the last check.
    private static void LastVoltageBeforeClose(NotificationService service, string log)
    {
        foreach (bool closes in new[] { true, false })
        {
            var aircraft = new Aircraft { Armed = true };
            SetBattery(aircraft);
            using var monitor = new Monitor(service, aircraft);
            monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25)); monitor.Phrases();
            aircraft.Battery(20);
            if (closes) { aircraft.Port.Open = false; } else { Reconnect(aircraft); }
            monitor.Tick(); monitor.Wait(5); monitor.Tick();
            string phrases = monitor.Phrases();
            Check(phrases == LostCritical,
                "The last voltage before a " + (closes ? "close" : "fast reconnect") + " was lost: '" + phrases + "'");
        }
    }

    // Without its limits, a new voltage is compared with the critical limit before. The filter is the same as for the alarm.
    private static void VoltageWithoutLimits(NotificationService service, string log)
    {
        const string Critical = "Battery 1, limits not loaded. Last value was critical. Land now.";
        Aircraft aircraft = new Aircraft { Armed = true }, second = new Aircraft(2);
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        string Volts(double volts)
        {
            monitor.Wait(1); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(volts));
            return monitor.Phrases();
        }
        Volts(20);
        aircraft.Port.Open = false; monitor.Tick();
        Reconnect(aircraft);
        aircraft.Port.Open = true; monitor.Tick(); monitor.Phrases();
        string good = Volts(24), oneValue = Volts(20);
        Check(good + oneValue == "", "24 V, and then one value of 20 V in the filter, said: '" + good + "', '" + oneValue + "'");
        string low = "";
        for (int i = 0; i < 6; i++) { low += Volts(20); }
        Check(low == Critical, "20 V without the limits said: '" + low + "'");

        // The operator selects a different aircraft and comes back.
        monitor.Select(second); monitor.After(second.Heartbeat); monitor.Wait(30); monitor.Phrases();
        monitor.Select(aircraft);
        string back = Volts(20);
        Check(back == Critical, "The selection of a different aircraft forgot the critical battery: '" + back + "'");
        back = "";
        for (int i = 0; i < 32; i++) { back += Volts(25); } // The critical row stays for 30 s after its last phrase.
        var row = service.Notifications.Single(item => item.Title == "BATT1 Limits Not Loaded" && item.Open);
        Check(back == "" && row.Severity == NotificationSeverity.Warning,
            "25 V without the limits is still critical: " + row.Message);
    }

    // The phrase of aircraft 1 waits while aircraft 2 is lost.
    private static void PhrasesOfTwoAircraft(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        SetBattery(first);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat, () => first.Battery(20)); monitor.Phrases();
        monitor.Wait(5); monitor.Tick();
        monitor.Select(second); monitor.After(second.Heartbeat); monitor.Wait(5); monitor.Tick();
        string phrases = monitor.Phrases();
        Check(phrases == LostCritical + " | Aircraft not heard.", "The losses of two aircraft said: " + phrases);
    }

    // The selected link closes, and Mission Planner selects the second radio of the same aircraft. It has no parameters there.
    private static void SecondRadio(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft { Armed = true };
        SetBattery(first);
        using var monitor = new Monitor(service, first);
        monitor.After(first.Heartbeat, () => first.Battery(20)); monitor.Phrases();
        first.Port.Open = false;
        monitor.Select(second);
        string lost = monitor.Phrases();
        monitor.After(second.Heartbeat, () => second.Battery(20));
        string rows = AlertRows(service, NotificationCategory.Link), phrases = monitor.Phrases();
        Check(lost == LostCritical && rows == "Critical Aircraft 1 Not Heard | Info Aircraft 1 Heard Again" &&
            phrases == "Battery 1, limits not loaded. Last value was critical. Land now.",
            "The change to the second radio gave: " + rows + " / " + lost + " / " + phrases);
    }

    // Mission Planner connects again between two checks, and then the aircraft is silent.
    private static void FastReconnect(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(6));
        Reconnect(aircraft);
        monitor.Tick(); monitor.Lose();
        string rows = AlertRows(service, NotificationCategory.Link);
        Check(rows == "Critical Aircraft 1 Not Heard", "A silent aircraft after a fast reconnect gave: " + rows);
    }

    private static void CriticalRow(NotificationService service, string log)
    {
        void Add(NotificationSeverity severity) => service.AddNotification(severity, NotificationCategory.Link, "Loss", "Fixture", atOnce: true);
        Add(NotificationSeverity.Critical); Add(NotificationSeverity.Warning); Add(NotificationSeverity.Warning);
        string rows = AlertRows(service, NotificationCategory.Link);
        Check(rows == "Critical Loss | Warning Loss", "A warning replaced a critical row, or its own row stayed: " + rows);
    }

    // One subscription for each link object, also after many selections, and packets from another thread.
    private static void PacketThreads(NotificationService service, string log)
    {
        Aircraft first = new Aircraft { Armed = true }, second = new Aircraft(2) { Armed = true };
        using var monitor = new Monitor(service, first);
        int Handlers(Aircraft aircraft) => ((EventHandler<MAVLink.MAVLinkMessage>)HiddenField(aircraft.Link, "_OnPacketReceived"))
            .GetInvocationList().Count(handler => handler.Method.DeclaringType.Assembly == typeof(NOMADConfig).Assembly);
        bool stop = false;
        Exception failure = null;
        int sent = 0;
        var reader = new Thread(() =>
        {
            try
            {
                while (!Volatile.Read(ref stop))
                {
                    foreach (var aircraft in new[] { first, second }) { aircraft.Heartbeat(); aircraft.Ekf(0x18); aircraft.Battery(25); }
                    sent++;
                }
            }
            catch (Exception error) { failure = error; }
        }) { IsBackground = true };
        reader.Start();
        try
        {
            Check(SpinWait.SpinUntil(() => Volatile.Read(ref sent) > 0, 10000), "The packet thread did not send.");
            for (int i = 0; i < 100; i++)
            {
                int start = Volatile.Read(ref sent);
                monitor.Select(i % 2 == 0 ? second : first); monitor.Tick();
                Check(SpinWait.SpinUntil(() => Volatile.Read(ref sent) != start, 10000), "The packets stopped at selection " + i + ".");
            }
            service.Dispose();
            int before = Volatile.Read(ref sent);
            Check(SpinWait.SpinUntil(() => Volatile.Read(ref sent) > before + 10, 10000),
                "The packets stopped at the end of the service.");
        }
        finally { Volatile.Write(ref stop, true); }
        Check(reader.Join(10000) && failure == null, "The packet thread failed: " + failure);
        Check(Handlers(first) == 1 && Handlers(second) == 1,
            "NOMAD has " + Handlers(first) + " and " + Handlers(second) + " handlers, not one.");
        Check(!service.Notifications.Any(item => item.Title.Contains("failed")),
            "A packet gave a failure: " + service.Notifications.FirstOrDefault()?.Message);

        int rows = service.Notifications.Count;
        monitor.Lose();
        Check(service.Notifications.Count == rows, "A check after the end of the service gave an alert.");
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
            service.Notifications[0].Message == "The connection on COM9 closed while system 1 was armed.",
            "The connection closed in flight, and the rows are: " + Rows());
        aircraft.Port.Open = true;
        monitor.Tick(); monitor.After(aircraft.Heartbeat);
        Check(Rows().EndsWith(" | Info Aircraft 1 Heard Again"), "The new connection did not end the alert: " + Rows());

        service.ClearAll();
        aircraft.Armed = false;
        monitor.After(aircraft.Heartbeat);
        aircraft.Port.Open = false; monitor.Tick();
        Check(Rows() == "", "A disconnect of a disarmed aircraft gave an alert: " + Rows());

        aircraft.Port.Open = true; monitor.After(aircraft.Heartbeat); monitor.Lose();
        bool shown = service.Notifications.Any(item => item.Open);
        aircraft.Port.Open = false; monitor.Tick();
        Check(shown && !service.Notifications.Any(item => item.Open), "The row of an aircraft that was off stays open after the disconnect.");
        service.ClearAll();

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
        Check(service.Notifications.Count == 0,
            "The playback of a log gave a flight alert: " + service.Notifications.FirstOrDefault()?.Title);
        aircraft.Link.logreadmode = false;
        monitor.Tick(); // The selection starts with a check. A message before it does not count.
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(15), () => aircraft.Ekf(0));
        bool Told(string title) => service.Notifications.Any(item => item.Title == title);
        Check(Told("BATT1 Critical") && Told("EKF Position Unavailable"),
            "The same messages without a playback gave no alert, so this case proves nothing.");
        monitor.Lose(); monitor.Phrases();
        aircraft.Port.Open = false; aircraft.Link.logreadmode = true;
        monitor.Lose();
        Check(monitor.Phrases() == "" && !service.Notifications.Any(item => item.Open), "The loss is still told in a log playback.");
    }

    // Mission Planner keeps the last values. A card must not show them as the state of now.
    private static void StaleCards(NotificationService service, string log)
    {
        var aircraft = new Aircraft { Armed = true };
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        using var view = new NOMADDashboardView(new NOMADConfig(), null, CancellationToken.None);
        var theme = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.WpfTheme", true);
        object Brush(string name) => theme.GetProperty(name, HiddenStatic | System.Reflection.BindingFlags.Public).GetValue(null);
        System.Windows.Controls.TextBlock Card(string name) => (System.Windows.Controls.TextBlock)HiddenField(view, name);
        string Cards()
        {
            CallHidden(view, "UpdateDataCore");
            return string.Join(" | ", new[] { "_lblFlightMode", "_lblGpsFix", "_lblBattery" }.Select(name =>
                (ReferenceEquals(Card(name).Foreground, Brush("SecondaryText")) ? "" : "COLOR ") + Card(name).Text));
        }
        const string None = "Unknown | Unknown | Unknown";
        string start = string.Join(" | ", new[] { "_lblFlightMode", "_lblGpsFix", "_lblBattery" }.Select(name => Card(name).Text));
        Check(start == None && Cards() == None, "Before the first packet, the cards show: " + start + ", then " + Cards());
        aircraft.Port.Open = false;
        Check(Cards() == "Not connected | Unknown | Unknown", "Without a connection, the cards show: " + Cards());
        aircraft.Port.Open = true;
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3, 17), () => aircraft.Battery(25));
        string live = Cards();
        Check(!live.Contains("ARMED") && live.EndsWith(" | COLOR 3D Fix (17 sats) | COLOR 25.0V") && live.StartsWith("COLOR "),
            "The cards of a live aircraft show: " + live);

        monitor.Wait(15); monitor.After(aircraft.Heartbeat, () => aircraft.Battery(25));
        string stopped = Cards();
        Check(stopped.Contains(" | Unknown · last 3D Fix (17 sats) | COLOR 25.0V") &&
            service.Notifications[0].Title == "GPS No Data", "Only the GPS message stopped, and the cards show: " + stopped);
        monitor.Wait(15); monitor.After(() => aircraft.Gps(3, 17), () => aircraft.Battery(25));
        string mode = Cards().Split('|')[0];
        Check(mode.StartsWith("Unknown"), "Only the heartbeat stopped, and the flight mode card shows: " + mode);

        var mav = aircraft.Link.MAV;
        var last = mav.lastvalidpacket = DateTime.UtcNow.AddSeconds(-10);
        string time = last.ToLocalTime().ToString("HH:mm:ss");
        const string Old = " | Unknown · last 3D Fix (17 sats) | Unknown · last 25.0V";
        string silent = Cards();
        Check(silent.StartsWith("Not heard since " + time + " · last ") && silent.EndsWith(Old), "10 s after the last packet, the cards show: " + silent);
        // The operator selects a different aircraft. Until the next check, the messages are still those of the old one.
        mav.lastvalidpacket = DateTime.UtcNow;
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3, 17), () => aircraft.Battery(25));
        Check(Cards().EndsWith("COLOR 25.0V"), "The aircraft is not live again: " + Cards());
        // The header says nothing about a log playback, so this card shows the arm state of the log.
        aircraft.Link.logreadmode = true; string playback = Cards(); aircraft.Link.logreadmode = false;
        Check(playback.Split('|')[0].EndsWith(" · ARMED ") && !Cards().Contains("ARMED"),
            "The cards of a log playback show: " + playback + ", and after it: " + Cards());
        byte id = mav.sysid;
        mav.sysid = 9;
        string other = Cards();
        mav.sysid = id;
        Check(other.EndsWith(Old), "The values of a different aircraft show as live: " + other);
        mav.lastvalidpacket = last;
        aircraft.Port.Open = false;
        string closed = Cards();
        Check(closed.StartsWith("Not connected · last data " + time) && closed.EndsWith(Old), "After the disconnect, the cards show: " + closed);
        mav.lastvalidpacket = DateTime.UtcNow;
        Check(Cards().EndsWith(Old), "A disconnect in the first 5 s shows live values: " + Cards());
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
