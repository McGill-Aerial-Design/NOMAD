// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Diagnostics;
using System.Linq;
using System.Runtime.Remoting.Messaging;
using System.Runtime.Remoting.Proxies;
using System.Threading;
using MissionPlanner.Comms;
using NOMAD.MissionPlanner;

// The flight alerts tell each change to a worse state at once, and they do not repeat old values of a silent aircraft.
internal static partial class PluginUiTests
{
    // A port that is open and has no data. It accepts each call.
    private sealed class OpenPort : RealProxy
    {
        internal OpenPort() : base(typeof(ICommsSerial)) { }

        public override IMessage Invoke(IMessage message)
        {
            var call = (IMethodCallMessage)message;
            var type = ((System.Reflection.MethodInfo)call.MethodBase).ReturnType;
            object result = call.MethodName == "get_IsOpen" ? true :
                type.IsValueType && type != typeof(void) ? Activator.CreateInstance(type) : null;
            return new ReturnMessage(result, null, 0, call.LogicalCallContext, call);
        }
    }

    // The selected aircraft of Mission Planner with an open port, and the check that the timer runs each second.
    private sealed class MonitoredAircraft : IDisposable
    {
        private const System.Reflection.BindingFlags Static = HiddenStatic;
        private readonly NotificationService _service;
        private readonly global::MissionPlanner.MAVLinkInterface _previous = global::MissionPlanner.MainV2.comPort;
        private readonly bool _sound = AudioAlerts.Enabled, _speech = AudioAlerts.SpeechEnabled;
        private readonly object _worker = Audio("_speechWorker").GetValue(null);
        internal readonly global::MissionPlanner.MAVLinkInterface Port = new global::MissionPlanner.MAVLinkInterface
            { sysidcurrent = 1, compidcurrent = 1, BaseStream = (ICommsSerial)new OpenPort().GetTransparentProxy() };
        internal readonly global::MissionPlanner.CurrentState State;

        private static System.Reflection.FieldInfo Audio(string name) => typeof(AudioAlerts).GetField(name, Static);

        internal MonitoredAircraft(NotificationService service)
        {
            _service = service;
            State = Port.MAV.cs;
            global::MissionPlanner.MainV2.comPort = Port;
            AudioAlerts.Enabled = AudioAlerts.SpeechEnabled = false;
            Check(State.connected, "The fixture has no open connection.");
            Silent(); // This check stores the first state.
        }

        // One second with a packet, and one without.
        internal void Second()
        {
            Port.MAV.lastvalidpacket = Port.MAV.lastvalidpacket == default ? DateTime.UtcNow : Port.MAV.lastvalidpacket.AddSeconds(1);
            Silent();
        }

        internal void Silent() => CallHidden(_service, "MonitorTimer_Elapsed", null, null);

        // In place of a wait of 40 s: the cooldowns and the age of the last packet.
        internal void Wait()
        {
            ((IDictionary)HiddenField(_service, "_lastNotificationTime")).Clear();
            ((IDictionary)HiddenField(_service, "_lastBatterySpeechTicks")).Clear();
            SetHidden(_service, "_packetTicks", Stopwatch.GetTimestamp() - 40 * Stopwatch.Frequency);
        }

        internal void Ekf(int flags)
        {
            var report = new MAVLink.mavlink_ekf_status_report_t { flags = (ushort)flags };
            Port.MAV.addPacket(new MAVLink.MAVLinkMessage(new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(
                MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT, report, false, 1, 1)));
            State.ekfflags = flags;
            Second();
        }

        internal void CriticalBattery()
        {
            State.battery_voltage = 10;
            foreach (var (name, value) in new[] { ("BATT_MONITOR", 4.0), ("BATT_CRT_VOLT", 20.4) })
            { Port.MAV.param.Add(new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
        }

        // Runs the action and returns the phrases that it gave to the voice. The voice and the beep themselves stay silent.
        internal string[] Phrases(Action action)
        {
            var queue = (ICollection)Audio("_speechQueue").GetValue(null);
            var played = (IDictionary)Audio("_lastPlayed").GetValue(null);
            Audio("_speechWorker").SetValue(null, new Thread(() => { })); // Never starts, so the queue keeps its phrases.
            played[AlertKind.BatteryCritical] = Stopwatch.GetTimestamp() + 3600 * Stopwatch.Frequency;
            AudioAlerts.Enabled = AudioAlerts.SpeechEnabled = true;
            try
            {
                action();
                return queue.Cast<object>().Select(item => (string)item.GetType().GetField("Text").GetValue(item)).ToArray();
            }
            finally
            {
                AudioAlerts.Enabled = AudioAlerts.SpeechEnabled = false;
                queue.GetType().GetMethod("Clear").Invoke(queue, null);
                played.Remove(AlertKind.BatteryCritical);
                Audio("_speechWorker").SetValue(null, _worker);
            }
        }

        public void Dispose()
        {
            global::MissionPlanner.MainV2.comPort = _previous;
            AudioAlerts.Enabled = _sound; AudioAlerts.SpeechEnabled = _speech;
        }
    }

    private static string AlertRows(NotificationService service, NotificationCategory category) => string.Join(" | ",
        service.Notifications.Reverse().Where(item => item.Category == category).Select(item => item.Severity + " " + item.Title));

    private static void FirstEkfReport(NotificationService service, string log)
    {
        const string changed = "EKF Position Validity Changed";
        using var flight = new MonitoredAircraft(service);
        string Rows() => AlertRows(service, NotificationCategory.EKF);
        flight.Second(); // Mission Planner has the flags 0 before the first report.
        flight.Ekf(0x18);
        Check(Rows() == "", "A connection to an aircraft with a position gave an alert: " + Rows());
        flight.Ekf(0x10); flight.Ekf(0x08); flight.Ekf(0x18);
        Check(Rows() == "Warning " + changed + " | Warning " + changed + " | Info " + changed,
            "A part of the position that is lost must give a warning, and its return must not: " + Rows());
    }

    private static void EkfPositionLosses(NotificationService service, string log)
    {
        const string lost = "Critical EKF Position Unavailable";
        using var flight = new MonitoredAircraft(service);
        string Rows() => AlertRows(service, NotificationCategory.EKF);
        flight.Ekf(0x18);
        flight.Ekf(0); flight.Ekf(0);
        Check(Rows().EndsWith(lost) && !Rows().EndsWith(lost + " | " + lost), "A lost position must give one alert: " + Rows());
        flight.Ekf(0x18);
        flight.Ekf(0);
        Check(Rows().EndsWith(lost), "The second loss of the position is not the newest row: " + Rows());
    }

    private const string FixWorse = "Warning GPS Fix Degraded", FixBetter = "Info GPS Fix Improved";

    private static void GpsFixLosses(NotificationService service, string log)
    {
        using var flight = new MonitoredAircraft(service);
        flight.State.satcount = 12;
        foreach (int fix in new[] { 3, 1, 3, 1, 1 }) { flight.State.gpsstatus = fix; flight.Second(); }
        string rows = AlertRows(service, NotificationCategory.GPS);
        Check(rows.EndsWith(FixWorse + " | " + FixBetter + " | " + FixWorse) &&
            service.Notifications[0].Message == "GPS changed from 3D Fix to No Fix",
            "The second loss of the fix is not the newest row: " + rows);
    }

    private static void SmallFixChanges(NotificationService service, string log)
    {
        using var flight = new MonitoredAircraft(service);
        flight.State.satcount = 12;
        string Rows() => AlertRows(service, NotificationCategory.GPS);
        void Fix(int fix) { flight.State.gpsstatus = fix; flight.Second(); }
        Fix(6); flight.Wait(); service.ClearAll();
        for (int i = 0; i < 5; i++) { Fix(5); Fix(6); }
        Fix(5); Fix(5);
        Check(Rows() == FixWorse + " | " + FixBetter, "An RTK fix that changes each second repeats its alerts: " + Rows());
        flight.Wait(); Fix(5);
        Check(Rows() == FixWorse + " | " + FixBetter + " | " + FixWorse,
            "A change that the cooldown dropped was never told: " + Rows());
    }

    private static void SilentAircraft(NotificationService service, string log)
    {
        using var flight = new MonitoredAircraft(service);
        string Rows() => AlertRows(service, NotificationCategory.Link);
        int batteries = 0, losses = 0;
        service.NotificationAdded += (sender, args) =>
        {
            batteries += args.Notification.Category == NotificationCategory.Battery ? 1 : 0;
            losses += args.Notification.Title == "Aircraft Not Heard" ? 1 : 0;
        };
        flight.Wait(); flight.Silent();
        Check(Rows() == "", "A port that never had an aircraft gave a loss: " + Rows());

        flight.State.armed = true;
        flight.CriticalBattery();
        var phrases = flight.Phrases(flight.Second);
        Check(batteries == 1 && phrases.Any(phrase => phrase.StartsWith("Battery 1 critical")),
            "A critical battery gave no alert: " + string.Join(" | ", phrases));
        flight.Silent();
        Check(losses == 0, "One second without a packet is not a loss.");
        phrases = flight.Phrases(() => { for (int i = 0; i < 3; i++) { flight.Wait(); flight.Silent(); } });
        Check(batteries == 1 && !phrases.Any(phrase => phrase.StartsWith("Battery")),
            "The battery alarm repeats old values of a silent aircraft: " + string.Join(" | ", phrases));
        Check(losses == 1 && Rows() == "Critical Aircraft Not Heard" && phrases.SequenceEqual(new[] { "Aircraft not heard." }),
            "The loss of an armed aircraft must give one critical alert and one phrase: " + Rows() + " / " + string.Join(" | ", phrases));

        flight.Second();
        Check(Rows() == "Info Aircraft Heard Again" && batteries == 2, "The return of the aircraft did not start the alerts again: " + Rows());

        flight.State.armed = false;
        phrases = flight.Phrases(() => { flight.Wait(); flight.Silent(); });
        Check(losses == 2 && Rows() == "Warning Aircraft Not Heard" && phrases.Length == 0,
            "An aircraft that is off after a landing must give one warning without a voice: " + Rows());
    }

    private static void LogPlayback(NotificationService service, string log)
    {
        using var flight = new MonitoredAircraft(service);
        flight.CriticalBattery();
        flight.State.armed = true;
        flight.Port.logreadmode = true;
        flight.Second(); flight.Second();
        flight.Wait(); flight.Silent();
        Check(service.Notifications.Count == 0, "The playback of a log gave a flight alert: " + service.Notifications.FirstOrDefault()?.Title);
    }
}
