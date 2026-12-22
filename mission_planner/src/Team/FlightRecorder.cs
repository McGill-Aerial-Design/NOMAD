// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using MissionPlanner;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    internal struct FlightSample
    {
        private const double FreshSeconds = 3.5;
        internal DateTimeOffset Now;
        // LinkOpen is for all connections of Mission Planner. Connected is for the connection of this aircraft.
        internal bool LinkOpen, Connected, Simulated;
        // From a new heartbeat, or null. Mission Planner shows "disarmed" before the first heartbeat.
        internal bool? Armed, AnyArmed;
        internal int Vehicle;
        internal string Mode, Firmware, TelemetryLog;
        internal double AltitudeM, BatteryV;

        // recorded: the flight that NOMAD records now, or null for the selected aircraft.
        internal static FlightSample Read(IReadOnlyCollection<MAVLinkInterface> connections, MAVLinkInterface selected,
            FlightItem recorded)
        {
            var sample = new FlightSample { Now = DateTimeOffset.Now };
            foreach (var connection in connections.Where(IsOpen))
            {
                sample.LinkOpen = true;
                foreach (var other in connection.MAVlist)
                {
                    if (!IsSimulated(other) && IsArmed(other) is bool armed)
                    { sample.AnyArmed = armed || sample.AnyArmed == true; }
                }
            }
            if (recorded != null)
            {
                selected = connections.FirstOrDefault(connection => IsOpen(connection) &&
                    LogPath(connection.logfile) == recorded.TelemetryLog)
                    ?? selected;
            }
            if (!IsOpen(selected)) { return sample; }
            var mav = recorded == null ? selected.MAV : selected.MAVlist[recorded.Vehicle >> 8, recorded.Vehicle & 255];
            if (mav?.cs == null) { return sample; }
            sample.Connected = true; sample.Armed = IsArmed(mav); sample.Mode = mav.cs.mode ?? "";
            sample.Vehicle = mav.sysid << 8 | mav.compid;
            sample.Simulated = IsSimulated(mav);
            sample.Firmware = mav.VersionString ?? "";
            sample.AltitudeM = mav.cs.alt / CurrentState.multiplieralt; sample.BatteryV = mav.cs.battery_voltage;
            sample.TelemetryLog = LogPath(selected.logfile);
            return sample;
        }

        private static bool IsOpen(MAVLinkInterface connection) => connection?.BaseStream?.IsOpen == true &&
            !connection.logreadmode;

        // Only a simulated ArduPilot has it.
        private static bool IsSimulated(MAVState mav) => mav.param.ContainsKey("SIM_SPEEDUP");

        private static bool? IsArmed(MAVState mav)
        {
            var packet = mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
            if (packet == null || Math.Abs((DateTime.UtcNow - packet.rxtime).TotalSeconds) > FreshSeconds)
            { return null; }
            var heartbeat = packet.ToStructure<MAVLink.mavlink_heartbeat_t>();
            // Ground stations and cameras are not aircraft, and some of them set the armed bit.
            if (heartbeat.autopilot == (byte)MAVLink.MAV_AUTOPILOT.INVALID) { return null; }
            return (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
        }

        // Mission Planner keeps only the stream. The name of the newest file is not safe: two
        // windows can log at the same time.
        internal static string LogPath(BufferedStream log) => (log == null ? null : typeof(BufferedStream)
            .GetField("_stream", BindingFlags.Instance | BindingFlags.NonPublic)?.GetValue(log) as FileStream)?.Name ??
                "";
    }

    // Makes one record for each flight. A flight is from arm to disarm. Reads only, and sends nothing to the aircraft.
    internal sealed class FlightRecorder : IDisposable
    {
        private static readonly TimeSpan SavePeriod = TimeSpan.FromSeconds(15);
        private const double RearmSeconds = 10, MaxStepSeconds = 5;
        internal const int ShortestFlightSeconds = 30;
        internal const string Disarmed = "Disarmed";
        private const double GroundAltitudeM = 2;
        private static readonly HashSet<string> _toldEnds = new HashSet<string>();
        private FlightItem _flight;
        // Another Mission Planner window can see that this flight is not finished.
        private FileStream _inUse;
        private DateTimeOffset _now, _lastSample, _lastSave;
        private double _armedSeconds;
        private double? _disarmedSeconds;
        internal bool Recording => _flight != null;
        internal FlightItem Flight => _flight;

        // Mission Planner closed during these flights.
        internal static void CloseUnfinished()
        {
            // One bad record must not stop the other flights.
            foreach (string folder in FlightLog.LockedFolders())
            { Guard.Try("Lock of flight record " + Path.GetFileName(folder), () => DeleteOldLock(folder), TellEnd); }
            foreach (var item in FlightLog.List().Where(item => item.State == FlightState.Recording))
            {
                Guard.Try("End of flight record " + Path.GetFileName(item.Folder), () => CloseUnfinished(item.Folder),
                    (name, error) =>
                    {
                        FlightLog.SetProblem(item, "The flight ended, but NOMAD cannot save this. " +
                            ErrorText.WithoutFolders(error.GetBaseException().Message));
                        TellEnd(name, error);
                    });
            }
        }

        // After a power loss, the lock file stays without an owner. To open it and close it deletes it.
        private static void DeleteOldLock(string folder)
        {
            try { Use(folder).Dispose(); FlightLog.DeniedLocks.TryRemove(folder, out _); }
            catch (IOException) { } // Its owner records now.
            catch (UnauthorizedAccessException)
            {
                // Windows also denies the access for a moment while it deletes the file.
                if (!File.Exists(Path.Combine(folder, FlightLog.LockFile))) { return; }
                FlightLog.DeniedLocks[folder] = true;
                throw;
            }
        }

        // Each send tries again, so the operator gets each record and cause one time.
        private static void TellEnd(string name, Exception error)
        {
            lock (_toldEnds)
            { if (!_toldEnds.Add(ErrorText.Key(name + ": " + error.GetBaseException().Message))) { return; } }
            Guard.Notify(name, error);
        }

        private static void CloseUnfinished(string folder)
        {
            FileStream inUse;
            try { inUse = Use(folder); }
            // Another window records it now.
            catch (IOException error) when (FlightLog.IsInUse(error))
            { Log.Info("Flight record " + Path.GetFileName(folder) + " stays open: " + error.Message); return; }
            using (inUse)
            {
                // Its window can have closed the record after the list was read.
                var newest = FlightLog.Load(folder);
                if (newest.State != FlightState.Recording) { return; }
                // The last save can be this old. The telemetry log has the rest.
                newest.Record.End += SavePeriod + TimeSpan.FromSeconds(MaxStepSeconds);
                newest.Closed += SavePeriod;
                Close(newest, "Mission Planner closed", FlightState.Waiting);
            }
        }

        private static FileStream Use(string folder) => new FileStream(Path.Combine(folder, FlightLog.LockFile),
            FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None, 1, FileOptions.DeleteOnClose);

        internal void Update(FlightSample sample, NOMADConfig config)
        {
            _now = sample.Now;
            if (_flight != null && (!sample.Connected || sample.TelemetryLog != _flight.TelemetryLog))
            { Finish("The connection closed"); return; }
            if (_flight == null)
            {
                if (sample.Armed == true && !sample.Simulated) { Start(sample, config); }
                return;
            }
            // The parameters of a simulator can come after its first heartbeat.
            if (sample.Simulated) { Close(_flight, "Simulated", FlightState.Discarded); Release(); return; }
            if (sample.Armed == null) { SaveSometimes(); return; } // The radio link is lost. The aircraft can still fly.
            var record = _flight.Record;
            // The clock of a laptop can go back when it gets internet time.
            double step = Math.Max(0, (sample.Now - _lastSample).TotalSeconds);
            _lastSample = sample.Now;
            if (step > MaxStepSeconds) { _lastSave = default; } // The link is back: save the new end now.
            if (sample.Now < record.Start) { record.Start = sample.Now; }
            if (sample.Armed == false)
            {
                _disarmedSeconds = _disarmedSeconds == null ? 0 : _disarmedSeconds + step;
                if (_disarmedSeconds == 0) { AddEnd(sample); }
                if (_disarmedSeconds >= RearmSeconds) { Finish(Disarmed); } else { SaveSometimes(); }
                return;
            }
            _disarmedSeconds = null;
            _armedSeconds += Math.Min(step, MaxStepSeconds); // A pause of this computer is not flight time.
            record.ArmedSeconds = (int)_armedSeconds;
            AddEnd(sample);
            record.MaxAltitudeM = Math.Round(Math.Max(record.MaxAltitudeM, sample.AltitudeM), 1);
            AddMode(record, sample);
            SaveSometimes();
        }

        // After a crash of Mission Planner, the last save is all that NOMAD knows about the time of the disconnect.
        private void SaveSometimes()
        {
            if ((_now - _lastSave).Duration() < SavePeriod) { return; }
            _flight.Closed = _now; FlightLog.Save(_flight); _lastSave = _now;
        }

        private void Start(FlightSample sample, NOMADConfig config)
        {
            string id = Guid.NewGuid().ToString("N").Substring(0, 6);
            var flight = new FlightItem
            {
                TelemetryLog = sample.TelemetryLog, Vehicle = sample.Vehicle, Closed = sample.Now,
                Folder = Path.Combine(FlightLog.Root, sample.Now.ToString("yyyyMMdd-HHmmss-",
                    CultureInfo.InvariantCulture) + id),
                Record = new FlightRecord
                {
                    Id = id, AircraftName = config.AircraftName, SystemId = sample.Vehicle >> 8,
                    NomadVersion = NomadRelease.Version, Firmware = sample.Firmware,
                    Start = sample.Now, End = sample.Now, BatteryStartV = Math.Round(sample.BatteryV, 2),
                    BatteryEndV = Math.Round(sample.BatteryV, 2),
                },
            };
            AddMode(flight.Record, sample);
            Directory.CreateDirectory(flight.Folder);
            FileStream inUse = null;
            try
            {
                inUse = Use(flight.Folder);
                try
                {
                    NOMADConfig.WriteAtomically(Path.Combine(flight.Folder, FlightLog.ProfileFile),
                        JsonConvert.SerializeObject(TeamProfiles.Share(config).Profile, Formatting.Indented),
                            keepBackup: false);
                }
                catch (FormatException error) { flight.Record.Missing.Add("NOMAD profile: " + error.Message); }
                FlightLog.Save(flight);
            }
            // The next sample tries again.
            catch
            {
                inUse?.Dispose();
                // The operator sees the first error. A folder that stays has no flight record, so nothing sends it.
                Guard.Try("Delete of an empty flight record", () => Directory.Delete(flight.Folder, true),
                    Guard.LogOnly);
                throw;
            }
            _disarmedSeconds = null; _armedSeconds = 0; _lastSample = _lastSave = sample.Now;
            _flight = flight; _inUse = inUse;
        }

        private void AddEnd(FlightSample sample)
        {
            var record = _flight.Record;
            if (sample.Now > record.End) { record.End = sample.Now; }
            record.BatteryEndV = Math.Round(sample.BatteryV, 2);
        }

        private static void AddMode(FlightRecord record, FlightSample sample)
        {
            var modes = record.Modes;
            if (modes.Count > 0 && modes[modes.Count - 1].EndsWith(" " + sample.Mode) || modes.Count >= 500) { return; }
            var time = sample.Now - record.Start;
            modes.Add(((int)time.TotalMinutes).ToString("00", CultureInfo.InvariantCulture) + ":" +
                time.Seconds.ToString("00", CultureInfo.InvariantCulture) + " " + sample.Mode);
        }

        // If a file cannot be written, the flight stays open and the next sample tries again.
        internal void Finish(string reason)
        {
            if (_flight == null) { return; }
            bool disarmed = _disarmedSeconds != null;
            // A short arm on the bench is not a flight. A crash soon after takeoff is.
            bool bench = disarmed && _armedSeconds < ShortestFlightSeconds &&
                _flight.Record.MaxAltitudeM < GroundAltitudeM;
            _flight.Closed = _now;
            Close(_flight, disarmed ? Disarmed : reason, bench ? FlightState.Discarded : FlightState.Waiting);
            Release();
        }

        private void Release() { _flight = null; _inUse?.Dispose(); _inUse = null; }

        // An unfinished flight stays on the disk as "Recording", and CloseUnfinished closes it.
        public void Dispose() { Release(); }

        private static void Close(FlightItem flight, string reason, FlightState state)
        {
            flight.Record.EndReason = reason; flight.State = state;
            try { FlightLog.Save(flight); }
            // The aircraft can arm again before the next try.
            catch { flight.Record.EndReason = ""; flight.State = FlightState.Recording; throw; }
        }
    }
}
