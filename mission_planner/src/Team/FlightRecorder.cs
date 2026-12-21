// SPDX-License-Identifier: Apache-2.0
using System;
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
        internal DateTimeOffset Now;
        internal bool Connected, Armed, Simulated;
        internal string Mode, Firmware, TelemetryLog;
        internal double AltitudeM, BatteryV;

        internal static FlightSample Read(MAVLinkInterface connection)
        {
            var sample = new FlightSample { Now = DateTimeOffset.Now };
            if (connection?.BaseStream?.IsOpen != true || connection.logreadmode || connection.MAV?.cs == null) { return sample; }
            var state = connection.MAV.cs;
            sample.Connected = true; sample.Armed = state.armed; sample.Mode = state.mode ?? "";
            sample.Simulated = connection.MAV.param.ContainsKey("SIM_SPEEDUP"); // Only a simulated ArduPilot has it.
            sample.Firmware = connection.MAV.VersionString ?? "";
            sample.AltitudeM = state.alt / CurrentState.multiplieralt; sample.BatteryV = state.battery_voltage;
            sample.TelemetryLog = LogPath(connection.logfile);
            return sample;
        }

        // Mission Planner keeps only the stream. The name of the newest file is not safe: two windows can log at the same time.
        internal static string LogPath(BufferedStream log) => (log == null ? null : typeof(BufferedStream)
            .GetField("_stream", BindingFlags.Instance | BindingFlags.NonPublic)?.GetValue(log) as FileStream)?.Name ?? "";
    }

    // Makes one record for each flight. A flight is from arm to disarm. Reads only, and sends nothing to the aircraft.
    internal sealed class FlightRecorder
    {
        private static readonly TimeSpan Rearm = TimeSpan.FromSeconds(10), MaxStep = TimeSpan.FromSeconds(5);
        private static readonly TimeSpan SavePeriod = TimeSpan.FromSeconds(15);
        internal const int ShortestFlightSeconds = 30;
        private FlightItem _flight;
        // Another Mission Planner window can see that this flight is not finished.
        private FileStream _inUse;
        private DateTimeOffset _lastSample, _lastSave;
        private DateTimeOffset? _disarmed;
        private double _armedSeconds;
        internal bool Recording => _flight != null;

        // Mission Planner closed during these flights.
        internal static void CloseUnfinished()
        {
            foreach (var item in FlightLog.List().Where(item => item.State == FlightState.Recording))
            {
                try { Use(item).Dispose(); }
                catch (IOException) { continue; } // Another window records it now.
                Close(item, "Mission Planner closed");
            }
        }

        private static FileStream Use(FlightItem item) => new FileStream(Path.Combine(item.Folder, "recording.lock"),
            FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None, 1, FileOptions.DeleteOnClose);

        internal void Update(FlightSample sample, NOMADConfig config)
        {
            if (_flight != null && (!sample.Connected || sample.TelemetryLog != _flight.TelemetryLog)) { Finish("The connection closed"); }
            if (_flight == null)
            {
                if (sample.Connected && sample.Armed && !sample.Simulated) { Start(sample, config); }
                return;
            }
            var record = _flight.Record;
            var step = sample.Now - _lastSample;
            _lastSample = sample.Now;
            if (!sample.Armed)
            {
                if (_disarmed == null) { _disarmed = sample.Now; record.End = sample.Now; record.BatteryEndV = Math.Round(sample.BatteryV, 2); }
                if (sample.Now - _disarmed >= Rearm) { Finish("Disarmed"); }
                return;
            }
            _disarmed = null;
            // A pause of this computer is not flight time.
            if (step > TimeSpan.Zero) { _armedSeconds += Math.Min(step.TotalSeconds, MaxStep.TotalSeconds); }
            record.ArmedSeconds = (int)_armedSeconds;
            record.End = sample.Now; record.BatteryEndV = Math.Round(sample.BatteryV, 2);
            record.MaxAltitudeM = Math.Round(Math.Max(record.MaxAltitudeM, sample.AltitudeM), 1);
            AddMode(sample);
            if (sample.Now - _lastSave >= SavePeriod) { FlightLog.Save(_flight); _lastSave = sample.Now; }
        }

        private void Start(FlightSample sample, NOMADConfig config)
        {
            string id = Guid.NewGuid().ToString("N").Substring(0, 6);
            var flight = new FlightItem
            {
                TelemetryLog = sample.TelemetryLog,
                Folder = Path.Combine(FlightLog.Root, sample.Now.ToString("yyyyMMdd-HHmmss-", CultureInfo.InvariantCulture) + id),
                Record = new FlightRecord
                {
                    Id = id, AircraftName = config.AircraftName, NomadVersion = NomadRelease.Version, Firmware = sample.Firmware,
                    Start = sample.Now, End = sample.Now, BatteryStartV = Math.Round(sample.BatteryV, 2), BatteryEndV = Math.Round(sample.BatteryV, 2),
                },
            };
            Directory.CreateDirectory(flight.Folder);
            _inUse = Use(flight);
            try
            {
                NOMADConfig.WriteAtomically(Path.Combine(flight.Folder, FlightLog.ProfileFile),
                    JsonConvert.SerializeObject(TeamProfiles.Share(config).Profile, Formatting.Indented), keepBackup: false);
            }
            catch (FormatException error) { flight.Record.Missing.Add("NOMAD profile: " + error.Message); }
            _disarmed = null; _armedSeconds = 0; _lastSample = _lastSave = sample.Now;
            _flight = flight;
            AddMode(sample);
            FlightLog.Save(flight);
        }

        private void AddMode(FlightSample sample)
        {
            var modes = _flight.Record.Modes;
            if (modes.Count > 0 && modes[modes.Count - 1].EndsWith(" " + sample.Mode) || modes.Count >= 500) { return; }
            var time = sample.Now - _flight.Record.Start;
            modes.Add(((int)time.TotalMinutes).ToString("00", CultureInfo.InvariantCulture) + ":" + time.Seconds.ToString("00", CultureInfo.InvariantCulture) + " " + sample.Mode);
        }

        internal void Finish(string reason)
        {
            var flight = _flight;
            _flight = null;
            _inUse?.Dispose(); _inUse = null;
            if (flight != null) { Close(flight, reason); }
        }

        // A short arm on the bench is not a flight.
        private static void Close(FlightItem flight, string reason)
        {
            if (flight.Record.ArmedSeconds < ShortestFlightSeconds) { Directory.Delete(flight.Folder, true); return; }
            flight.Record.EndReason = reason;
            flight.State = FlightState.Waiting;
            FlightLog.Save(flight);
        }
    }
}
