// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using MissionPlanner;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;

internal static partial class TeamTests
{
    private static readonly DateTimeOffset Noon = new DateTimeOffset(2027, 2, 14, 12, 0, 0, TimeSpan.FromHours(-5));

    private static byte[] Entry(DateTimeOffset time, int message, byte marker, bool signed = false, bool second = true)
    {
        ulong micro = (ulong)time.ToUnixTimeMilliseconds() * 1000;
        var header = second ? new byte[] { 0xFD, 3, (byte)(signed ? 1 : 0), 0, 0, 1, 1, (byte)message, (byte)(message >> 8), 0 }
            : new byte[] { 0xFE, 3, 0, 1, 1, (byte)message };
        return Enumerable.Range(0, 8).Select(i => (byte)(micro >> (56 - 8 * i))).Concat(header)
            .Concat(new byte[] { marker, marker, marker, 0, 0 }).Concat(new byte[signed ? 13 : 0]).ToArray();
    }

    private static byte[] Parameter(byte message, int nameAt, string name, bool second)
    {
        var payload = new byte[25]; System.Text.Encoding.ASCII.GetBytes(name).CopyTo(payload, nameAt);
        var entry = Entry(Noon, message, 0, second: second); int start = 8 + (second ? 10 : 6); entry[9] = 25;
        return entry.Take(start).Concat(payload).Concat(new byte[2]).ToArray();
    }

    private static int Cut(byte[] log, out byte[] copy, out string problem)
    {
        using (var target = new MemoryStream())
        {
            int count = FlightLog.CopyTelemetry(new MemoryStream(log), target, Noon.UtcDateTime, Noon.AddMinutes(1).UtcDateTime,
                CancellationToken.None, out problem);
            copy = target.ToArray(); return count;
        }
    }

    private static void TelemetryCut()
    {
        byte[] first = Entry(Noon, 0, 1), last = Entry(Noon.AddMinutes(1), 33, 2, signed: true), old = Entry(Noon.AddSeconds(5), 30, 3, second: false);
        var log = Entry(Noon.AddSeconds(-1), 0, 9).Concat(first).Concat(Entry(Noon, 256, 7)).Concat(old).Concat(Entry(Noon, 299, 7, signed: true))
            .Concat(last).Concat(Entry(Noon.AddSeconds(61), 0, 9)).ToArray();
        int count = Cut(log, out var copy, out var problem);
        Check(count == 3 && problem == null && copy.SequenceEqual(first.Concat(old).Concat(last)),
            "The cut lost a packet, or it kept another flight or a secret: " + count + " " + problem);
        count = Cut(first.Concat(last.Take(20)).ToArray(), out copy, out problem);
        Check(count == 1 && problem == null && copy.SequenceEqual(first), "An unfinished last packet was not left out");
        count = Cut(first.Concat(new byte[30]).ToArray(), out copy, out problem);
        Check(count == 1 && problem.Contains("damaged after 1"), "A damaged log was not reported");
        foreach (var secret in new[] { 5, 7, 256, 269, 299, 322, 323, 324 })
        { Check(Cut(Entry(Noon, secret, 1), out copy, out problem) == 0, "The cut kept message " + secret); }
        Check(Cut(Parameter(22, 8, "WIFI_PASSWORD1", true).Concat(Parameter(23, 6, "WIFI_PWDSTA1", false)).Concat(Parameter(22, 8, "WPNAV_SPEED", true))
            .ToArray(), out copy, out problem) == 1, "The cut kept a Wi-Fi password, or it lost a normal parameter");
        string path = LogFile("open.tlog");
        using (var open = new BufferedStream(new FileStream(path, FileMode.Open, FileAccess.ReadWrite, FileShare.Read)))
        { Check(FlightSample.LogPath(open) == path && FlightSample.LogPath(null) == "", "The log path of Mission Planner was not found"); }
    }

    private static FlightSample Sample(double seconds, bool armed = true, string mode = "Loiter", string log = "", double? altitude = null) => new FlightSample
    {
        Now = Noon.AddSeconds(seconds), LinkOpen = true, Connected = true, Armed = armed, AnyArmed = armed, Vehicle = 26 << 8 | 1, Mode = mode, Firmware = "ArduCopter V4.6", TelemetryLog = log,
        AltitudeM = altitude ?? seconds, BatteryV = 25 - seconds / 100,
    };

    private static void Fly(FlightRecorder recorder, int from, int to, string mode = "Loiter")
    { for (int second = from; second <= to; second++) { recorder.Update(Sample(second, mode: mode), Aircraft()); } }

    private static void FlightRecords()
    {
        var recorder = new FlightRecorder();
        recorder.Update(Sample(0, armed: false), Aircraft());
        Check(!recorder.Recording && FlightLog.List().Count == 0, "A disarmed aircraft made a record");
        Fly(recorder, 1, 21); Fly(recorder, 22, 31, "Auto RTL"); Fly(recorder, 32, 41, "RTL");
        recorder.Update(Sample(45, armed: false), Aircraft());
        recorder.Update(Sample(50), Aircraft()); // Armed again: the same flight.
        recorder.Update(Sample(110), Aircraft()); // The computer was asleep.
        recorder.Update(Sample(111, armed: false), Aircraft());
        Check(recorder.Recording, "The record closed before the time for a second arm");
        recorder.Update(Sample(121, armed: false), Aircraft());
        var item = FlightLog.List().Single(); var record = item.Record;
        Check(!recorder.Recording && item.State == FlightState.Waiting && record.EndReason == "Disarmed" && record.AircraftName == "MegaQuad V1" && record.SystemId == 26,
            "The flight did not close");
        Check(record.Start == Noon.AddSeconds(1) && record.End == Noon.AddSeconds(111) && record.ArmedSeconds == 50 && record.MaxAltitudeM == 110,
            "Flight times are wrong: " + record.ArmedSeconds + " s armed, end " + record.End);
        Check(string.Join("|", record.Modes) == "00:00 Loiter|00:21 Auto RTL|00:31 RTL|00:49 Loiter", "Modes are wrong: " + string.Join("|", record.Modes));
        string profile = File.ReadAllText(Path.Combine(item.Folder, FlightLog.ProfileFile));
        Check(profile.Contains("MegaQuad V1") && !profile.Contains("w0rd"), "The flight profile is wrong or has a password");
        Directory.Delete(item.Folder, true);

        // A crash soon after takeoff is a flight.
        Fly(recorder, 0, 20); recorder.Update(Sample(21, false), Aircraft()); recorder.Finish("Test");
        Check(FlightLog.List().Single().State == FlightState.Waiting, "NOMAD deleted a short flight that left the ground");
        Directory.Delete(FlightLog.List().Single().Folder, true);
        Action bench = () => { for (int second = 0; second <= 20; second++) { recorder.Update(Sample(second, altitude: 0.4), Aircraft()); } };
        bench(); recorder.Update(Sample(21, false, altitude: 0.4), Aircraft()); recorder.Finish("Test");
        Check(FlightLog.List().Count == 0, "A short arm on the bench made a flight");
        FlightLog.DeleteDiscarded(); Check(Directory.GetDirectories(FlightLog.Root).Length == 0, "A short arm left a folder");
        // The file is in use at the end of a short arm. The aircraft arms again, and the save works again.
        bench(); recorder.Update(Sample(21, false, altitude: 0.4), Aircraft());
        using (new FileStream(Path.Combine(FlightLog.List().Single().Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.Read))
        { Throws<IOException>(() => recorder.Update(Sample(32, false), Aircraft()), ""); }
        Fly(recorder, 33, 50);
        Check(FlightLog.List().Single().State == FlightState.Recording, "The disk says that a flight in the air ended");
        // The simulator sends its parameters late.
        var late = Sample(51); late.Simulated = true; recorder.Update(late, Aircraft());
        Check(!recorder.Recording && FlightLog.List().Count == 0, "NOMAD kept the flight of a simulator"); FlightLog.DeleteDiscarded();
        // The connection closes soon after takeoff.
        Fly(recorder, 0, 20); recorder.Update(new FlightSample { Now = Noon.AddSeconds(21) }, Aircraft());
        item = FlightLog.List().Single(); Check(item.State == FlightState.Waiting && item.Record.EndReason.Contains("connection"), "A flight with a lost connection was deleted");
        Directory.Delete(item.Folder, true);
        // The radio is silent for a long time, then the operator disconnects.
        Fly(recorder, 0, 40);
        foreach (int second in new[] { 41, 60, 90 })
        { var lost = Sample(second); lost.Armed = lost.AnyArmed = null; recorder.Update(lost, Aircraft()); }
        Check(recorder.Recording, "A silent radio was used as a landing");
        recorder.Update(new FlightSample { Now = Noon.AddSeconds(91) }, Aircraft());
        item = FlightLog.List().Single(); Check(item.Record.EndReason.Contains("connection"), "A silent radio was recorded as a landing");
        Directory.Delete(item.Folder, true);
        // The clock goes back one hour, and the radio link stops for a time.
        Fly(recorder, 0, 40); recorder.Update(Sample(-3600), Aircraft());
        var silent = Sample(-3590); silent.Armed = silent.AnyArmed = null; recorder.Update(silent, Aircraft());
        Check(recorder.Recording, "A silent aircraft closed the record");
        recorder.Update(Sample(-3580, false), Aircraft()); recorder.Update(Sample(-3569, false), Aircraft());
        item = FlightLog.List().Single();
        Check(item.Record.EndReason == "Disarmed" && item.Record.Start == Noon.AddHours(-1) && item.Record.End == Noon.AddSeconds(40), "A clock change made a wrong time range");
        Directory.Delete(item.Folder, true);
        var simulated = Sample(0); simulated.Simulated = true; recorder.Update(simulated, Aircraft());
        Check(!recorder.Recording, "A simulated aircraft made a record");

        Fly(recorder, 0, 45);
        FlightRecorder.CloseUnfinished();
        Check(FlightLog.List().Single().State == FlightState.Recording, "A second window closed the flight of the first window");
        // End of the process: Windows releases the file, and nothing else runs.
        Field<FileStream>(recorder, "_inUse").Dispose();
        FlightRecorder.CloseUnfinished();
        item = FlightLog.List().Single();
        Check(item.State == FlightState.Waiting && item.Record.EndReason.Contains("closed") && item.Record.ArmedSeconds >= 30 &&
            item.Record.End >= Noon.AddSeconds(45), "A stopped session lost its flight or a part of it");
        Directory.Delete(item.Folder, true);

        // The radio link is lost for 11 minutes. Then Mission Planner stops.
        recorder = new FlightRecorder(); Fly(recorder, 0, 45);
        for (int second = 46; second <= 706; second++)
        { var lost = Sample(second); lost.Armed = null; recorder.Update(lost, Aircraft()); }
        Field<FileStream>(recorder, "_inUse").Dispose();
        FlightRecorder.CloseUnfinished();
        item = FlightLog.List().Single();
        Check(item.Closed >= Noon.AddSeconds(706) && item.Record.End < Noon.AddSeconds(70),
            "A stopped session forgot how long the radio link was lost: closed " + item.Closed + ", end " + item.Record.End);
        Directory.Delete(item.Folder, true);

        // The link comes back, and Mission Planner stops 12 seconds later. The second time, the aircraft is on the ground.
        foreach (bool armed in new[] { true, false })
        {
            recorder = new FlightRecorder(); Fly(recorder, 0, 45);
            for (int second = 46; second <= 706; second++)
            { var lost = Sample(second); lost.Armed = null; recorder.Update(lost, Aircraft()); }
            for (int second = 707; second <= (armed ? 719 : 712); second++) { recorder.Update(Sample(second, armed), Aircraft()); }
            Field<FileStream>(recorder, "_inUse").Dispose();
            FlightRecorder.CloseUnfinished();
            item = FlightLog.List().Single();
            Check(item.Record.End >= Noon.AddSeconds(armed ? 719 : 707),
                "The record lost the time after the link came back, armed " + armed + ": end " + item.Record.End);
            Directory.Delete(item.Folder, true);
        }
    }

    private static string LogFile(string name)
    {
        string path = Path.Combine(_work, name);
        File.WriteAllBytes(path, Enumerable.Range(0, 80).SelectMany(second => Entry(Noon.AddSeconds(second), 0, (byte)second)).ToArray());
        return path;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void FlightIsSentAfterDisconnect()
    {
        string remote = NewRemote(), log = LogFile("soon.tlog");
        Func<string, TeamRepository> computer = name => Computer(remote, name, onlyNewFiles: true);
        Action<FlightLogs, double> closed = (logs, second) =>
        { logs.Update(new FlightSample { Now = Noon.AddSeconds(second) }, Aircraft()); Wait(logs.Sending.ContinueWith(task => 0)); };
        Action<FlightLogs, int, int, bool> fly = (logs, from, to, armed) =>
        { for (int second = from; second <= to; second++) { logs.Update(Sample(second, armed, log: log), Aircraft()); } };
        Func<FlightItem> only = () => FlightLog.List().Single();
        using (var logs = new FlightLogs("test", canSignIn => computer("soon")))
        {
            closed(logs, -20); closed(logs, -10); // The first try finds no flight.
            // Mission Planner lets nobody open its log while it is connected.
            using (new FileStream(log, FileMode.Open, FileAccess.ReadWrite, FileShare.None))
            {
                fly(logs, 0, 40, true); fly(logs, 41, 60, false);
                Check(logs.Sending.IsCompleted && only().State == FlightState.Waiting && only().Message == "",
                    "NOMAD tried to send while Mission Planner was connected: " + only().Message);
                Throws<InvalidOperationException>(() => logs.SendNow(), "after you disconnect");
                Check(logs.Hold().Contains("after you disconnect"), "The window does not say what to do while it is connected");
            }
            closed(logs, 61); Check(only().State == FlightState.Waiting, "NOMAD did not wait for the log file to close");
            closed(logs, 67); Check(only().State == FlightState.Sent, "The flight waited for the next try: " + only().Message);
            Directory.Delete(only().Folder, true);

            // The connection closes in flight. The operator can need the internet to connect again.
            fly(logs, 100, 140, true); closed(logs, 141); closed(logs, 700);
            Check(only().State == FlightState.Waiting && logs.Hold().Contains("Send now"), "NOMAD used the internet while the aircraft could fly");
            // Before the first heartbeat, nothing is known.
            var unknown = Sample(710, log: log); unknown.Armed = unknown.AnyArmed = null;
            logs.Update(unknown, Aircraft()); closed(logs, 711); closed(logs, 717);
            Check(only().State == FlightState.Waiting, "A connection without a heartbeat ended the wait");
            closed(logs, 745);
            Check(only().State == FlightState.Sent, "NOMAD kept the flight of an old connection: " + only().Message);
            Directory.Delete(only().Folder, true);
            fly(logs, 800, 840, true); closed(logs, 841); closed(logs, 841 + 601);
            Check(only().State == FlightState.Sent, "NOMAD did not send a flight that ended without a landing");
            var item = only(); item.State = FlightState.Waiting; FlightLog.Save(item);
            Wait(logs.SendNow().ContinueWith(task => 0));
            Check(only().State == FlightState.Sent, "The operator could not send a flight");
            // The radio link is lost for 11 minutes before the disconnect. A restarted NOMAD also waits from the disconnect.
            Directory.Delete(only().Folder, true);
            for (int second = 1000; second <= 1040; second++) { logs.Update(Sample(second, log: log), Aircraft()); }
            var lost = Sample(1700, log: log); lost.Armed = null; logs.Update(lost, Aircraft()); closed(logs, 1701);
            using (var restarted = new FlightLogs("test", canSignIn => computer("soon")))
            {
                closed(restarted, 1702); closed(restarted, 1710);
                Check(only().State == FlightState.Waiting, "A restart after a lost radio link sent the flight at once");
            }
            closed(logs, 1701 + 601); Check(only().State == FlightState.Sent, "The flight after a lost radio link was not sent: " + only().Message);
            item = only();
            // A different aircraft is armed at the disconnect.
            item.State = FlightState.Waiting; FlightLog.Save(item);
            var second2 = Sample(2000, false, log: log); second2.AnyArmed = true; logs.Update(second2, Aircraft());
            closed(logs, 2001); closed(logs, 2100); Check(only().State == FlightState.Waiting, "NOMAD did not wait for the other aircraft");

            // A second window records a flight.
            var recorder = new FlightRecorder(); Fly(recorder, 9300, 9340);
            closed(logs, 9900); closed(logs, 19000);
            Check(FlightLog.List().Single(entry => entry.Record.Id == item.Record.Id).State == FlightState.Waiting, "One window sent files while the other one recorded");
            Throws<InvalidOperationException>(() => logs.SendNow(), "Another Mission Planner window");
            recorder.Update(Sample(9341, false), Aircraft()); recorder.Finish("Test");
            closed(logs, 29000);
            Check(FlightLog.List().All(entry => entry.State == FlightState.Sent), "The flights of two windows were not sent");
            foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }

            // Mission Planner moves the log after the disconnect. NOMAD can look too early.
            string moved = LogFile("moved.tlog"), sorted = Path.Combine(_work, "QUADROTOR", "1"), hidden = Path.Combine(Path.GetTempPath(), "nomad-moved-" + Guid.NewGuid().ToString("N"));
            for (int second = 0; second <= 40; second++) { logs.Update(Sample(second, log: moved), Aircraft()); }
            logs.Update(Sample(41, false, log: moved), Aircraft());
            File.Move(moved, hidden);
            closed(logs, 42); closed(logs, 48);
            Check(only().State == FlightState.Waiting && only().Message.Contains("not there yet"), "NOMAD sent a flight without its telemetry log: " + only().Message);
            Directory.CreateDirectory(sorted); File.Move(hidden, Path.Combine(sorted, "moved.tlog"));
            closed(logs, 48 + 601);
            Check(only().State == FlightState.Sent && only().Record.Missing.Count == 0 && Files(remote).Contains(only().Record.Id + "/telemetry.tlog.zip"),
                "NOMAD did not find the moved telemetry log: " + string.Join(";", only().Record.Missing));
            Directory.Delete(only().Folder, true);

            // A second window stops in flight, while this window stays open.
            var stopped = new FlightRecorder(); Fly(stopped, 100, 140); stopped.Dispose();
            Check(only().State == FlightState.Recording, "The test does not leave an open record");
            closed(logs, 9000); closed(logs, 9700);
            Check(only().State == FlightState.Sent && only().Record.EndReason.Contains("closed"), "The flight of a stopped window was not sent: " + only().Message);
            Directory.Delete(only().Folder, true);

            // The file of a flight is damaged by a power loss.
            fly(logs, 100, 140, true); fly(logs, 141, 160, false); fly(logs, 200, 240, true); logs.Update(new FlightSample { Now = Noon.AddSeconds(241) }, Aircraft());
            File.WriteAllBytes(Path.Combine(FlightLog.List()[0].Folder, FlightLog.ItemFile), new byte[300]);
            // Windows deletes this file when its owner stops, but not after a power loss.
            File.WriteAllText(Path.Combine(FlightLog.List()[0].Folder, FlightLog.LockFile), "");
            closed(logs, 250); closed(logs, 9000); closed(logs, 99999);
            Check(FlightLog.List().Count == 2 && FlightLog.List().All(entry => entry.State == FlightState.Sent) &&
                FlightLog.List().Any(entry => entry.Record.Missing.Any(line => line.Contains("damaged"))), "A damaged record was not sent, or it is hidden");
            foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }

            // One save fails, because another program reads the file. Then the first flight has a file that NOMAD cannot read.
            fly(logs, 30000, 30010, true);
            using (new FileStream(Path.Combine(only().Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.Read))
            { fly(logs, 30011, 30040, true); Check(logs.Problem.Contains("another process") && NotificationService.Shared.Notifications.Count(note => note.Category == NotificationCategory.System &&
                note.Message.Contains("cannot write the flight record")) == 1, "A failed save was hidden, or it was reported again and again"); }
            fly(logs, 30041, 30080, true); Check(logs.Problem == "", "NOMAD did not try the save again");
            fly(logs, 30081, 30100, false); Check(only().Record.ArmedSeconds == 80 && only().Record.EndReason == "Disarmed", "One failed save damaged the record");
            fly(logs, 30200, 30240, true); fly(logs, 30241, 30260, false);
            var flights = FlightLog.List();
            using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ProfileFile), FileMode.Open, FileAccess.Read, FileShare.None))
            { closed(logs, 30261); closed(logs, 30270); }
            flights = FlightLog.List();
            Check(flights.Count == 2 && flights[0].State == FlightState.Sent && flights[1].State == FlightState.Waiting && flights[1].Message != "",
                "A problem with one flight stopped another flight: " + flights[0].State + " " + flights[1].State);
            closed(logs, 31000); Check(FlightLog.List().All(entry => entry.State == FlightState.Sent), "The flight with the problem was not sent later");
            foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }
        }
        // The address changes in flight while the record is in use. The new service must not see a second window.
        var old = new FlightLogs("test", canSignIn => computer("soon"));
        fly(old, 0, 40, true);
        using (new FileStream(Path.Combine(only().Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.Read)) { old.Dispose(); }
        Check(!FlightLog.IsRecording(), "A closed service keeps the record");
        foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }
        // The link closes in flight. A second window is open, and then Mission Planner starts again.
        using (var lost = new FlightLogs("test", canSignIn => computer("soon")))
        using (var idle = new FlightLogs("test", canSignIn => computer("soon")))
        {
            closed(idle, -30); closed(idle, -20);
            fly(lost, 0, 40, true); closed(lost, 41);
            Check(FlightLog.List().Count == 1, "The end of the connection started a second flight");
            closed(idle, 590); Check(only().State == FlightState.Waiting, "A second window used the internet while the aircraft could fly");
        }
        // The link closes in flight, and a restart does not end the wait.
        using (var logs = new FlightLogs("test", canSignIn => computer("soon")))
        {
            closed(logs, 50); closed(logs, 70); closed(logs, 630);
            Check(only().State == FlightState.Waiting && only().Message == "" && logs.Hold().Contains("Send now"), "A restart in flight sent the flight: " + only().State + only().Message);
        }
        // One flight cannot be sent by Git. The next try starts with the other flight.
        int calls = 0;
        using (var logs = new FlightLogs("test", canSignIn => calls++ == 0 ? new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "bad"), false, true, null) : computer("soon")))
        {
            fly(logs, 100, 140, true); fly(logs, 141, 160, false); closed(logs, 161); closed(logs, 167); closed(logs, 645);
            var flights = FlightLog.List(); Check(flights.Count == 2 && flights[1].Message != "" && flights[0].Message == "", "The first send did not stop at the oldest flight");
            string order = ""; logs.Changed += () => { foreach (var entry in FlightLog.List().Where(entry => entry.State == FlightState.Sent && !order.Contains(entry.Record.Id))) { order += entry.Record.Id + " "; } };
            closed(logs, 9000);
            Check(order == flights[0].Record.Id + " " + flights[1].Record.Id + " ", "A flight that failed before blocks the other flights: " + order);
            foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }
        }
        // Three flights failed without internet. Later, only the oldest one fails.
        bool noInternet = true;
        using (var logs = new FlightLogs("test", canSignIn => noInternet ? new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "bad"), false, true, null) : computer("soon")))
        {
            for (int start = 100; start <= 300; start += 100) { fly(logs, start, start + 40, true); fly(logs, start + 41, start + 60, false); }
            closed(logs, 361); closed(logs, 367); closed(logs, 1000); closed(logs, 2000);
            Check(FlightLog.List().All(entry => entry.Message != ""), "The test does not have three failed flights");
            string first = FlightLog.List()[2].Record.Id;
            noInternet = false;
            // The server refuses this flight on each try, as GitHub does with a file that is too large.
            string hook = Path.Combine(remote, "hooks", "pre-receive"); Directory.CreateDirectory(Path.GetDirectoryName(hook));
            File.WriteAllText(hook, "#!/bin/sh\nwhile read old new name; do git diff --name-only $old $new | grep -q " + first + " && exit 1; done\nexit 0\n");
            closed(logs, 3000); closed(logs, 4000); File.Delete(hook);
            Check(FlightLog.List().Count(entry => entry.State == FlightState.Sent) == 2 && FlightLog.List()[2].State == FlightState.Waiting, "One flight that always fails blocks other failed flights: " + string.Join("|", FlightLog.List().Select(entry => entry.State + entry.Message)));
            foreach (var entry in FlightLog.List()) { Directory.Delete(entry.Folder, true); }
        }
        // The recorder saves while other parts read all the time.
        var busy = new FlightRecorder(); Fly(busy, 0, 40);
        using (var stop = new CancellationTokenSource())
        {
            var reader = System.Threading.Tasks.Task.Run(() => { while (!stop.IsCancellationRequested) { if (FlightLog.List().Count != 1) { throw new InvalidOperationException("A record was not there for a moment"); } } });
            var flight = FlightLog.List().Single();
            for (int i = 0; i < 200; i++) { FlightLog.Save(flight); Thread.Sleep(10); }
            stop.Cancel(); Wait(reader.ContinueWith(task => { if (task.IsFaulted) { throw task.Exception; } return 0; }));
        }
        busy.Update(Sample(41, false), Aircraft()); busy.Finish("Test"); Directory.Delete(only().Folder, true);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void FlightsReachTheTeam()
    {
        string remote = NewRemote(), log = LogFile("one.tlog");
        bool offline = false;
        var logs = new FlightLogs("test", canSignIn => offline
            ? new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "noflight"), false, true, null)
            : Computer(remote, "field", onlyNewFiles: true));
        Action<double, bool> update = (seconds, armed) => logs.Update(Sample(seconds, armed, log: log), Aircraft());
        for (int second = 0; second <= 40; second++) { update(second, true); }
        Action<double> closed = seconds => { logs.Update(new FlightSample { Now = Noon.AddSeconds(seconds) }, Aircraft()); Wait(logs.Sending.ContinueWith(task => 0)); };
        // The connection stops in flight, and the operator connects again on the ground.
        logs.Update(new FlightSample { Now = Noon.AddSeconds(41) }, Aircraft());
        logs.Update(new FlightSample { Now = Noon.AddSeconds(300) }, Aircraft());
        Check(logs.Sending.IsCompleted && FlightLog.List().Single().State == FlightState.Waiting, "NOMAD sent files while the aircraft could fly");
        offline = true;
        update(5001, false); closed(5002); closed(5008);
        var item = FlightLog.List().Single();
        Check(item.State == FlightState.Waiting && item.Message.Contains("cannot be reached"), "A flight without internet did not wait: " + item.Message);
        Check(NotificationService.Shared.Notifications.Any(note => note.Title == "NOMAD flights have a problem" && note.Message == item.Message),
            "A flight that was not sent gave no notification");
        offline = false;
        closed(5100); Check(FlightLog.List().Single().State == FlightState.Waiting, "NOMAD tried again too soon");
        closed(5008 + 601);
        item = FlightLog.List().Single();
        string folder = "flights/2027/2027-02-14/1200-MegaQuad V1-" + item.Record.Id;
        Check(item.State == FlightState.Sent && item.Message == "" && Files(remote) == ".gitignore\nREADME.md\n" + folder + "/flight.json\n" + folder +
            "/nomad-profile.json\n" + folder + "/telemetry.tlog.zip", "The team did not get the flight: " + item.Message + Files(remote));
        string sent = Git(remote, "show", "main:" + folder + "/flight.json");
        Check(sent.Contains("\"ArmedSeconds\": 40") && !sent.Contains(_work.Replace("\\", "\\\\")), "The sent record is wrong: " + sent);
        using (var zip = ZipFile.OpenRead(Path.Combine(item.Folder, FlightLog.TelemetryFile)))
        { Check(zip.Entries.Single().Length == 41 * Entry(Noon, 0, 0).Length, "The telemetry log does not match the flight: " + zip.Entries.Single().Length); }

        // Another computer sends, then this one adds the aircraft log from the SD card.
        Wait(Computer(remote, "otherfield", onlyNewFiles: true).PublishAsync("Other", root => Write(root, "other.txt"), CancellationToken.None));
        string bin = Path.Combine(_work, "00000012.BIN"); File.WriteAllBytes(bin, new byte[5000]);
        Wait(logs.AddAircraftLogAsync(item, bin).ContinueWith(task => { if (task.IsFaulted) { throw task.Exception; } return 0; }));
        Check(FlightLog.List().Single().State == FlightState.Waiting, "An added aircraft log does not wait");
        closed(5700);
        Check(FlightLog.List().Single().State == FlightState.Sent && Files(remote).Contains(folder + "/aircraft-log-00000012.BIN.zip") &&
            Files(remote).Contains("/telemetry.tlog.zip") && Files(remote).Contains("other.txt"), "The aircraft log was not added, or a file was lost");

        // A connection stops a send, and the flight goes out later.
        var gate = new ManualResetEventSlim(); var started = new ManualResetEventSlim();
        using (var slow = new FlightLogs("test", canSignIn => { started.Set(); gate.Wait(20000); return Computer(remote, "field", onlyNewFiles: true); }))
        {
            item = FlightLog.List().Single(); item.State = FlightState.Waiting; FlightLog.Save(item);
            slow.Update(new FlightSample { Now = Noon.AddSeconds(6000) }, Aircraft()); slow.Update(new FlightSample { Now = Noon.AddSeconds(6006) }, Aircraft());
            Check(started.Wait(20000), "The send did not start");
            slow.Update(Sample(6007, false, log: log), Aircraft());
            gate.Set(); Wait(slow.Sending.ContinueWith(task => 0));
            item = FlightLog.List().Single(other => other.Record.Id == item.Record.Id);
            Check(item.State == FlightState.Waiting && item.Message == "", "A send continued after a connection: " + item.State + item.Message);
        }
        using (var form = new FlightsForm(logs))
        {
            var bad = FlightLog.List().Single(); bad.Message = "The team repository cannot be reached. Check the internet connection.";
            bad.Record.Missing.Add("telemetry log: the file is not on this computer"); FlightLog.Save(bad);
            ShowHidden(form);
            var list = Field<Wpf.DataGrid>(form, "_list");
            Until(() => list.Items.Count == 1, "The flight is not in the list");
            string state = ((string[])list.Items[0])[3];
            Check(state.Contains("cannot be reached") && state.Contains("Missing: telemetry") && Field<Wpf.Button>(form, "_add").IsEnabled, "The list hides a problem: " + state);
            Check(Field<Wpf.TextBlock>(form, "_status").Text == state, "The full state is not visible");
            Capture(form, "flights");
            Click(Field<Wpf.Button>(form, "_send"));
            Until(() => ((string[])list.Items[0])[3].StartsWith("Sent"), "Send now did not send");
            form.Close();
        }
        logs.Dispose();
        logs.Update(Sample(9000, log: log), Aircraft());
        Check(FlightLog.List().Count == 1, "A closed service made a record");
    }

    // The recorder holds its lock while it writes the disk. Runs action on this thread meanwhile.
    private static void WhileTheRecorderWrites(FlightLogs logs, Action action, string name)
    {
        object recorder = Field<object>(logs, "_gate");
        ManualResetEventSlim writes = new ManualResetEventSlim(), returned = new ManualResetEventSlim();
        bool waited = false;
        var disk = new Thread(() => { lock (recorder) { writes.Set(); waited = !returned.Wait(5000); } }) { IsBackground = true };
        disk.Start(); Check(writes.Wait(5000), "The test does not hold the recorder");
        action(); returned.Set();
        Check(disk.Join(10000) && !waited, name + " holds the UI thread while the recorder writes the disk");
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SlowDiskDoesNotHoldTheWindow()
    {
        var logs = new FlightLogs("test", canSignIn => throw new InvalidOperationException("The test does not send"));
        using (var form = new FlightsForm(logs))
        {
            ShowHidden(form);
            Until(() => Field<string>(form, "_hold") != "", "The window did not read the flights");
            WhileTheRecorderWrites(logs, () => Click(Field<Wpf.Button>(form, "_send")), "Send now");
            Until(() => Field<Wpf.TextBlock>(form, "_status").Text.Contains("after you disconnect"), "Send now does not say why it waits");
            form.Close();
        }
        // The operator removes the repository address in Settings.
        new TeamSettings().Save();
        var plugin = new NOMADPlugin();
        typeof(NOMADPlugin).GetField("_flights", Hidden).SetValue(plugin, logs);
        WhileTheRecorderWrites(logs, () => typeof(NOMADPlugin).GetMethod("ApplyFlightLogSettings", Hidden).Invoke(plugin, null), "Settings Save");
        Check(Field<FlightLogs>(plugin, "_flights") == null, "Settings Save kept the old service");
        // The next plugin loop.
        Check(typeof(NOMADPlugin).GetMethod("CurrentFlights", Hidden).Invoke(plugin, null) == null && Field<bool>(logs, "_closed"),
            "The plugin loop did not close the old service");
    }

    private static string Files(string remote) => Git(remote, "-c", "core.quotePath=false", "ls-tree", "-r", "--name-only", "main");

    // Heartbeats as Mission Planner has them after a real connection.
    private static MAVLinkInterface Connection(System.Net.Sockets.TcpListener server, byte system, bool armed, out MAVState aircraft, MAVLink.MAV_AUTOPILOT autopilot = MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA)
    {
        var serial = new MissionPlanner.Comms.TcpSerial { client = new System.Net.Sockets.TcpClient("127.0.0.1", ((System.Net.IPEndPoint)server.LocalEndpoint).Port) };
        var connection = new MAVLinkInterface { BaseStream = serial, sysidcurrent = system, compidcurrent = 1 };
        connection.MAVlist[system, 1] = new MAVState(connection, system, 1);
        aircraft = connection.MAVlist[system, 1];
        Beat(aircraft, armed, autopilot);
        return connection;
    }

    private static void Beat(MAVState aircraft, bool armed, MAVLink.MAV_AUTOPILOT autopilot = MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, double age = 0)
    {
        var bytes = new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
        { autopilot = (byte)autopilot, base_mode = (byte)(armed ? MAVLink.MAV_MODE_FLAG.SAFETY_ARMED : 0) }, false, aircraft.sysid, aircraft.compid);
        aircraft.addPacket(new MAVLink.MAVLinkMessage(bytes, DateTime.UtcNow.AddSeconds(-age)));
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SamplesFromMissionPlanner()
    {
        var server = new System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, 0); server.Start();
        try
        {
            var first = Connection(server, 26, true, out var quad); var second = Connection(server, 27, false, out var plane);
            var all = new[] { first, second };
            var sample = FlightSample.Read(all, first, null);
            Check(sample.LinkOpen && sample.Connected && sample.Armed == true && sample.AnyArmed == true && sample.Vehicle == (26 << 8 | 1) && !sample.Simulated,
                "An armed aircraft was read wrong: " + sample.Armed + " " + sample.Vehicle);
            sample = FlightSample.Read(all, second, null);
            Check(sample.Armed == false && sample.AnyArmed == true && sample.Vehicle == (27 << 8 | 1), "The second connection was read wrong");
            Beat(quad, false);
            Check(FlightSample.Read(all, second, null).AnyArmed == false, "A disarmed aircraft is still armed");
            Beat(quad, true, age: 10);
            sample = FlightSample.Read(all, first, null);
            Check(sample.Connected && sample.Armed == null && sample.AnyArmed == false, "An old heartbeat was used");
            Beat(quad, true, MAVLink.MAV_AUTOPILOT.INVALID);
            Check(FlightSample.Read(all, first, null).Armed == null, "A ground station was read as an armed aircraft");
            // The recorded flight stays on its own aircraft when the operator selects a different one.
            Beat(quad, true); first.logfile = new BufferedStream(new FileStream(LogFile("read.tlog"), FileMode.Open));
            var recorded = new FlightItem { Vehicle = 26 << 8 | 1, TelemetryLog = Path.Combine(_work, "read.tlog") };
            sample = FlightSample.Read(all, second, recorded);
            Check(sample.Vehicle == (26 << 8 | 1) && sample.Armed == true && sample.TelemetryLog == recorded.TelemetryLog, "The record moved to the selected aircraft");
            quad.param.Add(new MAVLink.MAVLinkParam("SIM_SPEEDUP", 1, MAVLink.MAV_PARAM_TYPE.REAL32));
            sample = FlightSample.Read(all, first, null);
            Check(sample.Simulated && sample.AnyArmed == false, "A simulator was read as a real aircraft");
            first.logfile.Dispose(); first.logfile = null; first.BaseStream.Close();
            sample = FlightSample.Read(new[] { first }, first, null);
            Check(!sample.LinkOpen && !sample.Connected && sample.Armed == null, "A closed connection was read as open");
            second.BaseStream.Close();
        }
        finally { server.Stop(); }
    }
}
