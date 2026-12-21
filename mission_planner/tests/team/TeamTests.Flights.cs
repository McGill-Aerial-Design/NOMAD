// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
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
        string path = LogFile("open.tlog");
        using (var open = new BufferedStream(new FileStream(path, FileMode.Open, FileAccess.ReadWrite, FileShare.Read)))
        { Check(FlightSample.LogPath(open) == path && FlightSample.LogPath(null) == "", "The log path of Mission Planner was not found"); }
    }

    private static FlightSample Sample(double seconds, bool armed = true, string mode = "Loiter", string log = "") => new FlightSample
    {
        Now = Noon.AddSeconds(seconds), Connected = true, Armed = armed, Mode = mode, Firmware = "ArduCopter V4.6", TelemetryLog = log,
        AltitudeM = seconds, BatteryV = 25 - seconds / 100,
    };

    private static void Fly(FlightRecorder recorder, int from, int to, string mode = "Loiter")
    { for (int second = from; second <= to; second++) { recorder.Update(Sample(second, mode: mode), Aircraft()); } }

    private static void FlightRecords()
    {
        var recorder = new FlightRecorder();
        recorder.Update(Sample(0, armed: false), Aircraft());
        Check(!recorder.Recording && FlightLog.List().Count == 0, "A disarmed aircraft made a record");
        Fly(recorder, 1, 21); Fly(recorder, 22, 41, "RTL");
        recorder.Update(Sample(45, armed: false), Aircraft());
        recorder.Update(Sample(50), Aircraft()); // Armed again: the same flight.
        recorder.Update(Sample(110), Aircraft()); // The computer was asleep.
        recorder.Update(Sample(111, armed: false), Aircraft());
        Check(recorder.Recording, "The record closed before the time for a second arm");
        recorder.Update(Sample(121, armed: false), Aircraft());
        var item = FlightLog.List().Single(); var record = item.Record;
        Check(!recorder.Recording && item.State == FlightState.Waiting && record.EndReason == "Disarmed" && record.AircraftName == "MegaQuad V1",
            "The flight did not close");
        Check(record.Start == Noon.AddSeconds(1) && record.End == Noon.AddSeconds(111) && record.ArmedSeconds == 50 && record.MaxAltitudeM == 110,
            "Flight times are wrong: " + record.ArmedSeconds + " s armed, end " + record.End);
        Check(string.Join("|", record.Modes) == "00:00 Loiter|00:21 RTL|00:49 Loiter", "Modes are wrong: " + string.Join("|", record.Modes));
        string profile = File.ReadAllText(Path.Combine(item.Folder, FlightLog.ProfileFile));
        Check(profile.Contains("MegaQuad V1") && !profile.Contains("w0rd"), "The flight profile is wrong or has a password");
        Directory.Delete(item.Folder, true);

        Fly(recorder, 0, 20); recorder.Finish("Test");
        Check(FlightLog.List().Count == 0, "A short arm on the bench made a flight");
        var simulated = Sample(0); simulated.Simulated = true; recorder.Update(simulated, Aircraft());
        Check(!recorder.Recording, "A simulated aircraft made a record");

        Fly(recorder, 0, 45);
        FlightRecorder.CloseUnfinished();
        Check(FlightLog.List().Single().State == FlightState.Recording, "A second window closed the flight of the first window");
        // End of the process: Windows releases the file, and nothing else runs.
        Field<FileStream>(recorder, "_inUse").Dispose();
        FlightRecorder.CloseUnfinished();
        item = FlightLog.List().Single();
        Check(item.State == FlightState.Waiting && item.Record.EndReason.Contains("closed") && item.Record.ArmedSeconds >= 30, "A stopped session lost its flight");
        Directory.Delete(item.Folder, true);
    }

    private static string LogFile(string name)
    {
        string path = Path.Combine(_work, name);
        File.WriteAllBytes(path, Enumerable.Range(0, 80).SelectMany(second => Entry(Noon.AddSeconds(second), 0, (byte)second)).ToArray());
        return path;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void FlightIsSentAfterDisarm()
    {
        string remote = NewRemote(), log = LogFile("soon.tlog");
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "soon", onlyNewFiles: true)))
        {
            // The first try finds no flight. The flight ends before the time of the next try.
            logs.Update(Sample(-5, false, log: log), Aircraft()); Wait(logs.Sending.ContinueWith(task => 0));
            for (int second = 0; second <= 40; second++) { logs.Update(Sample(second, log: log), Aircraft()); }
            for (int second = 41; second <= 52; second++) { logs.Update(Sample(second, false, log: log), Aircraft()); }
            Wait(logs.Sending.ContinueWith(task => 0));
            var item = FlightLog.List().Single();
            Check(item.State == FlightState.Sent, "The flight waited for the next try: " + item.State + " " + item.Message);
            Directory.Delete(item.Folder, true);
        }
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
        Throws<InvalidOperationException>(() => logs.SendNow(), "after the flight ends");
        // The connection stops in flight. The aircraft can still fly.
        logs.Update(new FlightSample { Now = Noon.AddSeconds(41) }, Aircraft());
        logs.Update(new FlightSample { Now = Noon.AddSeconds(5000) }, Aircraft());
        Check(logs.Sending.IsCompleted && FlightLog.List().Single().State == FlightState.Waiting, "NOMAD sent files while the aircraft could fly");
        offline = true;
        update(5001, false); Wait(logs.Sending.ContinueWith(task => 0));
        var item = FlightLog.List().Single();
        Check(item.State == FlightState.Waiting && item.Message.Contains("cannot be reached"), "A flight without internet did not wait: " + item.Message);
        offline = false;
        update(5100, false); Check(logs.Sending.IsCompleted, "NOMAD tried again too soon");
        update(5001 + 601, false); Wait(logs.Sending.ContinueWith(task => 0));
        item = FlightLog.List().Single();
        string folder = "flights/2027/2027-02-14/1200-MegaQuad V1-" + item.Record.Id;
        Check(item.State == FlightState.Sent && item.Message == "" && Files(remote) == "README.md\n" + folder + "/flight.json\n" + folder +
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
        update(5700, false); Wait(logs.Sending.ContinueWith(task => 0));
        Check(FlightLog.List().Single().State == FlightState.Sent && Files(remote).Contains(folder + "/aircraft-log-00000012.BIN.zip") &&
            Files(remote).Contains("/telemetry.tlog.zip") && Files(remote).Contains("other.txt"), "The aircraft log was not added, or a file was lost");

        // Arming stops a send, and the flight goes out later.
        var gate = new ManualResetEventSlim(); var started = new ManualResetEventSlim();
        using (var slow = new FlightLogs("test", canSignIn => { started.Set(); gate.Wait(20000); return Computer(remote, "field", onlyNewFiles: true); }))
        {
            item = FlightLog.List().Single(); item.State = FlightState.Waiting; FlightLog.Save(item);
            slow.Update(Sample(6000, false, log: log), Aircraft());
            Check(started.Wait(20000), "The send did not start");
            slow.Update(Sample(6001, true, log: log), Aircraft());
            gate.Set(); Wait(slow.Sending.ContinueWith(task => 0));
            item = FlightLog.List().Single(other => other.Record.Id == item.Record.Id);
            Check(item.State == FlightState.Waiting && item.Message == "", "A send continued after arming: " + item.State + item.Message);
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

    private static string Files(string remote) => Git(remote, "-c", "core.quotePath=false", "ls-tree", "-r", "--name-only", "main");
}
