// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;

// The team control mapping: comparison rules, the guide, and the Controls page against a synthetic aircraft.
internal static partial class NativeFenceParametersTests
{
    private static Type Mapping => Plugin.GetType("NOMAD.MissionPlanner.ControlMapping", true);
    private static T Rule<T>(string name) => (T)Mapping.GetField(name, Static).GetValue(null);
    private static readonly string[] Kinds = { "Copter", "QuadPlane", "Plane" };

    private static (string Name, int Number) Mode(int button, int kind)
    {
        object item = ((Array)Rule<object>("Buttons")).GetValue(button - 1);
        object aircraft = Enum.ToObject(Plugin.GetType("NOMAD.MissionPlanner.MappedAircraft", true), kind);
        return ((string, int))item.GetType().GetMethod("For", Hidden).Invoke(item, new[] { aircraft });
    }

    private static Dictionary<string, float> Standard(int kind)
    {
        var values = new Dictionary<string, float> { ["RCMAP_ROLL"] = 1, ["RCMAP_PITCH"] = 2, ["RCMAP_THROTTLE"] = 3, ["RCMAP_YAW"] = 4,
            ["FLTMODE_CH"] = 8, ["RC5_OPTION"] = 153 };
        for (int channel = 1; channel <= 4; channel++) { values["RC" + channel + "_REVERSED"] = 0; }
        for (int button = 1; button <= 6; button++) { values["FLTMODE" + button] = Mode(button, kind).Number; }
        if (kind == 0) { values["FRAME_CLASS"] = 1; } else { values["Q_ENABLE"] = kind == 1 ? 1 : 0; }
        if (kind == 1) { values["Q_RTL_MODE"] = 1; values["RTL_AUTOLAND"] = 0; values["Q_GUIDED_MODE"] = 1; }
        return values;
    }

    // Each difference as "NAME=value", or "NAME=?" when a person must choose.
    private static string Differences(int kind, string changes = "", string field = "Expected")
    {
        var values = Standard(kind);
        foreach (string change in changes.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
        {
            string[] pair = change.Split('=');
            if (pair[1] == "none") { values.Remove(pair[0]); } else { values[pair[0]] = float.Parse(pair[1]); }
        }
        Func<string, double?> read = name => values.TryGetValue(name, out float value) ? value : (double?)null;
        object aircraft = Mapping.GetMethod("Identify", Static).Invoke(null, new object[] { read });
        Check(aircraft?.ToString() == Kinds[kind], "Parameters identify a " + Kinds[kind]);
        return string.Join(" ", ((IEnumerable)Mapping.GetMethod("Compare", Static).Invoke(null, new[] { aircraft, read })).Cast<object>()
            .Select(item => Field<string>(item, "Name") + "=" + (field == "Why" ? Field<string>(item, "Why") : Field<double?>(item, "Expected")?.ToString() ?? "?")));
    }

    private static void TestControlMapping(string directory, string guide)
    {
        for (int kind = 0; kind < 3; kind++)
        {
            Check(Differences(kind) == "", "A standard aircraft has no difference: " + Kinds[kind]);
            Check(Differences(kind, "RC10_OPTION=213 RC14_OPTION=17") == "", "Optional and free channels are allowed");
        }
        foreach (var (changes, expected) in new[]
        {
            ("RCMAP_ROLL=4", "RCMAP_ROLL=1"), ("RC2_REVERSED=1", "RC2_REVERSED=0"), ("FLTMODE_CH=6", "FLTMODE_CH=8"),
            ("FLTMODE1=0", "FLTMODE1=6"), ("FLTMODE6=2", "FLTMODE6=4"), ("FLTMODE2=none", "FLTMODE2=5"),
            ("RC5_OPTION=0", "RC5_OPTION=153"), ("RC8_OPTION=17", "RC8_OPTION=0"), ("RC3_OPTION=17", "RC3_OPTION=0"),
            // A function moves to its own channel, and only when that channel can take it.
            ("RC5_OPTION=0 RC13_OPTION=153", "RC5_OPTION=153 RC13_OPTION=0"), ("RC13_OPTION=153", "RC13_OPTION=0"),
            ("RC6_OPTION=213", "RC6_OPTION=0 RC10_OPTION=213"), ("RC6_OPTION=213 RC10_OPTION=213", "RC6_OPTION=0"),
            ("RC6_OPTION=213 RC10_OPTION=28", "RC6_OPTION=? RC10_OPTION=?"), ("RC5_OPTION=213", "RC5_OPTION=153 RC10_OPTION=213"),
            ("RC1_OPTION=213 RC10_OPTION=213", "RC1_OPTION=0"), ("RC10_OPTION=28", "RC10_OPTION=?"),
            ("RC13_OPTION=28 RC14_OPTION=28", "RC14_OPTION=?"), ("RC8_OPTION=28 RC13_OPTION=28", "RC8_OPTION=0"),
        }) { Check(Differences(0, changes) == expected, changes + " gave: " + Differences(0, changes)); }
        foreach (var (changes, expected) in new[]
        {
            ("Q_RTL_MODE=0", "Q_RTL_MODE=1"), ("Q_RTL_MODE=3", "Q_RTL_MODE=1"), ("RTL_AUTOLAND=2", "RTL_AUTOLAND=0"),
            ("Q_GUIDED_MODE=0", "Q_GUIDED_MODE=1"), ("Q_OPTIONS=32", ""), ("Q_OPTIONS=36", "Q_OPTIONS=32"),
        }) { Check(Differences(1, changes) == expected, changes + " gave: " + Differences(1, changes)); }
        foreach (var (changes, removed) in new[] { ("RC5_OPTION=31", true), ("RC8_OPTION=213 RC10_OPTION=28", true),
            ("RC5_OPTION=31 RC13_OPTION=31", false), ("RC6_OPTION=213 RC10_OPTION=0", false), ("RC5_OPTION=0", false) })
        { Check(Differences(0, changes, "Why").Contains("This removes the present function") == removed, "A lost function is not announced: " + changes + " gave: " + Differences(0, changes) + ": " + Differences(0, changes, "Why")); }
        for (int button = 1; button <= 6; button++)
        {
            Check(Mode(button, 0).Number != 3 && Mode(button, 1).Number != 10 && Mode(button, 2).Number != 10, "No button starts a mission");
            Check(Mode(button, 1).Number != 0, "A QuadPlane has no Manual button, because Manual stops the lift motors");
        }
        TestGuide(File.ReadAllLines(guide));
        TestTransmitter();
        using (var peer = new Peer(true)) { TestControlsPage(peer, directory); }
    }

    private static void TestGuide(string[] guide)
    {
        var rows = guide.Where(line => line.StartsWith("|")).Select(line => line.Trim('|').Split('|').Select(cell => cell.Trim()).ToArray()).ToList();
        void Has(string message, params string[] start) => Check(rows.Count(row => row.Length >= start.Length &&
            start.Select((cell, index) => cell == "" || row[index] == cell).All(same => same)) == 1, "The guide row is different: " + message);
        string Cell(int button, int kind) { var mode = Mode(button, kind); return mode.Name + " (" + mode.Number + ")"; }
        for (int button = 1; button <= 6; button++)
        {
            object item = ((Array)Rule<object>("Buttons")).GetValue(button - 1);
            Has("button " + button, button.ToString(), Field<string>(item, "Function"), Cell(button, 0), Cell(button, 1), Cell(button, 2));
        }
        var sticks = Rule<(string Name, string Parameter)[]>("Sticks");
        for (int index = 0; index < sticks.Length; index++) { Has(sticks[index].Name, (index + 1).ToString(), sticks[index].Name, "`" + sticks[index].Parameter + "`"); }
        var switches = Rule<(int Channel, int Option, string Function, bool Required)[]>("Switches");
        foreach (var item in switches)
        { Has(item.Function, item.Channel.ToString(), item.Function, item.Option.ToString(), item.Required ? "Each aircraft" : "Optional"); }
        Check(rows.Count(row => row.Last() == "Each aircraft" || row.Last() == "Optional") == switches.Length, "The guide has an extra switch");
        foreach (var item in Rule<(string Parameter, int Value, string, string, string)[]>("QuadPlane"))
        { Has(item.Parameter, "`" + item.Parameter + "`", item.Value.ToString()); }
        string[] values = rows.Single(row => row[0] == "TX15 value"), ranges = rows.Single(row => row[0] == "PWM range");
        var at = Mapping.GetMethod("ButtonAt", Static);
        int? ButtonAt(double pwm) => (int?)at.Invoke(null, new object[] { pwm });
        for (int button = 1; button <= 6; button++)
        {
            double value = double.Parse(values[button]);
            double[] range = ranges[button].Split(new[] { " to " }, StringSplitOptions.None).Select(double.Parse).ToArray();
            Check(ButtonAt(range[0]) == button && ButtonAt(range[1]) == button && value >= range[0] + 40 && value <= range[1] - 40,
                "Button value is well inside its own range: " + button);
        }
        Check(ButtonAt(0) == null && ButtonAt(800) == null && ButtonAt(2200) == null && ButtonAt(double.NaN) == null, "No signal selects no button");
    }

    private static void TestTransmitter()
    {
        var values = Standard(0); values["RC2_REVERSED"] = 1; values["RC1_MIN"] = 1000; values["RC1_MAX"] = 2000;
        Func<string, double?> read = name => values.TryGetValue(name, out float value) ? value : (double?)null;
        object test = Create("TransmitterTest", read, new Func<string, double?, string>((name, value) => name + ":" + value));
        var items = Field<IList>(test, "Items").Cast<object>().ToList();
        object Item(string name) => items.Single(item => Field<string>(item, "Name") == name);
        bool Passed(object item) => (bool)item.GetType().GetProperty("Passed", Hidden).GetValue(item);
        var channels = Enumerable.Repeat(1500d, 17).ToArray();
        void Send(int channel, double pwm) { channels[channel] = pwm; Call(test, "Observe", new Func<int, double>(number => channels[number])); }
        Send(5, 1000);
        Check(items.Count == 11 && Field<string>(Item("Roll stick"), "State") == "Center" && !items.Take(4).Any(Passed), "Centered sticks have not passed");
        Send(1, 1950); Check(Field<string>(Item("Roll stick"), "State").StartsWith("Right") && !Passed(Item("Roll stick")), "One end is not a full test");
        Send(1, 1150); Check(!Passed(Item("Roll stick")), "A stick that misses its calibrated end does not pass");
        Send(1, 1050); Check(Passed(Item("Roll stick")), "Both ends pass");
        Send(2, 1850); Check(Field<string>(Item("Pitch stick"), "State").StartsWith("Nose down"), "A reversed channel shows what the aircraft does");
        Send(8, 1158); Check(Passed(Item("Mode button 1")) && Field<string>(Item("Mode button 1"), "Function") == "FLTMODE1:6" &&
            !Passed(Item("Mode button 2")), "Only the button that the pilot pressed has passed");
        Check(!Passed(Item("Mode button 4")), "The button that was already on passed without a press");
        Send(8, 1500); Check(Passed(Item("Mode button 4")), "The first button passes when the pilot presses it again");
        Check(Field<string>(Item("Channel 5"), "Function").Contains("arms the aircraft") && !Passed(Item("Channel 5")), "The arm switch has a warning");
        Send(5, 2000); Check(Passed(Item("Channel 5")), "A switch passes after low and high");
        Send(1, 0); Check(Field<bool>(Item("Roll stick"), "Problem") && Field<string>(Item("Roll stick"), "State") == "No signal", "No signal is shown");
    }

    private static void TestControlsPage(Peer peer, string directory)
    {
        var values = Standard(1);
        foreach (var pair in new Dictionary<string, float> { ["FLTMODE1"] = 17, ["Q_RTL_MODE"] = 0, ["RC5_OPTION"] = 0, ["RC7_OPTION"] = 153, ["RC10_OPTION"] = 28 })
        { values[pair.Key] = pair.Value; }
        peer.Config.Inputs = Newtonsoft.Json.Linq.JArray.FromObject(new[] { new InputBinding { Id = "tilt", Name = "Camera tilt", Device = "Ground stick",
            Enabled = true, Source = "Axis", Action = "gimbal:pitch" } });
        Output.GetMethod("Initialize", Static).Invoke(null, new object[] { peer.Config });
        WindowsFormsSynchronizationContext.AutoInstall = false;
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000), ClientSize = new System.Drawing.Size(1040, 1180) })
        using (var view = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
        {
            view.Dock = DockStyle.Fill; form.Controls.Add(view); form.Show();
            string Text(string field) => Field<Wpf.TextBlock>(view, field).Text;
            Wpf.Button Button(string field) => Field<Wpf.Button>(view, field);
            // The page continues on the UI thread after each write, as it does in Mission Planner.
            void Finish(Task task)
            {
                var clock = System.Diagnostics.Stopwatch.StartNew();
                while (!task.IsCompleted && clock.ElapsedMilliseconds < 12000) { peer.Pump(5); Application.DoEvents(); }
                Check(task.IsCompleted, "The page did not finish a write before its deadline"); task.GetAwaiter().GetResult();
            }
            void Update() { Call(view, "UpdateData"); Application.DoEvents(); }
            Check(Text("_status").StartsWith("This aircraft has no standard"), "Fence-only parameters give no result: " + Text("_status"));
            peer.Load(values); peer.Heartbeat(false); peer.Pump(40); Update();
            Check(Text("_status").StartsWith("5 controls are different"), "The page finds each difference: " + Text("_status"));
            var shown = Field<Wpf.Grid>(view, "_rows").Children.OfType<Wpf.TextBlock>().Select(text => text.Text).ToList();
            Check(shown.Contains("QSTABILIZE (17)") && shown.Contains("Arm and disarm"), "Each row shows the value now and the standard in words");
            Check(Button("_fix").IsEnabled && Button("_undoButton").Visibility == System.Windows.Visibility.Collapsed, "Only Fix is offered");
            void Save(string name)
            {
                form.PerformLayout(); Application.DoEvents();
                using (var image = NOMAD.Testing.ControlRender.Capture(view)) { image.Save(Path.Combine(directory, name + ".png")); }
                // The image can take longer than a heartbeat stays fresh.
                peer.Heartbeat(false); peer.Pump(40);
            }
            Save("controls-different");
            var confirm = view.GetType().GetProperty("Confirm", Hidden);
            string question = null; bool answer = false;
            confirm.SetValue(view, new Func<string, bool>(text => { question = text; return answer; }));
            int writes = peer.Writes;
            Finish((Task)Call(view, "FixAsync"));
            Check(peer.Writes == writes && question.Contains("Remove the propellers") && question.Contains("Mode button 1"), "Cancel writes nothing");
            answer = true; peer.Heartbeat(true); peer.Pump(40); Update();
            Finish((Task)Call(view, "FixAsync"));
            Check(peer.Writes == writes && !Button("_fix").IsEnabled && Text("_hint").Contains("Disarm"), "An armed aircraft is not changed");
            peer.Heartbeat(false); peer.Pump(40); Update(); peer.Written.Clear();
            peer.Connection.giveComport = true;
            // Not a pool thread: on a busy computer, that starts too late.
            var busy = new Thread(() => { Thread.Sleep(400); peer.Connection.giveComport = false; });
            busy.Start();
            Finish((Task)Call(view, "FixAsync")); busy.Join();
            Check(peer.Values["FLTMODE1"] == 11 && peer.Values["Q_RTL_MODE"] == 1 && peer.Values["RC5_OPTION"] == 153 && peer.Values["RC7_OPTION"] == 0 &&
                peer.Values["RC10_OPTION"] == 28 && peer.Writes == writes + 4, "Fix corrects the clear values and leaves the choice: " + Text("_result") +
                $" nativeBusy={peer.Connection.giveComport}, payloadBusy={Output.GetField("_payloadBusy", Static).GetValue(null)}, writes={string.Join(",", peer.Written)}");
            Check(peer.Written.IndexOf("RC5_OPTION") < peer.Written.IndexOf("RC7_OPTION"), "The arm function is never missing while it moves");
            Check(Text("_result").StartsWith("Fixed and verified 4 settings") && Text("_status").StartsWith("1 control is different"), Text("_result"));
            Check(Button("_fix").Visibility == System.Windows.Visibility.Collapsed && Button("_undoButton").IsEnabled, "Undo is offered after a fix");
            Save("controls-fixed");
            Finish((Task)Call(view, "UndoAsync"));
            Check(peer.Values["FLTMODE1"] == 17 && peer.Values["RC5_OPTION"] == 0 && peer.Values["RC7_OPTION"] == 153, "Undo writes the previous values");
            // Somebody changes a value after the undo. That value is now the previous one.
            void Outside(float mode)
            { peer.Values["FLTMODE1"] = mode; Call(peer, "Parameter", "FLTMODE1", mode); peer.Heartbeat(false); peer.Pump(60); Update(); }
            Outside(5);
            Check(Button("_undoButton").Visibility == System.Windows.Visibility.Collapsed, "Undo is not offered again after a full undo");
            Finish((Task)Call(view, "FixAsync")); Finish((Task)Call(view, "UndoAsync"));
            Check(peer.Values["FLTMODE1"] == 5 && peer.Values["RC5_OPTION"] == 0, "A second undo wrote an older value: " + peer.Values["FLTMODE1"]);
            Outside(17);
            peer.IgnoreValue = true; Finish((Task)Call(view, "FixAsync")); peer.IgnoreValue = false;
            Check(Text("_result").StartsWith("Stopped at") && Text("_result").Contains("after 0 of 4") && Text("_result").Contains("can also have changed"),
                "A refused value is reported: " + Text("_result"));
            peer.Heartbeat(false); peer.Pump(40); Update();
            Finish((Task)Call(view, "FixAsync")); Check(peer.Values["FLTMODE1"] == 11, "Fix works again after a stop: " + Text("_result"));
            using (var second = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
            {
                peer.Heartbeat(false); peer.Pump(40); Call(second, "UpdateData");
                confirm.SetValue(second, new Func<string, bool>(text => { question = text; return true; }));
                Check(Field<Wpf.Button>(second, "_undoButton").IsEnabled, "Undo is available after the page was closed and opened again");
                peer.IgnoreValue = true; Finish((Task)Call(second, "UndoAsync")); peer.IgnoreValue = false;
                peer.Heartbeat(false); peer.Pump(40); Call(second, "UpdateData");
                Finish((Task)Call(second, "UndoAsync"));
                Check(peer.Values["FLTMODE1"] == 17 && peer.Values["Q_RTL_MODE"] == 0 && peer.Values["RC5_OPTION"] == 0 && peer.Values["RC7_OPTION"] == 153,
                    "Undo restores every original value after an undo that stopped: " + question);
            }
            // The second write reaches the aircraft, but its answers are lost: Undo asks the aircraft and restores both.
            peer.Heartbeat(false); peer.Pump(40); Update(); int count = 0;
            peer.OnWrite = name => { if (++count == 2) { peer.LoseAnswers = true; } };
            Finish((Task)Call(view, "FixAsync")); peer.OnWrite = null;
            Check(Text("_result").Contains("after 1 of 4") && Text("_result").Contains("can also have changed"), "A lost answer is reported: " + Text("_result"));
            peer.Heartbeat(false); peer.Pump(40); Update(); Finish((Task)Call(view, "UndoAsync"));
            Check(Text("_result").StartsWith("The aircraft did not answer"), "Undo does not guess: " + Text("_result"));
            peer.LoseAnswers = false; peer.Heartbeat(false); peer.Pump(40); Update(); Finish((Task)Call(view, "UndoAsync"));
            Check(peer.Values["FLTMODE1"] == 17 && peer.Values["Q_RTL_MODE"] == 0 && peer.Values["RC5_OPTION"] == 0 && Text("_result").StartsWith("Restored"),
                "Undo restores a setting that was never confirmed: " + Text("_result"));
            // The aircraft arms while a correction waits for the link.
            peer.Heartbeat(false); peer.Pump(40); Update(); writes = peer.Writes; peer.Connection.giveComport = true;
            var arming = (Task)Call(view, "FixAsync"); Thread.Sleep(100); peer.Heartbeat(true); peer.Connection.giveComport = false; Finish(arming);
            Check(peer.Writes == writes && Text("_result").Contains("after 0 of 4") && !Text("_result").Contains("can also"),
                "An aircraft that arms during the wait is not changed: " + Text("_result"));
            Thread.Sleep(3600); Update();
            Check(Text("_hint").Contains("Waiting for the aircraft"), "A silent aircraft gives the wrong instruction: " + Text("_hint"));
            peer.Heartbeat(false); peer.Pump(40); Update();

            peer.Channels(1500, 1500, 1100, 1500, 1000, 1500, 1000, 1158); peer.Pump(60); Update();
            Call(view, "StartTest");
            var service = Plugin.GetType("NOMAD.MissionPlanner.NomadJoystickService", true).GetProperty("Test", BindingFlags.Static | BindingFlags.NonPublic);
            Check(service.GetValue(null) != null && Text("_testStatus").StartsWith("0 of 13"), "The test starts with the live channels: " + Text("_testStatus"));
            foreach (ushort roll in new ushort[] { 1100, 1900 })
            { peer.Channels(roll, 1500, 1100, 1500, 1000, 1500, 2000, 1293); peer.Pump(60); Call(view, "ObserveTest"); }
            Check(Text("_testStatus").StartsWith("3 of 13") && Text("_testStatus").Contains("Aircraft mode"), "Moved controls pass: " + Text("_testStatus"));
            Save("controls-test");
            bool Suppressed() => (bool)Call(service.GetValue(null), "Suppresses", peer.Config);
            Check(Suppressed(), "The ground controls only light up during the test");
            peer.Heartbeat(true); peer.Pump(40);
            Check(!Suppressed(), "The ground controls must work as soon as the aircraft arms"); Call(view, "ObserveTest");
            Check(Text("_testStatus").Contains("The aircraft is armed"), "The page says that the controls work: " + Text("_testStatus"));
            peer.Heartbeat(false); peer.Pump(40); Check(Suppressed(), "The test takes the controls again after the aircraft disarms");
            view.Visible = false; Application.DoEvents();
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("left this page"), "Leaving the page gives the controls back");
            view.Visible = true; Call(view, "StartTest"); Check(service.GetValue(null) != null, "The test starts again");
            using (var window = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual, Location = new System.Drawing.Point(-20000, -20000) })
            using (var second = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
            {
                window.Controls.Add(second); window.Show(); peer.Heartbeat(false); peer.Pump(40);
                Call(second, "StartTest"); object other = service.GetValue(null); Call(view, "ObserveTest");
                Check(other != null && service.GetValue(null) == other && Text("_testStatus").Contains("another NOMAD window"),
                    "A test in a second window ends the first one and keeps running");
            }
            Check(service.GetValue(null) == null, "Closing the page gives the controls back");
            Call(view, "StartTest"); Check(service.GetValue(null) != null, "The test starts after the second window closed");
            Thread.Sleep(3600); Call(view, "ObserveTest");
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("does not respond"), "A silent aircraft stops the test");
            peer.Heartbeat(false); peer.Pump(40); Call(view, "StartTest"); peer.Connection.ReadOnly = true; Update();
            Check(service.GetValue(null) == null, "A lost aircraft stops the test");
            Call(view, "StartTest"); Check(service.GetValue(null) != null, "Ground station controls can be tested without an aircraft");
            Call(view, "ObserveTest"); Check(!Text("_testStatus").Contains("Every control works"), "A test without an aircraft is not complete");
            Check(Suppressed(), "The ground controls only light up without an aircraft"); peer.Connection.ReadOnly = false;
            Check(!Suppressed(), "The ground controls must work before the page sees the new aircraft"); Update();
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("An aircraft connected"),
                "A new aircraft ends the test, so its controls work when it arms");
        }
    }
}
