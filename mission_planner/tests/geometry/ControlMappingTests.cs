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
        string Words(string name, double value) => (string)Mapping.GetMethod("Describe", Static).Invoke(null,
            new[] { Enum.ToObject(Plugin.GetType("NOMAD.MissionPlanner.MappedAircraft", true), 1), name, value });
        foreach (var (name, value, words) in new[] { ("FLTMODE1", 17, "QSTABILIZE (17)"), ("FLTMODE1", 23, null), ("FLTMODE_CH", 6, "Channel 6"),
            ("RCMAP_ROLL", 4, "Channel 4"), ("RC2_REVERSED", 1, "Reversed (1)"), ("RC7_OPTION", 153, "Arm and disarm (153)"), ("RC7_OPTION", 0, "No function (0)"),
            ("RC7_OPTION", 28, null), ("Q_RTL_MODE", 1, "Fly home, land vertically (1)"), ("Q_RTL_MODE", 0, "Off (0)"), ("Q_RTL_MODE", 3, null), ("Q_OPTIONS", 36, "Forward (36)"),
            // 0 is "Off" only where ArduPilot says so. For another setting, the number stays a number.
            ("RTL_AUTOLAND", 0, "Off (0)"), ("Q_GUIDED_MODE", 0, "Off (0)"), ("FLTMODE_CH", 0, "Off (0)"), ("RC1_TRIM", 0, null), ("RC2_REVERSED", 2, null) })
        { Check(Words(name, value) == words, "The words of " + name + "=" + value + " are wrong: " + Words(name, value)); }
        TestGuide(File.ReadAllLines(guide));
        TestTransmitter();
        using (var peer = new Peer(true)) { TestControlsPage(peer, directory); }
        using (var peer = new Peer(true)) { TestStoredValues(peer); }
        using (var peer = new Peer(true)) { TestRestart(peer); }
        TestDialog();
    }

    // Mission Planner stores 28 as 28.000000000000004 and 29 as less than 29. The page must use the value of the aircraft.
    private static void TestStoredValues(Peer peer)
    {
        var values = Standard(1); values["RC5_OPTION"] = 28; peer.Load(values); peer.Heartbeat(false); peer.Pump(40);
        double Stored(string name) => peer.Connection.MAVlist[201, 42].param[name].Value;
        Check(Stored("RC5_OPTION") != 28 && (float)Stored("RC5_OPTION") == 28, "Mission Planner now stores 28 exactly: use a different number");
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000), ClientSize = new System.Drawing.Size(1040, 1180) })
        using (var view = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
        {
            view.Dock = DockStyle.Fill; form.Controls.Add(view); form.Show();
            string Text(string field) => Field<Wpf.TextBlock>(view, field).Text;
            var undo = Field<Wpf.Button>(view, "_undoButton");
            void Update() { peer.Heartbeat(false); peer.Pump(40); Call(view, "UpdateData"); Application.DoEvents(); }
            void Run(string action)
            {
                Update(); var task = (Task)Call(view, action); var clock = System.Diagnostics.Stopwatch.StartNew();
                while (!task.IsCompleted && clock.ElapsedMilliseconds < 12000) { peer.Pump(5); Application.DoEvents(); }
                Check(task.IsCompleted, "The page did not finish " + action + " before its deadline"); task.GetAwaiter().GetResult(); Update();
            }
            view.GetType().GetProperty("Confirm", Hidden).SetValue(view, new Func<string, bool>(text => true));
            peer.IgnoreValue = true; Run("FixAsync"); peer.IgnoreValue = false;
            Check(Text("_status") == "NOMAD did not change the aircraft" && undo.Visibility == System.Windows.Visibility.Collapsed,
                "The aircraft kept 28, but the page says: " + Text("_status") + ", Undo is " + undo.Visibility);
            Run("FixAsync"); Check(peer.Values["RC5_OPTION"] == 153, "Fix did not write the arm function: " + Text("_result"));
            // The undo reaches the aircraft, but its answers are lost. The next read finds the previous value.
            peer.OnWrite = name => peer.LoseAnswers = true; Run("UndoAsync"); peer.OnWrite = null; peer.LoseAnswers = false;
            int writes = peer.Writes; Run("UndoAsync");
            Check(peer.Values["RC5_OPTION"] == 28 && peer.Writes == writes && Text("_result").StartsWith("Nothing to undo") &&
                undo.Visibility == System.Windows.Visibility.Collapsed,
                $"A good undo of 28 is offered again: {Text("_result")}, writes={peer.Writes - writes}, Undo is {undo.Visibility}");
            // Only the bit for a wing landing goes away. 29 without it is 25.
            values = Standard(1); values["Q_OPTIONS"] = 29; peer.Load(values); Run("FixAsync");
            Check(peer.Values["Q_OPTIONS"] == 25, "Fix changed other options of 29: " + peer.Values["Q_OPTIONS"]);
        }
    }

    // The next step after a correction is outside of NOMAD, so no button is the main one until the aircraft starts again.
    private static void TestRestart(Peer peer)
    {
        var values = Standard(1); values["FLTMODE1"] = 17; peer.Load(values); peer.Clock(600000); peer.Heartbeat(false); peer.Pump(40);
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000), ClientSize = new System.Drawing.Size(1040, 760) })
        using (var view = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
        {
            view.Dock = DockStyle.Fill; form.Controls.Add(view); form.Show();
            string Text(string field) => Field<Wpf.TextBlock>(view, field).Text;
            bool Main(string field) { var button = Field<Wpf.Button>(view, field); return button.Style == button.FindResource("NomadMainButton"); }
            void Update() { peer.Heartbeat(false); peer.Pump(40); Call(view, "UpdateData"); Application.DoEvents(); }
            Update(); Check(Main("_fix") && !Main("_testButton"), "Fix is not the next step of an aircraft with a difference");
            view.GetType().GetProperty("Confirm", Hidden).SetValue(view, new Func<string, bool>(text => true));
            var task = (Task)Call(view, "FixAsync"); var clock = System.Diagnostics.Stopwatch.StartNew();
            while (!task.IsCompleted && clock.ElapsedMilliseconds < 12000) { peer.Pump(5); Application.DoEvents(); }
            Check(task.IsCompleted, "The correction did not finish before its deadline"); task.GetAwaiter().GetResult();
            peer.Clock(601000); Update();
            Check(Text("_status") == "Restart the aircraft" && Text("_hint") ==
                "1 setting is fixed and verified. Start the test after the restart." && !Field<Wpf.Button>(view, "_testButton").IsEnabled,
                "The page does not ask for the restart first: " + Text("_status") + ": " + Text("_hint"));
            // The operator leaves the page and comes back.
            string Reopened(out bool canTest)
            {
                using (var second = (UserControl)Create("NOMADControlsView", peer.Config, CancellationToken.None))
                {
                    peer.Heartbeat(false); peer.Pump(40); Call(second, "UpdateData");
                    canTest = Field<Wpf.Button>(second, "_testButton").IsEnabled;
                    return Field<Wpf.TextBlock>(second, "_status").Text;
                }
            }
            string reopened = Reopened(out bool ready);
            Check(reopened == "Restart the aircraft" && !ready, "A page that opens again forgets the restart: " + reopened);
            // A change of the NOMAD settings is not a restart of the aircraft.
            void Settings(string method) => Output.GetMethod(method, Static).Invoke(null, new object[] { peer.Config });
            Settings("UpdateSettings"); Update(); Update();
            Check(Text("_status") == "Restart the aircraft" && !Field<Wpf.Button>(view, "_testButton").IsEnabled && Button("_undoButton"),
                "A settings save ends the restart: " + Text("_status"));
            reopened = Reopened(out ready);
            Check(reopened == "Restart the aircraft" && !ready, "A page that opens after a settings save forgets the restart: " + reopened);
            bool Button(string field) => Field<Wpf.Button>(view, field).Visibility == System.Windows.Visibility.Visible;
            // An undo that sends nothing does not end the restart.
            view.GetType().GetProperty("Confirm", Hidden).SetValue(view, new Func<string, bool>(text => { peer.Heartbeat(true); peer.Pump(40); return true; }));
            int writes = peer.Writes; task = (Task)Call(view, "UndoAsync"); clock.Restart();
            while (!task.IsCompleted && clock.ElapsedMilliseconds < 12000) { peer.Pump(5); Application.DoEvents(); }
            Check(task.IsCompleted, "The undo did not finish before its deadline"); task.GetAwaiter().GetResult(); Update();
            Check(peer.Writes == writes && Text("_status") == "NOMAD did not change the aircraft" && Text("_hint").Contains("Restart it before the test") &&
                !Field<Wpf.Button>(view, "_testButton").IsEnabled, "An undo that sent nothing ends the restart: " + Text("_status") + ": " + Text("_hint"));
            var started = view.GetType().GetField("_started", Static); object seen = started.GetValue(null);
            started.SetValue(null, null); reopened = Reopened(out ready); started.SetValue(null, seen);
            Check(reopened == "Restart the aircraft" && !ready, "Without a clock, the test can start before the restart: " + reopened);
            peer.Clock(4000); Update();
            Check(Text("_status") == "The settings match the team standard" && Main("_testButton"),
                "The page did not see the new start of the aircraft: " + Text("_status") + ": " + Text("_hint"));
            var unconfirmed = view.GetType().GetField("_unconfirmed", Static);
            unconfirmed.SetValue(null, "FLTMODE1"); Settings("UpdateSettings"); reopened = Reopened(out ready); unconfirmed.SetValue(null, null);
            Check(reopened == "NOMAD does not know all settings of the aircraft" && !ready,
                "A page that opens again forgets a setting that the aircraft did not confirm: " + reopened);

            // The aircraft started with the corrected value. The undo arrives, but its answers are lost. The next undo finds nothing to
            // write, and the aircraft still uses the corrected value.
            // The clock of the aircraft continues while a write waits for its answer.
            var uptime = System.Diagnostics.Stopwatch.StartNew(); uint first = 8000;
            void Tick() => peer.Clock(first + (uint)uptime.ElapsedMilliseconds);
            void Run(string method, bool lose)
            {
                // The first update can make a new session, and a session needs a heartbeat of its own.
                Tick(); Update(); Update(); if (lose) { peer.OnWrite = name => peer.LoseAnswers = true; }
                var run = (Task)Call(view, method); var limit = System.Diagnostics.Stopwatch.StartNew();
                while (!run.IsCompleted && limit.ElapsedMilliseconds < 30000) { peer.Pump(5); Application.DoEvents(); }
                Check(run.IsCompleted, method + " did not finish before its deadline"); run.GetAwaiter().GetResult();
                peer.OnWrite = null; peer.LoseAnswers = false; Tick(); Update();
            }
            view.GetType().GetProperty("Confirm", Hidden).SetValue(view, new Func<string, bool>(text => true));
            Run("UndoAsync", true);
            Check(peer.Values["FLTMODE1"] == 17 && Text("_status") == "NOMAD does not know if the setting is undone",
                "The undo without an answer is different: " + peer.Values["FLTMODE1"] + ": " + Text("_status") + ": " + Text("_result"));
            Run("UndoAsync", false);
            var restart = view.GetType().GetField("_restart", Static);
            Check(Text("_result").StartsWith("Nothing to undo") && (bool)restart.GetValue(null) && !Field<Wpf.Button>(view, "_testButton").IsEnabled,
                "An undo with nothing to write ends a necessary restart: " + Text("_status") + ": " + Text("_result"));

            // The aircraft changes during a correction, and the new one already has a correction. The late result is not for it.
            uptime.Restart(); first = 1000; Tick(); Update(); Check(!(bool)restart.GetValue(null), "The new start did not end the restart");
            var originals = (IDictionary)view.GetType().GetField("Originals", Static).GetValue(null);
            var corrected = view.GetType().GetField("_corrected", Static);
            peer.OnWrite = name =>
            {
                peer.OnWrite = null; Settings("Initialize"); originals.Clear(); originals["RC9_OPTION"] = 1f;
                corrected.SetValue(null, Output.GetProperty("PlanGeneration", Static).GetValue(null));
            };
            Run("FixAsync", false);
            Check(originals.Count == 1 && originals.Contains("RC9_OPTION") && !(bool)restart.GetValue(null) && unconfirmed.GetValue(null) == null &&
                Text("_status") != "Restart the aircraft", "A late result changes the state of a different aircraft: " + originals.Count + ": " + Text("_status"));
            originals.Clear(); Run("FixAsync", false); restart.SetValue(null, false); Update();

            // The result of a test is for one start of the aircraft and for its settings.
            bool Complete() => (bool)view.GetType().GetProperty("TestComplete", Hidden).GetValue(view);
            void CompleteTest()
            {
                peer.Clock(600000); Update(); Call(view, "StartTest");
                foreach (object cell in Field<IList>(view, "_cells"))
                {
                    object item = Field<object>(cell, "Item");
                    foreach (string end in new[] { "Low", "High" }) { item.GetType().GetField(end, Hidden).SetValue(item, true); }
                    item.GetType().GetField("Problem", Hidden).SetValue(item, false);
                }
                Call(view, "Answer", true); Update();
                Check(Complete(), "The test is not complete: " + Text("_testStatus"));
            }
            CompleteTest(); peer.Values["RC7_OPTION"] = 17; Call(peer, "Parameter", "RC7_OPTION", 17f); peer.Pump(60); Update();
            Check(!Complete() && Text("_testStatus").StartsWith("The control settings changed"), "A test stays complete with a new switch: " + Text("_testStatus"));
            CompleteTest(); peer.Clock(1000); Update();
            Check(!Complete() && Text("_testStatus").StartsWith("The aircraft started again"), "A test stays complete after a new start: " + Text("_testStatus"));
        }
    }

    // Enter alone and Escape both write nothing.
    private static void TestDialog()
    {
        var changes = new List<(string, string, string, string)> { ("Mode button 1", "QSTABILIZE (17)", "RTL (11)", "") };
        using (var dialog = (Form)Create("ControlChangeDialog", "Fix 1 setting on System 1?", "Profile: Example", "Fix 1 setting", "Note.", changes))
        {
            dialog.StartPosition = FormStartPosition.Manual; dialog.Location = new System.Drawing.Point(-20000, -20000);
            dialog.Show(); Application.DoEvents();
            var focused = System.Windows.Input.Keyboard.FocusedElement as Wpf.Button;
            Check(focused != null && (string)focused.Content == "Cancel", "Enter alone writes to the aircraft: the focus is on " + focused?.Content);
            var root = (System.Windows.UIElement)dialog.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child;
            dialog.DialogResult = DialogResult.None;
            root.RaiseEvent(new System.Windows.Input.KeyEventArgs(System.Windows.Input.Keyboard.PrimaryDevice,
                System.Windows.PresentationSource.FromVisual(root), 0, System.Windows.Input.Key.Escape)
            { RoutedEvent = System.Windows.Input.Keyboard.PreviewKeyDownEvent });
            Check(dialog.DialogResult == DialogResult.Cancel, "Escape does not cancel the question: " + dialog.DialogResult);
        }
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
        // The last heartbeat, and the time of the test.
        (int Mode, DateTime Received)? heartbeat = null; string modeName = "AltHold"; var now = new DateTime(2026, 1, 1, 12, 0, 0, DateTimeKind.Utc);
        void Observe() => Call(test, "Observe", new Func<int, double>(number => channels[number]), heartbeat, modeName, now);
        void Send(int channel, double pwm) { channels[channel] = pwm; Observe(); }
        void Report(int mode, string name, double seconds) { now = now.AddSeconds(seconds); heartbeat = (mode, now); modeName = name; Observe(); }
        Send(5, 1000);
        Check(items.Count == 11 && Field<string>(Item("Roll stick"), "State") == "At center" && !items.Take(4).Any(Passed), "Centered sticks have not passed");
        Send(1, 1950); Check(Field<string>(Item("Roll stick"), "State").StartsWith("Right") && !Passed(Item("Roll stick")), "One end is not a full test");
        Send(1, 1150); Check(!Passed(Item("Roll stick")), "A stick that misses its calibrated end does not pass");
        Send(1, 1050); Check(Passed(Item("Roll stick")), "Both ends pass");
        Send(2, 1850); Check(Field<string>(Item("Pitch stick"), "State").StartsWith("Nose down"), "A reversed channel shows what the aircraft does");
        TestModeButtons();
        Check(Field<string>(Item("Channel 5"), "Function").Contains("arms the aircraft") && !Passed(Item("Channel 5")), "The arm switch has a warning");
        Send(5, 2000); Check(Passed(Item("Channel 5")), "A switch passes after low and high");
        Send(1, 0); Check(Field<bool>(Item("Roll stick"), "Problem") && Field<string>(Item("Roll stick"), "State") == "No signal", "No signal is shown");

        // The heartbeat comes one time each second, so the first one after a press can still have the previous mode.
        void TestModeButtons()
        {
            object first = Item("Mode button 1"), second = Item("Mode button 2"), fourth = Item("Mode button 4");
            string State(object item) => Field<string>(item, "State");
            bool Refused(object item) => Field<IEnumerable>(test, "Refused").Cast<object>().Contains(item);
            Check(Field<string>(first, "Function") == "FLTMODE1:6", "The page does not show the mode of the button");
            Report(2, "AltHold", 1);
            Check(!Passed(fourth) && State(fourth).StartsWith("On now. Press a different"), "The button that was already on passed without a press");
            now = now.AddSeconds(0.5); Send(8, 1158);
            Check(!Passed(first) && State(first) == "Pressed", "A press passed before the aircraft reported its mode: " + State(first));
            Report(2, "AltHold", 0.5); Check(!Passed(first) && !Refused(first), "The first heartbeat after a press is not a refusal");
            Report(6, "RTL", 1); Check(Passed(first) && State(first) == "On now" && !Passed(second), "The mode that the aircraft reported did not pass");
            // The pilot or the ground station changes the mode in a different way. That is not a fault of the button.
            for (int beat = 0; beat < 5; beat++) { Report(4, "Guided", 1); }
            Check(Passed(first) && !Refused(first), "A different mode without a press is a warning: " + State(first));
            now = now.AddSeconds(0.2); Send(8, 1293);
            Report(4, "Guided", 0.8); Report(4, "Guided", 1); Check(!Refused(second), "The page did not wait for the aircraft");
            Report(4, "Guided", 1.3);
            Check(!Passed(second) && Refused(second) && State(second) == "Pressed. The aircraft stays in Guided.", "A refused mode is not shown: " + State(second));
            Report(5, "Loiter", 1); Check(Passed(second) && !Refused(second), "A late answer did not pass");
            now = now.AddSeconds(0.2); Send(8, 1500); for (int beat = 0; beat < 4; beat++) { Report(5, "Loiter", 1); }
            now = now.AddSeconds(0.2); Send(8, 1158);
            Check(Refused(fourth) && State(fourth) == "The aircraft did not change its mode. Press it again.", "A refused button is forgotten: " + State(fourth));
            Report(6, "RTL", 1); now = now.AddSeconds(0.2); Send(8, 1500); Check(!Refused(fourth), "A new press keeps the old refusal");
            Report(2, "AltHold", 1); Check(Passed(fourth), "The first button did not pass when the pilot pressed it again");
            // The aircraft refuses the next press of the same button, and then the pilot only taps it.
            now = now.AddSeconds(0.2); Send(8, 1158); Report(6, "RTL", 1);
            now = now.AddSeconds(0.2); Send(8, 1500); for (int beat = 0; beat < 4; beat++) { Report(6, "RTL", 1); }
            Check(Refused(fourth) && !Passed(fourth), "A refused button keeps its check mark");
            foreach (ushort pulse in new ushort[] { 1158, 1500, 1158 }) { now = now.AddSeconds(0.2); Send(8, pulse); }
            Check(!Refused(fourth) && !Passed(fourth), "A press without an answer gives the check mark back");
        }
    }

    // The page without a mouse: Tab goes to each action in the order of the screen, the ring shows it, and Enter starts the test.
    private static void TestKeyboard(UserControl view, Action heartbeat)
    {
        var page = (System.Windows.FrameworkElement)view.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child;
        System.Windows.IInputElement Focused() => System.Windows.Input.Keyboard.FocusedElement;
        page.MoveFocus(new System.Windows.Input.TraversalRequest(System.Windows.Input.FocusNavigationDirection.First));
        var stops = new List<string>();
        for (int step = 0; step < 6 && Focused() is Wpf.Control stop; step++)
        {
            Application.DoEvents(); page.UpdateLayout();
            string name = System.Windows.Automation.AutomationProperties.GetName(stop);
            if (stops.Contains(name)) { break; }
            stops.Add(name);
            var ring = (Wpf.Border)stop.Template.FindName("Ring", stop);
            Check(ring != null && ring.Visibility == System.Windows.Visibility.Visible, "The focus is not visible on " + name);
            stop.MoveFocus(new System.Windows.Input.TraversalRequest(System.Windows.Input.FocusNavigationDirection.Next));
        }
        Check(string.Join(",", stops.Take(2)) == "Fix settings…,Start test", "The keyboard order is wrong: " + string.Join(",", stops));
        var button = Field<Wpf.Button>(view, "_testButton");
        void Enter()
        {
            heartbeat(); button.Focus();
            button.RaiseEvent(new System.Windows.Input.KeyEventArgs(System.Windows.Input.Keyboard.PrimaryDevice,
                System.Windows.PresentationSource.FromVisual(button), 0, System.Windows.Input.Key.Enter)
            { RoutedEvent = System.Windows.Input.Keyboard.KeyDownEvent });
        }
        bool Testing() => (bool)view.GetType().GetProperty("Testing", Hidden).GetValue(view);
        Enter(); Check(Testing() && (string)button.Content == "Stop test" && button.IsKeyboardFocused, "Enter did not start the test, or the focus moved away");
        Enter(); Check(!Testing(), "Enter did not stop the test");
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
            // The aircraft can be in the air, so a refusal gives the condition and does not ask for a landing or to disarm.
            void OnGround(string text) => Check(text.EndsWith("only on the ground and disarmed.") && !text.Contains("isarm the"),
                "The page gives an instruction that is dangerous in the air: " + text);
            string All(string table) => string.Join("|", Texts(Field<Wpf.Grid>(view, table))).Replace('\u00A0', ' ');
            IEnumerable<string> Texts(System.Windows.DependencyObject part) => part is Wpf.TextBlock text ? new[] { text.Text } :
                System.Windows.LogicalTreeHelper.GetChildren(part).OfType<System.Windows.DependencyObject>().SelectMany(Texts);
            // The result column of a correction that stopped.
            string Outcomes() => string.Join(",", Field<Wpf.Grid>(view, "_changeRows").Children.OfType<Wpf.DockPanel>()
                .Select(cell => cell.Children.OfType<Wpf.TextBlock>().Single().Text));
            Check(Text("_status") == "Settings not checked: aircraft type not known" && Text("_hint").Contains("Refresh the parameters"),
                "Fence-only parameters give no result: " + Text("_status"));
            peer.AircraftType = MAVLink.MAV_TYPE.GROUND_ROVER; peer.Heartbeat(false); peer.Pump(40); Update();
            Check(Text("_status") == "The team has no standard for a rover", "The page does not name the vehicle: " + Text("_status"));
            peer.AircraftType = MAVLink.MAV_TYPE.FIXED_WING;
            peer.Load(values); peer.Heartbeat(false); peer.Pump(40); Update();
            Check(Text("_status").StartsWith("5 settings are different"), "The page finds each difference: " + Text("_status"));
            var shown = Field<Wpf.Grid>(view, "_rows").Children.OfType<Wpf.TextBlock>().Select(text => text.Text.Replace('\u00A0', ' ')).ToList();
            Check(shown.Contains("QSTABILIZE (17)") && shown.Contains("RTL (11)") && shown.Contains("Arm and disarm (153)"), "Each row shows the value now and the standard in words");
            Check(All("_rows").Contains("is in use here. Move it to a free channel, then set channel 10 to Gimbal pitch (213).") && !All("_rows").Contains("{"),
                "The row does not say what to do: " + All("_rows"));
            Check(Text("_hint") == "NOMAD can fix 4. Change channel 10 in Mission Planner.", "The next step is wrong: " + Text("_hint"));
            Check(Button("_fix").IsEnabled && Button("_undoButton").Visibility == System.Windows.Visibility.Collapsed, "Only Fix is offered");
            void Save(string name)
            {
                form.PerformLayout(); Application.DoEvents();
                using (var image = NOMAD.Testing.ControlRender.Capture(view)) { image.Save(Path.Combine(directory, name + ".png")); }
                // The image can take longer than a heartbeat stays fresh.
                peer.Heartbeat(false); peer.Pump(40);
            }
            Save("controls-different");
            TestKeyboard(view, () => { peer.Heartbeat(false); peer.Pump(40); });
            var confirm = view.GetType().GetProperty("Confirm", Hidden);
            string question = null; bool answer = false;
            confirm.SetValue(view, new Func<string, bool>(text => { question = text; return answer; }));
            int writes = peer.Writes;
            Finish((Task)Call(view, "FixAsync"));
            Check(peer.Writes == writes && question.Contains("Remove the propellers") && question.Contains("Mode button 1"), "Cancel writes nothing");
            Check(question.StartsWith("Fix 4 settings on System 201, component 42 · QuadPlane?\nProfile: ") && question.Contains("This channel does nothing now."),
                "The question does not name the aircraft as the page does, or a change has no meaning: " + question);
            answer = true; peer.Heartbeat(true); peer.Pump(40); Update();
            Finish((Task)Call(view, "FixAsync"));
            Check(peer.Writes == writes && !Button("_fix").IsEnabled, "An armed aircraft is not changed");
            Check(Text("_status") == "The aircraft is armed" && Text("_hint") ==
                "5 settings are different from the team standard. Land and disarm to fix them or to test.",
                "The state line does not say that the aircraft is armed: " + Text("_status") + ": " + Text("_hint"));
            Call(view, "StartTest"); OnGround(Text("_testStatus"));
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
            Check(Text("_result") == "4 settings are fixed and verified." && Text("_status").StartsWith("1 setting is different") && Text("_hint") ==
                "4 settings are fixed and verified. Change channel 10 in Mission Planner, then restart the aircraft.", Text("_status") + ": " + Text("_hint"));
            Check(Button("_fix").Visibility == System.Windows.Visibility.Collapsed && Button("_undoButton").IsEnabled &&
                Button("_undoButton").Visibility == System.Windows.Visibility.Visible, "Undo is not offered after a fix");
            Check(Outcomes() == "Changed,Changed,Changed,Changed", "The page does not list what it changed: " + Outcomes());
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
            Check(Text("_result") == "Mode button 1: NOMAD could not confirm the new value.", "A refused value is reported: " + Text("_result"));
            // The new read says that the aircraft kept the previous value.
            Check(Text("_status") == "NOMAD did not change the aircraft" && Button("_undoButton").Visibility == System.Windows.Visibility.Collapsed,
                "A refused value looks like a change: " + Text("_status"));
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
            Check(Text("_result") == "RTL landing: NOMAD could not confirm the new value.", "A lost answer is reported: " + Text("_result"));
            // The read after the stop has no answer too, so the page does not guess.
            peer.Heartbeat(false); peer.Pump(40); Update();
            Check(Text("_status") == "Only 1 of 4 settings was fixed" && Outcomes() == "Changed,Not known,Not changed,Not changed",
                "The rows do not agree with the headline: " + Text("_status") + ": " + Outcomes());
            Check(All("_changeRows").StartsWith("1 changed, 1 not known, 2 not changed"), "The count does not agree with the rows: " + All("_changeRows"));
            Check(Text("_hint") == "Do not fly or test. No answer from the aircraft for RTL landing. Channel 7 arms the aircraft now. Fix again, or undo.",
                "The next step is wrong: " + Text("_hint"));
            Check(!Button("_testButton").IsEnabled, "A test can start while a setting of the aircraft is not known");
            Finish((Task)Call(view, "UndoAsync"));
            Check(Text("_result").StartsWith("The aircraft did not answer"), "Undo does not guess: " + Text("_result"));
            peer.LoseAnswers = false; peer.Heartbeat(false); peer.Pump(40); Update(); Finish((Task)Call(view, "UndoAsync"));
            Check(Outcomes() == "" || Field<Wpf.Grid>(view, "_changeRows").Visibility == System.Windows.Visibility.Collapsed,
                "The rows of the stopped correction stay after the undo");
            Check(peer.Values["FLTMODE1"] == 17 && peer.Values["Q_RTL_MODE"] == 0 && peer.Values["RC5_OPTION"] == 0 && Text("_result").EndsWith("restored and verified."),
                "Undo restores a setting that was never confirmed: " + Text("_result"));
            // The second write reaches the aircraft and only its first answers are lost: the read after the stop finds the new value.
            peer.Heartbeat(false); peer.Pump(40); Update(); count = 0;
            peer.OnWrite = name => { if (++count == 2) { peer.LoseAnswers = true; } };
            var stopping = (Task)Call(view, "FixAsync"); var lost = System.Diagnostics.Stopwatch.StartNew();
            var progress = new HashSet<string>();
            // The write and its own read use all their tries first. The page then notes the setting that it reads again.
            while (!stopping.IsCompleted && lost.ElapsedMilliseconds < 30000)
            {
                peer.Pump(5); Application.DoEvents(); progress.Add(Text("_status") + ": " + Outcomes());
                if ((string)view.GetType().GetField("_unconfirmed", Static).GetValue(null) == "Q_RTL_MODE") { peer.LoseAnswers = false; }
            }
            Finish(stopping); peer.OnWrite = null; peer.LoseAnswers = false; peer.Heartbeat(false); peer.Pump(40); Update();
            Check(progress.Contains("Writing setting 2 of 4: Changed,Writing,Waiting,Waiting"), "The page does not show each step: " + string.Join("; ", progress));
            Check(Outcomes() == "Changed,Changed,Not changed,Not changed", "The page did not read the setting again after the stop: " + Outcomes());
            // The undo stops at its second write. The page must not call it a correction.
            count = 0; peer.OnWrite = name => { if (++count == 2) { peer.LoseAnswers = true; } };
            Finish((Task)Call(view, "UndoAsync")); peer.OnWrite = null; peer.LoseAnswers = false; peer.Heartbeat(false); peer.Pump(40); Update();
            Check(Text("_status") == "Only 1 of 2 settings was undone" && Text("_hint").EndsWith("Undo again, or fix the settings.") &&
                Text("_hint").Contains("No answer from the aircraft for "),
                "An undo that stopped has the wrong words: " + Text("_status") + ": " + Text("_hint"));
            Finish((Task)Call(view, "UndoAsync"));
            // The aircraft arms while a correction waits for the link.
            peer.Heartbeat(false); peer.Pump(40); Update(); writes = peer.Writes; peer.Connection.giveComport = true;
            var arming = (Task)Call(view, "FixAsync"); Thread.Sleep(100); peer.Heartbeat(true); peer.Connection.giveComport = false; Finish(arming);
            Check(peer.Writes == writes && Text("_result") == "Mode button 1: the aircraft armed, so NOMAD did not send the new value.",
                "An aircraft that arms during the wait is not changed: " + Text("_result"));
            Thread.Sleep(3600); Update();
            Check(Text("_status") == "The aircraft does not respond" && Text("_hint") == "Keep clear: the aircraft was armed. Check the link.",
                "A silent aircraft gives the wrong instruction: " + Text("_status") + ": " + Text("_hint"));
            peer.Heartbeat(false); peer.Pump(40); Update();

            peer.Channels(1500, 1500, 1100, 1500, 1000, 1500, 1000, 1158); peer.Pump(60); Update();
            Call(view, "StartTest");
            var service = Plugin.GetType("NOMAD.MissionPlanner.NomadJoystickService", true).GetProperty("Test", BindingFlags.Static | BindingFlags.NonPublic);
            Check(service.GetValue(null) != null && Text("_status") == "13 controls left", "The test starts with the live channels: " + Text("_status"));
            Check(Text("_testStatus").Contains("5 settings are different"), "The test does not say that the settings are different: " + Text("_testStatus"));
            string Arm() => Field<object>(view, "_safetyNote").GetType().GetProperty("Words", Hidden).GetValue(Field<object>(view, "_safetyNote")) is Wpf.TextBlock note ? note.Text : "";
            Check(Arm().StartsWith("Propellers must be off.") && Arm().Contains("Arm switch (channel 7) last"), "The arm switch warning is wrong: " + Arm());
            foreach (ushort roll in new ushort[] { 1100, 1900 })
            { peer.Channels(roll, 1500, 1100, 1500, 1000, 1500, 2000, 1293); peer.Pump(60); Call(view, "ObserveTest"); }
            Check(Text("_status") == "11 controls left", "A mode button passed before the aircraft reported its mode: " + Text("_status"));
            peer.Mode = 19; peer.Heartbeat(false); peer.Pump(60); Call(view, "ObserveTest");
            Check(Text("_status") == "10 controls left", "Moved controls pass: " + Text("_status"));
            Save("controls-test");
            bool Suppressed() => (bool)Call(service.GetValue(null), "Suppresses", peer.Config);
            Check(Suppressed(), "The ground controls only light up during the test");
            peer.Heartbeat(true); peer.Pump(40);
            Check(!Suppressed(), "The ground controls must work as soon as the aircraft arms"); Call(view, "ObserveTest");
            Check(Text("_status") == "AIRCRAFT ARMED. Keep\u00A0clear." && Text("_hint") ==
                "On the ground, disarm with the arm switch (channel 7).\nGround station controls can operate again.",
                "An armed aircraft is not the headline of the test: " + Text("_status") + ": " + Text("_hint"));
            Check(Arm() == "Propellers must be off.", "The arm switch warning stays after the aircraft armed: " + Arm());
            peer.Heartbeat(false); peer.Pump(40); Check(Suppressed(), "The test takes the controls again after the aircraft disarms");
            view.Visible = false; Application.DoEvents();
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("left this page"), "Leaving the page gives the controls back");
            view.Visible = true; Call(view, "StartTest"); Check(service.GetValue(null) != null, "The test starts again");
            Call(view, "Answer", true); Check(service.GetValue(null) != null, "The operator can confirm controls that did not move");
            // NOMAD sees that a control moved. It does not know if the control does the correct thing.
            void MoveAll()
            {
                foreach (object cell in Field<IList>(view, "_cells"))
                {
                    object item = Field<object>(cell, "Item");
                    foreach (string end in new[] { "Low", "High" }) { item.GetType().GetField(end, Hidden).SetValue(item, true); }
                    item.GetType().GetField("Problem", Hidden).SetValue(item, false);
                }
                peer.Heartbeat(false); peer.Pump(40); Call(view, "ShowState");
            }
            bool Complete() => (bool)view.GetType().GetProperty("TestComplete", Hidden).GetValue(view);
            MoveAll();
            Check(Text("_status") == "All 13 controls moved" && Text("_hint") == "Was each function and direction correct?",
                "The page says more than NOMAD knows: " + Text("_status") + ": " + Text("_hint"));
            Check((string)Button("_testButton").Content == "Stop test" && Button("_correct").Visibility == System.Windows.Visibility.Visible &&
                Button("_wrongButton").Visibility == System.Windows.Visibility.Visible, "The page does not ask for the answer of the operator");
            Call(view, "StopTest", ""); Check(!Complete() && Text("_testStatus").Contains("13 of 13 controls moved"), "A test is complete without an answer");
            peer.Heartbeat(false); peer.Pump(40); Call(view, "StartTest"); MoveAll(); Call(view, "Answer", true);
            Check(service.GetValue(null) == null && Complete() && Text("_testStatus").StartsWith("Test completed"),
                "A complete test looks like a stop: " + Text("_testStatus"));
            peer.Heartbeat(false); peer.Pump(40); Call(view, "StartTest"); Call(view, "Answer", false);
            Check(service.GetValue(null) == null && Text("_status") == "Do not fly: a control is not correct" && !Text("_hint").StartsWith("It moved last"),
                "A wrong control is not a danger: " + Text("_status") + ": " + Text("_hint"));
            // The roll stick moves, and then the yaw stick. The page names the last one, and says that it only moved last.
            void Sticks(ushort roll, ushort yaw)
            {
                peer.Channels(roll, 1500, 1100, yaw, 1000, 1500, 1000, 1158); peer.Heartbeat(false); peer.Pump(60); Call(view, "ObserveTest");
            }
            Sticks(1500, 1500); Call(view, "StartTest"); Sticks(1500, 1500); Sticks(1900, 1500); Sticks(1900, 1900); Sticks(1900, 1910);
            Call(view, "Answer", false);
            string firstGroup = Texts(Field<Wpf.StackPanel>(view, "_testCells").Children[0]).First();
            Check(Text("_status") == "Do not fly: check yaw stick" && Text("_hint").StartsWith("It moved last before your report. ") &&
                firstGroup == "Moved last before your report",
                "The page does not name the control that moved last: " + Text("_status") + ": " + Text("_hint") + " / " + firstGroup);
            peer.Heartbeat(false); peer.Pump(40); Call(view, "StartTest");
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
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("did not respond"), "A silent aircraft stops the test");
            Check(Text("_status") == "The aircraft does not respond" && Text("_hint") == "Keep clear: the aircraft can be armed. Check the link, then start the test again.",
                "A lost aircraft is not the headline: " + Text("_status") + ": " + Text("_hint"));
            Check(!Button("_testButton").IsEnabled, "A test can start without an answer from the aircraft");
            peer.Heartbeat(false); peer.Pump(40); Call(view, "StartTest"); peer.Connection.ReadOnly = true; Update();
            Check(service.GetValue(null) == null, "A lost aircraft stops the test");
            Check(Text("_status") == "NOMAD cannot check this aircraft", "The header shows an aircraft, but the page says: " + Text("_status"));
            Call(view, "StartTest"); Check(service.GetValue(null) != null, "Ground station controls can be tested without an aircraft");
            Call(view, "ObserveTest"); Check(Text("_status") == "1 control left", "A test without an aircraft has other controls: " + Text("_status"));
            Check(Suppressed(), "The ground controls only light up without an aircraft"); peer.Connection.ReadOnly = false;
            Check(!Suppressed(), "The ground controls must work before the page sees the new aircraft"); Update();
            Check(service.GetValue(null) == null && Text("_testStatus").Contains("An aircraft connected"),
                "A new aircraft ends the test, so its controls work when it arms");
        }
    }
}
