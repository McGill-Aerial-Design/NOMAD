// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Comms;
using MissionPlanner.GCSViews;
using MissionPlanner.Utilities;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;

internal static partial class NativeFenceParametersTests
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
    private const BindingFlags Static = BindingFlags.Static | BindingFlags.NonPublic;
    private static readonly Assembly Plugin = typeof(NOMADConfig).Assembly;
    private static Type Output => Plugin.GetType("NOMAD.MissionPlanner.OutputController", true);
    private static int _checks;
    private static void Check(bool ok, string message) { Interlocked.Increment(ref _checks); if (!ok) { throw new Exception(message); } }
    private static object Call(object owner, string name, params object[] args) => owner.GetType().GetMethod(name, Hidden).Invoke(owner, args);
    private static T Field<T>(object owner, string name) => (T)owner.GetType().GetField(name, Hidden).GetValue(owner);
    private static object Create(string name, params object[] args) => Activator.CreateInstance(
        Plugin.GetType("NOMAD.MissionPlanner." + name, true), Hidden, null, args, null);
    private static T Editor<T>(object view, string name) where T : System.Windows.FrameworkElement
    {
        var editors = (IDictionary)Field<object>(view, "_editors");
        foreach (DictionaryEntry entry in editors)
            if (Field<string>(entry.Key, "Name") == name) return (T)entry.Value;
        throw new Exception("Missing fence editor: " + name);
    }

    [STAThread]
    private static int Main(string[] args)
    {
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string file = Path.Combine(args[0], name + (name == "MissionPlanner" ? ".exe" : ".dll"));
            return File.Exists(file) ? Assembly.LoadFrom(file) : null;
        };
        try { Run(args[1]); TestControlMapping(args[1], args[2]); Console.WriteLine($"PASS native Fence editor/parameters and control mapping: {_checks} checks; synthetic peer only"); return 0; }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
    }

    private static void Run(string directory)
    {
        Settings.CustomUserDataDirectory = directory;
        Settings.AppConfigName = "NOMAD-Fence-Test";
        Settings.FileName = Path.Combine(directory, "host.xml");
        string metadata = Settings.GetDataDirectory();
        Directory.CreateDirectory(metadata);
        foreach (string vehicle in new[] { "SITL", "AP_Periph", "ArduSub", "Rover", "ArduCopter", "ArduPlane", "AntennaTracker", "Blimp", "Heli" })
        {
            File.WriteAllText(Path.Combine(metadata, vehicle + ".apm.pdef.xml"),
                "<paramfile><vehicles><parameters name=\"" + vehicle + "\">" +
                "<param name=\"" + vehicle + ":FENCE_ENABLE\" humanName=\"Fence enabled\"><values><value code=\"0\">Disabled</value><value code=\"1\">Enabled</value><value code=\"2\">Enabled later</value></values></param>" +
                "<param name=\"" + vehicle + ":FENCE_MARGIN\" humanName=\"Fence margin\"><field name=\"Range\">0 100</field><field name=\"Units\">m</field></param>" +
                "<param name=\"" + vehicle + ":FENCE_TYPE\" humanName=\"Fence types\"><field name=\"Bitmask\">0:Altitude,2:Polygon</field></param>" +
                "<param name=\"" + vehicle + ":FLTMODE1\"><values><value code=\"11\">RTL</value><value code=\"17\">QSTABILIZE</value></values></param>" +
                "<param name=\"" + vehicle + ":RC7_OPTION\"><values><value code=\"0\">Do Nothing</value><value code=\"153\">ArmDisarm</value></values></param>" +
                "</parameters></vehicles></paramfile>");
        }
        Plugin.GetType("NOMAD.MissionPlanner.Log").GetField("_logPath", Static).SetValue(null, Path.Combine(directory, "nomad.log"));
        using (var peer = new Peer())
        {
            TestEditor(peer);
            using (var controller = (IDisposable)Create("FenceParameters", peer.Config))
            {
                peer.Controller = controller;
                peer.Finish((Task)Call(controller, "ReadAsync", (object)null));
                var parameters = Field<IList>(controller, "Parameters");
                Check(parameters.Count == 3, "Only aircraft-supported fence parameters are exposed");
                object enabled = parameters.Cast<object>().Single(p => Field<string>(p, "Name") == "FENCE_ENABLE");
                Check(Field<IList>(enabled, "Options").Count == 3 && Field<string>(enabled, "DisplayName") == "Fence enabled",
                    "Native firmware metadata drives enum values and friendly labels");
                object types = parameters.Cast<object>().Single(p => Field<string>(p, "Name") == "FENCE_TYPE");
                Check((bool)Call(types, "Allows", 5f) && !(bool)Call(types, "Allows", 2f), "Metadata bit positions validate masks");
                Render(parameters, peer.Config, directory);
                int writes = peer.Writes;
                string invalid = peer.Apply(new Dictionary<string, float> { ["FENCE_MARGIN"] = float.NaN });
                Check(peer.Writes == writes && invalid.Contains("Invalid"), "Nonfinite settings rejected without writes");
                peer.Heartbeat(true); peer.Pump(40);
                string armed = peer.Apply(new Dictionary<string, float> { ["FENCE_MARGIN"] = 4 });
                Check(peer.Writes == writes && armed.Contains("0 setting(s) verified") && !armed.Contains("may have changed"), "Armed aircraft refuses writes");
                controller.Dispose();
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", (object)null));
                peer.Heartbeat(false); peer.Pump(40);
                string applied = peer.Apply(new Dictionary<string, float> { ["FENCE_MARGIN"] = 4 });
                Check(applied.StartsWith("Verified 1") && peer.Values["FENCE_MARGIN"] == 4 && peer.Writes == writes + 1,
                    "Native PARAM_SET and independent readback verify one change on captured target");
                peer.IgnoreValue = true;
                string refused = peer.Apply(new Dictionary<string, float> { ["FENCE_MARGIN"] = 5, ["FENCE_ENABLE"] = 1 });
                Check(refused.Contains("Stopped at FENCE_MARGIN") && peer.Values["FENCE_ENABLE"] == 0 && peer.Writes == writes + 2,
                    "Different echoed/readback value stops the remaining settings");
                string retry = peer.Apply(new Dictionary<string, float> { ["FENCE_ENABLE"] = 1 });
                Check(peer.Writes == writes + 2 && retry.Contains("0 setting(s) verified"), "Uncertain session requires a new Read before retry");
                peer.IgnoreValue = false;
                peer.Controller.Dispose();
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", (object)null));
                peer.Heartbeat(false); peer.Pump(40);
                peer.Connection.ReadOnly = true;
                string retired = peer.Apply(new Dictionary<string, float> { ["FENCE_ENABLE"] = 1 });
                Check(peer.Writes == writes + 2 && retired.Contains("0 setting(s) verified"), "Retired writable context refuses new writes");
                peer.Connection.ReadOnly = false;
                peer.Controller.Dispose();
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", (object)null));
                peer.Heartbeat(false); peer.Pump(40);
                Thread.Sleep(3600);
                string stale = peer.Apply(new Dictionary<string, float> { ["FENCE_ENABLE"] = 1 });
                Check(peer.Writes == writes + 2 && stale.Contains("0 setting(s) verified"), "Expired disarmed heartbeat refuses writes");
                peer.Controller.Dispose();
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", (object)null));
                peer.Heartbeat(false); peer.Pump(40);
                peer.RetireAfterWrite = true;
                string partial = peer.Apply(new Dictionary<string, float> { ["FENCE_MARGIN"] = 6, ["FENCE_ENABLE"] = 1 });
                Check(peer.Writes == writes + 3 && peer.Values["FENCE_ENABLE"] == 0 && partial.Contains("Stopped at FENCE_MARGIN"),
                    "Profile retirement during native write prevents readback claims and all remaining writes");
            }
        }
        TestApplyResult();
        TestTermination(directory);
        TestUnreadTermination();
        Output.GetMethod("Shutdown", Static).Invoke(null, null);
    }

    // The operator confirms the changes. The aircraft holds its first answer until the test did the next step, so the
    // order of the steps does not depend on the speed of the computer.
    private static void TestApplyResult()
    {
        bool install = WindowsFormsSynchronizationContext.AutoInstall; var context = SynchronizationContext.Current;
        WindowsFormsSynchronizationContext.AutoInstall = false;
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        var previous = NotificationService.Shared;
        try
        {
            using (var service = NotificationService.Shared = new NotificationService())
            {
                string text = ApplyOnPage(service, "", close: true, out var values);
                Check(text.StartsWith("Info Fence: Synthetic Fence peer (system 201, component 42): Verified 2") && values["FENCE_MARGIN"] == 4 &&
                    values["FENCE_ENABLE"] == 1, "The confirmed changes end after the page closed, with one result: FENCE_ENABLE=" +
                    values["FENCE_ENABLE"] + ", " + text);
                // Two equal results in a short time are two notifications.
                foreach (bool close in new[] { true, true, false })
                {
                    text = ApplyOnPage(service, "arm", close, out values);
                    Check(text.StartsWith("Warning Fence: Synthetic Fence peer (system 201, component 42): Stopped at FENCE_MARGIN") &&
                        text.Contains("The fence can be off") && !text.Contains(" | ") && values["FENCE_ENABLE"] == 0,
                        "An aircraft that arms stops the writes, with one warning (page closed: " + close + "): " + text);
                }
                foreach (bool close in new[] { false, true })
                {
                    text = ApplyOnPage(service, "shutdown", close, out values);
                    Check(text.StartsWith("Warning Fence: Synthetic Fence peer (system 201, component 42): Stopped at FENCE_MARGIN; 0 setting(s)") &&
                        !text.Contains(" | ") && values["FENCE_ENABLE"] == 0,
                        "The end of Mission Planner stops the writes (page closed: " + close + "): " + text);
                }
            }
        }
        finally
        {
            NotificationService.Shared = previous;
            SynchronizationContext.SetSynchronizationContext(context); WindowsFormsSynchronizationContext.AutoInstall = install;
        }
        // Writes that are not verified. "Can be off" is only for a fence that this Apply turns off or had to turn on.
        foreach (var (before, name, value, off) in new[] { (1, "FENCE_ENABLE", 0, true), (1, "FENCE_ENABLE", 2, false),
            (0, "FENCE_ENABLE", 1, true), (0, "FENCE_MARGIN", 5, false) })
        {
            string text = Unverified(before, name, value, null);
            Check(text.Contains("Stopped at " + name) && text.Contains(name + " may have changed") && text.Contains("The fence can be off") == off,
                $"FENCE_ENABLE={before} on the aircraft and a write of {name}={value} that is not verified: " + text);
        }
        string other = Unverified(1, "FENCE_ENABLE", 2, 0);
        Check(other.Contains("changed from 1 to 0") && !other.Contains("may have changed"), "A different ground station turned the fence off: " + other);
    }

    // now: the value of FENCE_ENABLE that the aircraft gets from a different ground station after the read.
    private static string Unverified(int before, string name, int value, int? now)
    {
        using (var peer = new Peer())
        {
            peer.Values["FENCE_ENABLE"] = before; peer.Load(new Dictionary<string, float>());
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", (object)null));
            peer.Heartbeat(false); peer.Pump(40);
            peer.IgnoreValue = true;
            if (now.HasValue) { peer.Values["FENCE_ENABLE"] = now.Value; }
            return peer.Apply(new Dictionary<string, float> { [name] = value });
        }
    }

    // Applies two settings on a page. After the first write goes out, "arm" arms the aircraft and "shutdown" ends Mission
    // Planner. Then a second page reads and writes with the same input. Returns the new Fence notifications.
    private static string ApplyOnPage(NotificationService service, string step, bool close, out Dictionary<string, float> values)
    {
        object input = Create("FenceSetupInput");
        using (var answer = new ManualResetEventSlim())
        using (var end = new CancellationTokenSource())
        using (var peer = new Peer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000), ClientSize = new System.Drawing.Size(900, 700) })
        using (var view = (UserControl)Create("NativeFenceSetupView", end.Token, input, peer.Config))
        using (var second = (UserControl)Create("NativeFenceSetupView", end.Token, input, peer.Config))
        {
            void Wait(Func<bool> done, string step)
            {
                var clock = Stopwatch.StartNew();
                while (!done() && clock.ElapsedMilliseconds < 12000) { peer.Pump(5); Application.DoEvents(); }
                Check(done(), "The Fence page did not " + step + " before its deadline");
            }
            view.Dock = second.Dock = DockStyle.Fill; form.Controls.Add(view); form.Controls.Add(second); form.Show();
            int questions = 0;
            void Read(UserControl page)
            {
                peer.Heartbeat(false); peer.Pump(40);
                var read = (Task)Call(page, "ReadSettings", peer.Config); Wait(() => read.IsCompleted, "read"); read.GetAwaiter().GetResult();
            }
            foreach (var page in new[] { second, view })
            {
                Read(page);
                Editor<Wpf.TextBox>(page, "FENCE_MARGIN").Text = page == view ? "4" : "9";
                page.GetType().GetProperty("Confirm", Hidden).SetValue(page, new Func<string, bool>(text => { questions++; return true; }));
            }
            Editor<Wpf.ComboBox>(view, "FENCE_ENABLE").SelectedValue = 1;
            int writes = 0;
            var told = new List<string>();
            EventHandler<NotificationEventArgs> onAdded = (sender, args) =>
            {
                var item = args.Notification;
                if (item.Title.StartsWith("Fence")) { told.Add(item.Severity + " " + item.Title + ": " + item.Message); }
            };
            service.NotificationAdded += onAdded;
            peer.OnWrite = name =>
            {
                if (Interlocked.Increment(ref writes) > 1) { return; }
                answer.Wait(10000);
                if (step == "arm") { peer.Heartbeat(true); }
            };
            peer.Heartbeat(false); peer.Pump(40);
            var apply = (Task)Call(view, "ApplySettings");
            Wait(() => Volatile.Read(ref writes) > 0, "send the first setting");
            var other = (Task)Call(second, "ApplySettings");
            Check(other.IsCompleted && questions == 1 && Field<Wpf.TextBlock>(second, "_parameterStatus").Text.StartsWith("NOMAD still writes"),
                "A second page starts to write during the writes of the first page.");
            Field<Wpf.TextBlock>(second, "_parameterStatus").Text = "";
            var reread = (Task)Call(second, "ReadSettings", peer.Config);
            Check(reread.IsCompleted && Field<IDictionary>(second, "_editors").Count == 3 &&
                Field<Wpf.TextBlock>(second, "_parameterStatus").Text.StartsWith("NOMAD still writes"),
                "A second page starts to read during the writes of the first page.");
            Wait(() => reread.IsCompleted, "end the second read");
            if (close) { view.Dispose(); } else { view.BringToFront(); }
            if (step == "shutdown") { end.Cancel(); }
            answer.Set();
            Wait(() => apply.IsCompleted, "end the writes"); apply.GetAwaiter().GetResult();
            Check(peer.Values["FENCE_MARGIN"] == 4, "The second page wrote its value.");
            values = new Dictionary<string, float>(peer.Values);
            service.NotificationAdded -= onAdded;
            if (step != "shutdown")
            {
                Check(close || Field<Wpf.Button>(view, "_read").IsEnabled && Field<Wpf.Button>(view, "_apply").IsEnabled,
                    "The open page stays locked after its result.");
                peer.OnWrite = null; Read(second);
                Editor<Wpf.TextBox>(second, "FENCE_MARGIN").Text = "9";
                other = (Task)Call(second, "ApplySettings"); Wait(() => other.IsCompleted, "end the next writes"); other.GetAwaiter().GetResult();
                Check(peer.Values["FENCE_MARGIN"] == 9 && Field<object>(input, "Applying") == null,
                    "The next Read and Apply with the same input do not work: " + Field<Wpf.TextBlock>(second, "_parameterStatus").Text);
            }
            return string.Join(" | ", told);
        }
    }

    private static void TestTermination(string directory)
    {
        using (var peer = new Peer())
        using (var shared = (IDisposable)Create("TerminationController", peer.Config))
        {
            peer.Heartbeat(false); peer.Pump(30);
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            Check(Field<IList>(peer.Controller, "Parameters").Count == 3 && peer.ModeRequests >= 2 && peer.Writes == 0,
                "Automatic stock-aircraft discovery preserves ordinary Fence without extension settings/writes");
            peer.AddTermination(false, 1.9f, 0);
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            var parameters = Field<IList>(peer.Controller, "Parameters");
            Check(parameters.Count == 9 && peer.Writes == 0,
                "Advertised disabled extension exposes supported settings without enabling it");
            object action = parameters.Cast<object>().Single(p => Field<string>(p, "Name") == "AFS_TERM_ACTION");
            Check(Field<IList>(action, "Options").Count == 1 && (bool)Call(action, "Allows", 44f) &&
                !(bool)Call(action, "Allows", 42f), "Only controlled action44 is selectable, never a motor-cut action");
            var configured = EditTermination(parameters, peer.Config);
            foreach (float invalid in new[] { float.NaN, float.PositiveInfinity, 1.99f, 3.01f })
            {
                configured["AFS_TERM_RATE"] = invalid;
                string result = peer.Apply(configured);
                Check(peer.Writes == 0 && result.Contains("Invalid"), "Nonfinite/low/excess descent rate refuses all writes");
            }
            configured["AFS_TERM_RATE"] = 2.5f;
            configured["AFS_RC_FAIL_TIME"] = 0;
            Check(peer.Apply(configured).Contains("Invalid") && peer.Writes == 0, "Zero RC loss timeout refuses all writes");
            configured["AFS_RC_FAIL_TIME"] = 4.51f;
            Check(peer.Apply(configured).Contains("Invalid") && peer.Writes == 0, "RC loss timeout above4.5 refuses all writes");
            configured["AFS_RC_FAIL_TIME"] = 4.5f;
            foreach (string missing in new[] { "AFS_RC", "AFS_RC_FAIL_TIME", "AFS_GEOFENCE" })
            {
                object parameter = parameters.Cast<object>().Single(p => Field<string>(p, "Name") == missing);
                int index = parameters.IndexOf(parameter);
                parameters.Remove(parameter);
                var incomplete = new Dictionary<string, float>(configured); incomplete.Remove(missing);
                Check(peer.Apply(incomplete).Contains("invalid") && peer.Writes == 0,
                    "Missing commissioning field blocks enabling AFS: " + missing);
                parameters.Insert(index, parameter);
            }
            peer.Values["WP_SPD_DN"] = 2.3f;
            Check(peer.Apply(configured).Contains("invalid") && peer.Writes == 0, "Fresh lower native descent capability refuses all writes");
            foreach (float invalid in new[] { float.NaN, float.PositiveInfinity, 1.9f })
            {
                peer.Values["WP_SPD_DN"] = invalid;
                Check(peer.Apply(configured).Contains("invalid") && peer.Writes == 0,
                    "Nonfinite/insufficient fresh native descent capability refuses all writes");
            }
            peer.Values["WP_SPD_DN"] = 3;
            peer.Heartbeat(false); peer.Pump(30);
            // Mission Planner has a request of its own when the operator applies the settings.
            peer.Connection.giveComport = true;
            var busy = new Thread(() => { Thread.Sleep(400); peer.Connection.giveComport = false; });
            busy.Start();
            string applied = peer.Apply(configured); busy.Join();
            Check(applied.StartsWith("Verified 4") && peer.Written.SequenceEqual(new[] { "AFS_TERM_ACTION", "AFS_TERM_RATE",
                "AFS_RC_FAIL_TIME", "AFS_ENABLE" }), "Native controlled action/config are readback-verified before enabling: " + applied);
            Check(peer.Written.All(name => name.StartsWith("AFS_")) && peer.OtherCommands == 0,
                "Setup writes no ordinary landing/rate/RC-channel/GCS parameters and requests no flight mode");
            Check(!(bool)shared.GetType().GetProperty("CanRequest", Hidden).GetValue(shared),
                "Setup never grants armed menu request eligibility");
            Render(parameters, peer.Config, directory);
            peer.Controller.Dispose();
            // The image can take longer than a heartbeat stays fresh.
            peer.Heartbeat(false); peer.Pump(30);
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            peer.Heartbeat(false); peer.Pump(30);
            peer.IgnoreValue = true;
            int writes = peer.Writes;
            string refused = peer.Apply(new Dictionary<string, float> { ["AFS_TERM_RATE"] = 2.8f, ["AFS_RC_FAIL_TIME"] = 2 });
            Check(refused.Contains("Stopped at AFS_TERM_RATE") && refused.Contains("AFS_TERM_RATE may have changed") && peer.Writes == writes + 1 && peer.Values["AFS_RC_FAIL_TIME"] == 4.5f,
                "AFS echo/readback mismatch stops the remaining writes: " + refused + "; writes=" + (peer.Writes - writes));
        }
        using (var peer = new Peer(true))
        using (var shared = (IDisposable)Create("TerminationController", peer.Config))
        {
            peer.AddTermination(true);
            peer.Announce = false;
            peer.Heartbeat(false); peer.Pump(30);
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            Check(Field<IList>(peer.Controller, "Parameters").Count == 3 && peer.Writes == 0,
                "Custom parameter alone without native mode advertisement never exposes configuration");
        }
        using (var peer = new Peer(true))
        using (var shared = (IDisposable)Create("TerminationController", peer.Config))
        {
            peer.AddTermination(true);
            peer.Selectable = false;
            peer.Heartbeat(false); peer.Pump(30);
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            Check(Field<IList>(peer.Controller, "Parameters").Count == 9 && peer.Writes == 0 &&
                !(bool)shared.GetType().GetProperty("CanRequest", Hidden).GetValue(shared),
                "Disabled nonselectable QuadPlane extension exposes commissioning, not activation: " +
                peer.Controller.GetType().GetProperty("TerminationStatus", Hidden).GetValue(peer.Controller));
            var rate = Field<IList>(peer.Controller, "Parameters").Cast<object>().Single(p => Field<string>(p, "Name") == "AFS_TERM_RATE");
            Check(Field<double>(rate, "Maximum") == 3 && peer.ReadNames.Contains("Q_WP_SPD_DN") && !peer.ReadNames.Contains("WP_SPD_DN"),
                "QuadPlane reads its own native descent capability in metres per second");
            peer.Heartbeat(false); peer.Pump(30);
            peer.RetireAfterWrite = true;
            string retired = peer.Apply(new Dictionary<string, float> { ["AFS_TERM_ACTION"] = 44, ["AFS_ENABLE"] = 1 });
            Check(peer.Writes == 1 && retired.Contains("Stopped at AFS_TERM_ACTION") && peer.Values["AFS_ENABLE"] == 0,
                "Retirement during an AFS write prevents enabling and false readback claims");
        }
        using (var peer = new Peer())
        using (var shared = (IDisposable)Create("TerminationController", peer.Config))
        {
            peer.AddTermination(false);
            peer.Heartbeat(false); peer.Pump(30);
            peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
            peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
            peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
            peer.Heartbeat(false); peer.Pump(30);
            peer.LowerLimitAfterWrite = true;
            string limited = peer.Apply(new Dictionary<string, float>
                { ["AFS_TERM_ACTION"] = 44, ["AFS_TERM_RATE"] = 2.8f, ["AFS_ENABLE"] = 1 });
            Check(peer.Writes == 1 && limited.Contains("Stopped at AFS_TERM_RATE") && !limited.Contains("may have changed") && peer.Values["AFS_ENABLE"] == 0 &&
                peer.Values["AFS_TERM_RATE"] == 2.2f, "Descent capability reduced during sequence blocks rate/enabling writes");
        }
    }

    // The page has the rule of the termination card: it names a setting that did not come. It writes nothing without it.
    private static void TestUnreadTermination()
    {
        foreach (string missing in new[] { "AFS_RC", "WP_SPD_DN" })
        {
            using (var peer = new Peer())
            {
                peer.AddTermination(false);
                peer.Values.Remove(missing);
                var param = peer.Connection.MAV.param;
                var kept = param.Where(item => item.Name != missing).ToList();
                param.Clear(); param.AddRange(kept);
                using (var shared = (IDisposable)Create("TerminationController", peer.Config))
                {
                    peer.Heartbeat(false); peer.Pump(30);
                    peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                    peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
                    peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
                    string status = (string)peer.Controller.GetType().GetProperty("TerminationStatus", Hidden).GetValue(peer.Controller);
                    Check(status.Contains(missing + " not read"), "The page did not name the setting that did not come: " + status);
                    peer.Heartbeat(false); peer.Pump(30);
                    string applied = peer.Apply(new Dictionary<string, float> { ["AFS_TERM_ACTION"] = 44, ["AFS_ENABLE"] = 1 });
                    Check(peer.Writes == 0 && (missing == "WP_SPD_DN" || applied.Contains(missing + " not read")),
                        "The page wrote termination settings without " + missing + ": " + applied);
                }
            }
        }
        // Mission Planner clears its list at the end of a parameter download. A setting that the aircraft gave stays read.
        using (var peer = new Peer())
        {
            peer.AddTermination(false);
            using (var shared = (IDisposable)Create("TerminationController", peer.Config))
            {
                peer.Heartbeat(false); peer.Pump(30);
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
                peer.Finish((Task)Call(shared, "WaitForDiscoveryAsync"));
                var param = peer.Connection.MAV.param;
                int cleared = 0;
                peer.Connection.OnPacketReceived += (sender, packet) =>
                {
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_VALUE && Encoding.ASCII.GetString(packet
                        .ToStructure<MAVLink.mavlink_param_value_t>().param_id).TrimEnd('\0') == "WP_SPD_DN" && cleared++ == 0)
                    {
                        var kept = param.Where(item => item.Name != "WP_SPD_DN").ToList();
                        param.Clear(); param.AddRange(kept);
                    }
                };
                peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
                string status = (string)peer.Controller.GetType().GetProperty("TerminationStatus", Hidden).GetValue(peer.Controller);
                Check(cleared > 0 && status.Contains("2–3 m/s"), "A setting that Mission Planner removed from its list counted as not read: " + status);
            }
        }
        // The firmware takes each value of AFS_ENABLE and of the triggers that is not 0 as enabled. So the rules for an enabled
        // termination apply with AFS_ENABLE 2.
        foreach (int trigger in new[] { 0, 1, 2 })
        using (var peer = new Peer())
        {
            peer.AddTermination(false);
            peer.Values["AFS_ENABLE"] = 2; peer.Values["AFS_TERM_ACTION"] = 44; peer.Values["AFS_RC"] = trigger;
            using (var shared = (IDisposable)Create("TerminationController", peer.Config))
            {
                peer.Heartbeat(false); peer.Pump(30);
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
                peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
                peer.Heartbeat(false); peer.Pump(30);
                string applied = peer.Apply(new Dictionary<string, float> { ["AFS_TERM_RATE"] = 2.5f });
                Check(trigger == 0 ? peer.Writes == 0 && applied.Contains("invalid") : peer.Writes == 1 && applied.StartsWith("Verified 1"),
                    "Wrong result with AFS_ENABLE 2 and AFS_RC " + trigger + ": " + applied);
            }
        }
        // The firmware uses the descent limit without its sign.
        using (var peer = new Peer())
        {
            peer.AddTermination(false);
            peer.Values["WP_SPD_DN"] = -3;
            using (var shared = (IDisposable)Create("TerminationController", peer.Config))
            {
                peer.Heartbeat(false); peer.Pump(30);
                peer.Controller = (IDisposable)Create("FenceParameters", peer.Config);
                peer.Finish((Task)Call(peer.Controller, "ReadAsync", shared));
                peer.Finish((Task)Call(peer.Controller, "ReadTerminationAsync", shared));
                string status = (string)peer.Controller.GetType().GetProperty("TerminationStatus", Hidden).GetValue(peer.Controller);
                Check(status.Contains("2–3 m/s"), "A negative descent limit was not used by its size: " + status);
            }
        }
    }

    private static Dictionary<string, float> EditTermination(IList parameters, NOMADConfig config)
    {
        using (var view = (UserControl)Create("NativeFenceSetupView", CancellationToken.None, Create("FenceSetupInput"), config))
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) })
        {
            form.Controls.Add(view); form.Show(); Application.DoEvents();
            foreach (object parameter in parameters) { Call(view, "AddParameter", parameter); }
            Check(((Dictionary<string, float>)Call(view, "ReadEdits")).Count == 0,
                "Unconfigured current action/rate/timeout are shown without manufacturing proposed changes");
            var action = Editor<Wpf.ComboBox>(view, "AFS_TERM_ACTION");
            var rate = Editor<Wpf.TextBox>(view, "AFS_TERM_RATE");
            var timeout = Editor<Wpf.TextBox>(view, "AFS_RC_FAIL_TIME");
            Check(action.IsEnabled && action.Items.Count == 1 && action.SelectedIndex == -1 && rate.IsEnabled &&
                rate.Text == "1.9" && timeout.IsEnabled && timeout.Text == "0",
                "Actual view allows explicit correction from disabled AFS/action0/rate1.9/timeout0");
            action.SelectedValue = 44; rate.Text = "2.5"; timeout.Text = "4.5";
            Editor<Wpf.ComboBox>(view, "AFS_ENABLE").SelectedValue = 1;
            var changes = (Dictionary<string, float>)Call(view, "ReadEdits");
            Check(changes.Count == 4 && changes["AFS_TERM_ACTION"] == 44 && changes["AFS_TERM_RATE"] == 2.5f &&
                changes["AFS_RC_FAIL_TIME"] == 4.5f && changes["AFS_ENABLE"] == 1,
                "Actual view edits produce explicit controlled changes for the native Apply helper");
            return changes;
        }
    }

    private static void Render(IList parameters, NOMADConfig config, string directory)
    {
        foreach (float scale in new[] { 1f, 1.5f })
        using (var view = (UserControl)Create("NativeFenceSetupView", CancellationToken.None, Create("FenceSetupInput"), config))
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000), ClientSize = new System.Drawing.Size((int)(800 * scale), (int)(850 * scale)) })
        {
            view.Dock = DockStyle.Fill; form.Controls.Add(view);
            foreach (object parameter in parameters) { Call(view, "AddParameter", parameter); }
            view.Scale(new System.Drawing.SizeF(scale, scale));
            form.Show(); form.PerformLayout(); Application.DoEvents();
            var margin = Editor<Wpf.TextBox>(view, "FENCE_MARGIN");
            var type = Editor<Wpf.StackPanel>(view, "FENCE_TYPE");
            var enabled = Editor<Wpf.ComboBox>(view, "FENCE_ENABLE");
            Check(margin.Text == "2" && type.Children.OfType<Wpf.CheckBox>().Count(bit => bit.IsChecked == true) == 1 &&
                (int)enabled.SelectedValue == 0,
                "Real populated controls show fresh numeric, bitmask and enum settings at " + scale);
            foreach (string invalid in new[] { "-1", "101" })
            {
                margin.Text = invalid;
                try { Call(view, "ReadEdits"); throw new Exception("Out-of-range value was accepted: " + invalid); }
                catch (TargetInvocationException error) when (error.InnerException is ArgumentException) { }
            }
            margin.Text = "2";
            foreach (object parameter in parameters)
            {
                if (Field<IList>(parameter, "Options").Count == 0) { continue; }
                var combo = Editor<Wpf.ComboBox>(view, Field<string>(parameter, "Name"));
                Check(combo.SelectedValue is int selected && selected == Field<float>(parameter, "Value"),
                    "Populated enum retains the actual readback through parent/handle creation: " + combo.Name);
            }
            using (var bitmap = new System.Drawing.Bitmap(form.Width, form.Height))
            {
                form.DrawToBitmap(bitmap, new System.Drawing.Rectangle(0, 0, bitmap.Width, bitmap.Height));
                bitmap.Save(Path.Combine(directory, "populated-fence-" + scale + ".png"));
            }
        }
    }

    private static void TestEditor(Peer peer)
    {
        MainV2.comPort = peer.Connection;
        Settings.Instance["SHOWAGAIN_FlightPlan_Fence"] = "False";
        GMap.NET.GMaps.Instance.Mode = GMap.NET.AccessMode.CacheOnly;
        using (var planner = new FlightPlanner())
        {
            foreach (string name in new[] { "TXT_homealt", "TXT_homelat", "TXT_homelng" })
            { ((TextBox)typeof(FlightPlanner).GetField(name, Hidden).GetValue(planner)).Text = "1"; }
            var timer = (System.Windows.Forms.Timer)typeof(FlightPlanner).GetField("timer1", Hidden).GetValue(planner);
            planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.MISSION;
            planner.quickadd = true; planner.Commands.Rows.Clear(); planner.quickadd = false;
            planner.AddCommand(MAVLink.MAV_CMD.WAYPOINT, 7, 0, 0, 0, 2, 1, 30);
            var tag = new object(); planner.Commands.Rows[0].Tag = tag;
            int writes = peer.Writes;
            int packets = peer.Packets;
            var missions = peer.Connection.MAV.wps;
            var fences = peer.Connection.MAV.fencepoints;
            var previous = NotificationService.Shared;
            using (var service = NotificationService.Shared = new NotificationService())
            using (var drafts = (IDisposable)Create("NativePlanDrafts", planner))
            {
                // The newest message, and the list is empty for the next step.
                string Told()
                { string text = service.Notifications.FirstOrDefault()?.Message ?? "nothing"; service.ClearAll(); return text; }
                peer.Connection.giveComport = true;
                Check(!(bool)Call(drafts, "SelectFence") &&
                    (MAVLink.MAV_MISSION_TYPE)planner.cmb_missiontype.SelectedItem == MAVLink.MAV_MISSION_TYPE.MISSION,
                    "Busy native request refuses automatic switching before editor mutation");
                string told = Told();
                Check(told == "nothing", "The Fence page shows its own error, so Plan gives no notification: " + told);
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.FENCE;
                Check((MAVLink.MAV_MISSION_TYPE)planner.cmb_missiontype.SelectedItem == MAVLink.MAV_MISSION_TYPE.MISSION &&
                    Convert.ToDouble(planner.Commands.Rows[0].Cells[1].Value) == 7,
                    "Busy native request refuses manual switching and preserves Mission rows");
                told = Told();
                Check(told.Contains("wait for the native request"), "A refused change of the Plan type tells the operator why: " + told);
                peer.Connection.giveComport = false;
                Check((bool)Call(drafts, "SelectFence"), "Actual native combo/handler selects Fence");
                planner.AddCommand(MAVLink.MAV_CMD.FENCE_POLYGON_VERTEX_INCLUSION, 3, 0, 0, 0, 4, 3, 0);
                var fenceRow = planner.Commands.Rows[0];
                var fenceTag = new object(); fenceRow.Tag = fenceTag;
                var cellTag = new object(); fenceRow.Cells["Lat"].Tag = cellTag;
                var names = new[] { "Command", "Param1", "Lat", "Lon", "Alt", "Frame" };
                var values = Array.ConvertAll(names, name => fenceRow.Cells[name].Value);
                planner.Deactivate(); planner.Activate(); timer.Stop();
                Check((bool)Call(drafts, "SelectFence") &&
                    Enumerable.SequenceEqual(
                        Array.ConvertAll(names, name => planner.Commands.Rows[0].Cells[name].Value), values) &&
                    ReferenceEquals(planner.Commands.Rows[0].Tag, fenceTag) &&
                    ReferenceEquals(planner.Commands.Rows[0].Cells["Lat"].Tag, cellTag),
                    "Native deactivate/activate and repeated Fence selection preserve staged vertex fields/tags");
                peer.Connection.giveComport = true;
                Check(!(bool)Call(drafts, "SelectFence") &&
                    Enumerable.SequenceEqual(
                        Array.ConvertAll(names, name => planner.Commands.Rows[0].Cells[name].Value), values),
                    "Busy native request is refused even when Fence is already selected");
                peer.Connection.giveComport = false;
                long previousGeneration = (long)Output.GetProperty("Generation", Static).GetValue(null);
                Output.GetMethod("UpdateSettings", Static).Invoke(null, new object[] { peer.Config.Clone() });
                Check((long)Output.GetProperty("Generation", Static).GetValue(null) > previousGeneration,
                    "Same-aircraft settings still retire custom control commands");
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.MISSION;
                Check(planner.Commands.Rows.Cast<DataGridViewRow>().Count(row => !row.IsNewRow) == 1 &&
                    Convert.ToDouble(planner.Commands.Rows[0].Cells[1].Value) == 7 && ReferenceEquals(planner.Commands.Rows[0].Tag, tag),
                    "Actual native switch restores unsaved Mission row values/tags");
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.RALLY;
                planner.AddCommand(MAVLink.MAV_CMD.RALLY_POINT, 0, 0, 0, 0, 8, 7, 40);
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.FENCE;
                Check(planner.Commands.Rows.Cast<DataGridViewRow>().Count(row => !row.IsNewRow) == 1 &&
                    Convert.ToDouble(planner.Commands.Rows[0].Cells[5].Value) == 3, "Fence draft survives manual mode changes");
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.RALLY;
                Check(Convert.ToDouble(planner.Commands.Rows[0].Cells[5].Value) == 7, "Rally draft survives manual mode changes");
                peer.Pump(40);
                Check(peer.Packets == packets && peer.Writes == writes && ReferenceEquals(peer.Connection.MAV.wps, missions) && missions.Count == 0 &&
                    ReferenceEquals(peer.Connection.MAV.fencepoints, fences) && fences.Count == 0,
                    "Mode switching preserves aircraft caches and emits zero parameter writes");
                told = Told();
                Check(told == "nothing", "A change of the Plan type that keeps all rows gives no notification: " + told);
                planner.quickadd = true;
                Check(!(bool)Call(drafts, "SelectFence") &&
                    (MAVLink.MAV_MISSION_TYPE)planner.cmb_missiontype.SelectedItem == MAVLink.MAV_MISSION_TYPE.RALLY,
                    "Native editor batch refuses switching and preserves the current mode");
                planner.quickadd = false;
                bool retire = true;
                DataGridViewRowsRemovedEventHandler onRemove = (sender, args) =>
                {
                    if (!retire) { return; }
                    retire = false;
                    Output.GetMethod("Initialize", Static).Invoke(null, new object[] { peer.Config });
                };
                planner.Commands.RowsRemoved += onRemove;
                Check(!(bool)Call(drafts, "SelectFence"), "Context retired during actual native switch rejects stale restoration");
                planner.Commands.RowsRemoved -= onRemove;
                Check(planner.Commands.Rows.Cast<DataGridViewRow>().Count(row => !row.IsNewRow) == 0,
                    "Reentrant context change does not restore saved Fence rows");
                Output.GetMethod("Initialize", Static).Invoke(null, new object[] { peer.Config });
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.MISSION;
                Check(planner.Commands.Rows.Cast<DataGridViewRow>().Count(row => !row.IsNewRow) == 0,
                    "Retired generation never restores a previous Mission draft");
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.FENCE;
                planner.AddCommand(MAVLink.MAV_CMD.FENCE_POLYGON_VERTEX_INCLUSION, 3, 0, 0, 0, 4, 3, 0);
                Told();
                Output.GetMethod("Initialize", Static).Invoke(null, new object[] { peer.Config });
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.MISSION;
                told = Told();
                Check(told.Contains("connection changed") && told.Contains("discarded its Fence rows"),
                    "A fence that the change of the connection discards is named to the operator: " + told);
                planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.FENCE;
                told = Told();
                Check(told == "nothing", "The loss is told one time: " + told);
                // A change of the connection: Mission Planner keeps the rows on screen, and NOMAD tells it at once.
                _ = planner.Handle;
                void Reconnect(bool otherThread = false)
                {
                    foreach (bool readOnly in new[] { true, false })
                    {
                        peer.Connection.ReadOnly = readOnly;
                        ThreadStart notice = () => _ = Output.GetProperty("PlanGeneration", Static).GetValue(null);
                        if (otherThread) { var thread = new Thread(notice); thread.Start(); thread.Join(); } else { notice(); }
                        Application.DoEvents();
                    }
                }
                void Clear() { planner.quickadd = true; planner.Commands.Rows.Clear(); planner.quickadd = false; }
                int Rows() => planner.Commands.Rows.Cast<DataGridViewRow>().Count(row => !row.IsNewRow);
                void Draw() => planner.AddCommand(MAVLink.MAV_CMD.FENCE_POLYGON_VERTEX_INCLUSION, 3, 0, 0, 0, 4, 3, 0);
                void Choose(MAVLink.MAV_MISSION_TYPE type) => planner.cmb_missiontype.SelectedItem = type;
                Clear(); Draw();
                Choose(MAVLink.MAV_MISSION_TYPE.RALLY); planner.AddCommand(MAVLink.MAV_CMD.RALLY_POINT, 0, 0, 0, 0, 8, 7, 40); Told();
                Reconnect();
                int messages = service.Notifications.Count; told = Told();
                Check(messages == 1 && told.Contains("discarded its Fence rows") && told.Contains("The Rally rows on screen") && Rows() == 1,
                    $"A new connection tells the loss at once, one time ({messages}): " + told);
                Choose(MAVLink.MAV_MISSION_TYPE.FENCE); told = Told();
                Check(told.Contains("discarded its Rally rows"), "The rows from before the change are discarded: " + told);
                Clear(); Draw(); Choose(MAVLink.MAV_MISSION_TYPE.RALLY); planner.AddCommand(MAVLink.MAV_CMD.RALLY_POINT, 0, 0, 0, 0, 8, 7, 40);
                Reconnect(); Choose(MAVLink.MAV_MISSION_TYPE.FENCE);
                messages = service.Notifications.Count; Told();
                Check(messages == 2, "The second loss removed the first one from the list: " + messages);
                Clear(); Draw(); Reconnect(); Told();
                Clear(); Draw();
                Choose(MAVLink.MAV_MISSION_TYPE.MISSION); Choose(MAVLink.MAV_MISSION_TYPE.FENCE); told = Told();
                Check(told == "nothing" && Rows() == 1, $"A fence that is drawn after the change stays, also with equal values: rows={Rows()}, {told}");
                Clear(); Draw(); Reconnect(otherThread: true); told = Told();
                Check(told.Contains("The Fence rows on screen"), "A change that a different thread reports is told: " + told);
                // The operator changes a part of the rows after the connection change.
                Clear(); Draw(); Draw(); Reconnect(); Told();
                planner.Commands.Rows.RemoveAt(0);
                Choose(MAVLink.MAV_MISSION_TYPE.MISSION); told = Told();
                Check(told.Contains("Fence rows are partly from before the connection change"), "Old rows in a changed fence are told: " + told);
                Choose(MAVLink.MAV_MISSION_TYPE.FENCE); told = Told();
                Check(told == "nothing" && Rows() == 1, $"The changed fence stays, and the warning comes one time: rows={Rows()}, {told}");
                // The connection changes during the native switch.
                string Titles() { string all = ""; foreach (var item in service.Notifications) { all += item.Title + "; "; } service.ClearAll(); return all; }
                foreach (bool fails in new[] { false, true })
                {
                    Choose(MAVLink.MAV_MISSION_TYPE.FENCE); Clear(); Draw(); Told();
                    bool once = true;
                    DataGridViewRowsRemovedEventHandler onSwitch = (sender, args) =>
                    {
                        if (!once) { return; }
                        once = false;
                        Output.GetMethod("Initialize", Static).Invoke(null, new object[] { peer.Config });
                        if (fails) { throw new InvalidOperationException("Synthetic native failure"); }
                    };
                    planner.Commands.RowsRemoved += onSwitch;
                    Choose(MAVLink.MAV_MISSION_TYPE.RALLY);
                    planner.Commands.RowsRemoved -= onSwitch;
                    var type = (MAVLink.MAV_MISSION_TYPE)planner.cmb_missiontype.SelectedItem;
                    string titles = Titles();
                    Check(!once && type == (fails ? MAVLink.MAV_MISSION_TYPE.FENCE : MAVLink.MAV_MISSION_TYPE.RALLY) && Rows() == 0 &&
                        titles.Contains("Plan discarded Fence rows") && titles.Contains("Plan type not changed") == fails,
                        $"A connection change in the native switch keeps no old rows (fails={fails}): {type}, rows={Rows()}, {titles}");
                }
            }
            NotificationService.Shared = previous;
            timer.Stop();
        }
    }

    private sealed class Peer : IDisposable
    {
        internal readonly NOMADConfig Config = new NOMADConfig { AircraftName = "Synthetic Fence peer" };
        internal readonly MAVLinkInterface Connection = new MAVLinkInterface();
        internal readonly Dictionary<string, float> Values = new Dictionary<string, float>
            { ["FENCE_MARGIN"] = 2, ["FENCE_ENABLE"] = 0, ["FENCE_TYPE"] = 4 };
        private readonly TcpListener _listener = new TcpListener(IPAddress.Loopback, 0);
        private readonly TcpClient _server;
        private readonly TcpSerial _serial = new TcpSerial { autoReconnect = false };
        private readonly Thread _worker;
        private readonly MAVLink.MavlinkParse _encoder = new MAVLink.MavlinkParse();
        private readonly object _send = new object();
        private volatile bool _stop;
        private bool _armedState;
        private long _lastHeartbeat, _sent, _received;
        private Exception _failure;
        internal IDisposable Controller;
        internal int Writes, Packets, ModeRequests, OtherCommands;
        internal volatile bool LoseAnswers;
        // The aircraft does not answer the next request for this setting.
        internal volatile string LoseOnce;
        internal uint Mode;
        internal Action<string> OnWrite;
        internal bool IgnoreValue, RetireAfterWrite, LowerLimitAfterWrite;
        internal bool Announce = true, Selectable = true;
        internal MAVLink.MAV_TYPE AircraftType = MAVLink.MAV_TYPE.QUADROTOR;
        internal readonly List<string> Written = new List<string>(), ReadNames = new List<string>();

        internal Peer(bool plane = false)
        {
            // A request of the previous aircraft runs until its time limit, also after its connection closes.
            Check(SpinWait.SpinUntil(() => !(bool)Output.GetField("_payloadBusy", Static).GetValue(null), 35000),
                "A request of the previous aircraft did not end");
            AircraftType = plane ? MAVLink.MAV_TYPE.FIXED_WING : MAVLink.MAV_TYPE.QUADROTOR;
            _listener.Start();
            _serial.client = new TcpClient("127.0.0.1", ((IPEndPoint)_listener.LocalEndpoint).Port);
            _server = _listener.AcceptTcpClient(); _server.ReceiveTimeout = 100;
            Connection.BaseStream = _serial; Connection.sysidcurrent = 201; Connection.compidcurrent = 42;
            Connection.OnPacketReceived += (sender, packet) => Interlocked.Increment(ref _received);
            _worker = new Thread(Respond) { IsBackground = true }; _worker.Start();
            Heartbeat(false); Pump(50);
            foreach (var pair in Values) { Parameter(pair.Key, pair.Value); }
            Pump(60);
            Output.GetField("CurrentConnection", Static).SetValue(null, new Func<MAVLinkInterface>(() => Connection));
            Output.GetMethod("Initialize", Static).Invoke(null, new object[] { Config });
        }

        internal void Finish(Task task, [System.Runtime.CompilerServices.CallerLineNumber] int line = 0)
        {
            var clock = Stopwatch.StartNew();
            // Longer than the 30 s limit of a mode scan.
            while (!task.IsCompleted && clock.ElapsedMilliseconds < 35000) { Pump(10); }
            Check(task.IsCompleted, $"Native Fence helper exceeded fixture deadline: line={line}, " +
                $"nativeBusy={Connection.giveComport}, mode requests={ModeRequests}");
            try { task.GetAwaiter().GetResult(); }
            catch (Exception error)
            {
                throw new Exception($"Fence fixture line={line}, nativeBusy={Connection.giveComport}, " +
                    $"payloadBusy={Output.GetField("_payloadBusy", Static).GetValue(null)}, " +
                    $"generation={Output.GetProperty("Generation", Static).GetValue(null)}", error);
            }
        }
        internal string Apply(Dictionary<string, float> changes)
        {
            var task = (Task<string>)Call(Controller, "ApplyAsync", changes, new Func<bool>(() => true));
            Finish(task); return task.GetAwaiter().GetResult();
        }
        internal void AddTermination(bool plane, float rate = 2.2f, float timeout = 1)
        {
            AircraftType = plane ? MAVLink.MAV_TYPE.FIXED_WING : MAVLink.MAV_TYPE.QUADROTOR;
            foreach (var pair in new Dictionary<string, float> { ["AFS_ENABLE"] = 0, ["AFS_TERM_ACTION"] = 0,
                ["AFS_TERM_RATE"] = rate, ["AFS_RC"] = 1, ["AFS_RC_FAIL_TIME"] = timeout, ["AFS_GEOFENCE"] = 1,
                [plane ? "Q_WP_SPD_DN" : "WP_SPD_DN"] = 3, ["AHRS_OPTIONS"] = 2 })
            { Values[pair.Key] = pair.Value; Parameter(pair.Key, pair.Value); }
            Heartbeat(false); Pump(80);
        }
        // Runs for this time, and until Mission Planner has each packet that the aircraft sent before the call. On a busy
        // computer, this thread can stop for longer than the time, and the page then shows the values from before a change.
        internal void Pump(int milliseconds)
        {
            var clock = Stopwatch.StartNew(); long sent = Interlocked.Read(ref _sent);
            bool Waiting() => !Connection.giveComport && Interlocked.Read(ref _received) < sent;
            while (clock.ElapsedMilliseconds < milliseconds || Waiting())
            {
                Check(clock.ElapsedMilliseconds < milliseconds + 5000, "Mission Planner did not read the packets of the aircraft: " +
                    $"sent={sent}, received={Interlocked.Read(ref _received)}");
                if ((Stopwatch.GetTimestamp() - Interlocked.Read(ref _lastHeartbeat)) / (double)Stopwatch.Frequency > 1)
                { Heartbeat(_armedState); }
                if (!Connection.giveComport && _serial.BytesToRead > 0) { Connection.readPacket(); }
                else { Thread.Sleep(1); }
                if (_failure != null) { throw new Exception("Synthetic peer failed", _failure); }
            }
        }
        private void Respond()
        {
            var parser = new MAVLink.MavlinkParse();
            while (!_stop)
            {
                try
                {
                    var packet = parser.ReadPacket(_server.GetStream());
                    if (packet == null) { continue; }
                    Packets++;
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_REQUEST_READ)
                    {
                        var request = packet.ToStructure<MAVLink.mavlink_param_request_read_t>();
                        Check(request.target_system == 201 && request.target_component == 42, "Read addressed captured target");
                        string name = Encoding.ASCII.GetString(request.param_id).TrimEnd('\0');
                        ReadNames.Add(name);
                        // An aircraft does not answer a request for a setting that it does not have.
                        if (!LoseAnswers && Values.TryGetValue(name, out float value)) { Parameter(name, value); }
                        Heartbeat(_armedState);
                    }
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_SET)
                    {
                        var request = packet.ToStructure<MAVLink.mavlink_param_set_t>();
                        Check(request.target_system == 201 && request.target_component == 42, "Write addressed captured target");
                        string name = Encoding.ASCII.GetString(request.param_id).TrimEnd('\0');
                        Writes++;
                        Written.Add(name);
                        OnWrite?.Invoke(name);
                        if (!IgnoreValue) { Values[name] = request.param_value; }
                        if (LowerLimitAfterWrite) { LowerLimitAfterWrite = false; Values["WP_SPD_DN"] = 2; }
                        if (RetireAfterWrite)
                        {
                            RetireAfterWrite = false;
                            Output.GetMethod("Initialize", Static).Invoke(null, new object[] { Config });
                        }
                        if (!LoseAnswers) { Parameter(name, Values[name]); }
                        Heartbeat(_armedState);
                    }
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG)
                    {
                        var request = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                        if (request.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && request.param1 == 435)
                        {
                            ModeRequests++;
                            if (Announce) { Send(MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES, new MAVLink.mavlink_available_modes_t
                            { custom_mode = Values.ContainsKey("AFS_TERM_RATE") ? 29U : 0U, mode_index = 1, number_modes = 1,
                                properties = Selectable ? 0U : (uint)MAVLink.MAV_MODE_PROPERTY.NOT_USER_SELECTABLE,
                                mode_name = Encoding.ASCII.GetBytes((Values.ContainsKey("AFS_TERM_RATE") ?
                                    "TERMINATE" : "STABILIZE").PadRight(35, '\0')) }); }
                        }
                        else { OtherCommands++; }
                        Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
                        { command = request.command, result = 0 });
                        Heartbeat(_armedState);
                    }
                }
                catch (IOException) { }
                catch (SocketException) { }
                catch (ObjectDisposedException) { }
                catch (Exception error) { _failure = error; return; }
            }
        }
        internal void Heartbeat(bool armed)
        {
            Interlocked.Exchange(ref _lastHeartbeat, Stopwatch.GetTimestamp());
            _armedState = armed;
            Send(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
            { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, type = (byte)AircraftType,
                base_mode = (byte)(armed ? 129 : 1), custom_mode = Mode, mavlink_version = 3 });
        }
        // The time since the aircraft started.
        internal void Clock(uint milliseconds) =>
            Send(MAVLink.MAVLINK_MSG_ID.ATTITUDE, new MAVLink.mavlink_attitude_t { time_boot_ms = milliseconds });
        internal void Load(IDictionary<string, float> values)
        {
            foreach (var pair in values) { Values[pair.Key] = pair.Value; }
            foreach (string name in new List<string>(Values.Keys)) { Parameter(name, Values[name]); Pump(1); }
            Pump(60);
        }
        internal void Channels(params ushort[] pwm) => Send(MAVLink.MAVLINK_MSG_ID.RC_CHANNELS, new MAVLink.mavlink_rc_channels_t
        { chancount = 8, chan1_raw = pwm[0], chan2_raw = pwm[1], chan3_raw = pwm[2], chan4_raw = pwm[3], chan5_raw = pwm[4],
            chan6_raw = pwm[5], chan7_raw = pwm[6], chan8_raw = pwm[7] });
        private void Parameter(string name, float value) => Send(MAVLink.MAVLINK_MSG_ID.PARAM_VALUE,
            new MAVLink.mavlink_param_value_t { param_id = Encoding.ASCII.GetBytes(name.PadRight(16, '\0')),
                param_value = value, param_count = (ushort)Values.Count, param_index = 0, param_type = 9 });
        private void Send(MAVLink.MAVLINK_MSG_ID id, object payload)
        {
            lock (_send)
            {
                byte[] bytes = _encoder.GenerateMAVLinkPacket20(id, payload, false, 201, 42, -1);
                _server.GetStream().Write(bytes, 0, bytes.Length);
                Interlocked.Increment(ref _sent);
            }
        }
        public void Dispose()
        {
            Controller?.Dispose(); _stop = true; _server.Close(); Connection.Close();
            Check(_worker.Join(2000), "Synthetic peer stopped"); _listener.Stop();
        }
    }
}
