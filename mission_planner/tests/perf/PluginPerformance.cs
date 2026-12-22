// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Security.Cryptography;
using System.Threading;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

// Measures the built NOMADPlugin.dll. The parent process starts one fresh child process per run, collects its JSON,
// samples the soak from outside and writes one report. A section that cannot measure is "unavailable" with its reason
// and makes the exit code 1; it never becomes a zero.
internal static partial class PluginPerformance
{
    // The heartbeat buffer of the soak child has the size for MaxSoakMinutes.
    private const int WarmRuns = 10, ColdRuns = 3, StallRuns = 5, MaxSoakMinutes = 180;
    private const string AppName = "NOMAD-Perf";
    // VideoLifetimeTests is the assembly name that the plugin gives access to its internals.
    private static string _hostDirectory, _pluginPath, _userData;
    private static Assembly _plugin;

    [STAThread]
    private static int Main(string[] args)
    {
        _hostDirectory = args[1]; _pluginPath = args[2]; _userData = args[3];
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            if (name == "NOMADPlugin") { return LoadPlugin(); }
            string path = Path.Combine(_hostDirectory, name == "MissionPlanner" ? name + ".exe" : name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        try { return args[0] == "report" ? Report(args[4], double.Parse(args[5], Invariant)) : Child(args[0], args[4]); }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
    }

    private static readonly System.Globalization.CultureInfo Invariant = System.Globalization.CultureInfo.InvariantCulture;

    // Mission Planner loads a plugin with Assembly.LoadFile; every NOMAD type in this process comes from here.
    private static Assembly LoadPlugin() => _plugin ?? (_plugin = Assembly.LoadFile(_pluginPath));

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Child(string mode, string output)
    {
        UseStorage(_userData);
        // An exception in a window message must end the run with its own stack, not wait behind an error dialog.
        System.Windows.Forms.Application.SetUnhandledExceptionMode(
            System.Windows.Forms.UnhandledExceptionMode.ThrowException);
        var result = new JObject();
        switch (mode)
        {
            case "startup": MeasureStartup(result); break;
            case "steps": MeasureStartupSteps(result); break;
            case "worker": MeasureWorker(result); break;
            case "stalls": MeasureStalls(result); break;
            case "soak": RunSoak(result); break;
            default: throw new ArgumentException("Unknown mode: " + mode);
        }
        File.WriteAllText(output, result.ToString());
        return 0;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void UseStorage(string directory)
    {
        MissionPlanner.Utilities.Settings.CustomUserDataDirectory = directory;
        MissionPlanner.Utilities.Settings.AppConfigName = AppName;
        MissionPlanner.Utilities.Settings.FileName = Path.Combine(directory, "host.xml");
        // GStreamer keeps its plugin list here, not in the operator's profile; a cold run includes the plugin scan.
        Environment.SetEnvironmentVariable("GST_REGISTRY", Path.Combine(directory, "gst-registry.bin"));
    }

    internal static void Check(bool condition, string message)
    { if (!condition) { throw new InvalidOperationException(message); } }

    internal static double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;

    internal static double Time(Action action)
    { var clock = Stopwatch.StartNew(); action(); return clock.Elapsed.TotalMilliseconds; }

    private static double Percentile(double[] sorted, double share) =>
        sorted[Math.Max(0, (int)Math.Ceiling(sorted.Length * share) - 1)];

    internal static JObject Stats(IEnumerable<double> values)
    {
        var sorted = values.OrderBy(value => value).ToArray();
        Check(sorted.Length > 0, "No samples were measured");
        return new JObject { ["n"] = sorted.Length, ["p50"] = Math.Round(Percentile(sorted, .5), 3),
            ["p95"] = Math.Round(Percentile(sorted, .95), 3), ["p99"] = Math.Round(Percentile(sorted, .99), 3),
            ["max"] = Math.Round(sorted.Last(), 3) };
    }

    // ---- Parent -------------------------------------------------------------------------------------------------

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Report(string path, double soakMinutes)
    {
        if (!(soakMinutes <= MaxSoakMinutes))
        {
            Console.Error.WriteLine("ERROR: -SoakMinutes " + soakMinutes + " is more than the limit of " + MaxSoakMinutes +
                " minutes. Nothing was measured.");
            return 1;
        }
        Console.WriteLine("Warm runs: " + WarmRuns + ", cold runs: " + ColdRuns + ", UI stall runs: " + StallRuns +
            ", soak: " + soakMinutes + " min");
        string warm = NewUserData("warm");
        double load = Math.Round(MachineCpuPercent(), 1);
        var report = new JObject
        {
            ["schema"] = 1, ["date"] = DateTime.Now.ToString("yyyy-MM-ddTHH:mm:sszzz", Invariant),
            ["plugin_version"] = FileVersionInfo.GetVersionInfo(_pluginPath).ProductVersion,
            ["plugin_sha256"] = Sha256(_pluginPath),
            ["machine"] = new JObject { ["processors"] = Environment.ProcessorCount, ["os"] = Environment.OSVersion.VersionString,
                ["cpu_busy_percent_before"] = load, ["idle"] = load <= MaximumIdleLoad },
        };
        var sections = new JObject();
        report["sections"] = sections;
        void Section(string name, Func<JObject> measure)
        {
            Console.WriteLine("Measuring " + name + "...");
            JObject result;
            try { result = measure(); result.AddFirst(new JProperty("status", "measured")); }
            catch (Exception error) { result = new JObject { ["status"] = "unavailable", ["reason"] = error.Message }; }
            sections[name] = result;
        }
        Section("package", MeasurePackage);
        Section("startup", () => StartupSection(warm));
        Section("worker", () => WorkerSection(warm));
        Section("ui_stalls", () => StallsSection(warm));
        Section("soak", () => MeasureSoak(warm, soakMinutes));
        File.WriteAllText(path, report.ToString());
        PrintTable(report);
        Console.WriteLine("Report: " + path);
        if (load > MaximumIdleLoad)
        {
            Console.WriteLine("WARNING: Other programs used " + load + "% of the CPU before the run. Do not compare these times. " +
                "Close the other programs and run it again.");
        }
        var missing = sections.Properties().Where(section => (string)section.Value["status"] != "measured").ToList();
        foreach (var section in missing)
        { Console.Error.WriteLine("UNAVAILABLE: " + section.Name + ": " + (string)section.Value["reason"]); }
        return missing.Count == 0 ? 0 : 1;
    }

    // One aircraft profile with one camera on a loopback port that has no sender. Every other setting is the default.
    private static string NewUserData(string name)
    {
        string directory = Path.Combine(_userData, name);
        UseStorage(directory);
        var config = new NOMADConfig { AircraftName = "Performance fixture", SelectedVideoInputName = "Synthetic camera" };
        config.VideoInputs.Add(new VideoInputProfile { Name = "Synthetic camera", Url = "udp://127.0.0.1:47917" });
        Directory.CreateDirectory(NOMADStorage.PluginsDirectory);
        File.WriteAllText(Path.Combine(NOMADStorage.PluginsDirectory, "nomad_aircraft_profiles.json"),
            Newtonsoft.Json.JsonConvert.SerializeObject(new NOMADProfiles(config)));
        return directory;
    }

    private static Process StartChild(string mode, string plugin, string userData, string output)
    {
        var start = new ProcessStartInfo(Assembly.GetExecutingAssembly().Location, string.Join(" ",
            new[] { mode, _hostDirectory, plugin, userData, output }.Select(value => "\"" + value + "\"")))
        { UseShellExecute = false, CreateNoWindow = true, RedirectStandardInput = true, RedirectStandardOutput = true,
            RedirectStandardError = true };
        return Process.Start(start);
    }

    private static JObject RunChild(string mode, string plugin, string userData, int seconds, Action<Process> attend = null)
    {
        string output = Path.Combine(_userData, "child-" + Guid.NewGuid().ToString("N") + ".json");
        using (var child = StartChild(mode, plugin, userData, output))
        {
            var errors = child.StandardError.ReadToEndAsync();
            try
            {
                try { if (attend == null) { child.StandardOutput.ReadToEndAsync(); } else { attend(child); } }
                catch (ChildEndedException) { }
                Check(child.WaitForExit(seconds * 1000), "The " + mode + " child did not finish in " + seconds +
                    " s (a message box also blocks it)");
            }
            finally { if (!child.HasExited) { child.Kill(); child.WaitForExit(); } }
            string Reason() => string.Join(" | ", errors.Result.Split('\n').Select(line => line.Trim())
                .Where(line => line.Length > 0).Take(6));
            Check(child.ExitCode == 0 && File.Exists(output), "The " + mode + " child failed with exit code " +
                child.ExitCode + ": " + Reason());
        }
        return JObject.Parse(File.ReadAllText(output));
    }

    private static JObject MeasurePackage()
    {
        var plugin = LoadPlugin();
        const string workerName = "NOMAD.Media.NOMADMediaWorker.exe";
        string workerPath = Path.Combine(_userData, "NOMADMediaWorker.exe");
        using (var source = plugin.GetManifestResourceStream(workerName))
        using (var target = File.Create(workerPath)) { source.CopyTo(target); }
        return new JObject { ["dll_bytes"] = new FileInfo(_pluginPath).Length, ["resources"] = Resources(plugin),
            ["worker_resources"] = Resources(Assembly.ReflectionOnlyLoadFrom(workerPath)) };
    }

    private static JArray Resources(Assembly assembly) => new JArray(assembly.GetManifestResourceNames().Select(name =>
    {
        using (var stream = assembly.GetManifestResourceStream(name))
        { return new JObject { ["name"] = name, ["bytes"] = stream.Length }; }
    }).OrderByDescending(entry => (long)entry["bytes"]).Take(10));

    // Cold: a new copy of the DLL and an empty NOMAD folder with one profile. Warm: the same files as an earlier process.
    private static JObject StartupSection(string warm)
    {
        var cold = new List<JObject>();
        for (int run = 0; run < ColdRuns; run++)
        {
            string directory = NewUserData("cold-startup-" + run), copy = Path.Combine(directory, "NOMADPlugin.dll");
            File.Copy(_pluginPath, copy);
            cold.Add(RunChild("startup", copy, directory, 60));
        }
        RunChild("startup", _pluginPath, warm, 60);
        // In turns, so a change of the load on the machine is in both and their totals stay comparable.
        List<JObject> runs = new List<JObject>(), steps = new List<JObject>();
        for (int run = 0; run < WarmRuns; run++)
        {
            runs.Add(RunChild("startup", _pluginPath, warm, 60));
            steps.Add(RunChild("steps", _pluginPath, warm, 60));
            steps[run]["unexplained_ms"] = (double)runs[run]["init_and_loaded_ms"] - (double)steps[run]["total_ms"];
        }
        return new JObject { ["cold"] = Merge(cold), ["warm"] = Merge(runs), ["warm_steps"] = Merge(steps),
            ["excluded"] = FakeHost.Excluded };
    }

    private static JObject WorkerSection(string warm)
    {
        var cold = Enumerable.Range(0, ColdRuns).Select(run =>
            RunChild("worker", _pluginPath, NewUserData("cold-worker-" + run), 120)).ToList();
        RunChild("worker", _pluginPath, warm, 120);
        var runs = Enumerable.Range(0, WarmRuns).Select(run => RunChild("worker", _pluginPath, warm, 120)).ToList();
        return new JObject { ["cold"] = Merge(cold), ["warm"] = Merge(runs), ["excluded"] = "Cold has no extracted files " +
            "and no GStreamer plugin list, but the Windows file cache can hold the DLL. The first frame is the test " +
            "source's: no network receive and no H.264 decode." };
    }

    // One opening of a page gives one largest gap, which changes much from run to run. Compare the medians.
    private static JObject StallsSection(string warm)
    {
        var runs = Enumerable.Range(0, StallRuns).Select(run => RunChild("stalls", _pluginPath, warm, 180)).ToList();
        return new JObject
        {
            ["runs"] = StallRuns,
            ["detector_check"] = new JArray(runs.Select(run => run["detector_check"])),
            ["video"] = new JArray(runs.Select(run => run["video"])),
            ["all_pages_and_video"] = MergeGaps(runs.Select(run => run["all_pages_and_video"])),
            ["phases"] = new JObject(((JObject)runs[0]["phases"]).Properties().Select(phase =>
                new JProperty(phase.Name, MergeGaps(runs.Select(run => run["phases"][phase.Name]))))),
            ["excluded"] = runs[0]["excluded"],
        };
    }

    // The stacks come from the run with the largest gap.
    private static JObject MergeGaps(IEnumerable<JToken> phaseOfEachRun)
    {
        var runs = phaseOfEachRun.OrderByDescending(run => (double)run["gap_ms"]["max"]).ToList();
        return new JObject { ["largest_gap_ms"] = Spread(runs.Select(run => (double)run["gap_ms"]["max"])),
            ["over_50_ms"] = Spread(runs.Select(run => (double)run["over_50_ms"])), ["worst"] = runs[0]["worst"] };
    }

    internal static JObject Spread(IEnumerable<double> values)
    {
        var sorted = values.OrderBy(value => value).ToArray();
        return new JObject { ["median"] = Percentile(sorted, .5), ["max"] = sorted.Last(), ["runs"] = new JArray(sorted) };
    }

    // The numbers of each run as statistics. Anything else is a fact about the plugin, taken from the first run.
    private static JObject Merge(List<JObject> runs)
    {
        var merged = new JObject();
        foreach (var property in runs[0].Properties())
        {
            var values = runs.Select(run => run[property.Name]).ToList();
            merged[property.Name] = property.Value;
            if (property.Value.Type != JTokenType.Float) { continue; }
            merged[property.Name] = Stats(values.Select(value => (double)value));
            merged[property.Name]["runs"] = new JArray(values.Select(value => Math.Round((double)value, 1)));
        }
        return merged;
    }

    private static string Sha256(string path)
    {
        using (var sha = SHA256.Create()) using (var file = File.OpenRead(path))
        { return BitConverter.ToString(sha.ComputeHash(file)).Replace("-", ""); }
    }

    private const double MaximumIdleLoad = 15;

    // Other load on the machine: the reader must see whether the numbers come from an idle machine.
    private static double MachineCpuPercent()
    {
        using (var counter = new PerformanceCounter("Processor", "% Processor Time", "_Total"))
        { counter.NextValue(); Thread.Sleep(3000); return counter.NextValue(); }
    }
}
