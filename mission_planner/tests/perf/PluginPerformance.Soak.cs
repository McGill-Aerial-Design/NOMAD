// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;

internal static partial class PluginPerformance
{
    private static readonly string[] Metrics =
        { "private_mb", "managed_heap_mb", "handles", "gdi_objects", "user_objects", "threads" };

    [DllImport("user32.dll")]
    private static extern uint GetGuiResources(IntPtr process, uint kind);

    // Samples one process from outside, so the sampler's own memory is not in the numbers.
    private sealed class ProcessSampler : IDisposable
    {
        internal readonly List<double> Seconds = new List<double>();
        private readonly List<double> _cpuSeconds = new List<double>();
        private readonly List<double[]> _samples = new List<double[]>();
        private readonly Process _process;
        private readonly string _name;
        private PerformanceCounter _heap;

        internal ProcessSampler(int id, string name) { _process = Process.GetProcessById(id); _name = name; }

        internal void Sample(double seconds)
        {
            _process.Refresh();
            Check(!_process.HasExited, "The " + _name + " process stopped during the soak");
            _samples.Add(new[] { _process.PrivateMemorySize64 / 1048576.0, ManagedHeap() / 1048576.0, _process.HandleCount,
                GetGuiResources(_process.Handle, 0), GetGuiResources(_process.Handle, 1), _process.Threads.Count });
            _cpuSeconds.Add(_process.TotalProcessorTime.TotalSeconds); Seconds.Add(seconds);
        }

        // The heap after the last collection. Counter instance names move between processes when one exits.
        private double ManagedHeap()
        {
            for (int attempt = 0; attempt < 3; attempt++)
            {
                if (_heap != null && ReadProcessId(_heap.InstanceName) == _process.Id) { return _heap.RawValue; }
                _heap?.Dispose(); _heap = null;
                string instance = new PerformanceCounterCategory(".NET CLR Memory").GetInstanceNames()
                    .FirstOrDefault(name => name.StartsWith(_process.ProcessName) && ReadProcessId(name) == _process.Id);
                if (instance != null)
                { _heap = new PerformanceCounter(".NET CLR Memory", "# Bytes in all Heaps", instance, true); }
            }
            throw new InvalidOperationException("No .NET CLR Memory counter for the " + _name + " process");
        }

        private static long ReadProcessId(string instance)
        {
            try
            {
                using (var counter = new PerformanceCounter(".NET CLR Memory", "Process ID", instance, true))
                { return counter.RawValue; }
            }
            catch (InvalidOperationException) { return -1; }
        }

        internal JObject Report(double warmupSeconds)
        {
            int first = Seconds.FindIndex(value => value >= warmupSeconds), count = Seconds.Count - first;
            Check(first >= 0 && count >= 30, "The soak is too short for a slope");
            var result = new JObject { ["cpu_percent_of_one_core"] = Math.Round(100 *
                (_cpuSeconds.Last() - _cpuSeconds[first]) / (Seconds.Last() - Seconds[first]), 1) };
            var times = Seconds.Skip(first).Select(value => value / 60).ToArray();
            for (int metric = 0; metric < Metrics.Length; metric++)
            {
                var values = _samples.Skip(first).Select(sample => sample[metric]).ToArray();
                Check(values.All(value => value > 0) || Metrics[metric] == "gdi_objects" || Metrics[metric] == "user_objects",
                    "No " + Metrics[metric] + " value for the " + _name + " process");
                result[Metrics[metric]] = new JObject
                {
                    ["start"] = Math.Round(Middle(values.Take(count / 10 + 1)), 2),
                    ["end"] = Math.Round(Middle(values.Skip(count - count / 10 - 1)), 2),
                    ["max"] = Math.Round(values.Max(), 2),
                    ["slope_per_min"] = Math.Round(Slope(times, values), 3),
                    ["slope_second_half_per_min"] =
                        Math.Round(Slope(times.Skip(count / 2).ToArray(), values.Skip(count / 2).ToArray()), 3),
                };
            }
            return result;
        }

        private static double Middle(IEnumerable<double> values) =>
            Percentile(values.OrderBy(value => value).ToArray(), .5);

        // Least squares.
        private static double Slope(double[] times, double[] values)
        {
            double time = times.Average(), value = values.Average();
            return times.Zip(values, (t, v) => (t - time) * (v - value)).Sum() / times.Sum(t => (t - time) * (t - time));
        }

        public void Dispose() { _heap?.Dispose(); _process.Dispose(); }
    }

    private static JObject MeasureSoak(string userData, double minutes)
    {
        double seconds = minutes * 60, warmup = Math.Min(300, Math.Max(30, seconds / 4));
        ProcessSampler plugin = null, worker = null;
        try
        {
            var child = RunChild("soak", _pluginPath, userData, 60, process =>
            {
                int workerId = WaitReady(process);
                process.StandardOutput.ReadToEndAsync();
                plugin = new ProcessSampler(process.Id, "plugin"); worker = new ProcessSampler(workerId, "media worker");
                var clock = Stopwatch.StartNew();
                while (clock.Elapsed.TotalSeconds < seconds)
                {
                    double now = clock.Elapsed.TotalSeconds;
                    plugin.Sample(now); worker.Sample(now);
                    Thread.Sleep(1000);
                }
                process.StandardInput.WriteLine("stop");
            });
            return new JObject { ["minutes"] = minutes, ["warmup_seconds"] = warmup, ["samples"] = plugin.Seconds.Count,
                ["plugin_process"] = plugin.Report(warmup), ["media_worker"] = worker.Report(warmup),
                ["video"] = child["video"], ["ui"] = child["ui"], ["excluded"] = "No network receive, no H.264 decode, no " +
                "tracking or depth model. managed_heap_mb is the size after the last garbage collection." };
        }
        finally { plugin?.Dispose(); worker?.Dispose(); }
    }

    // The child writes NOMAD's log lines and then "ready <media worker process ID>". End of output: the child ended,
    // and RunChild reports its error.
    private static int WaitReady(Process child)
    {
        var ready = Task.Run(() =>
        {
            string line;
            while ((line = child.StandardOutput.ReadLine()) != null)
            { if (line.StartsWith("ready ")) { return int.Parse(line.Substring(6)); } }
            return 0;
        });
        Check(ready.Wait(120000), "The soak child did not show video in 120 s");
        if (ready.Result == 0) { throw new ChildEndedException(); }
        return ready.Result;
    }

    private sealed class ChildEndedException : Exception { }

    private static void PrintTable(JObject report)
    {
        void Row(string name, string value) => Console.WriteLine("  " + name.PadRight(50) + " " + value);
        void Runs(string name, JToken stats) => Row(name, "p50 " + stats["p50"] + "  p95 " + stats["p95"] + "  max " +
            stats["max"] + "  (n=" + stats["n"] + ")");
        void Gaps(string name, JToken ui) => Row(name, "p50 " + ui["gap_ms"]["p50"] + "  p95 " + ui["gap_ms"]["p95"] +
            "  p99 " + ui["gap_ms"]["p99"] + "  max " + ui["gap_ms"]["max"] + "  over 50 ms: " + ui["over_50_ms"]);
        void Largest(string name, JToken merged) => Row(name, "largest gap: median " + merged["largest_gap_ms"]["median"] +
            "  max " + merged["largest_gap_ms"]["max"] + "  over 50 ms: median " + merged["over_50_ms"]["median"]);
        void Size(string name, JToken bytes) =>
            Row(name, ((long)bytes / 1048576.0).ToString("F1", Invariant));
        var sections = report["sections"];
        bool Measured(string name) => (string)sections[name]["status"] == "measured";

        Console.WriteLine();
        Console.WriteLine("NOMAD " + report["plugin_version"] + "; other CPU load before the run: " +
            report["machine"]["cpu_busy_percent_before"] + "%");
        if (Measured("package"))
        {
            Console.WriteLine("Package (MB)");
            Size("NOMADPlugin.dll", sections["package"]["dll_bytes"]);
            foreach (var entry in sections["package"]["worker_resources"].Take(4)) { Size("  " + entry["name"], entry["bytes"]); }
        }
        foreach (string name in new[] { "startup", "worker" }.Where(Measured))
        foreach (var kind in ((JObject)sections[name]).Properties().Where(entry => entry.Value.Type == JTokenType.Object))
        {
            Console.WriteLine((name == "startup" ? "UI thread at startup, " : "Media worker, ") + kind.Name + " (ms)");
            foreach (var value in ((JObject)kind.Value).Properties().Where(entry => entry.Name.EndsWith("_ms")))
            { Runs(value.Name, value.Value); }
        }
        if (Measured("ui_stalls"))
        {
            var stalls = sections["ui_stalls"];
            Console.WriteLine("UI thread gaps (ms) of " + stalls["runs"] + " runs; the detector reported the injected " +
                InjectedMs + " ms stalls as " + string.Join(", ", stalls["detector_check"].Select(run => run["reported_ms"])));
            foreach (var phase in ((JObject)stalls["phases"]).Properties()) { Largest(phase.Name, phase.Value); }
            Largest("all pages and video", stalls["all_pages_and_video"]);
            Row("video received / shown (FPS), each run", string.Join(", ",
                stalls["video"].Select(run => run["received_fps"] + " / " + run["shown_fps"])));
        }
        if (Measured("soak"))
        {
            var soak = sections["soak"];
            Console.WriteLine("Soak, " + soak["minutes"] + " min, first " + soak["warmup_seconds"] + " s left out");
            foreach (string process in new[] { "plugin_process", "media_worker" })
            {
                Row(process + " CPU (% of one core)", soak[process]["cpu_percent_of_one_core"].ToString());
                foreach (string metric in Metrics)
                {
                    var value = soak[process][metric];
                    Row("  " + metric, value["start"] + " -> " + value["end"] + "  slope " + value["slope_per_min"] +
                        " per min, second half " + value["slope_second_half_per_min"]);
                }
            }
            Gaps("UI thread gaps (ms)", soak["ui"]);
            Row("video received / shown (FPS)", soak["video"]["received_fps"] + " / " + soak["video"]["shown_fps"]);
        }
    }
}
