// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

// Shows what stopped while the video cases ran. It changes no check. Each kind of gap has its own witness:
//   machine  a second process of high priority: only the computer itself can stop it
//   disk     the second process writes 4 kB through to the disk four times each second
//   program  a thread of highest priority in this process: a stop of the process or of all its .NET threads
//   UI       the UI thread runs no message; its CPU time, wait reason and stack tell why
// This file uses no type of the plugin, so that the second process stays small.
internal sealed class StallWitness
{
    internal const string MachineArgument = "--stall-witness";
    private const int GapMs = 100, LongUiMs = 300, FirstLookMs = 250, NextLookMs = 500, MostLooks = 6, MostLines = 25;

    // The counters at one time. Differences of two samples tell what the computer did between them.
    private struct Sample
    {
        internal long Ticks, Idle, System, Program, Ui;
        internal uint FreePages, Faults, DiskPages;
        internal int Gen0, Gen1, Gen2;
    }

    private sealed class Gap
    {
        internal string Kind;
        internal long Start, End;
        internal Sample Before, After;
        internal bool Aircraft;
        internal List<string> Looks = new List<string>();
        internal double Ms => (End - Start) * 1000.0 / Stopwatch.Frequency;
    }

    private readonly object _gate = new object();
    private readonly SynchronizationContext _context;
    private readonly Thread _uiThread;
    private readonly int _uiId;
    private readonly IntPtr _uiHandle, _programHandle;
    private readonly Process _machine;
    private readonly List<Gap> _gaps = new List<Gap>();
    private readonly List<(long Start, string Name)> _cases = new List<(long, string)>();
    private readonly Sample _first;
    private Sample _caseStart, _uiLast;
    private List<string> _looks = new List<string>();
    private uint _fewestPages = uint.MaxValue, _fewestCasePages = uint.MaxValue;
    private bool _asked, _aircraft;
    private volatile bool _stopped;

    // Call it on the UI thread.
    internal StallWitness(SynchronizationContext context)
    {
        _context = context; _uiThread = Thread.CurrentThread; _uiId = GetCurrentThreadId();
        _uiHandle = OpenThread(0x0040, false, _uiId); // THREAD_QUERY_INFORMATION
        _programHandle = GetCurrentProcess();
        _first = _caseStart = _uiLast = Take();
        _machine = Process.Start(new ProcessStartInfo(Assembly.GetExecutingAssembly().Location,
            MachineArgument + " " + Process.GetCurrentProcess().Id)
        { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true });
        new Thread(ReadMachine) { IsBackground = true }.Start();
        new Thread(WatchProgram) { IsBackground = true, Priority = ThreadPriority.Highest }.Start();
        new Thread(WatchUi) { IsBackground = true, Priority = ThreadPriority.Highest }.Start();
    }

    internal void Stop()
    {
        _stopped = true;
        try { _machine.Kill(); _machine.WaitForExit(1000); }
        catch (InvalidOperationException) { } // It has ended.
        catch (System.ComponentModel.Win32Exception) { } // It ends now.
    }

    // Call it on the UI thread at the start of each case.
    internal void Begin(string name)
    {
        Answer();
        lock (_gate) { _caseStart = _uiLast; _cases.Add((_uiLast.Ticks, name)); _fewestCasePages = _uiLast.FreePages; }
    }

    // A synthetic aircraft is connected: from now to its end, a UI gap can stop tracking or fly follow.
    internal void Aircraft(bool connected)
    {
        Answer();
        lock (_gate) { _aircraft = connected; }
    }

    // The UI thread runs this: as the answer to a message, or at the start or end of a case.
    private void Answer()
    {
        var now = Take();
        lock (_gate)
        {
            if (Ms(_uiLast, now) > GapMs) { Add("UI", _uiLast, now, _looks); }
            _looks = new List<string>(); _uiLast = now; _asked = false;
        }
    }

    private void WatchProgram()
    {
        var last = Take();
        while (!_stopped)
        {
            Thread.Sleep(5);
            var now = Take();
            lock (_gate)
            {
                if (Ms(last, now) > GapMs) { Add("program", last, now, null); }
                _fewestPages = Math.Min(_fewestPages, now.FreePages);
                _fewestCasePages = Math.Min(_fewestCasePages, now.FreePages);
            }
            last = now;
        }
    }

    // Its own thread: a look can take long and must not count as a gap of the program.
    private void WatchUi()
    {
        double nextLook = FirstLookMs;
        while (!_stopped)
        {
            Thread.Sleep(5);
            var now = Take();
            bool ask, look;
            lock (_gate)
            {
                ask = !_asked; _asked = true;
                if (_looks.Count == 0) { nextLook = FirstLookMs; }
                look = _looks.Count < MostLooks && Ms(_uiLast, now) > nextLook;
            }
            if (ask)
            {
                try { _context.Post(state => Answer(), null); }
                catch (InvalidOperationException) { return; } // The UI thread has no message window any more.
            }
            if (!look) { continue; }
            nextLook = Ms(_uiLast, now) + NextLookMs;
            string seen = Look();
            lock (_gate)
            { if (Ms(_uiLast, now) > FirstLookMs) { _looks.Add(Ms(_uiLast, now).ToString("F0") + " ms: " + seen); } }
        }
    }

    // The state, the wait reason and the managed stack of the stopped UI thread.
    private string Look()
    {
        string state = "ended";
        using (var program = Process.GetCurrentProcess())
        {
            foreach (ProcessThread thread in program.Threads)
            {
                if (thread.Id != _uiId) { continue; }
                try
                {
                    state = thread.ThreadState.ToString();
                    if (thread.ThreadState == System.Diagnostics.ThreadState.Wait) { state += "/" + thread.WaitReason; }
                }
                catch (InvalidOperationException) { state = "running again"; }
            }
        }
        StackTrace stack = null;
        using (var done = new ManualResetEventSlim())
        using (var ready = new ManualResetEventSlim())
        {
            // The stopped UI thread can own a lock that the stack walk needs. This thread then lets it go on.
            var rescue = new Thread(() => { ready.Set(); while (!done.Wait(200)) { ResumeUi(); } });
            rescue.IsBackground = true; rescue.Start(); ready.Wait();
#pragma warning disable 618 // .NET Framework has no other way to read the stack of a different thread.
            try { _uiThread.Suspend(); stack = new StackTrace(_uiThread, false); }
#pragma warning restore 618
            catch (ThreadStateException) { }
            finally { ResumeUi(); done.Set(); rescue.Join(); }
        }
        var names = (stack?.GetFrames() ?? new StackFrame[0]).Select(frame => frame.GetMethod())
            .Where(method => method != null).Select(method => method.DeclaringType?.Name + "." + method.Name);
        return state + " in " + string.Join(" < ", names.Take(24));
    }

    private void ResumeUi()
    {
#pragma warning disable 618
        try { _uiThread.Resume(); }
#pragma warning restore 618
        catch (ThreadStateException) { } // It was not stopped, or it runs again.
    }

    private void Add(string kind, Sample before, Sample after, List<string> looks)
    {
        _gaps.Add(new Gap { Kind = kind, Start = before.Ticks, End = after.Ticks, Before = before, After = after,
            Aircraft = _aircraft, Looks = looks ?? new List<string>() });
    }

    // Call it on the UI thread when a case has failed.
    internal string Report()
    {
        Answer();
        Thread.Sleep(100); // The second process can still be on its way with the last gap.
        var text = new StringBuilder();
        using (var program = Process.GetCurrentProcess())
        {
            lock (_gate)
            {
                text.AppendLine("  stalls in this case, in ms from its start:");
                var gaps = _gaps.Where(gap => gap.End > _caseStart.Ticks).ToList();
                foreach (var gap in gaps.OrderByDescending(gap => gap.Ms).Take(MostLines).OrderBy(gap => gap.Start))
                { text.AppendLine("    " + ToMs(gap.Start - _caseStart.Ticks).ToString("F0") + ": " + Describe(gap)); }
                if (gaps.Count == 0) { text.AppendLine("    none over " + GapMs + " ms"); }
                else if (gaps.Count > MostLines)
                { text.AppendLine("    and " + (gaps.Count - MostLines) + " shorter gaps"); }
                text.Append("  computer in this case: " + Load(_caseStart, _uiLast) + "; lowest free memory " +
                    Megabytes(_fewestCasePages) + " MB; this program: " + program.WorkingSet64 / (1 << 20) + " MB, " +
                    program.Threads.Count + " threads; media workers: " + Workers());
            }
        }
        return text.ToString();
    }

    private static int Workers()
    {
        var workers = Process.GetProcessesByName("NOMADMediaWorker");
        foreach (var worker in workers) { worker.Dispose(); }
        return workers.Length;
    }

    private string Describe(Gap gap)
    {
        string text = gap.Kind + " stopped " + gap.Ms.ToString("F0") + " ms";
        if (gap.Kind != "machine") { text += ", the machine " + Within("machine", gap).ToString("F0") + " ms of it"; }
        if (gap.Kind == "UI") { text += ", the program " + Within("program", gap).ToString("F0") + " ms of it"; }
        if (gap.Kind == "UI" || gap.Kind == "program") { text += "; " + Load(gap.Before, gap.After); }
        if (gap.Kind == "UI") { text += "; UI thread ran " + ((gap.After.Ui - gap.Before.Ui) / 10000) + " ms"; }
        return text + string.Concat(gap.Looks.Select(look => Environment.NewLine + "      UI after " + look));
    }

    // How long the gaps of this kind overlap a gap, in ms.
    private double Within(string kind, Gap gap) => ToMs(_gaps.Where(other => other.Kind == kind)
        .Sum(other => Math.Max(0, Math.Min(gap.End, other.End) - Math.Max(gap.Start, other.Start))));

    private static string Load(Sample before, Sample after)
    {
        double all = Math.Max(1, after.System - before.System), idle = after.Idle - before.Idle;
        return "CPU " + (100 * (all - idle) / all).ToString("F0") + " %, this program " +
            (100 * (after.Program - before.Program) / all).ToString("F0") + " %; page faults " +
            unchecked(after.Faults - before.Faults) + ", pages from the disk " +
            unchecked(after.DiskPages - before.DiskPages) + "; GC " + (after.Gen0 - before.Gen0) + "/" +
            (after.Gen1 - before.Gen1) + "/" + (after.Gen2 - before.Gen2) + "; free memory " +
            Megabytes(after.FreePages) + " MB";
    }

    // One line for the run, then the longest UI gaps while an aircraft was connected: a near miss in a case that
    // passed has the same cause as a later failure. Other cases block the UI thread on purpose.
    internal string Summary()
    {
        Answer();
        lock (_gate)
        {
            var ui = _gaps.Where(gap => gap.Kind == "UI" && gap.Aircraft && gap.Ms > LongUiMs)
                .OrderByDescending(gap => gap.Ms).ToList();
            return "Stalls: " + string.Join("; ", new[] { "machine", "disk", "program" }.Select(kind =>
                Count(kind + " over " + GapMs + " ms", _gaps.Where(gap => gap.Kind == kind)))) + "; " +
                Count("UI with an aircraft over " + LongUiMs + " ms", ui) + "; " + Load(_first, _uiLast) +
                "; lowest free memory " + Megabytes(_fewestPages) + " MB" + string.Concat(ui.Take(MostLines).Select(
                    gap => Environment.NewLine + "  " + Case(gap) + ": " + Describe(gap)));
        }
    }

    private string Count(string kind, IEnumerable<Gap> gaps)
    {
        var all = gaps.OrderByDescending(gap => gap.Ms).ToList();
        return kind + " " + all.Count + (all.Count == 0 ? "" : " (" + string.Join(", ", all.Take(3).Select(gap =>
            gap.Ms.ToString("F0") + " ms in " + Case(gap))) + ")");
    }

    private string Case(Gap gap) => "\"" + _cases.LastOrDefault(item => item.Start < gap.End).Name + "\"";

    private Sample Take()
    {
        GetSystemTimes(out long idle, out long kernel, out long user); // The kernel time includes the idle time.
        GetProcessTimes(_programHandle, out _, out _, out long programKernel, out long programUser);
        GetThreadTimes(_uiHandle, out _, out _, out long uiKernel, out long uiUser);
        var counters = new uint[256];
        NtQuerySystemInformation(2, counters, counters.Length * 4, out _); // SystemPerformanceInformation
        return new Sample { Ticks = Stopwatch.GetTimestamp(), Idle = idle, System = kernel + user,
            Program = programKernel + programUser, Ui = uiKernel + uiUser, FreePages = counters[11],
            Faults = counters[15], DiskPages = counters[20], Gen0 = GC.CollectionCount(0),
            Gen1 = GC.CollectionCount(1), Gen2 = GC.CollectionCount(2) };
    }

    // Lines of the second process: kind, start and end. The Stopwatch time is the same in all processes.
    private void ReadMachine()
    {
        string line;
        while ((line = _machine.StandardOutput.ReadLine()) != null)
        {
            string[] parts = line.Split(' ');
            var gap = new Gap { Kind = parts[0], Start = long.Parse(parts[1]), End = long.Parse(parts[2]) };
            lock (_gate) { _gaps.Add(gap); }
        }
    }

    // The second process. It ends with the program that it belongs to.
    internal static int WatchMachine(string programId)
    {
        using (var self = Process.GetCurrentProcess()) { self.PriorityClass = ProcessPriorityClass.High; }
        Thread.CurrentThread.Priority = ThreadPriority.Highest;
        new Thread(WatchDisk) { IsBackground = true }.Start();
        using (var program = Process.GetProcessById(int.Parse(programId)))
        {
            long last = Stopwatch.GetTimestamp();
            while (!program.WaitForExit(5)) { last = WriteGap("machine", last); }
        }
        return 0;
    }

    private static void WatchDisk()
    {
        string path = Path.Combine(Path.GetTempPath(), "NOMAD-stall-witness-" + Guid.NewGuid().ToString("N"));
        var block = new byte[4096];
        using (var file = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None, block.Length,
            FileOptions.WriteThrough | FileOptions.DeleteOnClose))
        {
            while (true)
            {
                Thread.Sleep(250);
                long start = Stopwatch.GetTimestamp();
                file.Position = 0; file.Write(block, 0, block.Length); file.Flush(true);
                WriteGap("disk", start);
            }
        }
    }

    private static long WriteGap(string kind, long start)
    {
        long now = Stopwatch.GetTimestamp();
        if (ToMs(now - start) > GapMs) { Console.WriteLine(kind + " " + start + " " + now); }
        return now;
    }

    private static double Ms(Sample from, Sample to) => ToMs(to.Ticks - from.Ticks);
    private static double ToMs(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
    private static long Megabytes(uint pages) => pages * 4096L / (1 << 20);

    [DllImport("kernel32.dll")] private static extern int GetCurrentThreadId();
    [DllImport("kernel32.dll")] private static extern IntPtr GetCurrentProcess();
    [DllImport("kernel32.dll")] private static extern IntPtr OpenThread(int access, bool inherit, int id);
    [DllImport("kernel32.dll")] private static extern bool GetSystemTimes(out long idle, out long kernel,
        out long user);
    [DllImport("kernel32.dll")] private static extern bool GetProcessTimes(IntPtr process, out long created,
        out long ended, out long kernel, out long user);
    [DllImport("kernel32.dll")] private static extern bool GetThreadTimes(IntPtr thread, out long created,
        out long ended, out long kernel, out long user);
    [DllImport("ntdll.dll")] private static extern int NtQuerySystemInformation(int kind, uint[] data, int bytes,
        out int needed);
}
