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
using System.Windows.Forms;

// Shows what stopped while the video cases ran. It changes no check. Each kind of gap has its own witness:
//   machine  a second process of high priority: only the computer itself can stop it
//   disk(C:) the second process writes 4 kB through to the disk four times each second; one kind for each drive
//   program  a thread of highest priority in this process: a stop of the process or of all its .NET threads
//   UI       the UI thread runs no message; its CPU time, wait reason and stack tell why
// The second process also ends this program when a case does not end. See WatchCases.
// This file uses no type of the plugin, so that the second process stays small.
internal sealed class StallWitness
{
    internal const string MachineArgument = "--stall-witness";
    private const string EndMark = " .";
    // A case that needs more time than this never ends. The longest case needs 208 s on a GitHub machine and the next one
    // 51 s, so a slow computer does not come near.
    private const int CaseLimitS = 600, StacksLimitMs = 60000;
    // The second process writes who used the disk in each second with this many page reads or MB.
    private const int BusyFaults = 200, BusyMegabytes = 5, MostPrograms = 5;
    private const int GapMs = 100, LongUiMs = 300, FirstLookMs = 250, NextLookMs = 500, MostLooks = 6, MostLines = 25,
        LongestStopMs = 200;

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

    // What one program did with the disk: page reads (each can bring many pages), and MB of its file calls.
    private struct DiskUse
    {
        internal string Name;
        internal long Faults, Read, Written;
    }

    private readonly object _gate = new object();
    private readonly SynchronizationContext _context;
    private readonly Thread _uiThread;
    private readonly int _uiId;
    private readonly IntPtr _uiHandle, _programHandle;
    private readonly Process _machine;
    private readonly Thread _programWatch, _uiWatch;
    private readonly List<Gap> _gaps = new List<Gap>();
    private readonly List<(long Start, long End, DiskUse Use)> _uses = new List<(long, long, DiskUse)>();
    private readonly List<(long Start, string Name)> _cases = new List<(long, string)>();
    private readonly Sample _first;
    private Sample _caseStart, _uiLast;
    private List<string> _looks = new List<string>();
    private uint _fewestPages = uint.MaxValue, _fewestCasePages = uint.MaxValue;
    private bool _asked, _aircraft;
    private volatile bool _stopped;
    private readonly ManualResetEventSlim _rescueReady = new ManualResetEventSlim();
    // The second process did not start or has ended: nobody measured the computer and the disk.
    private volatile bool _noMachine;
    private readonly HashSet<string> _unknown = new HashSet<string>(); // Disks that refused the write.

    // Call it on the UI thread.
    internal StallWitness(SynchronizationContext context)
    {
        _context = context; _uiThread = Thread.CurrentThread; _uiId = GetCurrentThreadId();
        _uiHandle = OpenThread(0x0040, false, _uiId); // THREAD_QUERY_INFORMATION
        _programHandle = GetCurrentProcess();
        _first = _caseStart = _uiLast = Take();
        try
        {
            _machine = Process.Start(new ProcessStartInfo(Assembly.GetExecutingAssembly().Location,
                MachineArgument + " " + Process.GetCurrentProcess().Id)
            { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardInput = true });
            new Thread(ReadMachine) { IsBackground = true }.Start();
        }
        catch (System.ComponentModel.Win32Exception) { _noMachine = true; }
        _programWatch = new Thread(WatchProgram) { IsBackground = true, Priority = ThreadPriority.Highest };
        _uiWatch = new Thread(WatchUi) { IsBackground = true, Priority = ThreadPriority.Highest };
        new Thread(RescueUi) { IsBackground = true, Priority = ThreadPriority.Highest }.Start();
        _programWatch.Start(); _uiWatch.Start();
    }

    internal void Stop()
    {
        _stopped = true;
        // A look suspends the UI thread, so none may still run when the program ends.
        _uiWatch.Join(); _programWatch.Join();
        if (_machine == null) { return; }
        try { _machine.Kill(); _machine.WaitForExit(1000); }
        catch (InvalidOperationException) { } // It has ended.
        catch (System.ComponentModel.Win32Exception) { } // It ends now.
    }

    // Call it on the UI thread at the start of each case. role: of a failure, for the line that starts with FAIL.
    internal void Begin(string name, string role)
    {
        Answer();
        try { _machine?.StandardInput.WriteLine(role + "|" + name); }
        catch (IOException) { _noMachine = true; }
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
        _rescueReady.Wait();
#pragma warning disable 618 // .NET Framework has no other way to read the stack of a different thread.
        try { _uiThread.Suspend(); stack = new StackTrace(_uiThread, false); }
#pragma warning restore 618
        catch (ThreadStateException) { }
        finally { ResumeUi(); }
        var names = (stack?.GetFrames() ?? new StackFrame[0]).Select(frame => frame.GetMethod())
            .Where(method => method != null).Select(method => method.DeclaringType?.Name + "." + method.Name);
        return state + " in " + string.Join(" < ", names.Take(24));
    }

    // The stopped UI thread can own a lock that the stack walk needs, also the lock of the heap. This thread then lets it
    // go on. An allocation here waits for the same lock, and so does the first call of a method: the loop makes no object,
    // and each of its calls is done one time before the first look.
    private void RescueUi()
    {
        ResumeUi();
        int stoppedMs = 0;
        bool ready = false;
        while (!_stopped || UiIsSuspended())
        {
            Thread.Sleep(10);
            stoppedMs = UiIsSuspended() ? stoppedMs + 10 : 0;
            if (stoppedMs >= LongestStopMs) { ResumeUi(); stoppedMs = 0; }
            if (!ready) { ready = true; _rescueReady.Set(); }
        }
    }

    private bool UiIsSuspended() => (_uiThread.ThreadState &
        (System.Threading.ThreadState.Suspended | System.Threading.ThreadState.SuspendRequested)) != 0;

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
                text.AppendLine("  disk use in this case: " + Uses(_caseStart.Ticks, _uiLast.Ticks));
                text.Append("  computer in this case: " + Load(_caseStart, _uiLast) + "; lowest free memory " +
                    Megabytes(_fewestCasePages) + " MB; this program: " + program.WorkingSet64 / (1 << 20) + " MB, " +
                    program.Threads.Count + " threads");
            }
        }
        return text.ToString();
    }

    private string Describe(Gap gap)
    {
        string text = gap.Kind + " stopped " + gap.Ms.ToString("F0") + " ms";
        if (gap.Kind != "machine") { text += ", the machine " + Part("machine", gap); }
        // A thread that needs a page from a slow disk stops alone: the disk then shows a gap at the same time.
        if (gap.Kind == "UI") { text += ", the program " + Part("program", gap) +
            string.Concat(Disks.Keys.Select(disk => ", the " + disk + " " + Part(disk, gap))); }
        if (gap.Kind == "UI" || gap.Kind == "program") { text += "; " + Load(gap.Before, gap.After); }
        if (gap.Kind == "UI") { text += "; UI thread ran " + ((gap.After.Ui - gap.Before.Ui) / 10000) + " ms"; }
        if (gap.Kind == "UI" || gap.Kind == "program") { text += "; disk use " + Uses(gap.Start, gap.End); }
        return text + string.Concat(gap.Looks.Select(look => Environment.NewLine + "      UI after " + look));
    }

    // The programs that used the disk most in the seconds that this time touches.
    private string Uses(long start, long end)
    {
        var programs = _uses.Where(item => item.End > start && item.Start < end).GroupBy(item => item.Use.Name)
            .Select(group => new DiskUse { Name = group.Key, Faults = group.Sum(item => item.Use.Faults),
                Read = group.Sum(item => item.Use.Read), Written = group.Sum(item => item.Use.Written) })
            .OrderByDescending(use => use.Faults).ThenByDescending(use => use.Read + use.Written).Take(MostPrograms)
            .Select(use => use.Name + " " + use.Faults + " page reads, " + use.Read + " MB read, " + use.Written +
                " MB written").ToList();
        return _noMachine ? "unknown" : programs.Count == 0 ? "small" : string.Join(" | ", programs);
    }

    // How long the gaps of this kind overlap a gap.
    private string Part(string kind, Gap gap) => (_noMachine && kind != "program") || _unknown.Contains(kind) ? "unknown" :
        ToMs(_gaps.Where(other => other.Kind == kind).Sum(other => Math.Max(0,
            Math.Min(gap.End, other.End) - Math.Max(gap.Start, other.Start)))).ToString("F0") + " ms of it";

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
            return "Stalls: " + (_noMachine ? "no machine witness; " : "") + string.Join("; ",
                new[] { "machine" }.Concat(Disks.Keys).Concat(new[] { "program" })
                .Where(kind => !_noMachine || kind == "program").Select(kind =>
                _unknown.Contains(kind) ? kind + " unknown" :
                    Count(kind + " over " + GapMs + " ms", _gaps.Where(gap => gap.Kind == kind)))) + "; " +
                Count("UI with an aircraft over " + LongUiMs + " ms", ui) + "; " + Load(_first, _uiLast) +
                "; lowest free memory " + Megabytes(_fewestPages) + " MB; disk use " + Uses(0, long.MaxValue) +
                string.Concat(ui.Take(MostLines).Select(gap => Environment.NewLine + "  " + Case(gap) + ": " +
                    Describe(gap)));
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

    // Lines of the second process: kind, start and end; for "use" also the program and its numbers. The Stopwatch time
    // is the same in all processes. A line without its end mark is a line that the end of the process cut.
    private void ReadMachine()
    {
        string line;
        while ((line = _machine.StandardOutput.ReadLine()) != null)
        {
            if (!line.EndsWith(EndMark, StringComparison.Ordinal)) { continue; }
            string[] parts = line.Split(' ');
            if (parts[0] == "use")
            {
                var use = new DiskUse { Name = parts[3], Faults = long.Parse(parts[4]), Read = long.Parse(parts[5]),
                    Written = long.Parse(parts[6]) };
                lock (_gate) { _uses.Add((long.Parse(parts[1]), long.Parse(parts[2]), use)); }
                continue;
            }
            if (parts[0] == "unknown") { lock (_gate) { _unknown.Add(parts[1]); } continue; }
            var gap = new Gap { Kind = parts[0], Start = long.Parse(parts[1]), End = long.Parse(parts[2]) };
            lock (_gate) { _gaps.Add(gap); }
        }
        if (!_stopped) { _noMachine = true; }
    }

    // The second process. It ends with the program that it belongs to.
    internal static int WatchMachine(string programId)
    {
        using (var self = Process.GetCurrentProcess()) { self.PriorityClass = ProcessPriorityClass.High; }
        Thread.CurrentThread.Priority = ThreadPriority.Highest;
        foreach (var disk in Disks)
        {
            new Thread(() =>
            {
                try { WatchDisk(disk.Key, disk.Value); }
                // One drive without a witness must not end the others.
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                { Console.WriteLine("unknown " + disk.Key + EndMark); }
            }) { IsBackground = true }.Start();
        }
        new Thread(WatchPrograms) { IsBackground = true }.Start();
        new Thread(() => WatchCases(int.Parse(programId))) { IsBackground = true }.Start();
        using (var program = Process.GetProcessById(int.Parse(programId)))
        {
            long last = Stopwatch.GetTimestamp();
            while (!program.WaitForExit(5)) { last = WriteGap("machine", last); }
        }
        return 0;
    }

    // Ends the program when one case does not end, with the stacks of its threads. The program itself cannot do that: a
    // stopped collection or loader lock stops all of its threads. It gets a line at the start of each case.
    private static void WatchCases(int programId)
    {
        string current = null;
        var clock = new Stopwatch();
        new Thread(() =>
        {
            string line;
            while ((line = Console.ReadLine()) != null) { lock (clock) { current = line; clock.Restart(); } }
        }) { IsBackground = true }.Start();
        while (true)
        {
            Thread.Sleep(500);
            string[] hung;
            long elapsed;
            lock (clock)
            {
                elapsed = clock.ElapsedMilliseconds;
                if (elapsed < CaseLimitS * 1000L) { continue; }
                hung = current.Split(new[] { '|' }, 2);
            }
            // The same form as each other failure, for the soak report.
            Console.Error.WriteLine("FAIL: " + hung[1] + " (" + hung[0] + ", after " + elapsed + " ms)");
            Console.Error.WriteLine("The case did not end in " + CaseLimitS + " s. The program ends now, so no later case runs. " +
                "The threads of the program:");
            string stacks = null;
            var read = new Thread(() =>
            {
                try { stacks = HangReport.Stacks(programId); }
                catch (Exception error) { stacks = "Windows did not give the stacks: " + error; }
            }) { IsBackground = true };
            read.Start();
            Console.Error.WriteLine(read.Join(StacksLimitMs) ? stacks : "The stacks were not ready in 60 s.");
            using (var program = Process.GetProcessById(programId)) { program.Kill(); program.WaitForExit(); }
            Environment.Exit(1);
        }
    }

    // Which programs use the disk, also those of the computer itself.
    private static void WatchPrograms()
    {
        var last = DiskUses();
        while (true)
        {
            long start = Stopwatch.GetTimestamp();
            Thread.Sleep(1000);
            var now = DiskUses();
            foreach (var item in now)
            {
                last.TryGetValue(item.Key, out var before);
                long faults = item.Value.Faults - before.Faults, read = (item.Value.Read - before.Read) >> 20,
                    written = (item.Value.Written - before.Written) >> 20;
                if (faults < BusyFaults && read < BusyMegabytes && written < BusyMegabytes) { continue; }
                Console.WriteLine("use " + start + " " + Stopwatch.GetTimestamp() + " " +
                    item.Value.Name.Replace(' ', '_') + " " + faults + " " + read + " " + written + EndMark);
            }
            last = now;
        }
    }

    // How often a process waited for a page from the disk, from its start.
    internal static long PageReads(int id) => DiskUses()[id].Faults;

    // SystemProcessInformation, in the layout of 64-bit Windows; Process and its counters do not give the page reads.
    private static Dictionary<long, DiskUse> DiskUses()
    {
        var uses = new Dictionary<long, DiskUse>();
        int bytes = 1 << 22;
        IntPtr data = Marshal.AllocHGlobal(bytes);
        try
        {
            if (NtQuerySystemInformation(5, data, bytes, out _) != 0) { return uses; }
            for (IntPtr entry = data; ; entry += Marshal.ReadInt32(entry))
            {
                IntPtr name = Marshal.ReadIntPtr(entry, 64);
                uses[Marshal.ReadInt64(entry, 80)] = new DiskUse
                {
                    Name = name == IntPtr.Zero ? "Idle" : Marshal.PtrToStringUni(name, Marshal.ReadInt16(entry, 56) / 2),
                    Faults = (uint)Marshal.ReadInt32(entry, 16), Read = Marshal.ReadInt64(entry, 232),
                    Written = Marshal.ReadInt64(entry, 240),
                };
                if (Marshal.ReadInt32(entry) == 0) { return uses; }
            }
        }
        finally { Marshal.FreeHGlobal(data); }
    }

    // The system drive has the pages of Windows and WPF. The temporary files can be on a different drive, as on the
    // GitHub machines. With one drive there is one entry. Both processes read the same folders.
    private static readonly SortedDictionary<string, string> Disks = FindDisks();

    private static SortedDictionary<string, string> FindDisks()
    {
        var disks = new SortedDictionary<string, string>();
        foreach (string folder in new[] { Path.GetTempPath(),
            Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData) })
        {
            // Spaces separate the fields of a line between the processes.
            string drive = Path.GetPathRoot(Path.GetFullPath(folder)).TrimEnd('\\').ToUpperInvariant().Replace(' ', '_');
            disks["disk(" + drive + ")"] = folder;
        }
        return disks;
    }

    private static void WatchDisk(string kind, string folder)
    {
        string path = Path.Combine(folder, "NOMAD-stall-witness-" + Guid.NewGuid().ToString("N"));
        var block = new byte[4096];
        using (var file = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None, block.Length,
            FileOptions.WriteThrough | FileOptions.DeleteOnClose))
        {
            while (true)
            {
                Thread.Sleep(250);
                long start = Stopwatch.GetTimestamp();
                file.Position = 0; file.Write(block, 0, block.Length); file.Flush(true);
                WriteGap(kind, start);
            }
        }
    }

    private static long WriteGap(string kind, long start)
    {
        long now = Stopwatch.GetTimestamp();
        if (ToMs(now - start) > GapMs) { Console.WriteLine(kind + " " + start + " " + now + EndMark); }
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
    [DllImport("ntdll.dll")] private static extern int NtQuerySystemInformation(int kind, IntPtr data, int bytes,
        out int needed);
}
