// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;
using Newtonsoft.Json.Linq;

// Posts one message at a time to the UI thread, as Windows posts input. A gap is the time between two answers: about
// 16 ms (one Windows timer period) when the thread is free. A response is the time from one post to its answer.
internal sealed class Heartbeat : Control
{
    private const int BeatMessage = 0x8000 + 0x4E, StallMs = 50, BeatsPerSecond = 110;
    private struct Beat { internal long At; internal float Gap, Response; internal int Phase; }
    // Filled in place, so a long soak does not see the detector as heap growth.
    private readonly Beat[] _beats;
    private readonly Dictionary<int, StackTrace> _stacks = new Dictionary<int, StackTrace>();
    private readonly List<string> _phases = new List<string>();
    private readonly Thread _ui = Thread.CurrentThread, _poster;
    private readonly IntPtr _window;
    private volatile bool _stopping;
    private volatile StackTrace _stack;
    private int _count;
    private long _posted, _answered, _started;
    internal Action OnBeat;
    internal IEnumerable<string> Phases => _phases;

    [DllImport("user32.dll", SetLastError = true)]
    private static extern bool PostMessage(IntPtr window, int message, IntPtr first, IntPtr second);

    internal Heartbeat(int seconds)
    {
        _beats = new Beat[seconds * BeatsPerSecond];
        _window = Handle;
        _poster = new Thread(Post) { IsBackground = true, Name = "Heartbeat", Priority = ThreadPriority.Highest };
        _poster.Start();
    }

    // Call on the UI thread at the start of the work that the phase names.
    internal void Phase(string name)
    {
        if (_phases.Count == 0) { _started = Stopwatch.GetTimestamp(); }
        _phases.Add(name);
    }

    private void Post()
    {
        bool sampled = false;
        long last = 0;
        while (!_stopping)
        {
            long now = Stopwatch.GetTimestamp();
            if (Interlocked.Read(ref _posted) == 0)
            {
                if (now - last >= Stopwatch.Frequency / 100)
                {
                    sampled = false; last = now;
                    Interlocked.Exchange(ref _posted, now);
                    PostMessage(_window, BeatMessage, IntPtr.Zero, IntPtr.Zero);
                }
            }
            else if (!sampled && PluginPerformance.Ms(now - Interlocked.Read(ref _answered)) > StallMs)
            { sampled = true; SampleUiStack(); }
            Thread.Sleep(1);
        }
    }

    // What the UI thread does in a stall, once per stall. The timer resumes the thread if the stack walk needs a lock
    // that the suspended thread holds.
    private void SampleUiStack()
    {
#pragma warning disable 618 // Suspend is the only way to read another thread's stack on .NET Framework.
        void Resume() { try { _ui.Resume(); } catch (ThreadStateException) { } }
        using (new System.Threading.Timer(_ => Resume(), null, 500, Timeout.Infinite))
        {
            try { _ui.Suspend(); _stack = new StackTrace(_ui, false); }
            catch (ThreadStateException) { }
            finally { Resume(); }
        }
#pragma warning restore 618
    }

    protected override void WndProc(ref Message message)
    {
        if (message.Msg != BeatMessage) { base.WndProc(ref message); return; }
        long now = Stopwatch.GetTimestamp(), posted = Interlocked.Read(ref _posted);
        if (_answered != 0 && _phases.Count > 0 && !_stopping)
        {
            PluginPerformance.Check(_count < _beats.Length, "The heartbeat buffer is full");
            var beat = new Beat { At = now, Gap = (float)PluginPerformance.Ms(now - _answered),
                Response = (float)PluginPerformance.Ms(now - posted), Phase = _phases.Count - 1 };
            if (beat.Gap > StallMs && _stack != null) { _stacks[_count] = _stack; }
            _beats[_count++] = beat;
        }
        _stack = null;
        Interlocked.Exchange(ref _answered, now);
        Interlocked.Exchange(ref _posted, 0);
        OnBeat?.Invoke();
    }

    internal void Stop() { _stopping = true; _poster.Join(); }

    protected override void Dispose(bool disposing) { if (disposing) { Stop(); } base.Dispose(disposing); }

    internal JObject Report(string phase) => Report(name => name == phase);

    internal JObject Report(Func<string, bool> included)
    {
        var chosen = Enumerable.Range(0, _count).Where(index => included(_phases[_beats[index].Phase])).ToList();
        var stalls = chosen.Where(index => _beats[index].Gap > StallMs).OrderByDescending(index => _beats[index].Gap).ToList();
        return new JObject
        {
            ["gap_ms"] = PluginPerformance.Stats(chosen.Select(index => (double)_beats[index].Gap)),
            ["response_ms"] = PluginPerformance.Stats(chosen.Select(index => (double)_beats[index].Response)),
            ["over_50_ms"] = stalls.Count,
            ["worst"] = new JArray(stalls.Take(8).Select(index => new JObject
            {
                ["gap_ms"] = Math.Round(_beats[index].Gap, 1), ["during"] = _phases[_beats[index].Phase],
                ["at_s"] = Math.Round(PluginPerformance.Ms(_beats[index].At - _started) / 1000, 1),
                ["stack"] = _stacks.TryGetValue(index, out var stack) ? Describe(stack) : "not sampled (stall too short)",
            })),
        };
    }

    // The innermost call and the innermost NOMAD calls, or the innermost calls when no NOMAD method is on the stack.
    private static string Describe(StackTrace stack)
    {
        var calls = (stack.GetFrames() ?? new StackFrame[0]).Select(frame => frame.GetMethod())
            .Where(method => method?.DeclaringType != null)
            .Select(method => method.DeclaringType.FullName + "." + method.Name).ToList();
        if (calls.Count == 0) { return "no managed frame"; }
        var own = calls.Where(call => call.StartsWith("NOMAD.") || call.StartsWith("PluginPerformance")).Take(4).ToList();
        return own.Count > 0 ? calls[0] + " <- " + string.Join(" <- ", own) : string.Join(" <- ", calls.Take(6));
    }
}
