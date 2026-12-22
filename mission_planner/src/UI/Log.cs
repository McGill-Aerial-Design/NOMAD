// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Logging Helper
// ============================================================
// Single entry point for all plugin diagnostics. Replaces scattered
// Console.WriteLine("NOMAD: ...") calls so log levels can be gated
// centrally and output redirected without touching call sites.
//
// Output goes to the console AND to a rolling file under
// the host's custom user-data folder, or by default
// %LOCALAPPDATA%\Mission Planner\plugins\NOMAD\nomad.log — Mission
// Planner does not capture plugin console output in its own log, so
// the file is the only way to diagnose issues in a Release build.
//
// A call only queues its line. One background thread writes it: the
// disk or the console can block for seconds, and the callers include
// the UI thread, the fly follow and go-to updates and the setpoint
// sender.
// ============================================================

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Security.AccessControl;
using System.Text;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    internal static class Log
    {
        private static readonly object _fileLock = new object();
        private static string _logPath;
        private static bool _fileFailed;
        private static bool _consoleFailed;
        private const long MaxLogBytes = 5 * 1024 * 1024;
        // Lines that wait while the disk is blocked; more than this drops the oldest.
        private const int MaxWaiting = 2000;
        private static readonly Queue<(DateTime Time, string Message)> _waiting =
            new Queue<(DateTime Time, string Message)>();
        private static Thread _writer;
        private static bool _writing;
        private static int _dropped;

        public static void Info(string message) => Write(message);

        public static void Warn(string message) => Write($"WARNING — {message}");

        public static void Error(string message) => Write($"ERROR — {message}");

        [Conditional("DEBUG")]
        public static void Debug(string message) => Write(message);

        private static void Write(string message)
        {
            lock (_waiting)
            {
                if (_waiting.Count >= MaxWaiting) { _waiting.Dequeue(); _dropped++; }
                _waiting.Enqueue((DateTime.Now, message));
                if (_writer == null)
                {
                    _writer = new Thread(WriteLines) { IsBackground = true, Name = "NOMAD log" };
                    _writer.Start();
                    AppDomain.CurrentDomain.ProcessExit += (sender, args) => Flush(2000);
                    // A crash does not raise ProcessExit, and its last lines are the ones that explain it.
                    AppDomain.CurrentDomain.UnhandledException += (sender, args) => Flush(2000);
                }
                Monitor.PulseAll(_waiting);
            }
        }

        // Waits until the lines of before are written; false when that takes longer than the limit.
        internal static bool Flush(int milliseconds)
        {
            var clock = Stopwatch.StartNew();
            lock (_waiting)
            {
                while (_waiting.Count > 0 || _writing)
                {
                    int left = milliseconds - (int)clock.ElapsedMilliseconds;
                    if (left <= 0 || !Monitor.Wait(_waiting, left)) { return false; }
                }
                return true;
            }
        }

        private static void WriteLines()
        {
            while (true)
            {
                (DateTime Time, string Message) line;
                int dropped;
                lock (_waiting)
                {
                    _writing = false; Monitor.PulseAll(_waiting);
                    while (_waiting.Count == 0) { Monitor.Wait(_waiting); }
                    line = _waiting.Dequeue(); _writing = true;
                    dropped = _dropped; _dropped = 0;
                }
                string text = $"{line.Time:yyyy-MM-dd HH:mm:ss.fff} {line.Message}{Environment.NewLine}";
                // The dropped lines were between this line and the line before it.
                if (dropped > 0) { text = $"WARNING — {dropped} log lines were lost.{Environment.NewLine}{text}"; }
                // A different program can hold the file for a short time.
                while (_fileFailed = !WriteFile(text)) { Thread.Sleep(1000); }
                WriteConsole(line.Message);
            }
        }

        private static void WriteConsole(string message)
        {
            if (_consoleFailed) { return; }
            try { Console.WriteLine($"NOMAD: {message}"); }
            catch (Exception error) when (error is IOException || error is ObjectDisposedException) { _consoleFailed = true; }
        }

        private static bool WriteFile(string text)
        {
            try
            {
                lock (_fileLock)
                {
                    if (_logPath == null)
                    {
                        var dir = Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD");
                        Directory.CreateDirectory(dir);
                        _logPath = Path.Combine(dir, "nomad.log");
                    }
                    // Check every write so a long-running session keeps only two bounded generations.
                    // debt: two Mission Planner windows that reach 5 MB at the same moment lose one old log; revisit when
                    // an operator needs two windows with full logs; then roll over under a named mutex
                    var info = new FileInfo(_logPath);
                    if (info.Exists && info.Length >= MaxLogBytes)
                    {
                        var old = _logPath + ".old";
                        if (File.Exists(old)) File.Delete(old);
                        File.Move(_logPath, old);
                    }
                    // Others may read, move or delete the file while the writer has it open. A second Mission Planner
                    // can write it: with AppendData, Windows puts each write at the end, so no line breaks.
                    byte[] bytes = Encoding.UTF8.GetBytes(text);
                    using (var file = new FileStream(_logPath, FileMode.Append, FileSystemRights.AppendData,
                        FileShare.ReadWrite | FileShare.Delete, bytes.Length, FileOptions.None))
                    { file.Write(bytes, 0, bytes.Length); }
                }
                return true;
            }
            // Never let logging take the plugin down; the writer tries again.
            catch (Exception) { return false; }
        }
    }
}
