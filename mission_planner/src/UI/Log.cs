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
        // With _waiting locked: a try runs now, and the refused tries in a row. After ToldTries, about 5 s, the operator
        // must know it.
        private static bool _trying;
        private static int _refused;
        private const int ToldTries = 5;
        private static readonly AutoResetEvent _tryNow = new AutoResetEvent(false);
        private static bool _consoleFailed;
        private const long MaxLogBytes = 5 * 1024 * 1024;
        // Lines that wait while the disk is blocked; more than this drops the oldest.
        private const int MaxWaiting = 2000;
        private static readonly Queue<(DateTime Time, string Message, Exception Error)> _waiting =
            new Queue<(DateTime Time, string Message, Exception Error)>();
        private static Thread _writer;
        private static bool _writing;
        private static int _dropped;

        public static void Info(string message) => Write(message);

        public static void Warn(string message) => Write($"WARNING — {message}");

        public static void Error(string message) => Write($"ERROR — {message}");

        // The writer thread makes the text of the error, because that reads symbols from the disk.
        public static void Error(string message, Exception error) => Write($"ERROR — {message}", error);

        [Conditional("DEBUG")]
        public static void Debug(string message) => Write(message);

        private static void Write(string message, Exception error = null)
        {
            lock (_waiting)
            {
                if (_waiting.Count >= MaxWaiting) { _waiting.Dequeue(); _dropped++; }
                _waiting.Enqueue((DateTime.Now, message, error));
                if (_writer == null)
                {
                    _writer = new Thread(WriteLines) { IsBackground = true, Name = "NOMAD log" };
                    _writer.Start();
                    AppDomain.CurrentDomain.ProcessExit += (sender, args) => FlushAtEnd();
                    // A crash does not raise ProcessExit, and its last lines are the ones that explain it.
                    AppDomain.CurrentDomain.UnhandledException += (sender, args) => FlushAtEnd();
                }
                Monitor.PulseAll(_waiting);
            }
        }

        // A file that refuses its lines gets one more try now. If it refuses again, the exit does not wait longer. A try
        // that runs already does not count: it can be older than the release of the file.
        private static void FlushAtEnd()
        {
            lock (_waiting)
            {
                _tryNow.Set();
                WaitForWriter(2000, _refused == 0 ? int.MaxValue : _trying ? _refused + 1 : _refused);
            }
        }

        // Waits until the lines of before are written; false when that takes longer than the limit.
        internal static bool Flush(int milliseconds) => WaitForWriter(milliseconds, int.MaxValue);

        private static bool WaitForWriter(int milliseconds, int maxRefused)
        {
            var clock = Stopwatch.StartNew();
            lock (_waiting)
            {
                while (_waiting.Count > 0 || _writing)
                {
                    int left = milliseconds - (int)clock.ElapsedMilliseconds;
                    if (_refused > maxRefused || left <= 0 || !Monitor.Wait(_waiting, left)) { return false; }
                }
                return true;
            }
        }

        private static void WriteLines()
        {
            while (true)
            {
                (DateTime Time, string Message, Exception Error) line;
                int dropped;
                lock (_waiting)
                {
                    _writing = false; Monitor.PulseAll(_waiting);
                    while (_waiting.Count == 0) { Monitor.Wait(_waiting); }
                    line = _waiting.Dequeue(); _writing = true;
                    dropped = _dropped; _dropped = 0;
                }
                string message;
                try { message = ErrorText.WithoutUser(line.Error == null ? line.Message : line.Message + ": " + TextOf(line.Error)); }
                // An exception on this thread ends Mission Planner in flight. The text can have the name of the user.
                catch (Exception failure) { message = $"(text of this line failed: {failure.GetType()})"; }
                WriteConsole(message);
                string text = $"{line.Time:yyyy-MM-dd HH:mm:ss.fff} {message}{Environment.NewLine}";
                // The dropped lines were between this line and the line before it.
                if (dropped > 0) { text = $"WARNING — {dropped} log lines were lost.{Environment.NewLine}{text}"; }
                WriteUntilDone(text);
            }
        }

        private static string TextOf(Exception error)
        {
            try { return error.ToString(); }
            catch (Exception failure) { return $"{error.GetType()} (its text failed: {failure.GetType()})"; }
        }

        // A different program can hold the file for a short time, so the line waits. After ToldTries, the operator gets one
        // notification; the next one comes only after the file took a line and failed again.
        private static void WriteUntilDone(string text)
        {
            bool told = false;
            while (TryFile(text) is Exception error)
            {
                // Shared is null before the plugin has its notifications.
                if (!told && _refused >= ToldTries && NotificationService.Shared is NotificationService service)
                {
                    told = true;
                    // An error here only adds a line to the queue.
                    Guard.Try("Log notification", () => service.ShowFailure("Log", "NOMAD cannot write its log",
                        Path.GetFileName(_logPath) + ": " + ErrorText.WithoutFolders(error.Message)), Guard.LogOnly);
                }
                _tryNow.WaitOne(1000);
            }
        }

        private static Exception TryFile(string text)
        {
            lock (_waiting) { _trying = true; }
            var error = WriteFile(text);
            lock (_waiting)
            {
                _trying = false;
                _refused = error == null ? 0 : _refused + 1;
                Monitor.PulseAll(_waiting);
            }
            return error;
        }

        private static void WriteConsole(string message)
        {
            if (_consoleFailed) { return; }
            try { Console.WriteLine($"NOMAD: {message}"); }
            // An exception on this thread ends Mission Planner in flight.
            catch (Exception) { _consoleFailed = true; }
        }

        // Returns null when the file has the text.
        private static Exception WriteFile(string text)
        {
            try
            {
                lock (_fileLock)
                {
                    _logPath = _logPath ?? Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log");
                    // The folder can go away in a session.
                    Directory.CreateDirectory(Path.GetDirectoryName(_logPath));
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
                return null;
            }
            // Never let logging take the plugin down; the writer tries again.
            catch (Exception error) { return error; }
        }
    }
}
