// SPDX-License-Identifier: Apache-2.0
using System.IO;
using System.Text;
using System.Threading;

internal static partial class VideoLifetimeTests
{
    // Mission Planner's packet reader prints its link statistics each second in small unbuffered writes. In Mission
    // Planner that reader has its own thread; here the test's UI thread reads the packets, so a slow console (0.1 s to
    // 7 s measured with the output in a file) also stopped the video, the telemetry and the aircraft. Writes only
    // append to a queue, and one background thread prints it.
    private sealed class QueuedOutput : TextWriter
    {
        private readonly TextWriter _console;
        private readonly object _order = new object(), _gate = new object();
        private StringBuilder _text = new StringBuilder();

        internal QueuedOutput(TextWriter console)
        {
            _console = console;
            new Thread(() => { while (true) { Thread.Sleep(100); Flush(); } }) { IsBackground = true }.Start();
        }

        public override Encoding Encoding => _console.Encoding;
        public override void Write(char value) { lock (_gate) { _text.Append(value); } }
        public override void Write(string value) { lock (_gate) { _text.Append(value); } }
        public override void Write(char[] buffer, int index, int count)
        { lock (_gate) { _text.Append(buffer, index, count); } }

        public override void Flush()
        {
            lock (_order)
            {
                string text;
                lock (_gate) { text = _text.ToString(); _text.Clear(); }
                if (text.Length > 0) { _console.Write(text); _console.Flush(); }
            }
        }
    }
}
