// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner.Comms;
using NOMAD.MissionPlanner;

// Video without a camera or a media process: a drawn landscape that streams, freezes after one frame, or fails.
internal sealed class FakePipeline : IVideoPipeline
{
    internal enum Mode { Streams, Freezes, Fails }
    private readonly Mode _mode;
    private int _frames;
    internal FakePipeline(Mode mode) { _mode = mode; }

    public void Start(string pipeline, CancellationToken cancellation)
    {
        if (_mode == Mode.Fails)
        { throw new InvalidOperationException("Could not open rtsp://camera.invalid/live. The camera did not answer in 5 s."); }
    }

    public Bitmap ReadFrame(CancellationToken cancellation, out long receivedTicks, out DateTime receivedUtc)
    {
        cancellation.WaitHandle.WaitOne(_mode == Mode.Freezes && _frames > 0 ? Timeout.Infinite : 60);
        cancellation.ThrowIfCancellationRequested();
        _frames++;
        var frame = new Bitmap(1280, 720);
        using (var graphics = Graphics.FromImage(frame))
        using (var sky = new System.Drawing.Drawing2D.LinearGradientBrush(new Point(0, 0), new Point(0, 330),
            Color.SteelBlue, Color.LightGray))
        {
            graphics.FillRectangle(sky, 0, 0, 1280, 330);
            graphics.FillRectangle(Brushes.DarkOliveGreen, 0, 320, 1280, 400);
            graphics.FillPolygon(Brushes.DimGray, new[] { new Point(600, 320), new Point(660, 320), new Point(980, 720),
                new Point(420, 720) });
            graphics.FillRectangle(Brushes.Firebrick, 650, 480, 90, 50);
            graphics.FillRectangle(Brushes.Tan, 180, 260, 170, 110);
        }
        receivedTicks = Stopwatch.GetTimestamp(); receivedUtc = DateTime.UtcNow;
        return frame;
    }

    public void Dispose() { }
}

internal sealed class StoppedSimulation : ISimulationConnection
{
    public bool IsConnected => false;
    public bool CanStart(out string reason) { reason = "The render harness never starts a simulator."; return false; }
    public Task ConnectAsync(SimulationEndpoint endpoint, string directory, CancellationToken cancellation) =>
        throw new InvalidOperationException("The render harness never connects.");
    public void CloseTransport() { }
    public void CloseOwned() { }
}

// An open link that has no device: reads give nothing and writes stop here.
internal sealed class MemoryLink : ICommsSerial
{
    public Stream BaseStream => Stream.Null;
    public bool IsOpen => true;
    public int BaudRate { get; set; }
    public int DataBits { get; set; }
    public int BytesToRead => 0;
    public int BytesToWrite => 0;
    public bool DtrEnable { get; set; }
    public bool RtsEnable { get; set; }
    public string PortName { get; set; } = "Render";
    public int ReadBufferSize { get; set; }
    public int ReadTimeout { get; set; }
    public int WriteBufferSize { get; set; }
    public int WriteTimeout { get; set; }
    public void Open() { }
    public void Close() { }
    public void Dispose() { }
    public void DiscardInBuffer() { }
    public void toggleDTR() { }
    public int Read(byte[] buffer, int offset, int count) => 0;
    public int ReadByte() => 0;
    public int ReadChar() => 0;
    public string ReadExisting() => "";
    public string ReadLine() => "";
    public void Write(string value) { }
    public void Write(byte[] buffer, int offset, int count) { }
    public void WriteLine(string value) { }
}
