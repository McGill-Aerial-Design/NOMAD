// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Records the flights of this computer and sends them to the team while the aircraft is disarmed.
    internal sealed class FlightLogs : IDisposable
    {
        internal static readonly TimeSpan RetryPeriod = TimeSpan.FromMinutes(10);
        private readonly object _gate = new object();
        // One user of the flight files at a time: a send, or a log that the operator adds.
        private readonly SemaphoreSlim _files = new SemaphoreSlim(1);
        private readonly CancellationTokenSource _closing = new CancellationTokenSource();
        private readonly FlightRecorder _recorder = new FlightRecorder();
        private readonly Func<bool, TeamRepository> _repository;
        private CancellationTokenSource _sendingStop;
        private DateTimeOffset _nextSend = DateTimeOffset.MinValue;
        private bool _armed, _mayFly, _closed, _recorderFailed;

        internal string Address { get; }
        internal Task Sending { get; private set; } = Task.CompletedTask;
        // Not on the UI thread.
        internal event Action Changed;

        internal FlightLogs(string address)
            : this(address, canSignIn => new TeamRepository(address, canSignIn, onlyNewFiles: true)) { }

        internal FlightLogs(string address, Func<bool, TeamRepository> repository)
        {
            Address = address; _repository = repository;
            FlightRecorder.CloseUnfinished();
        }

        // Call about one time each second. It does not wait for Git.
        internal void Update(FlightSample sample, NOMADConfig config)
        {
            bool changed;
            lock (_gate)
            {
                if (_closed) { return; }
                bool recording = _recorder.Recording;
                Record(sample, config);
                changed = recording != _recorder.Recording;
                _armed = sample.Armed;
                // The aircraft can still fly after a lost connection. Wait until it is seen disarmed.
                if (sample.Connected) { _mayFly = sample.Armed; }
                // Send a new flight now. The retry time is only for a send that failed.
                if (changed && !_recorder.Recording) { _nextSend = DateTimeOffset.MinValue; }
                // The aircraft link can use the same internet connection.
                if (_mayFly) { _sendingStop?.Cancel(); }
                else if (!_recorder.Recording && sample.Now >= _nextSend) { BeginSend(sample.Now, false); }
            }
            if (changed) { Changed?.Invoke(); }
        }

        private void Record(FlightSample sample, NOMADConfig config)
        {
            if (_recorderFailed) { return; }
            try { _recorder.Update(sample, config); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                _recorderFailed = true;
                Log.Error("NOMAD stopped the flight records until the next start: " + error.Message);
            }
        }

        // The operator clicked: Git can open its sign-in window.
        internal Task SendNow()
        {
            lock (_gate)
            {
                if (_closed || _armed || _recorder.Recording)
                { throw new InvalidOperationException("NOMAD sends flights only after the flight ends."); }
                BeginSend(DateTimeOffset.Now, true);
                return Sending;
            }
        }

        private void BeginSend(DateTimeOffset now, bool canSignIn)
        {
            if (!Sending.IsCompleted) { return; }
            _nextSend = now + RetryPeriod;
            _sendingStop?.Dispose();
            _sendingStop = CancellationTokenSource.CreateLinkedTokenSource(_closing.Token);
            var token = _sendingStop.Token;
            Sending = Task.Run(() => SendAsync(canSignIn, token));
        }

        private async Task SendAsync(bool canSignIn, CancellationToken token)
        {
            FlightItem item = null;
            try
            {
                await _files.WaitAsync(token).ConfigureAwait(false);
                try
                {
                    var repository = _repository(canSignIn);
                    foreach (var next in FlightLog.List().Where(flight => flight.State == FlightState.Waiting).Reverse())
                    {
                        item = next;
                        FlightLog.PrepareTelemetry(item, token);
                        await repository.PublishAsync("Flight " + FlightLog.TeamFolder(item.Record).Substring("flights/".Length),
                            root => FlightLog.CopyTo(item, root), token).ConfigureAwait(false);
                        item.State = FlightState.Sent; item.Message = "";
                        FlightLog.Save(item);
                        Changed?.Invoke();
                    }
                }
                finally { _files.Release(); }
            }
            catch (OperationCanceledException) { lock (_gate) { _nextSend = DateTimeOffset.MinValue; } } // Send after this flight.
            catch (Exception error)
            {
                // The flight stays on this computer, and the next try starts with it.
                Log.Warn("Flights were not sent: " + error.Message);
                if (item?.State == FlightState.Waiting) { item.Message = error.Message; FlightLog.Save(item); }
                Changed?.Invoke();
            }
        }

        internal async Task AddAircraftLogAsync(FlightItem flight, string path)
        {
            await _files.WaitAsync(_closing.Token).ConfigureAwait(false);
            try
            {
                // A send can end between the click and this line, so read the newest state.
                var item = FlightLog.List().Single(other => other.Record.Id == flight.Record.Id);
                if (item.State == FlightState.Recording) { throw new InvalidOperationException("Wait until the flight ends."); }
                FlightLog.AddAircraftLog(item, path);
            }
            finally { _files.Release(); }
            lock (_gate) { _nextSend = DateTimeOffset.MinValue; }
            Changed?.Invoke();
        }

        public void Dispose()
        {
            lock (_gate)
            {
                if (_closed) { return; }
                _closed = true;
                _closing.Cancel();
                try { _recorder.Finish("NOMAD closed"); }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                { Log.Error("The last flight record was not closed: " + error.Message); }
            }
        }
    }
}
