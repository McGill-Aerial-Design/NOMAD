// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Records the flights of this computer and sends them to the team. It sends only while Mission
    // Planner has no connection, because an aircraft link can use the same internet, and Mission
    // Planner lets nobody read its open telemetry log.
    internal sealed class FlightLogs : IDisposable
    {
        internal static readonly TimeSpan RetryPeriod = TimeSpan.FromMinutes(10);
        private static readonly TimeSpan AfterDisconnect = TimeSpan.FromSeconds(5);
        private readonly object _gate = new object();
        private readonly CancellationTokenSource _closing = new CancellationTokenSource();
        private readonly FlightRecorder _recorder = new FlightRecorder();
        private readonly Func<bool, TeamRepository> _repository;
        private CancellationTokenSource _sendingStop;
        private DateTimeOffset _nextSend = DateTimeOffset.MinValue;
        private bool _started, _closed, _linkOpen = true, _armed;

        internal string Address { get; }
        internal Task Sending { get; private set; } = Task.CompletedTask;
        // The flight that NOMAD records now, or null.
        internal FlightItem Recorded { get { lock (_gate) { return _recorder.Flight; } } }
        // Empty, or why NOMAD cannot record now.
        internal string Problem { get; private set; } = "";
        // Not on the UI thread.
        internal event Action Changed;

        internal FlightLogs(string address)
            : this(address, canSignIn => new TeamRepository(address, canSignIn, onlyNewFiles: true)) { }

        internal FlightLogs(string address, Func<bool, TeamRepository> repository)
        {
            Address = address; _repository = repository;
        }

        // Call about one time each second. It does not wait for Git.
        internal void Update(FlightSample sample, NOMADConfig config)
        {
            bool changed;
            lock (_gate)
            {
                if (_closed) { return; }
                var before = (_recorder.Recording, Problem, _linkOpen);
                Record(sample, config);
                if (sample.AnyArmed != null) { _armed = sample.AnyArmed.Value; }
                // After a disconnect in flight, the operator needs the internet to connect again.
                // A new connection stops a send.
                if (_linkOpen && !sample.LinkOpen)
                { _nextSend = sample.Now + (_armed ? RetryPeriod : AfterDisconnect); _armed = false; }
                _linkOpen = sample.LinkOpen;
                changed = before != (_recorder.Recording, Problem, _linkOpen);
                if (_linkOpen || !Sending.IsCompleted && Blocked() != null) { _sendingStop?.Cancel(); }
                // The second check is for a clock that went back.
                else if (sample.Now >= _nextSend || _nextSend - sample.Now > RetryPeriod)
                { BeginSend(sample.Now, false); }
            }
            if (changed) { Changed?.Invoke(); }
        }

        private void Record(FlightSample sample, NOMADConfig config)
        {
            try
            {
                if (!_started)
                {
                    // The flights of earlier runs. Not on the UI thread, because there can be many.
                    FlightRecorder.CloseUnfinished();
                    FlightLog.DeleteDiscarded();
                    _started = true;
                }
                bool recording = _recorder.Recording;
                _recorder.Update(sample, config);
                if (recording && !_recorder.Recording) { FlightLog.DeleteDiscarded(); }
                Problem = "";
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                // The next sample tries again.
                string cause = error.GetBaseException().Message;
                if (Problem == "")
                {
                    NotificationService.Shared?.AddNotification(NotificationSeverity.Warning,
                        NotificationCategory.System, "Flights",
                        "NOMAD cannot write the flight record: " + cause);
                }
                Problem = cause;
            }
        }

        // Why NOMAD must not send now, or null.
        private string Blocked() => _linkOpen ? "NOMAD sends flights after you disconnect in Mission Planner."
            : FlightLog.IsRecording() ? "Another Mission Planner window records a flight. NOMAD sends flights after it."
                : null;

        // Why a flight waits. It reads the disk.
        internal string Hold()
        {
            lock (_gate)
            {
                return Blocked() ?? (_nextSend > DateTimeOffset.Now ? "NOMAD sends it at " +
                    _nextSend.ToString("HH:mm") + ", or click Send now." : "NOMAD sends it soon.");
            }
        }

        // The operator clicked: Git can open its sign-in window. Not on the UI thread, because it reads the disk.
        internal Task SendNow()
        {
            lock (_gate)
            {
                string blocked = _closed ? "The flight log settings changed. Open this window again." : Blocked();
                if (blocked != null) { throw new InvalidOperationException(blocked); }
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
            Sending = Task.Run(() => SendAsync(now, canSignIn, token));
        }

        // clicked: the operator decided to use the internet now.
        private async Task SendAsync(DateTimeOffset now, bool clicked, CancellationToken token)
        {
            FlightItem item = null;
            try
            {
                using (await FlightLog.OwnAsync(token).ConfigureAwait(false))
                {
                    FlightRecorder.CloseUnfinished(); // Another window can have stopped.
                    if (FlightLog.IsRecording()) { return; }
                    var flights = FlightLog.List();
                    // The records are for all windows, also after a restart. The aircraft of such
                    // a flight can still fly.
                    var open = flights.FirstOrDefault(flight => flight.Record.EndReason != FlightRecorder.Disarmed &&
                        (now - flight.Closed).Duration() < RetryPeriod);
                    if (open != null && !clicked)
                    {
                        lock (_gate) { _nextSend = open.Closed + RetryPeriod; }
                        return;
                    }
                    var repository = _repository(clicked);
                    // The oldest flight first. The flight that failed last goes last, so that it
                    // does not block the others.
                    foreach (var next in flights.Where(flight =>
                        flight.State == FlightState.Waiting).Reverse().OrderBy(flight => flight.LastFailure))
                    {
                        item = next;
                        // A problem with the files of one flight must not stop the other flights.
                        bool files = true;
                        try
                        {
                            FlightLog.PrepareTelemetry(next, token);
                            files = false;
                            await repository.PublishAsync("Flight " +
                                FlightLog.TeamFolder(next.Record).Substring("flights/".Length), root =>
                            {
                                files = true;
                                var paths = FlightLog.CopyTo(next, root);
                                files = false;
                                return paths;
                            }, token).ConfigureAwait(false);
                        }
                        catch (Exception error) when (files &&
                            (error is IOException || error is UnauthorizedAccessException))
                        { Report(next, error); continue; }
                        item.State = FlightState.Sent; item.Message = "";
                        FlightLog.Save(item);
                        Changed?.Invoke();
                    }
                }
            }
            // Send after this flight.
            catch (OperationCanceledException) { lock (_gate) { _nextSend = DateTimeOffset.MinValue; } }
            catch (Exception error)
            {
                Report(item, error); // The flight stays on this computer.
            }
        }

        private void Report(FlightItem item, Exception problem)
        {
            Log.Warn("Flights were not sent: " + problem.Message);
            if (item != null)
            {
                item.State = FlightState.Waiting; item.Message = problem.Message; item.LastFailure = DateTimeOffset.Now;
                try { FlightLog.Save(item); }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                { Log.Error("The state of a flight was not saved: " + error.Message); }
            }
            Changed?.Invoke();
        }

        internal async Task AddAircraftLogAsync(FlightItem flight, string path)
        {
            using (await FlightLog.OwnAsync(_closing.Token).ConfigureAwait(false))
            {
                // A send can end between the click and this line, so read the newest state.
                var item = FlightLog.List().Single(other => other.Record.Id == flight.Record.Id);
                if (item.State == FlightState.Recording)
                { throw new InvalidOperationException("Wait until the flight ends."); }
                FlightLog.AddAircraftLog(item, path);
            }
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
                finally { _recorder.Dispose(); }
            }
        }
    }
}
