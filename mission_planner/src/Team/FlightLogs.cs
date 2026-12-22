// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Records the flights of this computer and sends them to the team. It sends only while Mission Planner has no connection,
    // because an aircraft link can use the same internet, and Mission Planner lets nobody read its open telemetry log.
    internal sealed class FlightLogs : IDisposable
    {
        internal static readonly TimeSpan RetryPeriod = TimeSpan.FromMinutes(10);
        private static readonly TimeSpan AfterDisconnect = TimeSpan.FromSeconds(5);
        private readonly object _gate = new object();
        // One user of the flight files at a time: a send, or a log that the operator adds.
        private readonly SemaphoreSlim _files = new SemaphoreSlim(1);
        private readonly CancellationTokenSource _closing = new CancellationTokenSource();
        private readonly FlightRecorder _recorder = new FlightRecorder();
        private readonly Func<bool, TeamRepository> _repository;
        private CancellationTokenSource _sendingStop;
        private DateTimeOffset _nextSend = DateTimeOffset.MinValue;
        private bool _closed, _linkOpen = true, _otherArmed;
        private int _disarmedVehicle;

        internal string Address { get; }
        internal Task Sending { get; private set; } = Task.CompletedTask;
        // The aircraft to read for the next sample. 0 is the selected aircraft.
        internal int Vehicle { get { lock (_gate) { return _recorder.Vehicle; } } }
        // Empty, or why NOMAD cannot record now.
        internal string Problem { get; private set; } = "";
        // Not on the UI thread.
        internal event Action Changed;

        internal FlightLogs(string address)
            : this(address, canSignIn => new TeamRepository(address, canSignIn, onlyNewFiles: true)) { }

        internal FlightLogs(string address, Func<bool, TeamRepository> repository)
        {
            Address = address; _repository = repository;
            FlightRecorder.CloseUnfinished();
            FlightLog.DeleteDiscarded();
        }

        // Call about one time each second. It does not wait for Git.
        internal void Update(FlightSample sample, NOMADConfig config)
        {
            bool changed;
            lock (_gate)
            {
                if (_closed) { return; }
                bool recording = _recorder.Recording;
                string problem = Problem;
                Record(sample, config);
                changed = recording != _recorder.Recording || problem != Problem;
                if (sample.AnyArmed != null) { _otherArmed = sample.AnyArmed.Value; }
                if (_linkOpen && !sample.LinkOpen) { _nextSend = sample.Now + AfterDisconnect; }
                _linkOpen = sample.LinkOpen;
                if (_linkOpen || !Sending.IsCompleted && FlightLog.IsRecording()) { _sendingStop?.Cancel(); }
                // The second check is for a clock that went back.
                else if (!_otherArmed && (sample.Now >= _nextSend || _nextSend - sample.Now > RetryPeriod)) { BeginSend(sample.Now, false, false); }
            }
            if (changed) { Changed?.Invoke(); }
        }

        private void Record(FlightSample sample, NOMADConfig config)
        {
            try
            {
                bool recording = _recorder.Recording;
                _recorder.Update(sample, config);
                if (recording && !_recorder.Recording) { FlightLog.DeleteDiscarded(); }
                if (sample.Armed != false) { _disarmedVehicle = 0; }
                else if (_disarmedVehicle != sample.Vehicle) { MarkLanded(item => item.Vehicle == sample.Vehicle); _disarmedVehicle = sample.Vehicle; }
                Problem = "";
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                // The next sample tries again.
                if (Problem != error.Message) { Log.Error("NOMAD cannot write the flight record: " + error.Message); }
                Problem = error.Message;
            }
        }

        private static void MarkLanded(Func<FlightItem, bool> which)
        {
            foreach (var item in FlightLog.List().Where(item => !item.Landed && item.State != FlightState.Recording && which(item)))
            { item.Landed = true; FlightLog.Save(item); }
        }

        // NOMAD did not see the end of a flight, so only the operator knows if the aircraft is on the ground.
        internal bool NeedsLandingConfirmation
        { get { lock (_gate) { return _otherArmed || FlightLog.List(all: true).Any(item => !item.Landed && item.State != FlightState.Recording); } } }

        // The operator clicked: Git can open its sign-in window.
        internal Task SendNow(bool onGround)
        {
            lock (_gate)
            {
                if (_closed || _linkOpen)
                { throw new InvalidOperationException("Disconnect the aircraft in Mission Planner first. NOMAD sends flights only while it is not connected."); }
                if (FlightLog.IsRecording())
                { throw new InvalidOperationException("Another Mission Planner window records a flight. NOMAD sends flights after it."); }
                if (!onGround && NeedsLandingConfirmation)
                { throw new InvalidOperationException("NOMAD did not see the aircraft land."); }
                if (onGround) { _otherArmed = false; }
                BeginSend(DateTimeOffset.Now, true, onGround);
                return Sending;
            }
        }

        private void BeginSend(DateTimeOffset now, bool canSignIn, bool onGround)
        {
            if (!Sending.IsCompleted) { return; }
            _nextSend = now + RetryPeriod;
            _sendingStop?.Dispose();
            _sendingStop = CancellationTokenSource.CreateLinkedTokenSource(_closing.Token);
            var token = _sendingStop.Token;
            Sending = Task.Run(() => SendAsync(canSignIn, onGround, token));
        }

        private async Task SendAsync(bool canSignIn, bool onGround, CancellationToken token)
        {
            FlightItem item = null;
            try
            {
                await _files.WaitAsync(token).ConfigureAwait(false);
                try
                {
                    if (onGround) { MarkLanded(item => true); }
                    var flights = FlightLog.List(all: true);
                    // One aircraft that can still fly stops all flights. A restart or another window does not change that.
                    if (FlightLog.IsRecording() || flights.Any(flight => !flight.Landed)) { return; }
                    var repository = _repository(canSignIn);
                    foreach (var next in flights.Where(flight => flight.State == FlightState.Waiting).Reverse())
                    {
                        item = next;
                        // A problem with the files of one flight must not stop the other flights.
                        bool files = true;
                        try
                        {
                            FlightLog.PrepareTelemetry(next, token);
                            files = false;
                            await repository.PublishAsync("Flight " + FlightLog.TeamFolder(next.Record).Substring("flights/".Length), root =>
                            {
                                files = true;
                                var paths = FlightLog.CopyTo(next, root);
                                files = false;
                                return paths;
                            }, token).ConfigureAwait(false);
                        }
                        catch (Exception error) when (files && (error is IOException || error is UnauthorizedAccessException))
                        { Report(next, error); continue; }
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
                Report(item, error);
            }
        }

        private void Report(FlightItem item, Exception problem)
        {
            Log.Warn("Flights were not sent: " + problem.Message);
            if (item != null)
            {
                item.State = FlightState.Waiting; item.Message = problem.Message;
                try { FlightLog.Save(item); }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                { Log.Error("The state of a flight was not saved: " + error.Message); }
            }
            Changed?.Invoke();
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
