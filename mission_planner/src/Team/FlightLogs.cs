// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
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
        // The last send that was not canceled. A failure from this time or later is still a problem.
        private DateTimeOffset _lastSend = DateTimeOffset.MaxValue;
        // Problems that the operator knows. Without internet, each try fails with the same cause.
        private HashSet<string> _told = new HashSet<string>();

        internal string Address { get; }
        internal Task Sending { get; private set; } = Task.CompletedTask;
        // The flight that NOMAD records now, or null.
        internal FlightItem Recorded { get { lock (_gate) { return _recorder.Flight; } } }
        // Empty, or why NOMAD cannot record now.
        internal string Problem { get; private set; } = "";
        // Empty, or why the last send stopped before its first flight. A flight has its own message.
        internal string SendProblem { get; private set; } = "";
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
                    ShowProblems();
                }
                bool recording = _recorder.Recording;
                _recorder.Update(sample, config);
                if (recording && !_recorder.Recording) { FlightLog.DeleteDiscarded(); }
                Problem = "";
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                // The next sample tries again.
                string cause = ErrorText.WithoutFolders(error.GetBaseException().Message);
                if (Problem == "")
                {
                    Log.Error("The flight record was not written", error);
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
                    SendProblem = "";
                    FlightRecorder.CloseUnfinished(); // Another window can have stopped.
                    if (FlightLog.IsRecording()) { return; }
                    var flights = FlightLog.List();
                    // The team has these flights.
                    foreach (var sent in flights.Where(flight => flight.State == FlightState.Sent && flight.Unsaved))
                    { SaveSent(sent); }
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
                        // The first problem is usual: Mission Planner still moves its log. The next try tells it.
                        { Report(next, error, now, alert: next.Message != ""); continue; }
                        SaveSent(next);
                    }
                    _lastSend = now;
                }
            }
            // Send after this flight.
            catch (OperationCanceledException) when (token.IsCancellationRequested)
            { lock (_gate) { _nextSend = DateTimeOffset.MinValue; } }
            // This thread owns the state of the flight, so each error must give a reason. The flight stays here.
            catch (Exception error)
            {
                if (item != null) { _lastSend = now; }
                Report(item, error, now, alert: true);
            }
            finally { ShowProblems(); Changed?.Invoke(); }
        }

        private void SaveSent(FlightItem item)
        {
            item.State = FlightState.Sent; item.Message = "";
            FlightLog.SaveOrKeep(item);
            Changed?.Invoke();
        }

        private void Report(FlightItem item, Exception problem, DateTimeOffset now, bool alert)
        {
            Log.Error("Flights were not sent", problem);
            string cause = ErrorText.WithoutFolders(problem.Message);
            if (item == null) { SendProblem = cause; return; }
            item.State = FlightState.Waiting; item.Message = cause; item.LastFailure = now; item.Alert = alert;
            FlightLog.SaveOrKeep(item);
        }

        // One row has all present problems. Only a problem that the operator does not know gives a toast.
        private void ShowProblems() => Guard.Try("Flight notification", () =>
        {
            var unreadable = new List<string>();
            var flights = FlightLog.List(unreadable);
            var rows = unreadable.Select(text => (Text: "NOMAD cannot read and send " + text, Alert: true)).ToList();
            if (SendProblem != "") { rows.Add((SendProblem, true)); }
            rows.AddRange(flights.Where(flight => flight.Unsaved)
                .Select(flight => (Path.GetFileName(flight.Folder) + ": " + flight.Message, true)));
            var waiting = flights.Where(flight => flight.State == FlightState.Waiting && flight.Message != "" &&
                !flight.Unsaved).ToList();
            rows.AddRange(waiting.Where(flight => flight.LastFailure >= _lastSend)
                .Select(flight => (flight.Message, flight.Alert)));
            var alerts = rows.Where(row => row.Alert).Select(row => ErrorText.Key(row.Text)).ToList();
            bool toast = alerts.Any(key => !_told.Contains(key));
            // A problem that ended is new if it comes back. A flight that the last send did not try keeps its cause.
            _told = new HashSet<string>(alerts.Concat(waiting.Select(flight => ErrorText.Key(flight.Message))
                .Where(_told.Contains)));
            if (rows.Count == 0) { NotificationService.Shared?.RemoveFailure("Flights"); return; }
            NotificationService.Shared?.ShowFailure("Flights", "NOMAD flights have a problem",
                string.Join(" ", rows.Select(row => row.Text).Distinct()), toast: toast);
        }, Guard.LogOnly);

        // Returns false when the settings changed or NOMAD closed before NOMAD added the log.
        internal async Task<bool> AddAircraftLogAsync(FlightItem flight, string path)
        {
            try
            {
                using (await FlightLog.OwnAsync(_closing.Token).ConfigureAwait(false))
                {
                    // A send can end between the click and this line, so read the newest state.
                    var item = FlightLog.LoadOrDamaged(flight.Folder);
                    if (item.State == FlightState.Recording)
                    { throw new InvalidOperationException("Wait until the flight ends."); }
                    FlightLog.AddAircraftLog(item, path);
                }
            }
            catch (OperationCanceledException) when (_closing.IsCancellationRequested)
            { Log.Info("NOMAD closed the flight logs before it added an aircraft log."); return false; }
            lock (_gate) { _nextSend = DateTimeOffset.MinValue; }
            Changed?.Invoke();
            return true;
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
                { Log.Error("The last flight record was not closed", error); } // The next start closes it.
                finally { _recorder.Dispose(); }
            }
        }
    }
}
