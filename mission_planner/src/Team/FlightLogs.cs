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
        // By folder, why the last send did not send a flight. Tell: the operator must get a notification.
        private volatile Dictionary<string, (string Text, bool Tell)> _causes = new Dictionary<string, (string, bool)>();
        // Problems that the operator knows, as ErrorText.Key. Without internet, each try fails with the same cause.
        private readonly HashSet<string> _told = new HashSet<string>();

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
            var causes = new Dictionary<string, (string, bool)>();
            try
            {
                using (await FlightLog.OwnAsync(token).ConfigureAwait(false))
                {
                    if (SendProblem != "") { SendProblem = ""; Changed?.Invoke(); }
                    FlightRecorder.CloseUnfinished(); // Another window can have stopped.
                    if (FlightLog.IsRecording()) { return; }
                    var flights = FlightLog.List();
                    foreach (var sent in flights.Where(FlightLog.IsSent).ToList()) { SaveSent(sent); }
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
                    foreach (var next in flights.Where(flight => flight.State == FlightState.Waiting &&
                        !FlightLog.IsSent(flight)).Reverse().OrderBy(flight => flight.LastFailure))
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
                        {
                            // The next try is the usual end of a first problem: Mission Planner still moves its log.
                            causes[next.Folder] = Report(next, error, tell: next.Message != "");
                            continue;
                        }
                        SaveSent(next);
                    }
                    _causes = causes;
                }
            }
            // Send after this flight.
            catch (OperationCanceledException) when (token.IsCancellationRequested)
            { lock (_gate) { _nextSend = DateTimeOffset.MinValue; } }
            // This thread owns the state of the flight, so each error must give a reason. The flight stays here.
            catch (Exception error) when (item == null)
            {
                Log.Error("Flights were not sent", error);
                SendProblem = ErrorText.WithoutFolders(error.Message);
                Changed?.Invoke();
            }
            catch (Exception error) { causes[item.Folder] = Report(item, error, tell: true); _causes = causes; }
            finally { ShowProblems(); }
        }

        // The team has this flight. If its file cannot be written, the next send tries only this again, without Git.
        private void SaveSent(FlightItem item)
        {
            item.State = FlightState.Sent; item.Message = "";
            try { FlightLog.Save(item); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                Log.Error("The state of a sent flight was not saved", error);
                item.State = FlightState.Waiting;
                FlightLog.SetProblem(item, FlightState.Sent,
                    "Sent, but its state was not saved. " + ErrorText.WithoutFolders(error.Message));
            }
            Changed?.Invoke();
        }

        private (string Text, bool Tell) Report(FlightItem item, Exception problem, bool tell)
        {
            Log.Error("Flights were not sent", problem);
            string cause = ErrorText.WithoutFolders(problem.Message);
            item.State = FlightState.Waiting; item.Message = cause; item.LastFailure = DateTimeOffset.Now;
            try { FlightLog.Save(item); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                Log.Error("The state of a flight was not saved", error);
                // The next send does not know this failure, so it cannot tell it as a second one.
                tell = true;
                cause += " NOMAD also cannot save the state of this flight.";
            }
            Changed?.Invoke();
            return (cause, tell);
        }

        // Makes the two rows equal to the problems of this moment. Only a problem that the operator does not know gives a
        // toast. An error here must not stop the send or the recorder.
        private void ShowProblems() => Guard.Try("Flight notification", () =>
        {
            var unreadable = new List<string>();
            var flights = FlightLog.List(unreadable);
            var waiting = flights.Where(flight => flight.State == FlightState.Waiting && !FlightLog.IsSent(flight))
                .ToList();
            var last = _causes;
            var causes = SendProblem != "" ? new List<(string Text, bool Tell)> { (SendProblem, true) }
                : waiting.Where(flight => last.ContainsKey(flight.Folder)).Select(flight => last[flight.Folder]).ToList();
            var texts = causes.Select(cause => cause.Text).Distinct().ToList();
            // The send does not stop at a record that it cannot read.
            var records = unreadable.Select(text => "NOMAD cannot read " + text + " The team possibly does not have it.")
                .Concat(flights.Where(flight => FlightLog.Problem(flight) != null)
                    .Select(flight => Path.GetFileName(flight.Folder) + ": " + FlightLog.Problem(flight))).ToList();
            bool newCause, newRecord;
            lock (_told)
            {
                newCause = causes.Count(cause => cause.Tell && _told.Add(ErrorText.Key(cause.Text))) > 0;
                newRecord = records.Count(text => _told.Add(ErrorText.Key(text))) > 0;
                // A problem that ended is new if it comes back. A flight that the last send did not try keeps its cause.
                _told.IntersectWith(texts.Concat(records).Concat(waiting.Select(flight => flight.Message))
                    .Select(ErrorText.Key));
            }
            var service = NotificationService.Shared;
            service?.SetFailure("Flights", "Flights wait on this computer", string.Join(" ", texts), newCause);
            service?.SetFailure("Flight records", "A flight record has a problem", string.Join(" ", records), newRecord);
        }, Guard.LogOnly);

        internal async Task AddAircraftLogAsync(FlightItem flight, string path)
        {
            using (await FlightLog.OwnAsync(_closing.Token).ConfigureAwait(false))
            {
                // A send can end between the click and this line, so read the newest state.
                var item = FlightLog.LoadOrDamaged(flight.Folder);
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
                // The record stays on the disk as "Recording", and the next start closes it.
                { Log.Error("The last flight record was not closed", error); }
                finally { _recorder.Dispose(); }
            }
        }
    }
}
