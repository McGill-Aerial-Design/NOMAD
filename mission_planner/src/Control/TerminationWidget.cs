// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Diagnostics;
using System.Drawing;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // A Dashboard card, shown only for an aircraft that has the termination firmware.
    // Its owner disposes it: WinForms does not dispose WPF children.
    internal sealed class TerminationWidget : System.Windows.Controls.Border, IDisposable
    {
        private readonly TerminationController _controller;
        private readonly CancellationToken _shutdown;
        private readonly TerminationGesture _gesture = new TerminationGesture();
        private readonly Stopwatch _clock = Stopwatch.StartNew();
        private readonly System.Windows.Forms.Timer _timer = new System.Windows.Forms.Timer { Interval = 50 };
        private readonly System.Windows.Controls.TextBlock _status;
        private readonly System.Windows.Controls.Button _check;
        internal bool IsDisposed { get; private set; }
        private readonly Func<bool> _canInteract;
        private readonly Func<IWin32Window, string, DialogResult> _confirm;
        internal Task PendingReview { get; private set; } = Task.CompletedTask;
        // Busy: a review or a request runs. A check does not hold the gesture back.
        private bool _busy, _checkRuns, _waitingForRelease, _reviewCancelled, _confirming, _requested;
        private long _generation;
        private uint _mode;
        private string _target, _error;

        [DllImport("user32.dll")]
        private static extern short GetAsyncKeyState(int key);
        [DllImport("user32.dll")]
        private static extern IntPtr GetForegroundWindow();

        internal TerminationWidget(TerminationController controller, CancellationToken shutdown,
            Func<bool> canInteract = null, Func<IWin32Window, string, DialogResult> confirm = null)
        {
            _canInteract = canInteract ?? CanInteract;
            _confirm = confirm ?? Confirm;
            _controller = controller;
            _shutdown = shutdown;
            var content = new System.Windows.Controls.DockPanel();
            var header = new System.Windows.Controls.DockPanel { Margin = new System.Windows.Thickness(0, 0, 0, 4) };
            System.Windows.Controls.DockPanel.SetDock(header, System.Windows.Controls.Dock.Top);
            _check = WpfUi.Action("Check", async () => await CheckSupportAsync());
            _check.Margin = new System.Windows.Thickness(0);
            System.Windows.Controls.DockPanel.SetDock(_check, System.Windows.Controls.Dock.Right);
            header.Children.Add(_check);
            var title = WpfUi.CardTitle("Terminate");
            title.Foreground = WpfTheme.Error;
            header.Children.Add(title);
            content.Children.Add(header);
            _status = WpfUi.Text("");
            _status.Margin = new System.Windows.Thickness(0);
            _status.Foreground = WpfTheme.SecondaryText;
            content.Children.Add(_status);
            SetResourceReference(StyleProperty, "NomadCard");
            Child = content;
            _timer.Tick += Sample;
            // Sampling starts when a host window shows the card.
            System.Windows.PresentationSource.AddSourceChangedHandler(this, (sender, args) =>
            { if (args.NewSource != null && !IsDisposed) { _timer.Start(); } });
            RefreshStatus();
        }

        internal bool IsForeground()
        {
            var form = WpfUi.OwnerForm(this);
            return !_shutdown.IsCancellationRequested && !IsDisposed && WpfUi.OnScreen(this) && form?.Visible == true &&
                form.ContainsFocus && GetForegroundWindow() == form.Handle;
        }

        // True when the screen point (device pixels) is on this card. False without a host window.
        internal bool Contains(Point screen) => System.Windows.PresentationSource.FromVisual(this) != null &&
            new System.Windows.Rect(RenderSize).Contains(PointFromScreen(new System.Windows.Point(screen.X, screen.Y)));

        private bool CanInteract() => IsForeground() && Contains(System.Windows.Forms.Cursor.Position);

        private void Sample(object sender, EventArgs args)
        {
            if (_confirming) { RefreshStatus(); return; }
            bool eligible = _canInteract();
            bool left = eligible && (GetAsyncKeyState(0xA0) & 0x8000) != 0;
            bool right = eligible && (GetAsyncKeyState(0xA1) & 0x8000) != 0;
            SampleState(eligible, left, right, _clock.ElapsedMilliseconds);
        }

        internal void SampleState(bool eligible, bool left, bool right, long milliseconds)
        {
            if (_confirming) { return; }
            // A shorter text here or in a card beside this one must not move the edge past the cursor: that cancels the gesture.
            MinHeight = eligible ? ActualHeight : 0;
            if (!eligible)
            {
                _gesture.Reset();
                _reviewCancelled = true;
                if (_waitingForRelease) { _waitingForRelease = _busy = false; _controller?.EndReview(); }
                RefreshStatus();
                return;
            }
            if (_waitingForRelease && !left && !right)
            {
                _waitingForRelease = false;
                PendingReview = ConfirmAndRequestAsync();
            }
            else if (!_busy && _gesture.Update(_controller?.CanRequest == true,
                left, right, milliseconds))
            { PrepareReview(); }
            RefreshStatus();
        }

        private async Task CheckSupportAsync()
        {
            if (_busy || _checkRuns || _controller == null || _shutdown.IsCancellationRequested) { return; }
            _checkRuns = true;
            _gesture.Reset();
            RefreshStatus();
            _error = null;
            try { await _controller.CheckAsync(); }
            catch (Exception) { _error = "Support could not be verified."; }
            finally { _checkRuns = false; RefreshStatus(); }
        }

        private void PrepareReview()
        {
            if (_busy || _controller == null || !_canInteract()) { return; }
            _busy = true;
            _reviewCancelled = false;
            _error = null;
            try
            {
                if (_reviewCancelled || !_canInteract() ||
                    !_controller.TryCaptureRequest(out _generation, out _mode)) { return; }
                _target = _controller.TargetDescription;
                _waitingForRelease = true;
            }
            catch (Exception) { _error = "Support could not be verified. No termination sent."; }
            finally
            {
                if (!_waitingForRelease) { _busy = false; }
                RefreshStatus();
            }
        }

        private async Task ConfirmAndRequestAsync()
        {
            _confirming = true;
            _requested = false;
            _gesture.Reset();
            try
            {
                if (_reviewCancelled || !_canInteract() || !_controller.CanRequest) { return; }
                var result = _confirm(WpfUi.OwnerForm(this), _target);
                if (result != DialogResult.OK) { return; }
                if (IsDisposed || _shutdown.IsCancellationRequested)
                { ShowResult("No TERMINATE sent: the page closed before OK." + TerminationController.Advice); return; }
                _requested = true;
                var request = _controller.RequestAsync(_generation, _mode);
                RefreshStatus();
                ShowResult(await request);
            }
            catch (Exception)
            {
                ShowResult(_requested ? "Termination outcome is uncertain. Inspect aircraft; do not replay." :
                    "No TERMINATE sent: the review failed." + TerminationController.Advice);
            }
            finally
            {
                // A request ends its own review. Later, a review of a different page can be open.
                if (!_requested) { _controller.EndReview(); }
                _confirming = _busy = false;
                RefreshStatus();
            }
        }

        // The page can close while the request runs. The operator must still get the result.
        private void ShowResult(string text)
        {
            bool observed = text == TerminationController.ObservedText;
            var owner = IsDisposed || _shutdown.IsCancellationRequested ? null : WpfUi.OwnerForm(this);
            if (owner != null)
            {
                MessageBox.Show(owner, text, "Termination", MessageBoxButtons.OK,
                    observed ? MessageBoxIcon.Information : MessageBoxIcon.Warning);
                return;
            }
            // The time makes each title different: the service drops a second notification with the same title for 30 s.
            // An Info notification opens no window, so an observed termination is a warning.
            NotificationService.Shared?.AddNotification(observed ? NotificationSeverity.Warning : NotificationSeverity.Critical,
                NotificationCategory.System, "Termination " + DateTime.Now.ToString("HH:mm:ss.f"), text);
        }

        private static DialogResult Confirm(IWin32Window owner, string target) => MessageBox.Show(owner, ReviewText(target),
            "TERMINATE aircraft", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2);

        private static string ReviewText(string target) =>
            $"Activate TERMINATE on {target}?\n" +
            "Fixed wing: motor off and full termination surfaces. VTOL: rapid descent through touchdown.\n" +
            "The aircraft chooses its response. This latches until controller reboot.\n" +
            "This is not a LAND command.\n" +
            $"NOMAD repeats the command for up to {TerminationController.RepeatSeconds} s, until the aircraft shows TERMINATE. " +
            "A change of mode after OK ends this.";

        internal void RefreshStatus()
        {
            if (IsDisposed) { return; }
            bool unknown = _controller?.Unknown == true;
            Visibility = unknown || _controller?.Installed == true ? System.Windows.Visibility.Visible
                : System.Windows.Visibility.Collapsed;
            _check.IsEnabled = !_busy && !_checkRuns && _controller?.Heard == true && !_shutdown.IsCancellationRequested;
            string detail = _error ?? _controller?.Status ?? "Termination unavailable.";
            string vertical = _controller?.VerticalProblem, unread = _controller?.Unread;
            int count = _controller?.UnreadNames.Length ?? 0;
            // The aircraft can terminate, but the operator must know this.
            long? age = _controller?.OldHeartbeatAge;
            // The card has no space for two complete warnings. The tooltip has them.
            string warning = vertical == null ? unread : count == 0 && age == null ? "Refused in vertical flight · " + vertical :
                "Refused in vertical flight by " + vertical.Split(' ')[0] + (count == 0 ? "" : " · " + count + " not read");
            bool checking = _checkRuns || (unknown && _controller.Checking), attention = warning != null || age.HasValue;
            string summary;
            if (_waitingForRelease) { summary = "Release both Shift keys to review."; }
            else if (_controller?.Requesting == true) { summary = _controller.Status; }
            else if (_controller?.Observed == true) { summary = "Observed · reboot required"; }
            // The window with the review or with the result is open. Its text does not change, so the present age is here.
            else if (_busy) { summary = _requested ? "Request ended · read the result" : "Review open" + (age.HasValue ? " · heartbeat " + age + " s old" : ""); }
            else if (_controller?.CanRequest == true)
            {
                string old = age.HasValue ? "Heartbeat " + age + " s old" : null;
                summary = (old != null && warning != null ? old + " · " : "") + (vertical != null ? warning + ". Both Shifts to review" :
                    (warning ?? old ?? "Hover") + " · press/release both Shifts to review");
            }
            else if (checking && _controller.Heard) { summary = "Checking support…"; }
            // Only the header shows the arm state. A second aircraft with the same id can be armed.
            else if (_controller?.Supported == true) { summary = warning == null ? "Supported · only while armed" : "Only while armed · " + warning; }
            else
            {
                attention = true;
                summary = _controller?.Connected != true ? "Not connected" : !_controller.Heard ? "Unavailable · no heartbeat" :
                    unknown ? "Not ready · NOMAD tries again" : "Unavailable · " + (_controller.Problem ?? "check support");
            }
            if (vertical != null) { detail = "The aircraft refuses TERMINATE in vertical flight: " + vertical + ". " + detail; }
            _status.Text = summary;
            _status.Foreground = attention ? WpfTheme.Warning : WpfTheme.SecondaryText;
            ToolTip = detail;
            _status.ToolTip = detail;
            _check.ToolTip = detail;
        }

        public void Dispose()
        {
            IsDisposed = true;
            _reviewCancelled = true;
            if (_waitingForRelease) { _controller?.EndReview(); }
            _gesture.Reset();
            _timer.Dispose();
        }
    }
}
