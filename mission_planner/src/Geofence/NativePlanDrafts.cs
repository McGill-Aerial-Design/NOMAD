// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.GCSViews;

namespace NOMAD.MissionPlanner
{
    // MP 1.3.83 reloads aircraft caches on mode changes; keep unsaved editor rows separately.
    internal sealed class NativePlanDrafts : IDisposable
    {
        private readonly FlightPlanner _planner;
        private readonly Dictionary<MAVLink.MAV_MISSION_TYPE, DataGridViewRow[]> _rows =
            new Dictionary<MAVLink.MAV_MISSION_TYPE, DataGridViewRow[]>();
        private MAVLink.MAV_MISSION_TYPE _mode;
        private MAVLinkInterface _port;
        private MAVState _mav;
        private object _stream;
        private byte _system, _component;
        private long _generation;
        // The rows on screen at the last change of the connection; null after the next change of the type.
        private DataGridViewRow[] _before;
        private string _beforeValues;
        private bool _changing, _selecting, _disposed;
        internal string Error { get; private set; }
        internal bool IsFor(FlightPlanner planner) => !_disposed && ReferenceEquals(planner, _planner);

        internal NativePlanDrafts(FlightPlanner planner)
        {
            _planner = planner ?? throw new ArgumentNullException(nameof(planner));
            _mode = (MAVLink.MAV_MISSION_TYPE)planner.cmb_missiontype.SelectedItem;
            CaptureContext();
            planner.cmb_missiontype.SelectedIndexChanged -= planner.Cmb_missiontype_SelectedIndexChanged;
            planner.cmb_missiontype.SelectedIndexChanged += Switch;
            planner.Disposed += OnDisposed;
            OutputController.ConnectionChanged += OnConnectionChanged;
        }

        internal bool SelectFence()
        {
            Error = null;
            if (_disposed || _planner.IsDisposed) { Error = "Native Plan is unavailable."; return false; }
            if (MainV2.comPort?.giveComport == true)
            { Error = "Wait for Mission Planner's native request before changing mission type."; return false; }
            _selecting = true;
            try { _planner.cmb_missiontype.SelectedItem = MAVLink.MAV_MISSION_TYPE.FENCE; }
            finally { _selecting = false; }
            return Error == null && NativeFenceDraft.IsFence(_planner);
        }

        private void CaptureContext()
        {
            _port = MainV2.comPort;
            _mav = _port?.MAV;
            _stream = _port?.BaseStream;
            _system = _mav?.sysid ?? 0;
            _component = _mav?.compid ?? 0;
            _generation = OutputController.PlanGeneration;
        }

        private bool SameContext => ReferenceEquals(MainV2.comPort, _port) && ReferenceEquals(_port?.MAV, _mav) &&
            ReferenceEquals(_port?.BaseStream, _stream) && (_mav?.sysid ?? 0) == _system &&
            (_mav?.compid ?? 0) == _component && OutputController.PlanGeneration == _generation;

        // A new notification replaces the row with the same title, so the title of a loss names the types of the rows.
        private static void Warn(string title, string message) => NotificationService.Shared?.AddNotification(
            NotificationSeverity.Warning, NotificationCategory.System, title, message, atOnce: true);

        private DataGridViewRow[] Shown => _planner.Commands.Rows.Cast<DataGridViewRow>().Where(row => !row.IsNewRow).ToArray();
        private static string Values(IEnumerable<DataGridViewRow> rows) => string.Join("\n", rows.Select(row =>
            string.Join("|", row.Cells.Cast<DataGridViewCell>().Select(cell => cell.Value))));

        // The event can come from each thread and inside the output lock, so the UI thread does the work later.
        private void OnConnectionChanged() => Guard.Try("Plan connection change", () =>
        {
            if (_disposed || !_planner.IsHandleCreated) { return; }
            try { _planner.BeginInvoke(new Action(() => UiAsync.RunSync(_planner, NewConnection, "Plan connection change"))); }
            catch (InvalidOperationException) when (!_planner.IsHandleCreated) { } // Plan closed, and its rows with it.
        }, Guard.LogOnly);

        // Rows of one aircraft must never go to a different one. Mission Planner keeps the rows on screen when the
        // connection changes, so they stay until the next change of the type. Rows that the operator changes after this
        // moment are for the new connection.
        private void NewConnection()
        {
            if (_disposed || _changing || SameContext) { return; }
            string hidden = Names(TakeHidden());
            var shown = Shown;
            // One connect gives more than one event.
            bool warn = shown.Length > 0 && !FromBefore(shown);
            MarkShown();
            if (hidden.Length == 0 && !warn) { return; }
            Warn(hidden.Length > 0 ? "Plan discarded " + hidden + " rows" : "Plan rows from before the connection change",
                "The connection changed." + (hidden.Length > 0 ? " Plan discarded its " + hidden + " rows." : "") +
                (warn ? " The " + Name(_mode) + " rows on screen are from before the change. A change of the Plan type " +
                    "discards them, so save them to a file first if you need them." : "") + " Review Plan before any Write.");
        }

        private void MarkShown() { _before = Shown; _beforeValues = Values(_before); }

        // A new Stage or Read with equal values makes new rows, and those are for the new connection.
        private bool FromBefore(DataGridViewRow[] shown) => _before != null && shown.SequenceEqual(_before) &&
            Values(shown) == _beforeValues;
        private bool PartlyFromBefore(DataGridViewRow[] shown) => _before != null && shown.Intersect(_before).Any();

        // Forgets the stored rows and uses the new connection. Returns the types that had rows.
        private MAVLink.MAV_MISSION_TYPE[] TakeHidden()
        {
            var types = _rows.Where(pair => pair.Key != _mode && pair.Value.Length > 0).Select(pair => pair.Key).ToArray();
            _rows.Clear();
            CaptureContext();
            return types;
        }

        private static string Name(MAVLink.MAV_MISSION_TYPE type) => type == MAVLink.MAV_MISSION_TYPE.FENCE ? "Fence" :
            type == MAVLink.MAV_MISSION_TYPE.RALLY ? "Rally" : "Mission";
        private static string Names(IEnumerable<MAVLink.MAV_MISSION_TYPE> types) => string.Join(" and ", types.Select(Name));

        private static void WarnDiscarded(IEnumerable<MAVLink.MAV_MISSION_TYPE> types)
        {
            if (types.Any())
            {
                Warn("Plan discarded " + Names(types) + " rows",
                    "The connection changed. Plan discarded its " + Names(types) + " rows. Review Plan before any Write.");
            }
        }

        // The connection changed during the native switch, so the stored rows are for the old one. The rows that Mission
        // Planner loaded during the change can be for the old one too.
        private void DiscardStored()
        {
            bool stored = _rows.TryGetValue(_mode, out var left) && left.Length > 0;
            var lost = TakeHidden();
            WarnDiscarded(stored ? lost.Append(_mode) : lost);
            MarkShown();
        }

        private void Switch(object sender, EventArgs args)
        {
            if (_changing || _disposed) { return; }
            var requested = (MAVLink.MAV_MISSION_TYPE)_planner.cmb_missiontype.SelectedItem;
            var grid = _planner.Commands;
            string problem = "Plan type not changed";
            _changing = true;
            try
            {
                Error = null;
                if (grid.IsCurrentCellInEditMode || _planner.quickadd || MainV2.comPort?.giveComport == true)
                {
                    _planner.cmb_missiontype.SelectedItem = _mode;
                    Error = "Finish the Plan edit or wait for the native request before changing mission type.";
                    return;
                }
                var shown = Shown;
                bool changed = !SameContext;
                var lost = changed ? TakeHidden() : new MAVLink.MAV_MISSION_TYPE[0];
                if (changed || FromBefore(shown))
                {
                    _rows.Remove(_mode);
                    WarnDiscarded(shown.Length > 0 ? lost.Append(_mode) : lost);
                }
                else
                {
                    _rows[_mode] = shown.Select(NativeFenceDraft.CopyRow).ToArray();
                    // The operator changed only a part of the rows. A fence without some of its points is worse than old
                    // points, and NOMAD cannot know which rows the operator wants.
                    if (PartlyFromBefore(shown))
                    {
                        Warn("Old and new " + Name(_mode) + " rows in Plan", "The " + Name(_mode) +
                            " rows are partly from before the connection change. Review them before any Write.");
                    }
                }
                _before = null;
                _planner.Cmb_missiontype_SelectedIndexChanged(sender, args);
                if (!SameContext)
                {
                    DiscardStored();
                    _mode = requested;
                    problem = "Connection changed during the Plan switch";
                    Error = "Aircraft context changed during the native switch. Review Plan and try again.";
                    return;
                }
                if (_rows.TryGetValue(requested, out var saved)) { Restore(saved); }
                _mode = requested;
            }
            catch (Exception error)
            {
                Error = "Native Plan switch failed: " + error.Message;
                try
                {
                    _planner.cmb_missiontype.SelectedItem = _mode;
                    _planner.Cmb_missiontype_SelectedIndexChanged(sender, args);
                    if (!SameContext) { DiscardStored(); }
                    else if (_rows.TryGetValue(_mode, out var saved)) { Restore(saved); }
                }
                catch { Error += " Review the native editor before any Write."; }
            }
            finally
            {
                _changing = false;
                // SelectFence gives its error to the Fence page. A change in Plan has only the notification.
                if (Error != null && !_selecting) { Warn(problem, Error); }
            }
        }

        private void Restore(DataGridViewRow[] saved)
        {
            bool quickadd = _planner.quickadd;
            try
            {
                _planner.quickadd = true;
                _planner.Commands.CurrentCell = null;
                _planner.Commands.Rows.Clear();
                foreach (var row in saved) { _planner.Commands.Rows.Add(NativeFenceDraft.CopyRow(row)); }
            }
            finally { _planner.quickadd = quickadd; }
            _planner.writeKML();
        }

        private void OnDisposed(object sender, EventArgs args) { Dispose(); }
        public void Dispose()
        {
            if (_disposed) { return; }
            _disposed = true;
            _planner.Disposed -= OnDisposed;
            OutputController.ConnectionChanged -= OnConnectionChanged;
            if (!_planner.cmb_missiontype.IsDisposed)
            {
                _planner.cmb_missiontype.SelectedIndexChanged -= Switch;
                _planner.cmb_missiontype.SelectedIndexChanged += _planner.Cmb_missiontype_SelectedIndexChanged;
            }
            _rows.Clear();
        }
    }
}
