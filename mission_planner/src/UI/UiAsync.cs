// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD UI Async Guard
// ============================================================
// WinForms event handlers must be void. These helpers keep UI-thread
// marshalling observed. Guard writes each exception to the log and shows
// a notification that names the operation, so the name is operator text.
//
//   UiAsync.Run(owner, async () => { ... }, "name") — async fire-and-forget
//   UiAsync.RunSync(owner, () => { ... }, "name")   — synchronous, does
//     the InvokeRequired check internally.
// ============================================================

using System;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    internal static class UiAsync
    {
        // For a click: each failure is reported. A timer gives at most one report of an equal failure in 1 s.
        public static void Run(Control owner, Func<Task> action, string operationName)
        {
            _ = RunObservedAsync(owner, action, operationName);
        }

        /// <summary>
        /// Synchronous UI-thread marshal.  Replaces the common pattern
        ///   if (control.InvokeRequired) { control.BeginInvoke(...); return; }
        /// with a single call that also catches disposal errors.
        /// </summary>
        public static void RunSync(Control owner, Action action, string operationName)
        {
            if (CannotUpdate(owner)) return;
            Guard.Try(operationName, () =>
            {
                try
                {
                    if (owner.InvokeRequired)
                    {
                        owner.BeginInvoke(new Action(() => RunSync(owner, action, operationName)));
                        return;
                    }
                    action();
                }
                // ObjectDisposedException is an InvalidOperationException.
                catch (InvalidOperationException error) when (CannotUpdate(owner))
                {
                    Log.Info($"{operationName}: the window closed. {error.Message}");
                }
            }, Guard.Notify);
        }

        private static bool CannotUpdate(Control owner) =>
            owner == null || owner.IsDisposed || owner.Disposing || !owner.IsHandleCreated;

        // A command can fail for its own reason after its window closed, so only a disposed object is expected here.
        private static Task RunObservedAsync(Control owner, Func<Task> action, string operationName) =>
            Guard.TryAsync(operationName, async () =>
            {
                try
                {
                    await action().ConfigureAwait(true);
                }
                catch (ObjectDisposedException error) when (owner != null && (owner.IsDisposed || owner.Disposing))
                {
                    Log.Info($"{operationName}: the window closed. {error.Message}");
                }
            }, Guard.NotifyClick);
    }
}
