// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // Each worker operation has a time budget, and the watchdog stops the worker when an operation is over it.
    // Touch starts the budget of the operation on this thread again.
    internal static class NativeProgress
    {
        [ThreadStatic] internal static Action Current;
        internal static void Touch() { Current?.Invoke(); }
    }

    // A lock of the worker that other operations can hold for a long time. A cancel ends the wait: the worker stops, and
    // all video with it, when a cancel takes more than 2 s. The wait has no limit and does not use the time of the
    // operation, because the operation that holds the lock has its own budget.
    internal static class WorkerGate
    {
        internal static IDisposable Enter(object gate, CancellationToken token)
        {
            while (!Monitor.TryEnter(gate, 50)) { token.ThrowIfCancellationRequested(); NativeProgress.Touch(); }
            return new Hold(gate);
        }

        private sealed class Hold : IDisposable
        {
            private readonly object _gate;
            internal Hold(object gate) { _gate = gate; }
            public void Dispose() { Monitor.Exit(_gate); }
        }
    }
}
#endif
