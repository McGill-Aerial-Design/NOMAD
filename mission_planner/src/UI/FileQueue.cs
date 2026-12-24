// SPDX-License-Identifier: Apache-2.0
using System;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Writes files away from the UI thread, one after the other. A slow disk must not stop the UI thread, because it also
    // sends the setpoints. Each write has its own thread: Save in Settings waits for its write, and the hold comes after it, so
    // a full thread pool must not delay the write. The task has the error of its write: await it in Guard.TryAsync, and the report runs on the UI thread.
    internal sealed class FileQueue
    {
        private readonly object _gate = new object();
        internal Task Last { get; private set; } = Task.CompletedTask;

        internal Task Run(Action write)
        {
            lock (_gate)
            {
                return Last = Last.ContinueWith(before => write(), CancellationToken.None,
                    TaskContinuationOptions.LongRunning, TaskScheduler.Default);
            }
        }

        // For the end of the owner. Returns false when a write still runs.
        internal bool Wait(int milliseconds) => Task.WaitAny(new[] { Last }, milliseconds) == 0;
    }
}
