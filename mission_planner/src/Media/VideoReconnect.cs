// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;

namespace NOMAD.MissionPlanner
{
    // Decides if and when a video that ended starts again. For the UI thread of one player.
    internal sealed class VideoReconnect
    {
        internal const string Lost = "Video lost, trying again";
        private const int StableSeconds = 10;
        private static readonly int[] WaitSeconds = { 1, 2, 5, 10 };
        private bool _hadPicture;
        private long _pictureSince; // The first picture after the last start; 0: none.
        private int _attempts;

        // The operator starts the video.
        internal void Reset() { _hadPicture = false; _pictureSince = 0; _attempts = 0; }

        internal void OnPicture()
        {
            _hadPicture = true;
            if (_pictureSince == 0) { _pictureSince = Stopwatch.GetTimestamp(); }
        }

        // Null: do not try again. An address that never gave a picture needs the operator.
        internal TimeSpan? NextWait(VideoSession session)
        {
            if (!_hadPicture || !session.CanReconnect) { return null; }
            // A video that fails again after each start must not start each second.
            bool stable = _pictureSince != 0 &&
                Stopwatch.GetTimestamp() - _pictureSince > StableSeconds * Stopwatch.Frequency;
            if (stable) { _attempts = 0; }
            _pictureSince = 0;
            return TimeSpan.FromSeconds(WaitSeconds[Math.Min(_attempts++, WaitSeconds.Length - 1)]);
        }
    }
}
