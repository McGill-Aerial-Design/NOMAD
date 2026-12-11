// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;

namespace NOMAD.MissionPlanner
{
    // The fly follow preflight: every start check with its current state, before the operator presses Fly follow.
    public partial class EmbeddedVideoPlayer
    {
        private List<PreflightItem> FlyFollowPreflight() => TargetFollowController.Preflight(
            OutputController.CaptureTarget(_aircraft), IsTracking, _input.TrackingCalibrated, _session.DepthEnabled);
    }
}
