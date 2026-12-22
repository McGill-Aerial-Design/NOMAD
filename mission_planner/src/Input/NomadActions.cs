// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // NOMAD functions that a joystick button or switch can use. No action moves the aircraft: fly follow and fly to
    // here start only on the Video page and the map, and one action here stops them.
    internal static class NomadActions
    {
        internal const string StopFollowing = "nomad:stop";
        // A switch sets an on/off action to its own position; a button changes it.
        internal static readonly (string Id, string Label, bool OnOff)[] All =
        {
            (StopFollowing, "Stop all following (gimbal and aircraft)", false),
            ("nomad:center", "Gimbal: center", false),
            ("nomad:down", "Gimbal: look down", false),
            ("nomad:track", "Video: gimbal tracking on/off", true),
            ("nomad:clear", "Video: clear the target", false),
            ("nomad:detect", "Video: detection on/off", true),
            ("nomad:autofollow", "Video: auto follow on/off", true),
            ("nomad:depth", "Video: obstacle depth on/off", true),
            ("nomad:depthmap", "Video: depth overlay on/off", true),
            ("nomad:geo", "Video: freeze a geo snapshot", false),
            ("nomad:snapshot", "Video: save a snapshot", false),
            ("nomad:play", "Video: play on/off", true),
            ("nomad:fullscreen", "Video: full screen", false),
        };

        internal static bool Contains(string action) => All.Any(item => item.Id == action);
        internal static bool OnOff(string action) => All.Any(item => item.Id == action && item.OnOff);

        // The plugin sets this. The second value is the position of a switch, or null for a button press.
        internal static Action<string, bool?> Run { get; set; }
    }
}
