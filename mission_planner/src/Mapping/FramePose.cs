// SPDX-License-Identifier: Apache-2.0
namespace NOMAD.MissionPlanner
{
    // The aircraft and camera pose of one video frame. No host or UI types: the core set uses them.
    // These are camera estimates and search hints, never evidence that a target was visually found.
    internal sealed class GroundCameraEstimate
    {
        internal object Epoch { get; }
        internal double Latitude { get; }
        internal double Longitude { get; }
        internal double AltitudeMslMeters { get; }
        internal double HomeAltitudeMslMeters { get; }
        internal double PitchDegrees { get; }
        internal double RollDegrees { get; }
        internal double HeadingDegrees { get; }
        internal long CaptureTicks { get; }
        internal string Source { get; }
        // Ground below the aircraft relative to HOME, and where it came from (GroundSource).
        internal double GroundHeightAboveHomeMeters { get; }
        internal string GroundSource { get; }
        // HOME position; NaN when unknown. The 3D map uses HOME as its origin.
        internal double HomeLatitude { get; }
        internal double HomeLongitude { get; }

        internal GroundCameraEstimate(object epoch, double latitude, double longitude, double altitudeMsl,
            double homeAltitudeMsl, double pitch, double roll, double heading, long captureTicks, string source,
            double groundHeightAboveHome = 0, double homeLatitude = double.NaN, double homeLongitude = double.NaN,
            string groundSource = null)
        {
            GroundSource = groundSource;
            HomeLatitude = homeLatitude; HomeLongitude = homeLongitude;
            Epoch = epoch; Latitude = latitude; Longitude = longitude; AltitudeMslMeters = altitudeMsl;
            HomeAltitudeMslMeters = homeAltitudeMsl; PitchDegrees = pitch; RollDegrees = roll;
            HeadingDegrees = heading; CaptureTicks = captureTicks; Source = source;
            GroundHeightAboveHomeMeters = groundHeightAboveHome;
        }
    }

    // Aircraft roll, pitch and yaw (degrees, ArduPilot ATTITUDE) at the time of one video frame.
    internal sealed class BodyAttitude
    {
        internal double RollDegrees { get; }
        internal double PitchDegrees { get; }
        internal double YawDegrees { get; }
        internal BodyAttitude(double roll, double pitch, double yaw)
        { RollDegrees = roll; PitchDegrees = pitch; YawDegrees = yaw; }
    }
}
