// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Linq;
using System.IO;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    public sealed class VideoInputProfile
    {
        public string Name { get; set; } = "";
        public string SourceType { get; set; } = "Network";
        public string CaptureDevicePath { get; set; } = "";
        public string Url { get; set; } = "";
        public string RtspTransport { get; set; } = "TCP";
        public bool RtspSkipOptions { get; set; }
        public int LatencyMs { get; set; } = 100;
        public int QueueMaxBuffers { get; set; } = 1;
        public bool DropOldFrames { get; set; } = true;
        public string DetectorModelProfilePath { get; set; } = "";
        public bool TrackingCalibrated { get; set; }
        public string TrackingMode { get; set; } = "Object";
        // "CPU" (default) or "GPU": EfficientTAM video memory on an NVIDIA DirectX 12 GPU for Object tracking.
        public string ObjectTracker { get; set; } = "CPU";
        public bool GroundPredictionEnabled { get; set; }
        // From a gimbal command to the receipt of the picture that shows it, with the receiver buffer. 0: not measured.
        public int CameraDelayEstimateMs { get; set; }
        // The marker of such a measurement: the LatencyMs that it includes. Null for a value of an older version, which
        // left the buffer out. Older versions refuse a profile with an unknown field, so null is not written.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public int? CameraDelayLatencyMs { get; set; }
        // Pinhole: the camera's horizontal FOV. Fisheye: the horizontal FOV of the rectified pinhole image.
        public int HorizontalFovDeg { get; set; } = 90;
        // "Pinhole" (default) or "Fisheye": an OpenCV fisheye calibration (FisheyeLens) at LensWidth x LensHeight.
        public string LensModel { get; set; } = "Pinhole";
        public int LensWidth { get; set; }
        public int LensHeight { get; set; }
        public double LensFx { get; set; }
        public double LensFy { get; set; }
        public double LensCx { get; set; }
        public double LensCy { get; set; }
        public double LensK1 { get; set; }
        public double LensK2 { get; set; }
        public double LensK3 { get; set; }
        public double LensK4 { get; set; }
        public int PitchMinDeg { get; set; } = -90;
        public int PitchMaxDeg { get; set; } = 90;
        public int YawMinDeg { get; set; } = -90;
        public int YawMaxDeg { get; set; } = 90;
        public int PitchSign { get; set; } = 1;
        public int YawSign { get; set; } = 1;
        public int TrackingMaxRateDegSec { get; set; } = 10;
        // Directions where this camera sees its own aircraft (AirframeMask text); painted on the Video page.
        public string AirframeMask { get; set; } = "";
        public List<ServoGimbalAxis> ServoGimbalAxes { get; set; } = new List<ServoGimbalAxis>();

        // Null for a pinhole lens. Pinhole profiles ignore the other lens fields.
        internal FisheyeLens Lens => LensModel != "Fisheye" ? null : new FisheyeLens(LensWidth, LensHeight,
            LensFx, LensFy, LensCx, LensCy, LensK1, LensK2, LensK3, LensK4);

        internal void SetLens(FisheyeLens lens)
        {
            LensModel = lens == null ? "Pinhole" : "Fisheye";
            LensWidth = lens?.Width ?? 0; LensHeight = lens?.Height ?? 0;
            LensFx = lens?.Fx ?? 0; LensFy = lens?.Fy ?? 0; LensCx = lens?.Cx ?? 0; LensCy = lens?.Cy ?? 0;
            LensK1 = lens?.K1 ?? 0; LensK2 = lens?.K2 ?? 0; LensK3 = lens?.K3 ?? 0; LensK4 = lens?.K4 ?? 0;
        }

        internal const int MaximumCameraDelayMs = 2000;

        internal void SetMeasuredCameraDelay(int milliseconds)
        { CameraDelayEstimateMs = milliseconds; CameraDelayLatencyMs = LatencyMs; }

        // For the gain of the servo tracking: an old or missing measurement does not include the receiver buffer.
        internal int TotalDelayMs => CameraDelayLatencyMs.HasValue ? CameraDelayEstimateMs : LatencyMs + CameraDelayEstimateMs;

        // Why the operator must measure the camera delay; null when the measurement is good.
        internal string CameraDelayProblem => CameraDelayLatencyMs == LatencyMs ? null :
            CameraDelayLatencyMs.HasValue ? "The jitter buffer changed after the measurement: measure it again." :
            CameraDelayEstimateMs != 0 ? "An older NOMAD version left out the jitter buffer: measure it again." :
            "Not measured.";

        internal VideoInputProfile Copy()
        {
            var copy = (VideoInputProfile)MemberwiseClone();
            copy.ServoGimbalAxes = ServoGimbalAxes?.Select(axis => axis?.Copy()).ToList();
            return copy;
        }

        internal void Validate()
        {
            ServoGimbalAxis.Validate(ServoGimbalAxes);
            if (TrackingCalibrated && ServoGimbalAxes.Any(axis =>
                (axis.Axis == "Pitch" && (PitchMinDeg < axis.MinimumAngleDeg || PitchMaxDeg > axis.MaximumAngleDeg)) ||
                (axis.Axis == "Yaw" && (YawMinDeg < axis.MinimumAngleDeg || YawMaxDeg > axis.MaximumAngleDeg))))
            { throw new JsonSerializationException("Tracking travel limits must fit the configured servo gimbal angles."); }
            if (string.IsNullOrWhiteSpace(Name) || Name != Name.Trim() || Name.Length > 80 ||
                Name.Any(char.IsControl))
            { throw new JsonSerializationException("Video input names must be trimmed text from 1 to 80 characters."); }
            if (RtspTransport != "TCP" && RtspTransport != "UDP")
            { throw new JsonSerializationException("Video RTSP transport must be TCP or UDP."); }
            if ((SourceType != "Network" && SourceType != "Camera") || CaptureDevicePath == null || Url == null ||
                CaptureDevicePath.Length > 1024 || CaptureDevicePath.Any(char.IsControl))
            { throw new JsonSerializationException("Review the video source type and capture device."); }
            if (LatencyMs < 0 || LatencyMs > 5000 || QueueMaxBuffers < 1 || QueueMaxBuffers > 120)
            { throw new JsonSerializationException("Video latency must be 0..5000 ms and queue size 1..120 frames."); }
            if (ObjectTracker != "CPU" && ObjectTracker != "GPU")
            { throw new JsonSerializationException("Object tracker must be CPU or GPU."); }
            if ((TrackingMode != "Object" && TrackingMode != "Area") || CameraDelayEstimateMs < 0 ||
                CameraDelayEstimateMs > MaximumCameraDelayMs || CameraDelayLatencyMs < 0 || CameraDelayLatencyMs > 5000)
            { throw new JsonSerializationException("Review tracking mode and camera delay (0..2000 ms)."); }
            if (DetectorModelProfilePath == null || DetectorModelProfilePath.Length > 1024 ||
                DetectorModelProfilePath.Any(char.IsControl) || HorizontalFovDeg < 5 || HorizontalFovDeg > 170 ||
                (DetectorModelProfilePath != "" && (!Path.IsPathRooted(DetectorModelProfilePath) ||
                    Path.GetPathRoot(DetectorModelProfilePath).Length < 3)) ||
                PitchMinDeg < -90 || PitchMaxDeg > 90 || PitchMinDeg >= PitchMaxDeg ||
                YawMinDeg < GimbalCommand.YAW_MIN_DEG || YawMaxDeg > GimbalCommand.YAW_MAX_DEG ||
                YawMinDeg >= YawMaxDeg ||
                (PitchSign != -1 && PitchSign != 1) || (YawSign != -1 && YawSign != 1) ||
                TrackingMaxRateDegSec < 1 || TrackingMaxRateDegSec > 60)
            { throw new JsonSerializationException("Review vision FOV, pitch/yaw limits, signs and rate (1..60 deg/s)."); }
            // Pinhole keeps the 5..170 limits: stored profiles above 120 must still load. Settings warns instead.
            if (LensModel != "Pinhole" && LensModel != "Fisheye")
            { throw new JsonSerializationException("The lens model must be Pinhole or Fisheye."); }
            if (new[] { LensFx, LensFy, LensCx, LensCy, LensK1, LensK2, LensK3, LensK4 }
                .Any(value => double.IsNaN(value) || double.IsInfinity(value)))
            { throw new JsonSerializationException("Lens calibration values must be finite numbers."); }
            string lensProblem = Lens?.Problem(HorizontalFovDeg, LensWidth, LensHeight);
            if (lensProblem != null) { throw new JsonSerializationException(lensProblem); }
            try
            {
                if (SourceType == "Camera") { VideoCaptureDevice.QuotedPath(CaptureDevicePath); return; }
                if (Url?.StartsWith("udp://", StringComparison.OrdinalIgnoreCase) == true)
                { VideoStreamAddress.UdpPort(Url); }
                else { VideoStreamAddress.QuotedRtspUrl(Url); }
            }
            catch (FormatException)
            { throw new JsonSerializationException(SourceType == "Camera" ? "Choose a local camera or capture card device." :
                "Video input requires an absolute RTSP URL or UDP listening port."); }
        }
    }
}
