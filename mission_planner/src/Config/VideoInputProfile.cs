// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Linq;
using System.IO;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    // One measured camera delay (CameraDelayProbe). PoseMs: receipt of a picture less the moment that it shows, by
    // the clock of the autopilot. CommandToPictureMs: a gimbal command to the first picture that shows it.
    internal sealed class CameraDelay
    {
        internal int PoseMs { get; }
        internal int CommandToPictureMs { get; }
        internal bool LessExact { get; }
        internal CameraDelay(int pose, int command, bool lessExact)
        { PoseMs = pose; CommandToPictureMs = command; LessExact = lessExact; }
    }

    public sealed class VideoInputProfile
    {
        internal const int MinimumPoseDelayMs = -300, MaximumPoseDelayMs = 2000, MaximumCommandDelayMs = 5000;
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
        // The camera delay of an older NOMAD version: from a gimbal command to the picture, less LatencyMs. It is in use
        // until the first measurement of this version, which writes the fields below it. 0: not measured.
        public int CameraDelayEstimateMs { get; set; }
        // Receipt of a picture less the moment that it shows, by the clock of the autopilot (AutopilotClock.TryMade).
        // An older version refuses a profile with an unknown field, so NOMAD writes these fields only after a measurement.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public int? PoseDelayMs { get; set; }
        // Null: a test version of 2026-12-23 measured PoseDelayMs against the arrival of the reports.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public bool? PoseDelayByAutopilotClock { get; set; }
        // PoseDelayMs can be up to 0.2 s too long: the gimbal reports no angle of its own.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public bool? PoseDelayLessExact { get; set; }
        // From a gimbal command to the first picture that shows it.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public int? CommandToPictureMs { get; set; }
        // The jitter buffer in both measured delays. Null when the video source changed after the measurement.
        [JsonProperty(NullValueHandling = NullValueHandling.Ignore)]
        public int? DelayBufferMs { get; set; }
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

        // Only an RTSP source has the jitter buffer (VideoPipeline).
        private int BufferMs => SourceType == "Network" &&
            Url?.StartsWith("rtsp", StringComparison.OrdinalIgnoreCase) == true ? LatencyMs : 0;

        // For the aircraft and gimbal pose of a picture.
        internal int PictureDelayMs => PoseDelayMs ?? CameraDelayEstimateMs;

        // For the gain of the servo tracking. A buffer that became larger after the measurement counts at once.
        internal int SteeringDelayMs => CommandToPictureMs.HasValue ?
            CommandToPictureMs.Value + Math.Max(0, BufferMs - (DelayBufferMs ?? 0)) : LatencyMs + CameraDelayEstimateMs;

        // Why the operator must measure the camera delay; null when the measurement is good.
        internal string CameraDelayProblem =>
            !PoseDelayMs.HasValue && CameraDelayEstimateMs == 0 ? "The camera delay is not measured." :
            PoseDelayByAutopilotClock != true ?
                "An older NOMAD version measured the camera delay in another way. Measure it again." :
            !DelayBufferMs.HasValue ? "The video source changed after the camera delay check. Measure it again." :
            DelayBufferMs != BufferMs ? "The jitter buffer changed after the camera delay check. Measure it again." :
            null;

        internal string CameraDelayText => !PoseDelayMs.HasValue && CameraDelayEstimateMs == 0 ? "not measured" :
            PoseDelayLessExact == true ? ProbablyLess(PictureDelayMs) + " (no gimbal angle report)" : PictureDelayMs + " ms";

        // Without an angle report, the time that the gimbal needs to move is in the value.
        internal static string ProbablyLess(int milliseconds) => "about " + milliseconds + " ms, probably less";

        internal void SetCameraDelay(CameraDelay delay)
        {
            PoseDelayMs = delay.PoseMs; CommandToPictureMs = delay.CommandToPictureMs;
            PoseDelayLessExact = delay.LessExact; DelayBufferMs = BufferMs; PoseDelayByAutopilotClock = true;
        }

        internal bool SameCameraDelay(VideoInputProfile other) => CameraDelayEstimateMs == other.CameraDelayEstimateMs &&
            PoseDelayMs == other.PoseDelayMs && PoseDelayLessExact == other.PoseDelayLessExact &&
            CommandToPictureMs == other.CommandToPictureMs && DelayBufferMs == other.DelayBufferMs &&
            PoseDelayByAutopilotClock == other.PoseDelayByAutopilotClock;

        internal void CopyCameraDelay(VideoInputProfile other)
        {
            CameraDelayEstimateMs = other.CameraDelayEstimateMs; PoseDelayMs = other.PoseDelayMs;
            PoseDelayLessExact = other.PoseDelayLessExact; CommandToPictureMs = other.CommandToPictureMs;
            DelayBufferMs = other.DelayBufferMs; PoseDelayByAutopilotClock = other.PoseDelayByAutopilotClock;
        }

        // The settings editor makes a new profile. The delay of another video source stays in use, but it is marked.
        internal void KeepCameraDelay(VideoInputProfile old)
        {
            CopyCameraDelay(old);
            if (SourceType != old.SourceType || Url != old.Url || CaptureDevicePath != old.CaptureDevicePath)
            { DelayBufferMs = null; }
        }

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
                CameraDelayEstimateMs > 2000)
            { throw new JsonSerializationException("Review tracking mode and camera delay (0..2000 ms)."); }
            if (PoseDelayMs < MinimumPoseDelayMs || PoseDelayMs > MaximumPoseDelayMs ||
                CommandToPictureMs < 0 || CommandToPictureMs > MaximumCommandDelayMs ||
                DelayBufferMs < 0 || DelayBufferMs > 5000 || PoseDelayMs.HasValue != CommandToPictureMs.HasValue ||
                PoseDelayMs.HasValue != PoseDelayLessExact.HasValue || (DelayBufferMs.HasValue && !PoseDelayMs.HasValue) ||
                (PoseDelayByAutopilotClock.HasValue && !PoseDelayMs.HasValue))
            { throw new JsonSerializationException("Review the measured camera delay (-300..2000 ms)."); }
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
