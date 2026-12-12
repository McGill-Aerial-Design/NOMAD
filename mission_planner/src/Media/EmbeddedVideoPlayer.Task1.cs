// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Input;

namespace NOMAD.MissionPlanner
{
    // AEAC 2027 Task 1 survey. Stage 1: a left click on the live video adds a deer sighting; sightings within 15 m
    // chain into herd centres, shown as read-only map pins. Stage 2: the geo snapshots and their marks are the deer
    // list and the 10 m clusters. The sightings share the binding of the geo snapshots: a change of video stream,
    // aircraft, profile, HOME or autopilot clears both. NOMAD sends no command from here.
    public partial class EmbeddedVideoPlayer
    {
        private Task1Survey _task1 = new Task1Survey();
        // Stage 1: a left click on the live video adds a sighting instead of selecting a target.
        internal bool Task1Stage1 { get; private set; }
        internal Task1Survey Task1 => _task1;
        internal IReadOnlyList<GeoEntity> Task1Deer => _geoEntities;
        // Folder of the report file; tests set it.
        internal string Task1Directory { get; set; }

        private bool GeoEmpty => _geo.Snapshots.Count == 0 && _task1.Sightings.Count == 0;

        private void ClearTask1() => _task1 = new Task1Survey();

        // Stage 1 on also opens the geo snapshot bar, for its hover label and target height.
        internal void SetTask1Stage1(bool on)
        {
            ValidateUiThread();
            Task1Stage1 = on;
            if (on && !_geoOn && VideoControls != null) { BeginGeo(); }
        }

        // Adds a Stage 1 sighting at an image pixel of the displayed live frame; returns null, or why not.
        internal string AddTask1Sighting(PointF pixel)
        {
            ValidateUiThread();
            CheckGeoBinding();
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true || frame.Generation != _session.Generation)
            { return "Play live video before you add a sighting."; }
            if (!_input.TrackingCalibrated) { return "Calibrate this camera in Settings → Video first."; }
            if (!TryTargetHeight(out double target)) { return "Enter a target height from -5 to 50 m."; }
            var camera = frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            if (camera == null)
            { return "No camera pose for this frame: " + (frame.Motion?.CameraGap ?? "no aircraft telemetry") + "."; }
            if (!GroundProjection.TryProjectLocal(_input, frame.Image.Size, pixel, camera, target, out _, out _,
                out var anchor))
            { return "This point does not meet the ground plane. Click nearer the image centre."; }
            if (!GeoEmpty && !ReferenceEquals(_geoEpoch, camera.Epoch))
            { ClearGeo("Geo snapshots cleared: HOME or the autopilot changed."); }
            if (GeoEmpty)
            {
                _geoVideoGeneration = frame.Generation;
                _geoAircraftGeneration = OutputController.Generation;
                _geoEpoch = camera.Epoch;
            }
            string refusal = _task1.AddSighting(anchor.Latitude, anchor.Longitude);
            if (refusal == null) { RefreshGeo(); }
            return refusal;
        }

        // In Stage 1, every left click on the live video is a sighting; true when it was used here.
        private bool Task1Mouse(VideoSurface surface, MouseButton button, Point position)
        {
            if (!Task1Stage1 || _geoShown != null || button != MouseButton.Left) { return false; }
            surface.Focus();
            var frame = _displayedVideoFrame;
            if (frame == null || !VideoGeometry.TryImagePoint(position, frame.Image.Size, surface.Viewport,
                out var pixel)) { return true; }
            ShowGeoResult(AddTask1Sighting(pixel));
            return true;
        }

        // A point pin at each herd centre, for the Flight Data map.
        private IEnumerable<MapPin> Task1Pins() => _task1.Herds().Select((herd, index) =>
            new MapPin(herd.Latitude, herd.Longitude, 0, "Herd " + (index + 1) + ": " + herd.Sightings));

        // The report text from the marked deer and their 10 m clusters; returns null, or why not.
        internal string Task1ReportText(out string text) => Task1Survey.ReportText(_geoEntities.Count,
            _geoReport?.Connected.Select(group => group.Members.Count).ToArray() ?? Array.Empty<int>(), out text);

        // Writes <team>_task1_survey.txt (a whole new file or the old one); returns null, or why not. path: the file
        // written.
        internal string SaveTask1Report(string team, out string path)
        {
            ValidateUiThread();
            path = null;
            string refusal = Task1Survey.ReportFileName(team, out string name);
            if (refusal != null) { return refusal; }
            refusal = Task1ReportText(out string text);
            if (refusal != null) { return refusal; }
            string folder = Task1Directory ?? Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "aeac2027");
            try
            {
                Directory.CreateDirectory(folder);
                WriteReplacing(Path.Combine(folder, name), text);
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            { return "The report could not be saved in " + folder + ": " + error.Message; }
            path = Path.Combine(folder, name);
            return null;
        }
    }
}
