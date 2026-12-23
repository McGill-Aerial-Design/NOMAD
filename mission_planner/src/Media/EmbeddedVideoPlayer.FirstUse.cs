// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Threading;
using Media = System.Windows.Media;
using WpfTextBlock = System.Windows.Controls.TextBlock;

namespace NOMAD.MissionPlanner
{
    // The first use of code, a font or a drawing reads it from the disk and compiles it. On a busy disk the first
    // follow badge stopped the UI thread for 2.6 s, and fly follow then stopped itself (video limit 0.5 s). So the
    // first player with controls draws all that a flight command draws one time, and compiles the code of the commands,
    // on its own thread, while the operator sets up the video. No command starts before that is complete. It changes no
    // player.
    public partial class EmbeddedVideoPlayer
    {
        private const string FlightLoading = "NOMAD still loads its flight display. Try again in some seconds.";
        private static readonly Lazy<Task> FlightDisplay = new Lazy<Task>(LoadFlightDisplay);

        // Completes also after a fault, which the operator sees: the commands then load what they need on first use.
        internal static Task FlightReady => FlightDisplay.Value;

        private static bool Skip(string part) => (Environment.GetEnvironmentVariable("NOMAD_SKIP") ?? "").Contains(part);

        private static Task LoadFlightDisplay()
        {
            var loaded = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            var clock = Stopwatch.StartNew();
            var thread = new Thread(() =>
            {
                // Each part has its own guard, so that a fault in one does not stop the others. The drawing comes first,
                // because it stopped the UI thread for the longest time.
                Guard.Try("Load of the flight display", RehearseDrawing, Guard.Notify);
                if (!Skip("status")) { Guard.Try("Load of the status line", RehearseStatus, Guard.Notify); }
                if (!Skip("fault")) { Guard.Try("Load of the fault report", RehearseFault, Guard.Notify); }
                foreach (var type in CommandTypes)
                { Guard.Try("Load of " + type.Name, () => Compile(type), Guard.Notify); }
                Guard.Try("End of the flight display load", Dispatcher.CurrentDispatcher.InvokeShutdown, Guard.LogOnly);
                // This line also starts the log here, if it is the first one: the start needs 2 to 3 ms.
                if (!Skip("log")) Log.Info("Flight display loaded in " + clock.ElapsedMilliseconds + " ms");
                loaded.SetResult(true);
            }) { IsBackground = true, Name = "NOMAD first use" };
            thread.SetApartmentState(ApartmentState.STA); // WPF elements need it.
            if (!Guard.Try("Load of the flight display", () => thread.Start(), Guard.Notify)) { loaded.SetResult(true); }
            return loaded.Task;
        }

        // The code that runs between the start of a flight command and its end.
        private static readonly Type[] CommandTypes =
        {
            typeof(EmbeddedVideoPlayer), typeof(TargetFollowController), typeof(TargetFollowLaw),
            typeof(TargetVelocityEstimate), typeof(PlannedGoToController), typeof(PlannedGoToLaw), typeof(PathPlanner),
            typeof(VelocityResponse), typeof(AircraftMotion), typeof(FollowRoute), typeof(FollowPreflight),
            typeof(FlightCommand), typeof(LatestSender), typeof(OutputController), typeof(ObstacleMemory),
            typeof(GroundProjection),
        };

        // Compiles the methods of a type and of its nested types, without a call.
        private static void Compile(Type outer)
        {
            const BindingFlags Declared = BindingFlags.Static | BindingFlags.Instance | BindingFlags.Public |
                BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
            foreach (var type in outer.GetNestedTypes(Declared).Append(outer))
            {
                if (type.ContainsGenericParameters) { continue; }
                foreach (var method in type.GetMethods(Declared).Cast<MethodBase>().Concat(type.GetConstructors(Declared)))
                {
                    if (!method.IsAbstract && !method.ContainsGenericParameters)
                    { RuntimeHelpers.PrepareMethod(method.MethodHandle); }
                }
            }
        }

        // A pole 12 m north of the aircraft, seen by three scans; the goal is 30 m north, behind it.
        private static readonly VideoInputProfile RehearsalLens =
            new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        private static readonly GroundCameraEstimate RehearsalCamera = new GroundCameraEstimate(new object(), 45, 0, 50,
            0, -30, 0, 0, 1, "rehearsal", 0, 45, 0);

        private static ObstacleMemory RehearsalMap()
        {
            var points = Enumerable.Range(0, 5).Select(height => new[] { 12.2, .2, height - 2.0 }).ToList();
            var scan = new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], 12, 0, 0,
                points.Select(point => point[0]).ToArray(), points.Select(point => point[1]).ToArray(),
                points.Select(point => point[2]).ToArray())
            { Hits = points.Select(point => true).ToArray(), Ground = points.Select(point => false).ToArray() };
            var map = new ObstacleMemory();
            for (int number = 0; number < ObstacleMemory.ConfirmScans; number++)
            { map.Integrate(RehearsalCamera, scan, 1 + number * .2); }
            return map;
        }

        // A stop shows its cause in the status line, which cuts a long text. The first cut in the program read the font
        // from the disk and stopped the UI thread for 0.3 s, so the obstacle points came back late. The text looks as
        // in VideoStatusView.xaml.
        private static void RehearseStatus()
        {
            var status = new WpfTextBlock { FontFamily = WpfTheme.Font, FontSize = 12, Text = Letters,
                TextTrimming = System.Windows.TextTrimming.CharacterEllipsis };
            status.Measure(new System.Windows.Size(200, 40));
            status.Arrange(new System.Windows.Rect(0, 0, 200, 40));
            new Media.Imaging.RenderTargetBitmap(200, 40, 96, 96, Media.PixelFormats.Pbgra32).Render(status);
        }

        // The first fault in the program reads the code for errors, their texts and the symbols of NOMAD from the disk.
        // This one stays here: no log, notification or count gets it.
        private static void RehearseFault()
        {
            object nothing = null;
            try { nothing.GetHashCode(); }
            catch (NullReferenceException error) { error.ToString(); }
        }

        private static readonly string Letters =
            new string(Enumerable.Range(' ', '~' - ' ' + 1).Select(code => (char)code).ToArray()) + "°·";

        // The overlay texts, the planned path and the obstacle columns, drawn and rendered to a bitmap in memory. WPF
        // keeps fonts and glyphs for all threads.
        private static void RehearseDrawing()
        {
            var surface = new VideoSurface(null);
            var image = new Size(640, 360);
            var area = new RectangleF(PointF.Empty, image);
            var visual = new Media.DrawingVisual();
            using (var graphics = visual.RenderOpen())
            {
                foreach (var brush in new[] { WpfTheme.Info, WpfTheme.Warning, WpfTheme.Error })
                { DrawLabel(surface, graphics, Letters, brush, 320, 8, .5, 0, area); }
                var path = new List<double[]> { new[] { 0.0, 0.0 }, new[] { 10.0, 4.0 }, new[] { 30.0, 0.0 } };
                DrawRoute(graphics, new FollowRoute(RehearsalCamera.Epoch, 0, 0, path, 1), RehearsalMap(), 1.6,
                    RehearsalCamera, RehearsalLens, image, area);
                DrawCells(graphics, CellImage(new int[4], 2, 2), area, Media.BitmapScalingMode.NearestNeighbor);
                graphics.DrawLine(CrosshairPen, At(0, 0), At(9, 9));
            }
            new Media.Imaging.RenderTargetBitmap(image.Width, image.Height, 96, 96, Media.PixelFormats.Pbgra32)
                .Render(visual);
        }
    }
}
