// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Drawing;
using System.Runtime.CompilerServices;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    internal static class VisualTrackerFactory
    {
        private static readonly object CodeGate = new object();
        private static bool _codeLoaded;

        internal static IVisualTracker Create(CancellationToken cancellationToken,
            VisualTrackingMode mode = VisualTrackingMode.Object, bool gpuObjectTracker = false)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (mode != VisualTrackingMode.Object && mode != VisualTrackingMode.Area)
            { throw new ArgumentOutOfRangeException(nameof(mode)); }
            if (gpuObjectTracker && mode == VisualTrackingMode.Object)
            {
                // Explicit choice: a failure is reported, never silently replaced by the CPU tracker.
                try { return CreateGpu(cancellationToken); }
                catch (Exception) when (cancellationToken.IsCancellationRequested)
                { throw new OperationCanceledException(cancellationToken); }
                catch (Exception error) when (!(error is OutOfMemoryException))
                { throw new InvalidOperationException("GPU Object tracker could not load: " + error.Message, error); }
            }
            try
            {
                VisionRuntime.EnsureOpenCvLoaded(cancellationToken);
                LoadCode(cancellationToken);
                return CreateLoaded(mode);
            }
            catch (Exception) when (cancellationToken.IsCancellationRequested)
            { throw new OperationCanceledException(cancellationToken); }
            catch (Exception error) when (!(error is OutOfMemoryException))
            { throw new InvalidOperationException("Visual tracker could not load. Windows x64 is required.", error); }
        }

        // Windows reads code from the disk at its first use. A tracking call has 2 s, and a disk can stop for longer
        // (3.8 s measured). So each tracker follows a drawing here, where the load has 120 s: a target, a camera
        // turn, a lost target and a search. The vision tests check that both trackers follow the drawing and lose it. Both modes load together, because a load at the first
        // selection of the other mode takes longer than its image stays valid (0.5 s).
        private static void LoadCode(CancellationToken token)
        {
            using (WorkerGate.Enter(CodeGate, token))
            {
                if (_codeLoaded) { return; }
                using (var drawing = Drawing())
                using (var blank = new Bitmap(drawing.Width, drawing.Height))
                {
                    foreach (var mode in new[] { VisualTrackingMode.Object, VisualTrackingMode.Area })
                    using (var tracker = CreateLoaded(mode))
                    {
                        tracker.Initialize(drawing, DrawnTarget, token);
                        // The third match in a row verifies the target.
                        for (int frame = 0; frame < 4; frame++) { tracker.Update(drawing, token); }
                        tracker.Update(drawing, token, new VisualFrameContext(new PointF(6, 0)));
                        tracker.Update(blank, token);
                        tracker.Update(drawing, token, new VisualFrameContext(null, true));
                    }
                }
                _codeLoaded = true;
            }
        }

        internal static readonly RectangleF DrawnTarget = new RectangleF(660, 330, 540, 420);

        // The Area tracker needs texture, and the Object tracker needs an object that is different from the ground.
        internal static Bitmap Drawing()
        {
            var drawing = new Bitmap(1920, 1080);
            var random = new Random(173);
            using (var graphics = Graphics.FromImage(drawing))
            {
                graphics.Clear(Color.FromArgb(40, 40, 40));
                graphics.SetClip(DrawnTarget);
                for (int index = 0; index < 600; index++)
                {
                    using (var brush = new SolidBrush(Color.FromArgb(random.Next(256), random.Next(256), random.Next(256))))
                    {
                        graphics.FillRectangle(brush, random.Next(640, 1200), random.Next(310, 750),
                            random.Next(9, 39), random.Next(9, 39));
                    }
                }
            }
            return drawing;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static IVisualTracker CreateGpu(CancellationToken token) =>
            new EfficientTamVisualTracker(VisionRuntime.EnsureTrackerModel(token), token);

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static IVisualTracker CreateLoaded(VisualTrackingMode mode) =>
            mode == VisualTrackingMode.Area ? (IVisualTracker)new AreaVisualTracker() : new ObjectVisualTracker();
    }
}

#else
// SPDX-License-Identifier: Apache-2.0
using System.Threading;
namespace NOMAD.MissionPlanner
{
    internal static class VisualTrackerFactory
    {
        internal static IVisualTracker Create(CancellationToken token, VisualTrackingMode mode = VisualTrackingMode.Object,
            bool gpuObjectTracker = false) => new MediaWorkerTracker(token, mode, gpuObjectTracker);
    }
}
#endif
