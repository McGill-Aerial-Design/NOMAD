// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Runtime.CompilerServices;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    internal static class VisualTrackerFactory
    {
        private static readonly object CodeGate = new object();
        private static bool _codeLoaded;
        // The worker writes it to its log.
        internal static Action<string> LoadNotice = text => { };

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
        // (3.8 s measured). So the trackers follow drawings here, where the load has 120 s. Both modes load together,
        // because a load at the first selection of the other mode takes longer than its image stays valid (0.5 s).
        private static void LoadCode(CancellationToken token)
        {
            using (WorkerGate.Enter(CodeGate, token))
            {
                if (_codeLoaded) { return; }
                Prepare(VisualTrackingMode.Object, false, token);
                // Without a clear object, the Object tracker uses its second method and does not verify the target.
                Prepare(VisualTrackingMode.Object, true, token);
                Prepare(VisualTrackingMode.Area, true, token);
                _codeLoaded = true;
            }
        }

        // The operator can track also when a tracker does not take its drawing. The log says it, because the first
        // selection can then be slow.
        private static void Prepare(VisualTrackingMode mode, bool textured, CancellationToken token)
        {
            string problem;
            try
            {
                var third = FollowDrawing(mode, textured, token)[2];
                problem = third.Found || mode == VisualTrackingMode.Object && textured ? null : third.State + ", " + third.Status;
            }
            catch (SelectionRefusedException error) { problem = error.Message; }
            if (problem != null) { LoadNotice("The " + mode + " tracker did not verify the drawing of its load: " + problem); }
        }

        // A target, a camera turn, a lost target and a search. The third match in a row verifies the target. Returns each
        // result, for the vision tests.
        internal static List<VisualTrackingResult> FollowDrawing(VisualTrackingMode mode, bool textured, CancellationToken token)
        {
            var results = new List<VisualTrackingResult>();
            using (var drawing = Drawing(textured))
            using (var blank = new Bitmap(drawing.Width, drawing.Height))
            using (var tracker = CreateLoaded(mode))
            {
                void Update(Bitmap image, VisualFrameContext context = default) => results.Add(tracker.Update(image, token, context));
                tracker.Initialize(drawing, DrawnTarget, token);
                for (int frame = 0; frame < 3; frame++) { Update(drawing); }
                Update(drawing, new VisualFrameContext(new PointF(6, 0)));
                Update(blank);
                Update(drawing, new VisualFrameContext(null, true));
                for (int frame = 0; frame < 2; frame++) { Update(drawing); }
            }
            return results;
        }

        private static RectangleF DrawnTarget = new RectangleF(660, 330, 540, 420);

        // The Area tracker needs texture in the complete picture. The Object tracker needs a target that is different from
        // its ground.
        private static Bitmap Drawing(bool textured)
        {
            var drawing = new Bitmap(1920, 1080);
            var place = textured ? new Rectangle(Point.Empty, drawing.Size) : Rectangle.Round(DrawnTarget);
            var random = new Random(173);
            using (var graphics = Graphics.FromImage(drawing))
            {
                graphics.Clear(Color.FromArgb(40, 40, 40));
                graphics.SetClip(place);
                for (int index = 0; index < (textured ? 2200 : 600); index++)
                {
                    using (var brush = new SolidBrush(Color.FromArgb(random.Next(256), random.Next(256), random.Next(256))))
                    {
                        graphics.FillRectangle(brush, place.X + random.Next(place.Width), place.Y + random.Next(place.Height),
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
