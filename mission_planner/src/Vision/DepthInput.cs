// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;

namespace NOMAD.MissionPlanner
{
    // The depth model input of a frame, in the plugin and the worker. The plugin sends a large frame at this size:
    // the worker would scale it the same way, and a 1920x1080 frame is 8 MB to copy to the worker (its input, 0.6 MB).
    internal static class DepthInput
    {
        internal const int Width = 518;

        // Model input height for an input width; it keeps the frame aspect. The ViT patch is 14 pixels.
        internal static int Height(Size image, int width = Width) =>
            Math.Max(140, Math.Min(518, (int)Math.Round(width * (double)image.Height / image.Width / 14) * 14));

        internal static Bitmap Scaled(Bitmap frame, int width, int height)
        {
            var scaled = new Bitmap(width, height, PixelFormat.Format24bppRgb);
            using (var graphics = Graphics.FromImage(scaled))
            {
                graphics.InterpolationMode = InterpolationMode.Bilinear;
                graphics.DrawImage(frame, new Rectangle(0, 0, width, height));
            }
            return scaled;
        }
    }
}
