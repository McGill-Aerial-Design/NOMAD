// SPDX-License-Identifier: Apache-2.0
using System;
using System.ComponentModel;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Windows.Media.Imaging;
using Int32Rect = System.Windows.Int32Rect;

namespace NOMAD.MissionPlanner
{
    // A file that is complete or is not there. It never replaces a file.
    internal static class NewFile
    {
        internal static void Write(string path, Action<Stream> write)
        {
            bool created = false, complete = false;
            try
            {
                using (var output = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                { created = true; write(output); }
                complete = true;
            }
            finally { if (created && !complete) { Remove(path); } }
        }

        // Through the memory: GDI+ gives "generic error" for a full disk, and the write below gives the real cause.
        // The complete PNG is in the managed memory for a short time. That is accepted for one picture for each click.
        internal static void WritePng(string path, Bitmap picture)
        {
            using (var png = new MemoryStream())
            {
                picture.Save(png, ImageFormat.Png);
                Write(path, png.WriteTo);
            }
        }

        // A frozen Bgr32 picture of the screen: any thread can write it. Not with a WPF encoder: that makes a dispatcher
        // for the thread, and Windows keeps its window class after the thread ends.
        internal static void WritePng(string path, BitmapSource picture)
        {
            using (var copy = new Bitmap(picture.PixelWidth, picture.PixelHeight, PixelFormat.Format32bppRgb))
            {
                var bits = copy.LockBits(new Rectangle(Point.Empty, copy.Size), ImageLockMode.WriteOnly, copy.PixelFormat);
                try { picture.CopyPixels(Int32Rect.Empty, bits.Scan0, bits.Stride * bits.Height, bits.Stride); }
                finally { copy.UnlockBits(bits); }
                WritePng(path, copy);
            }
        }

        // The first error goes to the caller, so an error of this goes only to the log.
        internal static void Remove(string path) => Guard.Try("Remove partial file", () => File.Delete(path), Guard.LogOnly);

        // The status line can cut the cause at its end, so the operator also gets it in a notification.
        internal static void Notify(string name, Exception error) => Guard.NotifyClick(name, new IOException(Cause(error)));

        // For the operator: why the file is not there, without its path. The log has the full error.
        internal static string Cause(Exception error)
        {
            bool windows = (error is IOException || error is UnauthorizedAccessException) && (uint)error.HResult >> 16 == 0x8007;
            return windows ? new Win32Exception(error.HResult & 0xFFFF).Message : error.Message;
        }
    }
}
