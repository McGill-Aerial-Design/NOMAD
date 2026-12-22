// SPDX-License-Identifier: Apache-2.0
using System;
using System.ComponentModel;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading.Tasks;

// Packs one vision file for the media worker with LZMS from cabinet.dll. VisionUnpacker.cs reads the result.
// A packed file is a list of parts: the byte count of the LZMS data (4 bytes), the stride (1 byte) and the data.
// Each part unpacks to PartBytes bytes, the last one to the rest. The file does not contain its unpacked size.
// Windows PowerShell 5.1 compiles this file as C# 5 (prepare_vision.ps1).
public static class VisionPacker
{
    // The worker looks for a cancel between two parts. A slow PC took 0.5 s for a part of 8 MB and 1.3 s for 16 MB, and the
    // limit is 2 s. Parts of 16 MB save only 0.2 MB in all.
    private const int PartBytes = 8 << 20;
    private const uint Lzms = 5;
    // A stride of 4 puts the first bytes of all 4-byte numbers together, then the second bytes. This is better for model
    // weights. LZMS also has its own block size: 0 is the small Windows default, which is better for data that does not
    // become smaller. Each part gets its own best values, so a new input needs no new setting.
    private static readonly int[] Strides = { 1, 2, 4 };
    private static readonly uint[] Blocks = { 0, PartBytes };

    public static void Pack(string source, string target)
    {
        byte[] bytes = File.ReadAllBytes(source);
        var parts = new Part[(bytes.Length + PartBytes - 1) / PartBytes];
        Parallel.For(0, parts.Length, index =>
        {
            var data = new byte[Math.Min(PartBytes, bytes.Length - index * PartBytes)];
            Buffer.BlockCopy(bytes, index * PartBytes, data, 0, data.Length);
            // A fast gzip finds the best stride: for the files of 2026, it loses only 21 KB of 150 MB against tries with LZMS.
            int stride = Strides.OrderBy(value => GzipLength(Split(data, value))).First();
            byte[] split = Split(data, stride);
            var tries = new byte[Blocks.Length][];
            Parallel.For(0, tries.Length, block => tries[block] = Compress(split, Blocks[block]));
            parts[index] = new Part { Stride = (byte)stride, Data = tries.OrderBy(packed => packed.Length).First() };
        });
        // A stopped build must not leave a part of a file under the final name.
        string temporary = target + ".tmp";
        using (var output = new BinaryWriter(File.Create(temporary)))
        { foreach (Part part in parts) { output.Write(part.Data.Length); output.Write(part.Stride); output.Write(part.Data); } }
        File.Delete(target);
        File.Move(temporary, target);
    }

    private struct Part { internal byte Stride; internal byte[] Data; }

    private static long GzipLength(byte[] data)
    {
        using (var packed = new MemoryStream())
        {
            using (var gzip = new GZipStream(packed, CompressionLevel.Fastest, true)) { gzip.Write(data, 0, data.Length); }
            return packed.Length;
        }
    }

    private static byte[] Split(byte[] part, int stride)
    {
        var split = new byte[part.Length];
        int next = 0, whole = part.Length - part.Length % stride;
        for (int first = 0; first < stride; first++)
        { for (int index = first; index < whole; index += stride) { split[next++] = part[index]; } }
        Buffer.BlockCopy(part, whole, split, whole, part.Length - whole);
        return split;
    }

    private static byte[] Compress(byte[] data, uint block)
    {
        IntPtr compressor;
        if (!CreateCompressor(Lzms, IntPtr.Zero, out compressor)) { throw new Win32Exception(); }
        try
        {
            // 1 = COMPRESS_INFORMATION_CLASS_BLOCK_SIZE.
            if (block != 0 && !SetCompressorInformation(compressor, 1, ref block, (UIntPtr)4)) { throw new Win32Exception(); }
            var packed = new byte[data.Length + 65536];
            UIntPtr count;
            if (!Compress(compressor, data, (UIntPtr)data.Length, packed, (UIntPtr)packed.Length, out count))
            { throw new Win32Exception(); }
            Array.Resize(ref packed, (int)count);
            return packed;
        }
        finally { CloseCompressor(compressor); }
    }

    [DllImport("cabinet.dll", SetLastError = true)]
    private static extern bool CreateCompressor(uint algorithm, IntPtr allocation, out IntPtr compressor);
    [DllImport("cabinet.dll", SetLastError = true)]
    private static extern bool SetCompressorInformation(IntPtr compressor, int kind, ref uint value, UIntPtr size);
    [DllImport("cabinet.dll", SetLastError = true)]
    private static extern bool Compress(IntPtr compressor, byte[] data, UIntPtr size, byte[] packed, UIntPtr capacity,
        out UIntPtr count);
    [DllImport("cabinet.dll")]
    private static extern bool CloseCompressor(IntPtr compressor);
}
