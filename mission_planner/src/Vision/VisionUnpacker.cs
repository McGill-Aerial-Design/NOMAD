// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // Unpacks a vision file of the worker. scripts/build/VisionPacker.cs describes the format and writes the files.
    // LZMS unpacks some damaged data without an error, so the caller must compare the SHA-256. No number in the packed
    // file decides how much memory this takes: the size of the unpacked file is pinned.
    internal static class VisionUnpacker
    {
        private const int PartBytes = 8 << 20, BlockBytes = 1 << 20;
        private const uint Lzms = 5;

        // Writes the file and returns its SHA-256. It looks for a cancel before it unpacks a part and before
        // each MB that it reads or writes, because the worker stops when a cancel takes more than 2 s. Each part starts
        // the budget of the operation again: the first selection after an update has 5 s, and a slow PC can need more.
        internal static string Unpack(Stream packed, string path, string name, int size, CancellationToken token)
        {
            IntPtr decompressor = Open(name, Lzms);
            try
            {
                using (var hash = SHA256.Create())
                using (var output = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                {
                    var unpacked = new byte[Math.Min(size, PartBytes)];
                    var data = new byte[unpacked.Length + 65536];
                    var joined = new byte[unpacked.Length];
                    for (int left = size, count; left > 0; left -= count)
                    {
                        token.ThrowIfCancellationRequested();
                        count = Math.Min(left, PartBytes);
                        int length = Fill(packed, data, 5, token) ? BitConverter.ToInt32(data, 0) : 0, stride = data[4];
                        if (length < 1 || length > data.Length || (stride != 1 && stride != 2 && stride != 4) ||
                            !Fill(packed, data, length, token))
                        { throw new InvalidDataException(MediaWire.VisionFileDamaged(name)); }
                        // Windows gives error 605 for damaged data, but also other errors, for example without free memory.
                        if (!Decompress(decompressor, data, (UIntPtr)length, unpacked, (UIntPtr)count, out var written))
                        {
                            throw new InvalidDataException(
                                MediaWire.VisionFileNotUnpacked(name, Marshal.GetLastWin32Error()));
                        }
                        if (written != (UIntPtr)count)
                        { throw new InvalidDataException(MediaWire.VisionFileDamaged(name)); }
                        Join(unpacked, joined, count, stride);
                        for (int offset = 0; offset < count; offset += BlockBytes)
                        {
                            token.ThrowIfCancellationRequested();
                            int some = Math.Min(BlockBytes, count - offset);
                            hash.TransformBlock(joined, offset, some, null, 0);
                            output.Write(joined, offset, some);
                        }
                        NativeProgress.Touch();
                    }
                    if (packed.Position < packed.Length) { throw new InvalidDataException(MediaWire.VisionFileDamaged(name)); }
                    hash.TransformFinalBlock(data, 0, 0);
                    return VisionModelProfile.Hex(hash.Hash);
                }
            }
            finally { CloseDecompressor(decompressor); }
        }

        internal static IntPtr Open(string name, uint algorithm)
        {
            try { if (CreateDecompressor(algorithm, IntPtr.Zero, out var decompressor)) { return decompressor; } }
            // Windows 7 has a cabinet.dll without these functions.
            catch (Exception error) when (error is DllNotFoundException || error is EntryPointNotFoundException)
            { throw new InvalidOperationException(MediaWire.LzmsRequired); }
            throw new InvalidOperationException(MediaWire.VisionFileNotUnpacked(name, Marshal.GetLastWin32Error()));
        }

        // The packed file is a resource, thus a mapped file: a read can wait for the disk. .NET copies more than 2 KB with
        // native code, and only then a garbage collection does not wait too. So do not read in small blocks.
        private static bool Fill(Stream input, byte[] buffer, int count, CancellationToken token)
        {
            int done = 0;
            for (int read = 1; done < count && read > 0; done += read)
            {
                token.ThrowIfCancellationRequested();
                read = input.Read(buffer, done, Math.Min(BlockBytes, count - done));
            }
            return done == count;
        }

        // Puts the bytes back that the packer moved: it writes the first bytes of all numbers, then the second bytes.
        private static void Join(byte[] split, byte[] part, int count, int stride)
        {
            int next = 0, whole = count - count % stride;
            for (int first = 0; first < stride; first++)
            { for (int index = first; index < whole; index += stride) { part[index] = split[next++]; } }
            Buffer.BlockCopy(split, whole, part, whole, count - whole);
        }

        [DllImport("cabinet.dll", SetLastError = true), DefaultDllImportSearchPaths(DllImportSearchPath.System32)]
        private static extern bool CreateDecompressor(uint algorithm, IntPtr allocation, out IntPtr decompressor);
        [DllImport("cabinet.dll", SetLastError = true), DefaultDllImportSearchPaths(DllImportSearchPath.System32)]
        private static extern bool Decompress(IntPtr decompressor, byte[] data, UIntPtr size, byte[] unpacked,
            UIntPtr capacity, out UIntPtr count);
        [DllImport("cabinet.dll"), DefaultDllImportSearchPaths(DllImportSearchPath.System32)]
        private static extern bool CloseDecompressor(IntPtr decompressor);
    }
}
#endif
