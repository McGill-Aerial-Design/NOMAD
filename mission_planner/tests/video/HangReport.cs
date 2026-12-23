// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.IO;
using System.Runtime.InteropServices;

// The managed stacks of all threads of a different process that no longer answers. A .NET Framework program cannot list
// its own managed threads. dbgeng.dll is a part of Windows and SOS.dll is a part of .NET Framework, so this needs no
// installation. The attach is not invasive: it stops the threads only while it reads.
internal static class HangReport
{
    // The positions of these methods in IDebugClient and IDebugControl, after the three of IUnknown.
    private const int AttachProcess = 9, EndSession = 23, OpenLogFile = 5, CloseLogFile = 6, Execute = 63, WaitForEvent = 90;
    private const uint NotInvasive = 1, Detach = 2, ToAllClients = 1;

    private delegate int NoValue(IntPtr self);
    private delegate int OneValue(IntPtr self, uint value);
    private delegate int TwoValues(IntPtr self, uint first, uint second);
    private delegate int AttachTo(IntPtr self, ulong server, uint process, uint flags);
    private delegate int OpenFile(IntPtr self, [MarshalAs(UnmanagedType.LPStr)] string path, int append);
    private delegate int Run(IntPtr self, uint output, [MarshalAs(UnmanagedType.LPStr)] string command, uint flags);

    internal static string Stacks(int process)
    {
        Guid clientId = new Guid("27fe5639-8407-4f47-8364-ee118fb08ac8");
        Guid controlId = new Guid("5182e668-105e-416e-ad92-24ef800424ba");
        Marshal.ThrowExceptionForHR(DebugCreate(ref clientId, out IntPtr client));
        Marshal.ThrowExceptionForHR(Marshal.QueryInterface(client, ref controlId, out IntPtr control));
        string path = Path.GetTempFileName();
        try
        {
            Marshal.ThrowExceptionForHR(Method<OpenFile>(control, OpenLogFile)(control, path, 0));
            Marshal.ThrowExceptionForHR(Method<AttachTo>(client, AttachProcess)(client, 0, (uint)process, NotInvasive));
            Marshal.ThrowExceptionForHR(Method<TwoValues>(control, WaitForEvent)(control, 0, 10000));
            var run = Method<Run>(control, Execute);
            // The threads with their states and locks, then each stack.
            foreach (string command in new[] { ".loadby sos clr", "!threads", "!syncblk", "~*e !clrstack" })
            { run(control, ToAllClients, command, 0); }
            Method<NoValue>(control, CloseLogFile)(control);
            Method<OneValue>(client, EndSession)(client, Detach);
            return File.ReadAllText(path);
        }
        finally { File.Delete(path); }
    }

    private static T Method<T>(IntPtr com, int position) =>
        Marshal.GetDelegateForFunctionPointer<T>(Marshal.ReadIntPtr(Marshal.ReadIntPtr(com), (3 + position) * IntPtr.Size));

    [DllImport("dbgeng.dll")] private static extern int DebugCreate(ref Guid id, out IntPtr client);
}
