# SPDX-License-Identifier: Apache-2.0
# Every case uses a fresh CLR so static profile/log paths cannot leak between cases.
param([ValidateSet('', 'thread', 'default', 'custom', 'invalid')][string]$Case = '', [string]$OutputDirectory = '')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
if (!$Case) {
    $attempt = Join-Path $root ('build/tests/storage/attempt-' + [Guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory -Path $attempt -Force | Out-Null
    $windowsPowerShell = Join-Path $env:WINDIR 'System32/WindowsPowerShell/v1.0/powershell.exe'
    foreach ($name in @('thread', 'default', 'custom', 'invalid')) {
        & $windowsPowerShell -NoProfile -ExecutionPolicy Bypass -File $PSCommandPath -Case $name -OutputDirectory $attempt
        if ($LASTEXITCODE -ne 0) { throw "Native storage case failed: $name" }
    }
    # A crash must keep the last log lines. This child is a program of its own, because PowerShell handles an
    # unhandled exception in its own way. It logs 200 lines while the disk is blocked, then a thread throws.
    $crashProgram = Join-Path $attempt 'LogCrash.exe'
    Add-Type -OutputType ConsoleApplication -OutputAssembly $crashProgram -TypeDefinition @'
using System; using System.IO; using System.Reflection; using System.Runtime.InteropServices; using System.Threading;
public static class LogCrash
{
    [DllImport("kernel32.dll")] private static extern uint SetErrorMode(uint mode);
    public static void Main(string[] args)
    {
        SetErrorMode(3); // No error report window.
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string path = Path.Combine(args[0], new AssemblyName(request.Name).Name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        Assembly.LoadFrom(Path.Combine(args[0], "MissionPlanner.Utilities.dll")).GetType("MissionPlanner.Utilities.Settings")
            .GetField("CustomUserDataDirectory").SetValue(null, args[2]);
        Type log = Assembly.LoadFrom(args[1]).GetType("NOMAD.MissionPlanner.Log", true);
        object file = log.GetField("_fileLock", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        ManualResetEvent held = new ManualResetEvent(false), crashed = new ManualResetEvent(false);
        new Thread(() => { lock (file) { held.Set(); crashed.WaitOne(); } }) { IsBackground = true }.Start();
        held.WaitOne();
        // The disk works again only when the crash starts, so every line still waits at that time.
        AppDomain.CurrentDomain.UnhandledException += (sender, fault) => crashed.Set();
        for (int line = 0; line < 200; line++)
        { log.GetMethod("Info").Invoke(null, new object[] { "Owned crash line " + line }); }
        new Thread(() => { throw new InvalidOperationException("Owned crash"); }).Start();
        Thread.Sleep(20000);
    }
}
'@
    $crash = Start-Process $crashProgram -PassThru -Wait -WindowStyle Hidden -ArgumentList (@(
        (Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'),
        (Join-Path $root 'mission_planner/src/bin/Release/NOMADPlugin.dll'),
        (Join-Path $attempt 'crash')) | ForEach-Object { '"' + $_ + '"' })
    if ($crash.ExitCode -ne -532462766) { throw "The crash program did not end with its exception: $($crash.ExitCode)" }
    $crashLog = Get-ChildItem -LiteralPath (Join-Path $attempt 'crash') -Recurse -Filter nomad.log
    $kept = @(if ($crashLog) { Get-Content -LiteralPath $crashLog.FullName | Where-Object { $_ -match 'Owned crash line' } })
    if ($kept.Count -ne 200 -or $kept[-1] -notmatch 'Owned crash line 199$') {
        throw "The log lost lines at a crash: $($kept.Count) of 200 were written."
    }
    Write-Output 'PASS a crash keeps every waiting log line'
    Write-Output 'PASS native host default/custom/invalid NOMAD storage'
    return
}
$hostRoot = Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
[AppDomain]::CurrentDomain.add_AssemblyResolve((New-HostAssemblyResolver $hostRoot))
if ($Case -eq 'thread') {
    # The log of the plugin writes on its own thread, and .NET can ask for a library there.
    Add-Type -TypeDefinition @'
using System; using System.IO; using System.Reflection; using System.Threading;
public static class LibraryOnThread
{
    // Only the handler can find the first library. No one can find the second.
    public static bool Works()
    {
        bool found = false, missing = false;
        var thread = new Thread(() =>
        {
            try { found = Assembly.Load("MissionPlanner.Utilities") != null; } catch (FileNotFoundException) { }
            try { Assembly.Load("Nomad.Missing"); } catch (FileNotFoundException) { missing = true; }
        });
        thread.Start(); thread.Join();
        return found && missing;
    }
}
'@
    if (![LibraryOnThread]::Works()) { throw 'The handler did not answer correctly on a thread without PowerShell.' }
    Write-Output 'PASS a thread without PowerShell can ask for a library'
    return
}
[Reflection.Assembly]::LoadFrom((Join-Path $hostRoot 'MissionPlanner.Utilities.dll')) | Out-Null
$custom = Join-Path $OutputDirectory 'custom'
[MissionPlanner.Utilities.Settings]::CustomUserDataDirectory = switch ($Case) {
    'default' { '' }
    'custom' { $custom }
    'invalid' { 'relative-storage-must-not-be-used' }
}
$plugin = [Reflection.Assembly]::LoadFrom((Join-Path $root 'mission_planner/src/bin/Release/NOMADPlugin.dll'))
$storage = $plugin.GetType('NOMAD.MissionPlanner.NOMADStorage', $true)
$flags = [Reflection.BindingFlags]'Static,NonPublic'
$directory = $storage.GetProperty('PluginsDirectory', $flags)
if ($Case -eq 'default') {
    $expected = Join-Path ([Environment]::GetFolderPath('LocalApplicationData')) 'Mission Planner/plugins'
    if ($directory.GetValue($null) -cne $expected) { throw 'Default operator storage path changed.' }
    Write-Output 'PASS default path only; no operator profile or log opened'
    return
}
if ($Case -eq 'invalid') {
    $rejected = $false
    try { $directory.GetValue($null) | Out-Null } catch {
        if ($_.Exception.ToString().Contains('must be absolute')) { $rejected = $true } else { throw }
    }
    if (!$rejected) { throw 'Relative custom root was accepted or fell back.' }
    $profilesType = $plugin.GetType('NOMAD.MissionPlanner.NOMADProfiles', $true)
    $rejected = $false
    try { [Activator]::CreateInstance($profilesType) | Out-Null } catch {
        if ($_.Exception.ToString().Contains('must be absolute')) { $rejected = $true } else { throw }
    }
    if (!$rejected) { throw 'Profiles accepted invalid custom storage.' }
    $log = $plugin.GetType('NOMAD.MissionPlanner.Log', $true)
    $log.GetMethod('Info').Invoke($null, [object[]]@('Rejected storage test')) | Out-Null
    $clock = [Diagnostics.Stopwatch]::StartNew()
    while ($log.GetField('_refused', $flags).GetValue($null) -eq 0 -and $clock.ElapsedMilliseconds -lt 5000) { Start-Sleep -Milliseconds 20 }
    if ($log.GetMethod('Flush', $flags).Invoke($null, [object[]]@(0))) { throw 'Logger wrote a line without a valid root.' }
    if ($log.GetField('_refused', $flags).GetValue($null) -eq 0 -or $null -ne $log.GetField('_logPath', $flags).GetValue($null)) {
        throw 'Logger did not stop before selecting an operator fallback.'
    }
    Write-Output 'PASS invalid explicit root rejected before operator fallback'
    return
}
$nativeData = [IO.Path]::GetFullPath([MissionPlanner.Utilities.Settings]::GetUserDataDirectory())
if (!$nativeData.StartsWith($custom + '\', [StringComparison]::OrdinalIgnoreCase)) { throw 'Native user data escaped the owned root.' }
$expected = Join-Path $nativeData 'plugins'
if ($directory.GetValue($null).TrimEnd('\') -cne $expected) { throw 'Native custom storage root was not used.' }
$configType = $plugin.GetType('NOMAD.MissionPlanner.NOMADConfig', $true)
$profilesType = $plugin.GetType('NOMAD.MissionPlanner.NOMADProfiles', $true)
$config = [Activator]::CreateInstance($configType)
$config.AircraftName = 'Owned first profile'
$profiles = $profilesType.GetConstructor([type[]]@($configType)).Invoke([object[]]@($config))
$profiles.Save()
$profiles.Selected.Config.AircraftName = 'Owned second profile'
$profiles.Save()
$file = Join-Path $expected 'nomad_aircraft_profiles.json'
if (!(Test-Path -LiteralPath $file) -or !(Test-Path -LiteralPath ($file + '.bak'))) { throw 'Custom primary/backup missing.' }
$loaded = $profilesType.GetMethod('Load').Invoke($null, $null)
if ($loaded.Selected.Config.AircraftName -cne 'Owned second profile') { throw 'Custom profile load did not round trip.' }
if (!(Get-Content -LiteralPath ($file + '.bak') -Raw).Contains('Owned first profile')) { throw 'Backup did not retain preceding profile.' }
$log = $plugin.GetType('NOMAD.MissionPlanner.Log', $true)
$log.GetMethod('Info').Invoke($null, [object[]]@('Owned native storage check')) | Out-Null
if (!$log.GetMethod('Flush', $flags).Invoke($null, [object[]]@(5000))) { throw 'Logger did not finish.' }
$logPath = Join-Path $expected 'NOMAD/nomad.log'
if (!(Test-Path -LiteralPath $logPath) -or !(Get-Content -LiteralPath $logPath -Raw).Contains('Owned native storage check')) {
    throw 'Logger escaped or failed to use native custom storage.'
}
[IO.File]::WriteAllText($logPath + '.old', 'Previous log generation')
[IO.File]::WriteAllText($logPath, [string]::new([char]'x', 5 * 1024 * 1024 + 1))
$log.GetMethod('Info').Invoke($null, [object[]]@('After in-session rollover')) | Out-Null
if (!$log.GetMethod('Flush', $flags).Invoke($null, [object[]]@(5000))) { throw 'Logger did not finish.' }
if ((Get-Item -LiteralPath ($logPath + '.old')).Length -ne 5 * 1024 * 1024 + 1 -or
    (Get-Item -LiteralPath $logPath).Length -gt 1024 -or
    !(Get-Content -LiteralPath $logPath -Raw).Contains('After in-session rollover')) {
    throw 'Logger did not rotate an oversized log during the same session.'
}
Write-Output 'PASS actual custom profile save/load/backup and native logger'
