# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The NOMAD Authors
#
# Runs each registered video case alone, in its own process, and lists the cases that fail alone.
# Build the harness first, for example with `pixi run test-plugin-video -Exact "start-stop and repeated stop"`.
param([string]$Filter = '', [int]$TimeoutSeconds = 300)

$ErrorActionPreference = 'Continue'
$repoRoot = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$exe = Join-Path $repoRoot 'mission_planner\tests\video\bin\VideoLifetimeTests.exe'
$mpDir = 'C:\Program Files (x86)\Mission Planner'
if (-not (Test-Path -LiteralPath $exe -PathType Leaf)) {
    Write-Host 'ERROR: Build the video harness with pixi run test-plugin-video first.' -ForegroundColor Red
    exit 1
}
$names = @(& $exe $mpDir --list | Where-Object { $_ -and $_.IndexOf($Filter, [StringComparison]::OrdinalIgnoreCase) -ge 0 })
$failed = @()
$out = [IO.Path]::GetTempFileName(); $err = [IO.Path]::GetTempFileName()
foreach ($name in $names) {
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $case = Start-Process -FilePath $exe -ArgumentList ('"{0}" --exact "{1}"' -f $mpDir, $name) -NoNewWindow -PassThru `
        -RedirectStandardOutput $out -RedirectStandardError $err
    $null = $case.Handle # Windows PowerShell 5.1 reports ExitCode only when the handle was read.
    # A hung case must not stop the sweep: it fails after the timeout.
    if (-not $case.WaitForExit($TimeoutSeconds * 1000)) { $case.Kill(); $case.WaitForExit(); $code = 'timeout' }
    else { $code = $case.ExitCode }
    if ($code -eq 0) { Write-Host ("passes alone ({0:n0} s): {1}" -f $clock.Elapsed.TotalSeconds, $name); continue }
    $failed += $name
    Write-Host ("FAILS ALONE ({0:n0} s, exit {1}): {2}" -f $clock.Elapsed.TotalSeconds, $code, $name) -ForegroundColor Red
    Get-Content $err, $out | Where-Object { $_ -match '^FAIL|Exception:' } | Select-Object -First 3 |
        ForEach-Object { Write-Host "  $_" }
}
Remove-Item $out, $err -ErrorAction SilentlyContinue
Write-Host ("Cases that fail alone: {0} of {1}" -f $failed.Count, $names.Count)
$failed | ForEach-Object { Write-Host "  $_" }
if ($failed.Count -ne 0) { exit 1 }
exit 0
