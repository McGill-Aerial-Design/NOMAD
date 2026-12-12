# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The NOMAD Authors
# ============================================================
# Core boundary gate for the Mission Planner plugin
# ============================================================
# Compiles the core sources ALONE against base class libraries only.
# /noconfig stops csc.rsp from adding System.Drawing, WinForms and others.
# A core file must not use Mission Planner, WinForms, WPF, GMap, MAVLink,
# Newtonsoft, OpenCvSharp, ONNX, System.Drawing or native imports.
# See "Core boundary" in docs/architecture.md.
#
# Usage: pixi run test-plugin-core
# Exits non-zero and names the file that breaks the boundary.
# ============================================================

$ErrorActionPreference = 'Stop'
$repoRoot = Resolve-Path (Join-Path $PSScriptRoot '..\..')
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
$csc = Find-RoslynCompiler

# The core set, relative to mission_planner/src. Add a file only when it compiles here.
$core = @(
    'Control/FollowPreflight.cs',
    'Control/GimbalCommand.cs',
    'Control/PathPlanner.cs',
    'Control/PlannedGoTo.cs',
    'Control/TargetFollowLaw.cs',
    'Control/TerminationGesture.cs',
    'Input/GimbalInputState.cs',
    'Mapping/DepthObstacleScan.cs',
    'Mapping/FramePose.cs',
    'Mapping/GeoCluster.cs',
    'Mapping/GeoMath.cs',
    'Mapping/GroundGrid.cs',
    'Mapping/ObstacleMemory.cs',
    'Media/VideoStreamAddress.cs',
    'Notifications/AltitudeCallout.cs',
    'Plugin/MissionPlannerVersion.cs',
    'Survey/Task1Survey.cs',
    'Telemetry/AltitudeUnits.cs'
)
$references = @('/r:System.dll', '/r:System.Core.dll', '/r:System.Numerics.dll')

$src = Join-Path $repoRoot 'mission_planner/src'
$sources = $core | ForEach-Object { [IO.Path]::GetFullPath((Join-Path $src $_)) }
$broken = @()
foreach ($i in 0..($core.Count - 1)) {
    if (!(Test-Path -LiteralPath $sources[$i] -PathType Leaf)) { $broken += "$($core[$i]): file not found" }
    elseif (Select-String -LiteralPath $sources[$i] -Pattern 'DllImport' -SimpleMatch -Quiet) {
        $broken += "$($core[$i]): uses DllImport (native library)"
    }
}

$outDir = Join-Path $repoRoot 'build/tests/core'
New-Item -ItemType Directory -Force $outDir | Out-Null
if ($broken.Count -eq 0) {
    Write-Host "Compiling $($core.Count) core sources with base class libraries only..." -ForegroundColor Yellow
    $output = & $csc /nologo /noconfig /fullpaths /target:library /langversion:latest @references `
        "/out:$(Join-Path $outDir 'NOMADCore.dll')" @sources 2>&1 | ForEach-Object { "$_" }
    $compiled = $LASTEXITCODE -eq 0
    $seen = @{}
    foreach ($line in $output) {
        if ($line -notmatch '^(.+?\.cs)\(\d+,\d+\): error (.+)$') { continue }
        $file = $Matches[1]
        if ($file.StartsWith($src, [StringComparison]::OrdinalIgnoreCase)) { $file = $file.Substring($src.Length + 1) }
        $file = $file.Replace('\', '/')
        if (!$seen.ContainsKey($file)) { $seen[$file] = $true; $broken += "${file}: $($Matches[2])" }
    }
    if (!$compiled -and $broken.Count -eq 0) { $broken += "csc failed: $($output -join ' ')" }
}

if ($broken.Count -gt 0) {
    foreach ($item in $broken) { Write-Host "Core boundary broken: $item" -ForegroundColor Red }
    Write-Host 'Remove the forbidden dependency, or remove the file from the core list and docs.' -ForegroundColor Red
    exit 1
}
Write-Host "Core boundary holds: $($core.Count) sources compile alone." -ForegroundColor Green
