# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The NOMAD Authors
#
# Measures the built plugin: package, startup, media worker, UI stalls and a soak. Never starts Mission Planner.
# Build the plugin first with `pixi run build-plugin-only`. Exits 1 when a section could not be measured.
param([double]$SoakMinutes = 2, [string]$Report = '')

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$plugin = Join-Path $root 'mission_planner\src\bin\Release\NOMADPlugin.dll'
if (-not (Test-Path -LiteralPath $plugin -PathType Leaf)) {
    Write-Host 'ERROR: Build NOMADPlugin.dll with pixi run build-plugin-only first.' -ForegroundColor Red
    exit 1
}
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
$csc = Find-RoslynCompiler
$mpDir = 'C:\Program Files (x86)\Mission Planner'
$output = Join-Path $root 'build\tests\perf'
New-Item -ItemType Directory -Force $output | Out-Null
# The plugin gives only this assembly name access to its internals.
$exe = Join-Path $output 'VideoLifetimeTests.exe'
$references = @("/r:$plugin", '/r:System.Drawing.dll', '/r:System.Windows.Forms.dll')
foreach ($name in @('MissionPlanner.exe', 'MissionPlanner.Controls.dll', 'MissionPlanner.Utilities.dll',
    'MissionPlanner.Comms.dll', 'MissionPlanner.ArduPilot.dll', 'MAVLink.dll', 'Interfaces.dll', 'Newtonsoft.Json.dll',
    'GMap.NET.Core.dll', 'GMap.NET.Drawing.dll', 'GMap.NET.WindowsForms.dll')) { $references += "/r:$mpDir\$name" }
$references += '/r:' + (Join-Path ${env:ProgramFiles(x86)} `
    'Reference Assemblies/Microsoft/Framework/.NETFramework/v4.8/Facades/netstandard.dll')
$references += Get-WpfTestReferences
& $csc /nologo /target:exe /optimize+ /langversion:latest "/out:$exe" `
    ("/win32manifest:" + (Join-Path $root 'mission_planner/tests/ui/host.manifest')) @references `
    (Join-Path $root 'mission_planner/tests/perf/*.cs')
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
if (-not $Report) { $Report = Join-Path $output "report-$stamp.json" }
$Report = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Report)
$work = Join-Path $output "run-$stamp"
New-Item -ItemType Directory $work | Out-Null
$minutes = $SoakMinutes.ToString([Globalization.CultureInfo]::InvariantCulture)
try { & $exe report $mpDir $plugin $work $Report $minutes; $code = $LASTEXITCODE }
finally { Remove-Item -LiteralPath $work -Recurse -Force -ErrorAction SilentlyContinue }
exit $code
