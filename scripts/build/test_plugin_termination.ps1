# SPDX-License-Identifier: Apache-2.0
# Actual installed MP APIs, built product DLL and one owned synthetic loopback peer. Never installs or starts MP.
param([switch]$CompileOnly)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
$compiler = Find-RoslynCompiler
$hostRoot = Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'
$output = Join-Path $root 'build/tests/termination'
New-Item -ItemType Directory -Path $output -Force | Out-Null
# The end of one such subscription can remove a different one. See LinkPackets in docs/architecture.md.
$subscribers = Get-ChildItem (Join-Path $root 'mission_planner/src') -Recurse -Filter *.cs |
    Select-String -Pattern 'SubscribeToPacketType(' -SimpleMatch
if ($subscribers) { throw "Read packets through LinkPackets: $($subscribers -join '; ')" }
# A termination holds the write lock of Mission Planner while these readers run, so each one must take no lock for its frame.
# The two that are there have a case. Add a case for a new one, and then change this number.
$readers = @(Get-ChildItem (Join-Path $root 'mission_planner/src') -Recurse -Filter *.cs |
    Select-String -Pattern 'LinkPackets.Sent +=' -SimpleMatch)
if ($readers.Count -ne 2) { throw "Readers of LinkPackets.Sent without a case: $($readers -join '; ')" }
$plugin = Join-Path $root 'mission_planner/src/bin/Release/NOMADPlugin.dll'
$references = @('/r:System.Drawing.dll', '/r:System.Windows.Forms.dll', '/r:System.Xml.Linq.dll', "/r:$plugin")
foreach ($name in @('MissionPlanner.exe', 'MissionPlanner.ArduPilot.dll', 'MissionPlanner.Comms.dll',
    'MissionPlanner.Utilities.dll', 'MAVLink.dll', 'Interfaces.dll', 'Newtonsoft.Json.dll')) {
    $references += '/r:' + (Join-Path $hostRoot $name)
}
$references += '/r:' + (Join-Path ${env:ProgramFiles(x86)} 'Reference Assemblies/Microsoft/Framework/.NETFramework/v4.8/Facades/netstandard.dll')
$exe = Join-Path $output 'NativeTerminationTests.exe'
$references += Get-WpfTestReferences
& $compiler /nologo /target:exe /langversion:latest "/out:$exe" `
    ("/win32manifest:" + (Join-Path $root 'mission_planner/tests/ui/host.manifest')) @references `
    (Join-Path $root 'mission_planner/tests/termination/*.cs')
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Copy-Item -LiteralPath $plugin -Destination $output -Force
if ($CompileOnly) { exit 0 }
$attempt = Join-Path $output ('attempt-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $attempt | Out-Null
& $exe $hostRoot $attempt
exit $LASTEXITCODE
