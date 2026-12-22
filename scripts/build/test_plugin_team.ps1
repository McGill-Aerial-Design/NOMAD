# SPDX-License-Identifier: Apache-2.0
# Test the team repositories with local Git repositories. No network, no sign-in and no operator data.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
$compiler = Find-RoslynCompiler
$hostRoot = Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'
$output = Join-Path $root 'build/tests/team'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$plugin = Join-Path $root 'mission_planner/src/bin/Release/NOMADPlugin.dll'
$references = @('/r:System.IO.Compression.dll', '/r:System.IO.Compression.FileSystem.dll', '/r:System.Drawing.dll', '/r:System.Windows.Forms.dll', "/r:$plugin")
$references += Get-WpfTestReferences
$references += '/r:' + (Join-Path ${env:ProgramFiles(x86)} 'Reference Assemblies/Microsoft/Framework/.NETFramework/v4.8/Facades/netstandard.dll')
foreach ($name in @('MissionPlanner.exe', 'MissionPlanner.ArduPilot.dll', 'MissionPlanner.Comms.dll',
    'MissionPlanner.Controls.dll', 'MissionPlanner.Utilities.dll', 'MAVLink.dll', 'Newtonsoft.Json.dll', 'Interfaces.dll')) {
    $references += '/r:' + (Join-Path $hostRoot $name)
}
$exe = Join-Path $output 'TeamTests.exe'
& $compiler /nologo /target:exe /langversion:latest /nowarn:1702 "/out:$exe" @references `
    (Join-Path $root 'mission_planner/tests/team/*.cs')
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Copy-Item -LiteralPath $plugin -Destination $output -Force
& $exe $hostRoot (Join-Path $output ([Guid]::NewGuid().ToString('N').Substring(0, 8)))
exit $LASTEXITCODE
