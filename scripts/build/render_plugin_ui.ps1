# SPDX-License-Identifier: Apache-2.0
# Renders every NOMAD screen, state and size off screen to build/ui-render; never starts Mission Planner.
# Build the plugin first with `pixi run build-plugin-only`. -Only <text> renders the matching pages without the gate.
param([string]$Only = '')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
. (Join-Path $PSScriptRoot 'windows_build_tools.ps1')
$compiler = Find-RoslynCompiler
$hostRoot = Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'
$output = Join-Path $root 'build/tests/ui-render'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$plugin = Join-Path $root 'mission_planner/src/bin/Release/NOMADPlugin.dll'
$references = @('/r:System.Drawing.dll', '/r:System.Windows.Forms.dll', "/r:$plugin")
$references += Get-WpfTestReferences
$references += '/r:' + (Join-Path ${env:ProgramFiles(x86)} 'Reference Assemblies/Microsoft/Framework/.NETFramework/v4.8/Facades/netstandard.dll')
foreach ($name in @('MissionPlanner.exe', 'MissionPlanner.ArduPilot.dll', 'MissionPlanner.Comms.dll',
    'MissionPlanner.Controls.dll', 'MissionPlanner.Utilities.dll', 'MAVLink.dll', 'Newtonsoft.Json.dll', 'Interfaces.dll',
    'System.Memory.dll')) {
    $references += '/r:' + (Join-Path $hostRoot $name)
}
# The plugin opens its internals to the assembly name PluginUiTests.
$exe = Join-Path $output 'PluginUiTests.exe'
$sources = Get-ChildItem (Join-Path $root 'mission_planner/tests/ui/render') -Filter '*.cs' | ForEach-Object FullName
& $compiler /nologo /target:exe /langversion:latest /nowarn:1702 "/out:$exe" `
    ("/win32manifest:" + (Join-Path $root 'mission_planner/tests/ui/host.manifest')) @references @sources `
    (Join-Path $root 'mission_planner/tests/ui/ControlRender.cs')
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Copy-Item -LiteralPath $plugin -Destination $output -Force
$images = Join-Path $root 'build/ui-render'
if (Test-Path -LiteralPath $images) { Remove-Item -LiteralPath $images -Recurse -Force }
New-Item -ItemType Directory -Path $images | Out-Null
& $exe $hostRoot $images $root $Only
exit $LASTEXITCODE
