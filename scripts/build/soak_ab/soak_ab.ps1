# SPDX-License-Identifier: Apache-2.0
# Only for the throwaway branch soak-hold: one case, three variants of the product, in alternating order.
# -Build makes the three trees and programs; -Run runs them $Rounds times on this computer.
param([switch]$Build, [int]$Run = 0, [int]$Rounds = 3, [string]$Only = 'ABC', [string]$Output = 'soak')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$trees = Join-Path $root 'build\soak-ab'
$case = 'obstacle pipeline latency'
$variants = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'variants.json') -Raw | ConvertFrom-Json

if ($Build) {
    foreach ($name in $Only.ToCharArray()) {
        $tree = Join-Path $trees $name
        & git -C $root worktree add --quiet --detach $tree $variants."$name".commit
        if ($LASTEXITCODE) { throw "No tree for $name" }
        & python (Join-Path $PSScriptRoot 'patch.py') $tree
        if ($LASTEXITCODE) { throw "The counters do not fit variant $name" }
        & powershell -NoProfile -File (Join-Path $tree 'scripts\build\build_plugin_windows.ps1')
        if ($LASTEXITCODE) { throw "The build of $name failed" }
        # No case has this name: the gate script only compiles the test program.
        & powershell -NoProfile -File (Join-Path $tree 'scripts\build\test_plugin_video.ps1') -Filter 'compile only'
        $exe = Join-Path $tree 'mission_planner\tests\video\bin\VideoLifetimeTests.exe'
        if (-not (Test-Path -LiteralPath $exe)) { throw "The test program of $name is missing" }
    }
}
if ($Run -lt 1) { exit 0 }
New-Item -ItemType Directory -Force $Output | Out-Null
$position = 0
for ($round = 0; $round -lt $Rounds; $round++) {
    for ($step = 0; $step -lt $Only.Length; $step++) {
        # Each round and each runner starts with another variant.
        $name = "$($Only[($Run + $round + $step) % $Only.Length])"
        $position++
        $exe = Join-Path $trees "$name\mission_planner\tests\video\bin\VideoLifetimeTests.exe"
        $log = Join-Path $Output "run-$Run-$position-$name.log"
        & $exe 'C:\Program Files (x86)\Mission Planner' --exact $case 2>&1 | ForEach-Object { "$_" } |
            Out-File -LiteralPath $log -Encoding utf8
        $line = Get-Content -LiteralPath $log | Where-Object { $_ -like 'SOAK {*' } | Select-Object -Last 1
        Write-Host "$position $name exit $LASTEXITCODE $line"
    }
}
exit 0
