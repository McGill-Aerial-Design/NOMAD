# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The NOMAD Authors
#
# Proof only, never merge. Applies one deliberate break to FlightCommand.cs, builds, and runs only the cases that must
# catch it. Passes when each of these cases fails with the expected text. "none" applies no break: all cases must pass.
# -Check applies each break in memory only.
param([string]$Break = '', [switch]$Check)

$ErrorActionPreference = 'Stop'
$repoRoot = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$source = Join-Path $repoRoot 'mission_planner\src\Control\FlightCommand.cs'

# Old and New: the text in the product and the break. Cases: the exact name of a case and a pattern of its failure.
$breaks = [ordered]@{
    'round' = @{
        Old = @'
                held = WaitForLink();
                anyHeld |= held;
'@
        New = @'
                if (left > 0) { return true; }
'@
        Cases = @{
            'command end: a target that stalls after the stop gets no hold' = 'Fly To Here in a second stall: .*; 0\.0 N to 201'
            'command end: a target to the same point that stalls gets no hold' = 'Fly To Here in a second stall: .*; 0\.0 N to 201'
        }
    }
    'same' = @{
        Old = 'bool held = WaitForLink(), anyHeld'
        New = 'bool held = WaitForLink() && false, anyHeld'
        Cases = @{ 'command end: a target to the same point that stalls gets no hold' =
            'Timed out waiting for the short wait of the hold' }
    }
    'long' = @{
        Old = 'longWait ? _targetWaitMilliseconds : _reportWaitMilliseconds'
        New = '_targetWaitMilliseconds'
        Cases = @{ 'command end: one other write gives no long wait' = 'Timed out: the hold after one other write' }
    }
    'limit' = @{
        Old = 'if (left <= 0) { break; }'
        New = 'if (left <= 0) { left = 1000; }'
        Cases = @{ 'command end: many small writes delay the hold shortly' = 'Timed out: the hold on a busy link after \d+ waits' }
    }
    'exitcount' = @{
        Old = '(exit ? all : waited).ElapsedMilliseconds'
        New = 'waited.ElapsedMilliseconds'
        Cases = @{ 'command end: many small writes delay the exit shortly' =
            'The hold waited [5-7] times; the link was held after each wait: True' }
    }
    'limitreport' = @{
        Old = 'if (held) { _taken.Wait(_reportWaitMilliseconds); }'
        New = ''
        Cases = @{ 'command end: the limit of the waits leaves time for one report' =
            '(Fly To Here at the limit of the waits: .*; 0\.0 N to 201|Timed out waiting for the wait for the report)' }
    }
    'late' = @{
        Old = 'if (held && written) { _taken.Wait(_lateReportMilliseconds); }'
        New = ''
        Cases = @{ 'command end: a late report of a target alerts' =
            'A report after the hold: .*zero-velocity setpoint written to the link\.\)' }
    }
    'refused' = @{
        Old = 'if (_ended || !Target.IsCurrent) { _flew = flew; return false; }'
        New = 'if (_ended || !Target.IsCurrent) { return false; }'
        Cases = @{ 'command end: a refused velocity gives no alert' = 'A refused velocity gave an alert: Critical' }
    }
    'exit' = @{
        Old = '_waitLimitMilliseconds = 250;'
        New = '_waitLimitMilliseconds = 400;'
        Cases = @{ 'command end: the exit has time for the hold' = 'The exit has 500 ms, and the hold needs 520 ms' }
    }
    'link' = @{
        Old = 'else if (_ended && link.BaseStream?.IsOpen == true) {'
        New = 'else if (_ended && link == null) {'
        Cases = @{ 'command end: a target on another link cancels the hold that waits' =
            'Fly To Here on the second link: .*; 0\.0 N to 201' }
    }
    'closed' = @{
        Old = 'else if (_ended && link.BaseStream?.IsOpen == true) {'
        New = 'else if (_ended) {'
        Cases = @{ 'command end: a target on a closed link cancels nothing' =
            'A stop after a target on a closed link during .* must put 1 velocities and one hold on the link, not: 5\.0 N to 201 \(' }
    }
    'during' = @{
        Old = '_taker != null || _otherLink ? TargetWithHold : target'
        New = 'target'
        Cases = @{ 'command end: a target during the write of the hold alerts' =
            'A target during the write of the hold: .*zero-velocity setpoint written to the link\.\)' }
    }
    'zero' = @{
        Old = 'target.x != 0 && target.y != 0 && target.z != 0 && !'
        New = '(target.x != 0 || target.y != 0) && !'
        Cases = @{ 'command end: a new Fly To Here altitude ends nothing' = 'The altitude 0 ended the command' }
    }
    'row' = @{
        Old = @'
"Flight command end " + Target.System + "." + Target.Component + " " +
                    RuntimeHelpers.GetHashCode(Target.Connection);
'@
        New = '"Flight command end";'
        Cases = @{ 'command end: each aircraft has its own alert' = 'The alert of the first aircraft is gone' }
    }
    'flew' = @{
        Old = 'bool settled = !_flew || '
        New = 'bool settled = '
        Cases = @{ 'command end: no alert before the first velocity' =
            'A disconnect before the first velocity gave an alert: Critical' }
    }
    'unseen' = @{
        Old = 'outcome = HoldRefusal(out double heartbeatAge);'
        New = 'outcome = HoldRefusal(out double heartbeatAge) ?? (NewGuidedTarget ? "; no hold sent: break." : null);'
        Cases = @{
            'command end: a target that Mission Planner could not send gives an alert' = 'no hold sent: break\.'
            'command end: a target of Mission Planner after the hold comes last' =
                'The aircraft got: velocity target .*no hold sent: break\.'
        }
    }
}

# Returns the source with one break. The old text must be there exactly one time.
function Get-Broken([string]$name) {
    $text = [IO.File]::ReadAllText($source).Replace("`r`n", "`n")
    $old = $breaks[$name].Old.Replace("`r`n", "`n")
    $count = $text.Split([string[]]@($old), [StringSplitOptions]::None).Length - 1
    if ($count -ne 1) { throw "$name`: the old text is $count times in the source." }
    $text.Replace($old, $breaks[$name].New.Replace("`r`n", "`n"))
}

if ($Check) {
    foreach ($name in $breaks.Keys) { $null = Get-Broken $name; "$name applies: $($breaks[$name].Cases.Count) case(s)" }
    exit 0
}

if ($Break -eq 'none') {
    $cases = @{}
    foreach ($item in $breaks.Values) { foreach ($case in $item.Cases.Keys) { $cases[$case] = $null } }
} else {
    if (-not $breaks.Contains($Break)) { throw "There is no break with the name '$Break'." }
    $cases = $breaks[$Break].Cases
    [IO.File]::WriteAllText($source, (Get-Broken $Break))
}
git -C $repoRoot --no-pager diff --unified=0 -- $source

& powershell -NoProfile -File (Join-Path $PSScriptRoot 'build_plugin_windows.ps1')
if ($LASTEXITCODE -ne 0) { throw "The build of break '$Break' failed with exit $LASTEXITCODE" }

$wrong = 0
foreach ($case in $cases.Keys | Sort-Object) {
    $ErrorActionPreference = 'Continue'  # The test writes its failure to the error stream.
    $lines = @(& powershell -NoProfile -File (Join-Path $PSScriptRoot 'test_plugin_video.ps1') -Exact $case 2>&1 |
        ForEach-Object { "$_" })
    $code = $LASTEXITCODE
    $ErrorActionPreference = 'Stop'
    $lines | Write-Host
    $output = $lines -join "`n"
    if ($Break -eq 'none') {
        $right = $code -eq 0 -and $output -match 'Video cases: passed 1, failed 0, skipped 0'
        $first = if ($right) { 'passed' } else { 'failed or did not run' }
    } else {
        # The line after "FAIL: <case> (primary" is the exception of the case.
        $index = [Array]::FindIndex([string[]]$lines, [Predicate[string]]{ param($line) $line.StartsWith("FAIL: $case (primary") })
        $first = if ($index -ge 0 -and $index + 1 -lt $lines.Count) { $lines[$index + 1] } else { 'the case did not fail' }
        $right = $code -ne 0 -and $first -match $cases[$case] -and
            $output -match 'Video cases: passed 0, failed 1, skipped 0'
    }
    if (-not $right) { $wrong++ }
    $result = "$(if ($right) { 'AS EXPECTED' } else { 'WRONG' }) | break $Break | $case | $first"
    $result | Write-Host
    if ($env:GITHUB_STEP_SUMMARY) { $result | Add-Content $env:GITHUB_STEP_SUMMARY }
}
if ($wrong -ne 0) { throw "$wrong case(s) of break '$Break' did not give the expected result." }
# The last test run ended with an error code, and the shell of the workflow would return it.
exit 0
