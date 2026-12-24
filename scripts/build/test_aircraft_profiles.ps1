# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The NOMAD Authors
# Uses the configuration fixture's isolated directory, loaded plugin and temporary logger.
function Invoke-AircraftProfileTests {
    param($Plugin, $ConfigType, [string]$Temporary)

    $profilesType = $Plugin.GetType('NOMAD.MissionPlanner.NOMADProfiles', $true)
    $loadProfiles = $profilesType.GetMethod('LoadFromPaths', [Reflection.BindingFlags]'Static,NonPublic')
    $directory = Join-Path $Temporary 'aircraft-profiles'
    New-Item -ItemType Directory -Path $directory | Out-Null
    $primary = Join-Path $directory 'profiles.json'
    $backup = $primary + '.bak'
    function Load-Profiles {
        $loadArguments = New-Object object[] 2
        $loadArguments[0] = [string]$primary
        $loadArguments[1] = [string]$backup
        return $loadProfiles.Invoke($null, $loadArguments)
    }
    $profiles = Load-Profiles
    $alpha = $profiles.Selected
    if ($alpha.Config.FlightControllerModel -ne '') {
        throw 'Existing configurations acquired invented aircraft notes.'
    }
    $alpha.Config.AircraftName = 'Profile Alpha'
    $alpha.Config.FlightControllerModel = 'Controller Alpha'
    $alpha.Config.ReceiverType = 'Receiver Alpha'
    $alpha.Config.JoystickGimbalMaxRateDegSec = 20
    $alpha.Config.GimbalMountMode = 2
    $alpha.Config.ActuatorDefinitions = [Newtonsoft.Json.Linq.JArray]::Parse(
        '[{"id":"alpha_output","name":"Alpha Output","behavior":"RelayToggle","channel":0,"safe_pwm":1000}]')
    $beta = Load-Config ('{"AircraftName":"Profile Beta","FlightControllerModel":"Controller Beta",' +
        '"ReceiverType":"Receiver Beta","AircraftFirmware":"fixture-version","Airframe":"fixture-airframe",' +
        '"RouterLocalPort":14643,' +
        '"VideoInputs":[{"Name":"Camera","Url":"rtsp://profile-beta.invalid/stream"}],"SelectedVideoInputName":"Camera","AutoStartHudVideo":false,' +
        '"JoystickGimbalMaxRateDegSec":80,"GimbalMountMode":3,' +
        '"ActuatorDefinitions":[{"id":"beta_output","name":"Beta Output","behavior":"RelayToggle","channel":1,"safe_pwm":1000}]}')
    $added = $profiles.Add($beta)
    $profiles.Save()
    $reopened = Load-Profiles
    $restored = $reopened.Selected.Config
    if ($reopened.Aircraft.Count -ne 2 -or $reopened.SelectedId -ne $added.Id -or
        $restored.AircraftName -ne 'Profile Beta' -or $restored.FlightControllerModel -ne 'Controller Beta' -or
        $restored.ReceiverType -ne 'Receiver Beta' -or $restored.AircraftFirmware -ne 'fixture-version' -or
        $restored.Airframe -ne 'fixture-airframe') {
        throw 'Restart did not restore the selected aircraft and its optional notes.'
    }
    if ($restored.RouterLocalPort -ne 14643 -or $restored.SelectedVideoInput.Url -ne 'rtsp://profile-beta.invalid/stream' -or
        $restored.AutoStartHudVideo -or $restored.JoystickGimbalMaxRateDegSec -ne 80 -or
        $restored.GimbalMountMode -ne 3 -or
        $restored.ActuatorDefinitions.Count -ne 1 -or
        $restored.ActuatorDefinitions[0]['id'].ToString() -ne 'beta_output') {
        throw 'Restart mixed another aircraft''s connections, gimbal or actuator definitions into the selected profile.'
    }
    $clone = $reopened.Clone()
    $clone.Selected.Config.ActuatorDefinitions[0]['name'] = [Newtonsoft.Json.Linq.JValue]::new('Edited draft')
    $clone.Selected.Config.RouterLocalPort = 14652
    if ($reopened.Selected.Config.RouterLocalPort -ne 14643 -or
        $reopened.Selected.Config.ActuatorDefinitions[0]['name'].ToString() -ne 'Beta Output') {
        throw 'Editing a draft profile mutated the live profile collection.'
    }
    $portable = Join-Path $directory 'portable.json'
    $restored.ExportToFile($portable)
    $portableText = [IO.File]::ReadAllText($portable)
    [IO.File]::WriteAllText($portable + '.tmp', 'Unrelated temporary file')
    [IO.File]::WriteAllText($portable + '.bak', 'Unrelated backup file')
    $restored.ExportToFile($portable)
    if (![IO.File]::Exists($portable + '.tmp') -or
        [IO.File]::ReadAllText($portable + '.tmp') -cne 'Unrelated temporary file' -or
        [IO.File]::ReadAllText($portable + '.bak') -cne 'Unrelated backup file') {
        throw 'Export overwrote an unrelated staging or backup sibling.'
    }
    if ($portableText.Contains('Profile Alpha')) {
        throw 'Single-aircraft export included another aircraft configuration.'
    }
    $imported = $ConfigType.GetMethod('LoadFromFile').Invoke($null, [object[]]@([string]$portable))
    if ($imported.AircraftName -ne 'Profile Beta' -or
        $imported.GimbalMountMode -ne 3 -or
        $imported.ActuatorDefinitions[0]['id'].ToString() -ne 'beta_output') {
        throw 'Portable aircraft configuration did not restore independently.'
    }
    $profiles.SelectedId = $alpha.Id.ToUpperInvariant()
    $profiles.Save()
    $selectedAlpha = Load-Profiles
    if ($selectedAlpha.Selected.Config.AircraftName -ne 'Profile Alpha' -or
        $selectedAlpha.Selected.Config.JoystickGimbalMaxRateDegSec -ne 20 -or
        $selectedAlpha.Selected.Config.ActuatorDefinitions[0]['id'].ToString() -ne 'alpha_output') {
        throw 'Changing persisted selection did not restore the other aircraft independently.'
    }
    $beforeGuardPrimary = [IO.File]::ReadAllText($primary)
    $beforeGuardBackup = [IO.File]::ReadAllText($backup)
    $saveForConnection = $profilesType.GetMethod('SaveForConnection', [Reflection.BindingFlags]'Instance,NonPublic')
    $draft = $selectedAlpha.Clone()
    $draft.Selected.Config.AudioAlerts = -not $draft.Selected.Config.AudioAlerts
    $changed = $saveForConnection.Invoke($draft, [object[]]@($selectedAlpha, $true))
    if ($changed) { throw 'Audio-only Save requested a router restart.' }
    $beforeRefusedSave = [IO.File]::ReadAllText($primary)
    $changedDraft = $draft.Clone()
    $changedDraft.Selected.Config.RouterLocalPort = 14670
    $rejected = $false
    try { $saveForConnection.Invoke($changedDraft, [object[]]@($draft, $true)) | Out-Null } catch { $rejected = $true }
    if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $beforeRefusedSave) {
        throw 'Connected router change persisted a refused aircraft mapping.'
    }
    foreach ($setting in @('definition', 'input')) {
        $outputDraft = $draft.Clone()
        if ($setting -eq 'definition') {
            $outputDraft.Selected.Config.ActuatorDefinitions[0]['channel'] = [Newtonsoft.Json.Linq.JValue]::new(2)
        } else {
            $outputDraft.Selected.Config.Inputs = [Newtonsoft.Json.Linq.JArray]::Parse('[{"Id":"edit","Name":"Edited control","Device":"test","Source":"Axis","Action":"gimbal:pitch","Deadzone":0.2}]')
        }
        if ($saveForConnection.Invoke($outputDraft, [object[]]@($draft, $true))) {
            throw 'Connected payload/input edit requested a router restart.'
        }
        $savedOutput = Load-Profiles
        if ($setting -eq 'definition' -and $savedOutput.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 2) {
            throw 'Connected payload edit was not persisted.'
        }
        if ($setting -eq 'input' -and $savedOutput.Selected.Config.Inputs[0]['Id'].ToString() -ne 'edit') {
            throw 'Connected input edit was not persisted.'
        }
        if ($draft.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -eq 2 -or
            $draft.Selected.Config.Inputs.Count -ne 0) {
            throw 'Saving a connected draft mutated the previous active profile.'
        }
    }
    $beforeRefusedSave = [IO.File]::ReadAllText($primary)
    $payloadType = $Plugin.GetType('NOMAD.MissionPlanner.PayloadController', $true)
    $payloadType.GetMethod('ApplyProfile', [Reflection.BindingFlags]'Static,NonPublic').Invoke($null, [object[]]@($draft.Selected.Config)) | Out-Null
    $payload = $payloadType.GetProperty('Current', [Reflection.BindingFlags]'Static,NonPublic').GetValue($null)
    $busyField = $payloadType.GetField('_busy', [Reflection.BindingFlags]'Instance,NonPublic')
    $busyField.SetValue($payload, $true)
    try {
        $rejected = $false
        try { $saveForConnection.Invoke($draft.Clone(), [object[]]@($draft, $true)) | Out-Null } catch { $rejected = $true }
        if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $beforeRefusedSave) {
            throw 'Settings persisted while a native payload operation could lose its captured Safe target.'
        }
    } finally {
        $busyField.SetValue($payload, $false)
        $payloadType.GetMethod('Shutdown', [Reflection.BindingFlags]'Static,NonPublic').Invoke($null, @()) | Out-Null
    }
    $selectedDraft = $draft.Clone()
    $selectedDraft.SelectedId = $added.Id
    $rejected = $false
    try { $saveForConnection.Invoke($selectedDraft, [object[]]@($draft, $true)) | Out-Null } catch { $rejected = $true }
    if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $beforeRefusedSave) {
        throw 'Connected aircraft selection persisted before disconnect.'
    }
    if (-not $saveForConnection.Invoke($changedDraft, [object[]]@($draft, $false))) {
        throw 'Disconnected router change did not request replacement.'
    }
    [IO.File]::WriteAllText($primary, $beforeGuardPrimary)
    [IO.File]::WriteAllText($backup, $beforeGuardBackup)
    $validPrimary = [IO.File]::ReadAllText($primary)
    $validBackup = [IO.File]::ReadAllText($backup)
    [IO.File]::Move($primary, $primary + '.held')
    try {
        if ((Load-Profiles).SelectedId -ne $added.Id -or [IO.File]::ReadAllText($backup) -cne $validBackup) {
            throw 'A missing profile primary did not use the retained backup without changing it.'
        }
    } finally { [IO.File]::Move($primary + '.held', $primary) }
    $invalidCases = @('', '{', ($validPrimary + '{}'), $validPrimary.Replace($added.Id, $alpha.Id),
        $validPrimary.Replace('Profile Beta', 'PROFILE ALPHA'),
        $validPrimary.Replace('"Aircraft":', '"Unknown":0,"Aircraft":'),
        '{"Aircraft":[],"SelectedId":"00000000000000000000000000000000"}',
        $validPrimary.Replace('"SelectedId": "' + $alpha.Id.ToUpperInvariant() + '"',
            '"SelectedId": "00000000000000000000000000000000"'))
    foreach ($invalid in $invalidCases) {
        if ($invalid -ceq $validPrimary) { throw 'Invalid-profile fixture did not change its subject.' }
        [IO.File]::WriteAllText($primary, $invalid)
        $rejected = $false
        try { Load-Profiles | Out-Null } catch { $rejected = $true }
        if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $invalid -or
            [IO.File]::ReadAllText($backup) -cne $validBackup) {
            throw 'Invalid profile storage fell back or changed existing configuration files.'
        }
    }
    [IO.File]::WriteAllText($primary, $validPrimary)
    $failedSave = Load-Profiles
    $failedSave.SelectedId = $added.Id
    $heldPrimary = [IO.File]::Open($primary, [IO.FileMode]::Open, [IO.FileAccess]::Read, [IO.FileShare]::Read)
    $rejected = $false
    try { $failedSave.Save() } catch { $rejected = $true } finally { $heldPrimary.Dispose() }
    if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $validPrimary -or
        [IO.File]::ReadAllText($backup) -cne $validBackup) {
        throw 'A failed profile save replaced the previous persisted selection or backup.'
    }
    if ([IO.Directory]::GetFiles($directory, ([IO.Path]::GetFileName($primary) + '.*.tmp')).Count -ne 0) {
        throw 'A failed profile save leaked its owned staging file.'
    }
    foreach ($invalid in @('{"UnknownSetting":null}', '{"GimbalMountMode":4}', '{"GimbalMountMode":null}',
        '{"ActuatorDefinitions":{}}', '{"ActuatorDefinitions":[1]}', '{"FlightControllerModel":3}',
        '{"Inputs":null}', '{"Inputs":[{"Id":"invalid"}]}',
        '{"JoystickGimbalMaxRateDegSec":"NaN"}', '{"Inputs":[{"Id":"one","Name":"Invalid","Device":"test","Source":"Axis","Action":"gimbal:pitch","Deadzone":0.51}]}')) {
        $rejected = $false
        try { Load-Config $invalid | Out-Null } catch { $rejected = $true }
        if (-not $rejected) { throw 'Invalid aircraft hardware/configuration data was accepted.' }
    }
    $dateName = Load-Config '{"AircraftName":"2026-10-18T00:00:00Z"}'
    if ($dateName.AircraftName -cne '2026-10-18T00:00:00Z') {
        throw 'A textual aircraft name changed during parsing.'
    }
    $nested = [Newtonsoft.Json.Linq.JObject]::Parse($validPrimary)
    $nested['Aircraft'][0]['Config']['UnknownSetting'] = [Newtonsoft.Json.Linq.JValue]::new($true)
    $invalidNested = $nested.ToString()
    try {
        [IO.File]::WriteAllText($primary, $invalidNested)
        $rejected = $false
        try { Load-Profiles | Out-Null } catch { $rejected = $true }
        if (-not $rejected -or [IO.File]::ReadAllText($primary) -cne $invalidNested -or
            [IO.File]::ReadAllText($backup) -cne $validBackup) {
            throw 'Unknown nested configuration was accepted or changed existing files.'
        }
    } finally { [IO.File]::WriteAllText($primary, $validPrimary) }
    $filterType = $Plugin.GetType('NOMAD.MissionPlanner.GimbalArrowKeyFilter', $true)
    $filter = $filterType.GetConstructor([type[]]@($profilesType)).Invoke([object[]]@($selectedAlpha))
    # The save of a change in flight runs in a queue.
    $queue = $profilesType.GetProperty('Files', [Reflection.BindingFlags]'Instance,NonPublic').GetValue($selectedAlpha, $null)
    $wait = $queue.GetType().GetMethod('Wait', [Reflection.BindingFlags]'Instance,NonPublic')
    function Wait-Save {
        if (-not $wait.Invoke($queue, [object[]]@(10000))) { throw 'The save of the arrow keys did not end in 10 s.' }
    }
    try {
        $filterType.GetMethod('SetEnabled').Invoke($null, [object[]]@($true)) | Out-Null
        Wait-Save
        $afterToggle = Load-Profiles
        if (-not $afterToggle.Selected.Config.GimbalArrowKeysEnabled -or
            $afterToggle.Aircraft[1].Config.GimbalArrowKeysEnabled) {
            throw 'The live keyboard toggle did not persist only the active aircraft profile.'
        }
        $heldPrimary = [IO.File]::Open($primary, [IO.FileMode]::Open, [IO.FileAccess]::Read, [IO.FileShare]::Read)
        $rejected = $false
        try { $filterType.GetMethod('SetEnabled').Invoke($null, [object[]]@($false)) | Out-Null; Wait-Save }
        catch { $rejected = $true }
        finally { $heldPrimary.Dispose() }
        if ($rejected -or $filterType.GetProperty('Enabled').GetValue($null, $null) -or
            -not (Load-Profiles).Selected.Config.GimbalArrowKeysEnabled) {
            throw 'A failed save refused the change of the arrow keys, or changed the file.'
        }
        $selectedAlpha.Save()
        if ((Load-Profiles).Selected.Config.GimbalArrowKeysEnabled) { throw 'The next save did not write the arrow keys.' }
    } finally { $filter.Dispose() }
    # Each case starts from the same valid file, and one failure does not stop the next case.
    $failed = @()
    foreach ($case in @('Test-OldProfile', 'Test-CopyForRollback', 'Test-CopyOfBackup', 'Test-CopyOfEqualText',
        'Test-UnknownFieldError', 'Test-SecondWindow', 'Test-SameAircraft',
        'Test-CopyOfOldAircraft', 'Test-SelectedAircraft', 'Test-SelectedCamera', 'Test-ChoiceWithoutTarget',
        'Test-RemovedAircraft', 'Test-RemovedTwice', 'Test-ThreeWindows', 'Test-SameName', 'Test-NoticeEnds',
        'Test-NoticeAtConnect', 'Test-UnsavedChoiceEnds', 'Test-FirstSaves', 'Test-BackupOnly', 'Test-BackupNotice',
        'Test-MissingFile', 'Test-BusyFile', 'Test-LoadDuringSave', 'Test-AbandonedSave', 'Test-DamagedFileAtSave',
        'Test-RefusedFileCause', 'Test-DraftOfPresentFile', 'Test-DraftOfConnectedAircraft', 'Test-DraftKeepsUnsaved',
        'Test-DraftNamesLostChanges', 'Test-DraftNamesEachPart', 'Test-LinksOfOtherWindow', 'Test-RefusedChoice', 'Test-FileGoneInSettings', 'Test-ReplacedProfiles', 'Test-DraftWithoutAircraft', 'Test-DraftOfDamagedFile', 'Test-ChangeWhileSettingsOpen',
        'Test-DraftAfterFirstSave', 'Test-DraftAfterBackup', 'Test-ChoiceOfOtherWindow', 'Test-SaveAfterBackup', 'Test-OtherRights', 'Test-TwoProcesses')) {
        [IO.File]::WriteAllText($primary, $validPrimary)
        Write-Host ('Profile case: ' + $case)
        try { & $case } catch { $failed += $case + ': ' + $_.Exception.Message }
    }
    [IO.File]::WriteAllText($primary, $validPrimary)
    if ($failed.Count -ne 0) { throw ($failed -join [Environment]::NewLine) }
    Write-Host 'Aircraft profile persistence, isolation, export and storage fault checks passed.'
}

# The functions below use the variables and Load-Profiles of Invoke-AircraftProfileTests.
function Get-SaveError($Profiles) {
    try { $Profiles.Save() } catch { return $_.Exception.GetBaseException().Message }
    return ''
}

# Runs the test with its own notifications. $service has them.
function Invoke-WithNotifications([scriptblock]$Test) {
    $serviceType = $Plugin.GetType('NOMAD.MissionPlanner.NotificationService', $true)
    $shared = $serviceType.GetProperty('Shared')
    $previous = $shared.GetValue($null, $null)
    $service = $serviceType.GetConstructor([type[]]@()).Invoke([object[]]@())
    $shared.SetValue($null, $service, $null)
    try { & $Test } finally { $shared.SetValue($null, $previous, $null); $service.Dispose() }
}

# An empty text without a notification. A cast to a string gives $null there, and $null is not equal to ''.
function Get-OldValuesNotice {
    return @($service.Notifications | Where-Object { $_.Title -eq 'Check the aircraft settings' } |
        ForEach-Object { $_.Message }) -join ''
}

function Get-OldProfile {
    # All fields that NOMAD 0.5.0 writes, in its order.
    return @'
{
  "Aircraft": [ { "Id": "0123456789abcdef0123456789abcdef", "Config": {
    "VideoInputs": [ {
      "Name": "Front", "SourceType": "Network", "CaptureDevicePath": "", "Url": "rtsp://old.invalid/live",
      "RtspTransport": "TCP", "RtspSkipOptions": false, "LatencyMs": 100, "QueueMaxBuffers": 1,
      "DropOldFrames": true, "DetectorModelProfilePath": "", "TrackingCalibrated": false,
      "TrackingMode": "Object", "ObjectTracker": "CPU", "GroundPredictionEnabled": false,
      "GroundPlaneHeightMeters": 12.5, "CameraDelayEstimateMs": 0, "HorizontalFovDeg": 90, "PitchMinDeg": -90,
      "PitchMaxDeg": 90, "YawMinDeg": -90, "YawMaxDeg": 90, "PitchSign": 1, "YawSign": 1,
      "TrackingMaxRateDegSec": 10, "ServoGimbalAxes": []
    } ],
    "SelectedVideoInputName": "Front", "AutoStartHudVideo": true, "RouterClientEnabled": false,
    "LinkMonitorInterval": 500, "RouterLocalPort": 14600, "RouterLinks": [], "RouterPreferredLink": "",
    "DebugMode": false, "AudioAlerts": true, "AltitudeCallouts": true, "Inputs": [],
    "JoystickGimbalMaxRateDegSec": 60.0, "JoystickGimbalHorizontalAxis": "Yaw",
    "JoystickGimbalVerticalAxis": "Pitch", "JoystickGimbalHorizontalInverted": false,
    "JoystickGimbalVerticalInverted": false, "GimbalArrowKeysEnabled": false, "AircraftName": "Old aircraft",
    "FlightControllerModel": "", "ReceiverType": "", "AircraftFirmware": "", "Airframe": "",
    "GimbalMountMode": 2,
    "ActuatorDefinitions": [ { "id": "drop", "name": "Drop", "behavior": "ServoToggle", "channel": 9,
      "pwm_min": 1100, "pwm_max": 1900, "safe_pwm": 1100 } ]
  } } ],
  "SelectedId": "0123456789abcdef0123456789abcdef"
}
'@
}

function Test-OldProfile {
    $old = Get-OldProfile
    [IO.File]::WriteAllText($primary, $old)
    $loaded = (Load-Profiles).Selected.Config
    $oldConfig = [Newtonsoft.Json.Linq.JObject]::Parse($old)['Aircraft'][0]['Config']
    if (-not [Newtonsoft.Json.Linq.JToken]::DeepEquals($loaded.ActuatorDefinitions, $oldConfig['ActuatorDefinitions']) -or
        $loaded.SelectedVideoInput.Url -ne 'rtsp://old.invalid/live') { throw 'A NOMAD 0.5.0 profile lost its settings.' }
    if ([IO.File]::ReadAllText($primary) -cne $old) { throw 'The load changed the NOMAD 0.5.0 file.' }
    if ((Load-Config $oldConfig.ToString()).AircraftName -ne 'Old aircraft') { throw 'An export of NOMAD 0.5.0 does not load.' }
}

# With one copy, PowerShell gives its name and not a list: use @(Get-Copies).
function Get-Copies { [IO.Directory]::GetFiles($directory, 'profiles.before-*.json') | Sort-Object }
function Remove-Copies { foreach ($name in [IO.Directory]::GetFiles($directory, 'profiles.before-*')) { [IO.File]::Delete($name) } }
function Save-Note([string]$Note) {
    $profiles = Load-Profiles; $profiles.Selected.Config.ReceiverType = $Note; $profiles.Save()
}

# An older version refuses a file of this version. So each file of an older version must stay beside it.
function Test-CopyForRollback {
    $old = Get-OldProfile
    $changed = $old.Replace('rtsp://old.invalid/live', 'rtsp://changed.invalid/live')
    Save-Note 'New'
    if (@(Get-Copies).Count -ne 0) { throw 'A file of this version gave a copy.' }
    try {
        # An update, a rollback with a change in the old version, and an update again.
        [IO.File]::WriteAllText($primary, $old)
        Save-Note 'First'; Save-Note 'Second'
        $copies = @(Get-Copies)
        if ($copies.Count -ne 1 -or [IO.File]::ReadAllText($copies[0]) -cne $old) { throw 'The old file is not there for a rollback.' }
        # The name has the second, so the next copy needs a later one.
        $second = [DateTime]::Now.ToString('yyyyMMdd-HHmmss')
        while ([DateTime]::Now.ToString('yyyyMMdd-HHmmss') -eq $second) { Start-Sleep -Milliseconds 20 }
        [IO.File]::WriteAllText($primary, $changed)
        Save-Note 'Third'; Save-Note 'Fourth'
        $copies = @(Get-Copies)
        if ($copies.Count -ne 2 -or [IO.File]::ReadAllText($copies[0]) -cne $old -or
            [IO.File]::ReadAllText($copies[1]) -cne $changed) { throw 'The second old file is not there for a rollback.' }
        # Each name of the next 5 minutes is taken. The save must work, and the operator must know that there is no copy.
        $start = $copies[1].Substring(0, $copies[1].Length - 'yyyyMMdd-HHmmss.json'.Length); $now = [DateTime]::Now
        foreach ($later in 0..300) {
            $taken = $start + $now.AddSeconds($later).ToString('yyyyMMdd-HHmmss') + '.json'
            if (-not [IO.File]::Exists($taken)) { [IO.File]::WriteAllText($taken, 'Taken') }
        }
        [IO.File]::WriteAllText($primary, $old)
        Invoke-WithNotifications {
            Save-Note 'Fifth'
            $shown = @($service.Notifications | ForEach-Object { $_.Title + ' ' + $_.Message }) -join ''
            if (-not $shown.Contains('Copy of the old aircraft profiles failed') -or $shown.Contains($directory)) {
                throw ('The operator does not know that there is no copy, or gets a path: ' + $shown)
            }
        }
        if ((Load-Profiles).Selected.Config.ReceiverType -ne 'Fifth') { throw 'The missing copy stopped the save.' }
        if ([IO.File]::ReadAllText($copies[1]) -cne $changed) { throw 'A copy was written over.' }
        if ([IO.Directory]::GetFiles($directory, 'profiles.before-*.tmp').Count -ne 0) { throw 'A failed copy left a temporary file.' }
    } finally { Remove-Copies }
}

# The primary file is missing, and the backup is the only old file. The second save replaces it.
function Test-CopyOfBackup {
    $old = Get-OldProfile
    try {
        Save-Note 'One'; Save-Note 'Two'; [IO.File]::Delete($primary); Save-Note 'Three'
        if (@(Get-Copies).Count -ne 0) { throw 'A backup of this version gave a copy.' }
        [IO.File]::Delete($primary); [IO.File]::WriteAllText($backup, $old)
        Save-Note 'First'; Save-Note 'Second'
        $copies = @(Get-Copies)
        if ($copies.Count -ne 1 -or [IO.File]::ReadAllText($copies[0]) -cne $old) { throw 'The old backup is not there for a rollback.' }
    } finally { Remove-Copies }
}

# An old file can have the same text as this version writes for it, for example with empty lists. Then the operator adds a camera
# that the old version refuses.
function Test-CopyOfEqualText {
    Save-Note 'Same'
    $new = [IO.File]::ReadAllText($primary)
    $files = [ordered]@{
        'no version' = [regex]::Replace($new, ',\s*"SavedBy": "[^"]*"', '')
        'a different version' = [regex]::Replace($new, '"SavedBy": "[^"]*"', '"SavedBy": "0.0.1"')
        'a different build' = $new + ' '
    }
    foreach ($name in $files.Keys) {
        try {
            [IO.File]::WriteAllText($primary, $files[$name])
            $profiles = Load-Profiles
            $profiles.Selected.Config = Load-Config ('{"AircraftName":"' + $profiles.Selected.Name + '","SelectedVideoInputName":"New",' +
                '"VideoInputs":[{"Name":"New","Url":"rtsp://new.invalid/live"}]}')
            $profiles.Save()
            $copies = @(Get-Copies)
            if ($copies.Count -ne 1 -or [IO.File]::ReadAllText($copies[0]) -cne $files[$name]) { throw ('No copy of a file with ' + $name) }
            Save-Note 'After'
            if (@(Get-Copies).Count -ne 1) { throw ('A second copy after a file with ' + $name) }
        } finally { Remove-Copies }
    }
}

# Only the retired name is accepted. The error must say where to look.
function Test-UnknownFieldError {
    [IO.File]::WriteAllText($primary, (Get-OldProfile).Replace('GroundPlaneHeightMeters', 'GroundPlaneHeight'))
    $message = ''
    try { Load-Profiles | Out-Null } catch { $message = $_.Exception.GetBaseException().Message }
    foreach ($part in @('profiles.json', 'Old aircraft', 'Front', 'GroundPlaneHeight')) {
        if (-not $message.Contains($part)) { throw ('The error does not name ' + $part + ': ' + $message) }
    }
}

function Set-Channel($Profiles, [int]$Channel) {
    $Profiles.Selected.Config.ActuatorDefinitions[0]['channel'] = [Newtonsoft.Json.Linq.JValue]::new($Channel)
}

# The first window corrects an output and adds an aircraft. The second window makes small changes later.
function Test-SecondWindow {
    Invoke-WithNotifications {
        $first = Load-Profiles; $second = Load-Profiles
        $selected = $first.SelectedId
        Set-Channel $first 3
        $first.Add((Load-Config '{"AircraftName":"Profile Gamma"}')) | Out-Null
        $first.SelectedId = $selected
        $first.Save()
        if ((Get-OldValuesNotice) -ne '') { throw 'A save without a change of a different window gave a notification.' }
        foreach ($enabled in @($true, $false)) {
            $second.Selected.Config.GimbalArrowKeysEnabled = $enabled
            $second.Save()
            $file = Load-Profiles
            if ($file.Aircraft.Count -ne 3 -or $file.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
                throw 'A small save wrote the old profiles of a different window back.'
            }
            if ($file.Selected.Config.GimbalArrowKeysEnabled -ne $enabled) { throw 'The change of the second window is not in the file.' }
        }
        $notice = Get-OldValuesNotice
        foreach ($part in @('"Profile Alpha": The profile file has other values: payloads.', 'On the ground, open Settings and click Save')) {
            if (-not $notice.Contains($part)) { throw ('The notification does not say ' + $part + ': ' + $notice) }
        }
        # A copy, for example the draft of Settings, belongs to the same window.
        foreach ($note in @('Note 1', 'Note 2')) {
            $draft = $second.Clone(); $draft.Aircraft[1].Config.ReceiverType = $note; $draft.Save()
        }
        if ((Load-Profiles).Aircraft[1].Config.ReceiverType -ne 'Note 2') { throw 'A second draft of one window was lost.' }
    }
}

function Assert-SaveRefused($Profiles, [string[]]$Expected) {
    $before = [IO.File]::ReadAllText($primary)
    $message = Get-SaveError $Profiles
    if ([IO.File]::ReadAllText($primary) -cne $before) { throw ('The save changed the file. ' + $message) }
    foreach ($part in $Expected) {
        if (-not $message.Contains($part)) { throw ('The error does not say ' + $part + ': ' + $message) }
    }
    if ($message -match 'ActuatorDefinitions|VideoInputs|GimbalMountMode|Router|Joystick') { throw ('The error has a code name: ' + $message) }
}

# Two changes of one aircraft can each be correct and together drive the wrong output. So the second one is refused, in each
# order. An import puts a different aircraft in the place of this one.
function Test-SameAircraft {
    $changes = [ordered]@{
        payload = { param($aircraft) $aircraft.Config.ActuatorDefinitions[0]['channel'] = [Newtonsoft.Json.Linq.JValue]::new(4) }
        links = { param($aircraft) $aircraft.Config.RouterLocalPort = 14671 }
        name = { param($aircraft) $aircraft.Config.AircraftName = 'Renamed' }
        gimbal = { param($aircraft) $aircraft.Config.JoystickGimbalMaxRateDegSec = 33 }
        import = { param($aircraft) $aircraft.Config = Load-Config ('{"AircraftName":"Imported","RouterLocalPort":14672,' +
            '"ActuatorDefinitions":[{"id":"other","name":"Other","behavior":"RelayToggle","channel":5,"safe_pwm":1000}]}') }
    }
    foreach ($one in $changes.Keys) {
        foreach ($two in $changes.Keys) {
            [IO.File]::WriteAllText($primary, $validPrimary)
            $first = Load-Profiles; $second = Load-Profiles
            & $changes[$one] $first.Selected; $first.Save()
            & $changes[$two] $second.Selected
            # The same result in both windows is not a conflict.
            if ($one -eq $two) { $second.Save() }
            else { Assert-SaveRefused $second @('Both windows changed "', 'Nothing was saved', 'open it again', 'make your entries again') }
        }
    }
}

# The second window still has the old payload output, and a copy of that aircraft would have it too.
function Test-CopyOfOldAircraft {
    $first = Load-Profiles; $second = Load-Profiles
    Set-Channel $first 3; $first.Save()
    $copy = $second.Selected.Config.Clone(); $copy.AircraftName = 'Copy'; $second.Add($copy) | Out-Null
    Assert-SaveRefused $second @('"Copy" can have old values', 'open it again')
}

# Two windows for two aircraft. A different selection is not an old value.
function Test-SelectedAircraft {
    Invoke-WithNotifications {
        $first = Load-Profiles; $second = Load-Profiles
        $first.SelectedId = $added.Id; $first.Save()
        $second.Selected.Config.GimbalArrowKeysEnabled = $true; $second.Save()
        if ((Get-OldValuesNotice) -ne '') { throw ('A different selection gave a warning: ' + (Get-OldValuesNotice)) }
        if ((Load-Profiles).SelectedId -ne $added.Id) { throw 'A small save changed the selected aircraft of the next start.' }
    }
}

# A change of the camera must always work in flight.
function Test-SelectedCamera {
    $profiles = Load-Profiles
    $cameras = Load-Config ('{"VideoInputs":[{"Name":"A","Url":"rtsp://a.invalid/live"},{"Name":"B","Url":"rtsp://b.invalid/live"},' +
        '{"Name":"C","Url":"rtsp://c.invalid/live"}],"SelectedVideoInputName":"A"}')
    $profiles.Selected.Config.VideoInputs = $cameras.VideoInputs
    $profiles.Selected.Config.SelectedVideoInputName = 'A'
    $profiles.Save()
    $first = Load-Profiles; $second = Load-Profiles
    $first.Selected.Config.SelectedVideoInputName = 'B'; $first.Save()
    $second.Selected.Config.SelectedVideoInputName = 'C'; $second.Save()
    if ((Load-Profiles).Selected.Config.SelectedVideoInputName -ne 'C') { throw 'The last camera is not in the file.' }
    Set-Channel $first 3; $first.Save()
    $second.Selected.Config.SelectedVideoInputName = 'A'; $second.Save()
    $file = (Load-Profiles).Selected.Config
    if ($file.SelectedVideoInputName -ne 'A' -or $file.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
        throw 'A camera change after a payload change in the other window did not keep both.'
    }
}

# The first window removes the aircraft that the second window changes.
function Test-RemovedAircraft {
    $first = Load-Profiles; $second = Load-Profiles
    $first.SelectedId = $added.Id; $first.RemoveSelected(); $first.Save()
    $second.Aircraft[1].Config.AudioAlerts = -not $second.Aircraft[1].Config.AudioAlerts
    Assert-SaveRefused $second @('Both windows changed "Profile Beta". Nothing')
}

# The first window also corrects a payload of the other aircraft, and that must stay.
function Test-RemovedTwice {
    $first = Load-Profiles; $second = Load-Profiles
    Set-Channel $first 3
    foreach ($window in @($first, $second)) { $window.SelectedId = $added.Id; $window.RemoveSelected() }
    $first.Save()
    $message = Get-SaveError $second
    if ($message -ne '') { throw ('The same removal in two windows was refused: ' + $message) }
    $file = Load-Profiles
    if ($file.Aircraft.Count -ne 1 -or $file.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
        throw 'The removed aircraft is in the file, or the correction of the other aircraft is lost.'
    }
}

# A selection of what the other window removed. It must not refuse the save, and the next start needs a valid selection.
function Test-ChoiceWithoutTarget {
    # The second window selects the aircraft that the first window removes.
    $first = Load-Profiles; $second = Load-Profiles
    $first.SelectedId = $added.Id; $first.RemoveSelected(); $first.Save()
    $second.SelectedId = $added.Id; $second.Save()
    $file = Load-Profiles
    if ($file.Aircraft.Count -ne 1 -or $file.Selected.Name -ne 'Profile Alpha') { throw 'A removed aircraft is selected.' }
    # The same, but the removal comes last.
    [IO.File]::WriteAllText($primary, $validPrimary)
    $first = Load-Profiles; $second = Load-Profiles
    $second.SelectedId = $added.Id; $second.Save()
    $first.SelectedId = $added.Id; $first.RemoveSelected(); $first.Save()
    if ((Load-Profiles).Selected.Name -ne 'Profile Alpha') { throw 'The selection of a removed aircraft stayed.' }
    # Only a choice of the removed aircraft changed. It does not bring the aircraft back, in either order.
    foreach ($removeFirst in @($true, $false)) {
        [IO.File]::WriteAllText($primary, $validPrimary)
        $first = Load-Profiles; $second = Load-Profiles
        $first.SelectedId = $added.Id; $first.RemoveSelected()
        $second.Aircraft[1].Config.GimbalArrowKeysEnabled = -not $second.Aircraft[1].Config.GimbalArrowKeysEnabled
        if ($removeFirst) { $first.Save(); $second.Save() } else { $second.Save(); $first.Save() }
        if ((Load-Profiles).Aircraft.Count -ne 1) { throw 'A choice kept a removed aircraft.' }
    }
    # One window selects camera B, the other one removes it.
    [IO.File]::WriteAllText($primary, $validPrimary)
    $cameras = '{"VideoInputs":[{"Name":"A","Url":"rtsp://a.invalid/live"},{"Name":"B","Url":"rtsp://b.invalid/live"}],"SelectedVideoInputName":"A"}'
    $profiles = Load-Profiles
    $profiles.Selected.Config.VideoInputs = (Load-Config $cameras).VideoInputs
    $profiles.Selected.Config.SelectedVideoInputName = 'A'; $profiles.Save()
    $first = Load-Profiles; $second = Load-Profiles
    $first.Selected.Config.SelectedVideoInputName = 'B'; $first.Save()
    $second.Selected.Config.VideoInputs.RemoveAt(1); $second.Save()
    $file = (Load-Profiles).Selected.Config
    if ($file.VideoInputs.Count -ne 1 -or $file.SelectedVideoInputName -ne 'A') { throw 'A removed camera is selected or came back.' }
}

function Test-ThreeWindows {
    $first = Load-Profiles; $second = Load-Profiles; $third = Load-Profiles
    Set-Channel $first 3; $first.Save()
    Set-Channel $second 4; Assert-SaveRefused $second @('"Profile Alpha"')
    $third.Selected.Config.GimbalMountMode = 1; Assert-SaveRefused $third @('"Profile Alpha"')
    # A refused window stays refused. A second click must not get through.
    Assert-SaveRefused $second @('"Profile Alpha"')
}

function Test-SameName {
    $first = Load-Profiles; $second = Load-Profiles
    foreach ($window in @($first, $second)) {
        $selected = $window.SelectedId
        $window.Add((Load-Config '{"AircraftName":"Profile Gamma"}')) | Out-Null; $window.SelectedId = $selected
    }
    $first.Save()
    Assert-SaveRefused $second @('Two aircraft have the name "Profile Gamma"', 'Nothing was saved')
}

# The warning about old values goes away when the windows have the same values again.
function Test-NoticeEnds {
    Invoke-WithNotifications {
        $first = Load-Profiles; $second = Load-Profiles
        $channel = $first.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int])
        Set-Channel $first 3; $first.Save()
        $second.Selected.Config.GimbalArrowKeysEnabled = $true; $second.Save()
        if ((Get-OldValuesNotice) -eq '') { throw 'The fixture gave no warning.' }
        Set-Channel $first $channel; $first.Save()
        $second.Selected.Config.GimbalArrowKeysEnabled = $false; $second.Save()
        if ((Get-OldValuesNotice) -ne '') { throw ('The warning stayed: ' + (Get-OldValuesNotice)) }
    }
}

# The work with the file runs in a queue on a different thread. Returns its result.
function Wait-File($Task) {
    if (-not $Task.Wait(15000)) { throw 'The work with the profile file did not end in 15 s.' }
    return $Task.Result
}

# As the plugin at a start, a connect and after Cancel.
function Invoke-CheckFile($Profiles, [bool]$Current = $true) {
    $check = $profilesType.GetMethod('CheckFile', [Reflection.BindingFlags]'Instance,NonPublic')
    # Not a script block, because the queue has no PowerShell.
    $isCurrent = [Linq.Expressions.Expression]::Lambda([Func[bool]], [Linq.Expressions.Expression]::Constant($Current)).Compile()
    Wait-File $check.Invoke($Profiles, [object[]]@($isCurrent)) | Out-Null
}

function Invoke-Hidden($Profiles, [string]$Name, [object[]]$Values) {
    $profilesType.GetMethod($Name, [Reflection.BindingFlags]'Instance,NonPublic').Invoke($Profiles, $Values) | ForEach-Object { if ($_ -is [Threading.Tasks.Task]) { Wait-File $_ } } | Out-Null
}

# At a connect, NOMAD compares this window with the file. A window that never saved must know it too.
function Test-NoticeAtConnect {
    Invoke-WithNotifications {
        $first = Load-Profiles; $second = Load-Profiles
        Set-Channel $first 3; $first.Save()
        Invoke-CheckFile $second
        Assert-Notice (Get-OldValuesNotice) @('"Profile Alpha": The profile file has other values: payloads. On the ground, open Settings and click Save.')
        # A change in flight does not show the same notice again.
        $row = $service.Notifications[0]
        $second.Selected.Config.GimbalArrowKeysEnabled = -not $second.Selected.Config.GimbalArrowKeysEnabled
        Invoke-Hidden $second 'SaveChoice' @('Arrow keys changed.')
        if (-not [object]::ReferenceEquals($row, $service.Notifications[0])) { throw 'A change in flight repeated the warning.' }
        # The arrow keys of the file are different now, but they belong to the other window.
        Invoke-CheckFile $first
        if ((Get-OldValuesNotice) -ne '') { throw ('The arrow keys of the other window gave a warning: ' + (Get-OldValuesNotice)) }
        Invoke-CheckFile (Load-Profiles)
        if ((Get-OldValuesNotice) -ne '') { throw 'A window with the present values gave a warning.' }
    }
}

# The next good save also saves the change in flight, so the row that says "not saved" goes away.
function Test-UnsavedChoiceEnds {
    Invoke-WithNotifications {
        $profiles = Load-Profiles
        [IO.File]::WriteAllText($primary, '{')
        $profiles.Selected.Config.GimbalArrowKeysEnabled = $true
        Invoke-Hidden $profiles 'SaveChoice' @('Arrow keys changed.')
        $shown = @($service.Notifications | ForEach-Object { $_.Title }) -join ''
        if ($shown -ne 'Arrow keys changed. Not saved') { throw ('The operator does not know that the change is not saved: ' + $shown) }
        [IO.File]::WriteAllText($primary, $validPrimary)
        $profiles.Aircraft[1].Config.ReceiverType = 'After'; $profiles.Save()
        if ($service.Notifications.Count -ne 0) { throw 'The row stayed after a good save.' }
        if (-not (Load-Profiles).Selected.Config.GimbalArrowKeysEnabled) { throw 'The change in flight is not in the file.' }
    }
}

# Two windows start before there is a file. Each made its own first aircraft.
function Test-FirstSaves {
    $keptBackup = [IO.File]::ReadAllText($backup)
    [IO.File]::Delete($primary); [IO.File]::Delete($backup)
    try {
        $first = Load-Profiles; $second = Load-Profiles; $third = Load-Profiles
        $first.Selected.Config.ReceiverType = 'First'; $first.Save()
        $second.Selected.Config.ReceiverType = 'Second'
        Assert-SaveRefused $second @('there was no profile file', 'open it again')
        # Without a change of its own. Its aircraft is not in the file, so this save is not a success.
        Assert-SaveRefused $third @('there was no profile file', 'open it again')
        if ((Load-Profiles).Selected.Config.ReceiverType -ne 'First') { throw 'The first save is lost.' }
    } finally { [IO.File]::WriteAllText($backup, $keptBackup) }
}

# Both windows read the backup, because the file is missing. Then the changes of both must be in the new file.
function Test-BackupOnly {
    $keptBackup = [IO.File]::ReadAllText($backup)
    [IO.File]::WriteAllText($backup, $validPrimary); [IO.File]::Delete($primary)
    try {
        $first = Load-Profiles; $second = Load-Profiles
        Set-Channel $first 3; $first.Save()
        $second.Aircraft[1].Config.ReceiverType = 'Second'; $second.Save()
        $file = Load-Profiles
        if ($file.Aircraft[1].Config.ReceiverType -ne 'Second' -or $file.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
            throw 'The file does not have the changes of both windows.'
        }
    } finally { [IO.File]::WriteAllText($backup, $keptBackup) }
}

# The backup is one save old, so it can have an old PWM limit. The date must not depend on the calendar of Windows.
function Test-BackupNotice {
    Invoke-WithNotifications {
        Invoke-CheckFile (Load-Profiles)
        if ($service.Notifications.Count -ne 0) { throw 'A normal start gave a notification.' }
        [IO.File]::Delete($primary)
        [IO.File]::SetLastWriteTime($backup, [DateTime]::new(2026, 5, 4, 3, 2, 1))
        $culture = [Threading.Thread]::CurrentThread.CurrentCulture
        try {
            [Threading.Thread]::CurrentThread.CurrentCulture = [Globalization.CultureInfo]::new('th-TH')
            $window = Load-Profiles; Invoke-CheckFile $window; $open = Get-Draft $window
        } finally { [Threading.Thread]::CurrentThread.CurrentCulture = $culture }
        foreach ($text in @((Get-OldValuesNotice), $open.Notice)) {
            Assert-Notice $text @('The profile file is missing', 'its backup of 2026-05-04 03:02')
        }
    }
}

# Somebody removed the file while the window is open. A change in flight must not make a new file: the second one would
# destroy the last good backup. The operator makes the file again in Settings.
function Test-MissingFile {
    Invoke-WithNotifications {
        $profiles = Load-Profiles; $kept = [IO.File]::ReadAllText($backup)
        [IO.File]::Delete($primary)
        foreach ($enabled in @($true, $false, $true)) {
            $profiles.Selected.Config.GimbalArrowKeysEnabled = $enabled
            Invoke-Hidden $profiles 'SaveChoice' @('Arrow keys changed.')
        }
        if ([IO.File]::Exists($primary) -or [IO.File]::ReadAllText($backup) -cne $kept) { throw 'A change in flight wrote a file.' }
        Assert-Notice (@($service.Notifications | ForEach-Object { $_.Title + ' ' + $_.Message }) -join ' ') @(
            'Arrow keys changed. Not saved It is used now, but not saved: On the ground, open Settings', 'The profile file is missing')
        $open = Get-Draft $profiles
        Assert-Notice $open.Notice @('The profile file is missing', 'the values of this window')
        $open.Profiles.Selected.Config.ReceiverType = 'After'; $open.Profiles.Save(); $file = (Load-Profiles).Selected.Config
        if ($file.ReceiverType -ne 'After' -or -not $file.GimbalArrowKeysEnabled) { throw 'The save did not make the file again.' }
        if ($service.Notifications.Count -ne 0) { throw 'A notification stayed after the save from Settings.' }
    }
}

# The name is for the file of this test, so a running Mission Planner does not disturb it.
function Get-WriterName {
    return $profilesType.GetMethod('LockName', [Reflection.BindingFlags]'Static,NonPublic').Invoke($null, [object[]]@([string]$primary))
}

# Has the file from the return of this function until Dispose. Without a release, the thread ends like a window that ended.
# A thread owns a mutex, so this is a real thread. It needs no second PowerShell runspace.
function New-WriterHolder([string]$Name, [bool]$Release) {
    if (-not ('NomadWriterHolder' -as [type])) {
        Add-Type @'
using System;
using System.Threading;
public sealed class NomadWriterHolder : IDisposable
{
    private readonly ManualResetEvent _taken = new ManualResetEvent(false), _done = new ManualResetEvent(false);
    private readonly Thread _thread;
    public NomadWriterHolder(string name, bool release)
    {
        _thread = new Thread(() =>
        {
            // Without the close, the name stays until a garbage collection, and a later case cannot make its own lock.
            using (var writer = new Mutex(false, name))
            {
                if (!writer.WaitOne(10000)) { return; }
                _taken.Set();
                _done.WaitOne(60000);
                if (release) { writer.ReleaseMutex(); }
            }
        }) { IsBackground = true };
        _thread.Start();
        if (!_taken.WaitOne(30000)) { throw new TimeoutException("The fixture did not take the file."); }
    }
    public void Dispose() { _done.Set(); _thread.Join(); }
    // Releases the item when Windows refuses the first try, and signals that. The save has its own thread.
    public static ManualResetEvent DisposeAtRefusal(IDisposable item)
    {
        var refused = new ManualResetEvent(false);
        EventHandler<System.Runtime.ExceptionServices.FirstChanceExceptionEventArgs> first = null;
        first = (sender, args) =>
        {
            if (!(args.Exception is UnauthorizedAccessException)) { return; }
            AppDomain.CurrentDomain.FirstChanceException -= first;
            item.Dispose(); refused.Set();
        };
        AppDomain.CurrentDomain.FirstChanceException += first;
        return refused;
    }
}
'@
    }
    return [NomadWriterHolder]::new($Name, $Release)
}

# The other window ended in the middle of its save.
function Test-AbandonedSave {
    $profiles = Load-Profiles
    $name = Get-WriterName
    # Without this handle, Windows deletes the name with the thread that has it.
    $kept = [Threading.Mutex]::new($false, $name)
    try {
        (New-WriterHolder $name $false).Dispose()
        $profiles.Selected.Config.ReceiverType = 'After'; $profiles.Save()
    } finally { $kept.Dispose() }
    if ((Load-Profiles).Selected.Config.ReceiverType -ne 'After') { throw 'A window that ended keeps the file.' }
}

# The other window stops in the middle of its save. The wait must not stop the window of the operator for seconds.
function Test-BusyFile {
    $profiles = Load-Profiles
    $wait = $profilesType.GetField('SaveWaitMilliseconds', [Reflection.BindingFlags]'Static,NonPublic')
    if ($null -eq $wait -or $wait.GetRawConstantValue() -gt 500) { throw 'A save can stop the window of the operator too long.' }
    $holder = New-WriterHolder (Get-WriterName) $true
    $clock = [Diagnostics.Stopwatch]::StartNew()
    try {
        Assert-SaveRefused $profiles @('saves the aircraft profiles now', 'Try again')
        $clock.Stop()
    } finally { $holder.Dispose() }
    # The upper limit has time for a slow computer. A load waits for 5 seconds.
    if ($clock.ElapsedMilliseconds -lt 450 -or $clock.ElapsedMilliseconds -gt 4000) {
        throw ('The save waited ' + $clock.ElapsedMilliseconds + ' ms for the file, not 500 ms.')
    }
    $profiles.Save()
}

# During a save, the profile file can be missing for a moment. A new window must not take the backup then.
function Test-LoadDuringSave {
    $holder = New-WriterHolder (Get-WriterName) $true
    [IO.File]::Delete($primary)
    $message = ''
    try { Load-Profiles | Out-Null } catch { $message = $_.Exception.GetBaseException().Message } finally { $holder.Dispose() }
    if (-not $message.Contains('Start this Mission Planner again') -or $message.Contains('Close')) { throw ('A load during a save was not refused: ' + $message) }
}

# What Settings shows. "Notice" is the warning at its top.
function Get-Draft($Profiles, [bool]$Connected = $false) {
    $hidden = [Reflection.BindingFlags]'Instance,NonPublic'
    $draft = Wait-File $profilesType.GetMethod('Draft', $hidden).Invoke($Profiles, @())
    $values = @{}
    foreach ($field in $draft.GetType().GetFields($hidden)) { $values[$field.Name] = $field.GetValue($draft) }
    if ($Connected) { $values.Notice = $values.Connected + $values.Notice }
    return [pscustomobject]$values
}

function Assert-Notice([string]$Notice, [string[]]$Has, [string[]]$HasNot = @()) {
    foreach ($part in $Has) { if (-not $Notice.Contains($part)) { throw ('The warning does not say ' + $part + ': ' + $Notice) } }
    foreach ($part in $HasNot) { if ($Notice.Contains($part)) { throw ('The warning says ' + $part + ': ' + $Notice) } }
}

# The other window corrects the aircraft that is not selected here. A selection of it must use the correction.
function Test-DraftOfPresentFile {
    $window = Load-Profiles
    $other = Load-Profiles; $other.Aircraft[1].Config.JoystickGimbalMaxRateDegSec = 41; $other.Save()
    $file = [IO.File]::ReadAllText($primary); $old = $window.Aircraft[1].Config.JoystickGimbalMaxRateDegSec
    $open = Get-Draft $window $true
    if ($open.Notice -ne '') { throw ('Settings warns about an aircraft that this window does not use: ' + $open.Notice) }
    # The same as Cancel: nothing else follows.
    if ([IO.File]::ReadAllText($primary) -cne $file -or $window.Aircraft[1].Config.JoystickGimbalMaxRateDegSec -ne $old) {
        throw 'The opening of Settings changed the file or the aircraft in use.'
    }
    $open.Profiles.SelectedId = $added.Id; $open.Profiles.Save()
    if ($open.Profiles.Selected.Config.JoystickGimbalMaxRateDegSec -ne 41 -or
        (Load-Profiles).Selected.Config.JoystickGimbalMaxRateDegSec -ne 41) { throw 'A save from Settings used the old value.' }
}

function Test-DraftOfConnectedAircraft {
    $window = Load-Profiles; $other = Load-Profiles; Set-Channel $other 3; $other.Save()
    $line = 'Save changes the outputs of the connected aircraft "Profile Alpha" at once. Check its PWM limits and Safe positions first.'
    Assert-Notice (Get-Draft $window $true).Notice @($line, 'payloads')
    Assert-Notice (Get-Draft $window $false).Notice @('payloads') @('at once')
}

# Two windows with cameras A and B. $Change is for the first window, $InFlight for the second one, which does not save.
function Get-DraftAfter([scriptblock]$Change, [scriptblock]$InFlight = { }) {
    [IO.File]::WriteAllText($primary, $validPrimary)
    $start = Load-Profiles
    $start.Selected.Config.VideoInputs = (Load-Config ('{"VideoInputs":[{"Name":"A","Url":"rtsp://a.invalid/live"},' +
        '{"Name":"B","Url":"rtsp://b.invalid/live","CameraDelayEstimateMs":80}],"SelectedVideoInputName":"A"}')).VideoInputs
    $start.Selected.Config.SelectedVideoInputName = 'A'; $start.Selected.Config.GimbalArrowKeysEnabled = $false; $start.Save()
    $first = Load-Profiles; $second = Load-Profiles
    & $Change $first; $first.Save()
    & $InFlight $second.Selected.Config
    return Get-Draft $second $true
}

# The camera, the arrow keys and a delay that is not in the file belong to this window. Settings keeps them and saves them.
function Test-DraftKeepsUnsaved {
    $open = Get-DraftAfter {
        param($first) $first.Selected.Config.SelectedVideoInputName = 'B'; $first.Selected.Config.GimbalArrowKeysEnabled = $true
    }
    if ($open.Notice -ne '' -or $open.Profiles.Selected.Config.SelectedVideoInputName -ne 'A' -or
        $open.Profiles.Selected.Config.GimbalArrowKeysEnabled) { throw ('Settings took the camera of the other window: ' + $open.Notice) }
    $open.Profiles.Save(); $file = (Load-Profiles).Selected.Config
    if ($file.SelectedVideoInputName -ne 'A' -or $file.GimbalArrowKeysEnabled) { throw 'The file does not have what Settings showed.' }
    $open = Get-DraftAfter { param($first) $first.Aircraft[1].Config.ReceiverType = 'Other' } {
        param($config) $config.SelectedVideoInputName = 'B'; $config.GimbalArrowKeysEnabled = $true
        $config.VideoInputs[1].CameraDelayEstimateMs = 95
    }
    if ($open.Notice -ne '') { throw ('Settings warns about a change that it keeps: ' + $open.Notice) }
    $open.Profiles.Save(); $file = (Load-Profiles).Selected.Config
    if ($file.SelectedVideoInputName -ne 'B' -or -not $file.GimbalArrowKeysEnabled -or
        $file.VideoInputs[1].CameraDelayEstimateMs -ne 95) { throw 'Settings lost a change of this window.' }
}

# The other window changed this aircraft too, so the file wins. The operator must know what is different.
function Test-DraftNamesLostChanges {
    $inFlight = {
        param($config) $config.SelectedVideoInputName = 'B'; $config.GimbalArrowKeysEnabled = $true
        $config.VideoInputs[1].CameraDelayEstimateMs = 0
    }
    $open = Get-DraftAfter { param($first) Set-Channel $first 3 } $inFlight
    Assert-Notice $open.Notice @('payloads, cameras (also detection model, delay and airframe mask)', 'Save takes the values of the file',
        'export them first with Profile actions') @('arrow keys')
    if ($open.Profiles.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3 -or
        $open.Profiles.Selected.Config.SelectedVideoInputName -ne 'B') { throw 'Settings does not show the file with the selected camera.' }
    foreach ($change in @({ param($first) $first.Selected.Config.VideoInputs.RemoveAt(1) },
        { param($first) $first.Selected.Config.VideoInputs[1].Name = 'Rear' })) {
        Assert-Notice (Get-DraftAfter $change $inFlight).Notice @('cameras (') @('payloads', 'arrow keys')
    }
}

# Each setting that is different gives a warning without a code name, also a new setting that this test does not know.
function Test-DraftNamesEachPart {
    $compare = $profilesType.GetMethod('Compare', [Reflection.BindingFlags]'Instance,NonPublic')
    $lists = Load-Config ('{"VideoInputs":[{"Name":"N","Url":"rtsp://n.invalid/live"}],"SelectedVideoInputName":"N",' +
        '"RouterLinks":[{"Id":"n","Port":14750}],' +
        '"Inputs":[{"Id":"n","Name":"N","Device":"test","Source":"Axis","Action":"gimbal:pitch"}]}')
    $file = Load-Profiles; $notices = @{}
    foreach ($property in [Newtonsoft.Json.Linq.JObject]::FromObject($file.Selected.Config).Properties()) {
        $window = Load-Profiles; $setting = $ConfigType.GetProperty($property.Name)
        $value = $setting.GetValue($window.Selected.Config, $null)
        if ($value -is [bool]) { $value = -not $value }
        elseif ($value -is [string]) { $value = $value + ' other' }
        elseif ($value -is [int]) { $value = $value + 1 }
        elseif ($value -is [single]) { $value = [single]($value + 1) }
        else { $value = $setting.GetValue($lists, $null) }
        $setting.SetValue($window.Selected.Config, $value, $null)
        $notice = $compare.Invoke($window, [object[]]@($file))
        # These two belong to the window and not to the aircraft.
        $ofWindow = @('SelectedVideoInputName', 'GimbalArrowKeysEnabled') -contains $property.Name
        if (($notice -eq '') -ne $ofWindow) { throw ('Wrong warning for a different ' + $property.Name + ': ' + $notice) }
        if ($notice -cmatch '[a-z][A-Z]') { throw ('The warning has a code name: ' + $notice) }
        $notices[$property.Name] = $notice
    }
    $names = @{ ActuatorDefinitions = 'payloads'; VideoInputs = 'cameras'; Inputs = 'input controls'; RouterLinks = 'links'
        GimbalMountMode = 'gimbal'; Airframe = 'other settings' }
    foreach ($name in $names.Keys) { Assert-Notice $notices[$name] @(': ' + $names[$name]) }
}

# Links cannot change with a connection. The operator must know that the other window changed them.
function Test-LinksOfOtherWindow {
    function Get-ConnectedError($Draft, $Window) {
        try { $saveForConnection.Invoke($Draft, [object[]]@($Window, $true)) | Out-Null }
        catch { return $_.Exception.GetBaseException().Message }
        return ''
    }
    $window = Load-Profiles; $open = Get-Draft $window $true
    $open.Profiles.Selected.Config.RouterLocalPort = 14680
    Assert-Notice (Get-ConnectedError $open.Profiles $window) @('Disconnect Mission Planner') @('The profile file')
    $other = Load-Profiles; $other.Selected.Config.RouterLocalPort = 14681; $other.Save()
    Assert-Notice (Get-ConnectedError (Get-Draft $window $true).Profiles $window) @('Disconnect Mission Planner', 'The profile file has other links')
}

# Both windows changed one aircraft, this one in flight. Save in Settings then uses the file, and the operator must know it.
function Test-RefusedChoice {
    Invoke-WithNotifications {
        $window = Load-Profiles; $other = Load-Profiles; Set-Channel $other 3; $other.Save()
        $window.Selected.Config.ReceiverType = 'In flight'
        Invoke-Hidden $window 'SaveChoice' @('Camera settings changed.')
        $text = @($service.Notifications | Where-Object { $_.Title -eq 'Camera settings changed. Not saved' } | ForEach-Object { $_.Message }) -join ''
        Assert-Notice $text @('It is used now', 'Save in Settings uses the file; make this change again after it.', 'Both windows changed "Profile Alpha"')
        $open = (Get-Draft $window).Profiles
        if ($open.Selected.Config.ReceiverType -eq 'In flight' -or
            $open.Selected.Config.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) { throw 'Settings does not show the file.' }
    }
}

# Settings showed the file, and the file is gone at Save. A second look at Settings then says that it makes a new file.
function Test-FileGoneInSettings {
    $window = Load-Profiles; $open = (Get-Draft $window).Profiles
    [IO.File]::Delete($primary)
    Assert-Notice (Get-SaveError $open) @('The profile file is missing', 'Nothing was saved', 'open it again')
    if ([IO.File]::Exists($primary)) { throw 'The save made a new file that Settings did not announce.' }
    $again = Get-Draft $window
    Assert-Notice $again.Notice @('The profile file is missing')
    $message = Get-SaveError $again.Profiles
    if ($message -ne '' -or -not [IO.File]::Exists($primary)) { throw ('The second save did not make the file: ' + $message) }
    # The same again after that save, because Settings now shows a file.
    $open = (Get-Draft $again.Profiles).Profiles; [IO.File]::Delete($primary)
    Assert-Notice (Get-SaveError $open) @('The profile file is missing')
}

# A save from Settings gave the plugin other profiles during the read of a check.
function Test-ReplacedProfiles {
    Invoke-WithNotifications {
        $window = Load-Profiles; $other = Load-Profiles; Set-Channel $other 3; $other.Save()
        Invoke-CheckFile $window $false
        if ($service.Notifications.Count -ne 0) { throw 'A check of replaced profiles gave a notification.' }
        Invoke-CheckFile $window $true
        if ((Get-OldValuesNotice) -eq '') { throw 'The fixture gave no notification.' }
    }
}

# The other window removed the aircraft of this window. The page then allows only a selection; the video case tests it.
function Test-DraftWithoutAircraft {
    $window = Load-Profiles; $other = Load-Profiles; $other.RemoveSelected(); $other.Save()
    $open = Get-Draft $window
    Assert-Notice $open.Notice @('The profile file does not have "Profile Alpha". Select an aircraft.')
    if ($open.HasAircraft) { throw 'Settings does not know that the aircraft is missing.' }
    Invoke-WithNotifications {
        Invoke-CheckFile $window
        Assert-Notice (Get-OldValuesNotice) @('The profile file does not have "Profile Alpha"', 'open Settings and select an aircraft') @('click Save')
    }
}

function Test-DraftOfDamagedFile {
    $window = Load-Profiles; $window.Selected.Config.ReceiverType = 'In use'
    [IO.File]::WriteAllText($primary, '{')
    $open = Get-Draft $window
    Assert-Notice $open.Notice @('Export only', 'profiles.json', 'for each export, click New, then load it')
    if ($open.CanSave -or $open.Profiles.Selected.Config.ReceiverType -ne 'In use') { throw 'Settings is not for an export of this window.' }
    Invoke-WithNotifications {
        Invoke-CheckFile $window
        Assert-Notice (@($service.Notifications | ForEach-Object { $_.Title + ' ' + $_.Message }) -join ' ') @(
            'Aircraft settings not checked', 'profiles.json')
    }
}

function Test-ChangeWhileSettingsOpen {
    $window = Load-Profiles; $open = Get-Draft $window
    $other = Load-Profiles; Set-Channel $other 3; $other.Save()
    $open.Profiles.Selected.Config.ReceiverType = 'Entry'
    Assert-SaveRefused $open.Profiles @('Both windows changed "Profile Alpha"', 'open it again', 'make your entries again')
    $again = (Get-Draft $window).Profiles; $again.Selected.Config.ReceiverType = 'Entry'; $again.Save()
    $file = (Load-Profiles).Selected.Config
    if ($file.ReceiverType -ne 'Entry' -or $file.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
        throw 'The second try did not save both changes.'
    }
}

# Two windows start without a file. After the first save, Settings of the second window is the way out.
function Test-DraftAfterFirstSave {
    $keptBackup = [IO.File]::ReadAllText($backup)
    [IO.File]::Delete($primary); [IO.File]::Delete($backup)
    try {
        $first = Load-Profiles; $second = Load-Profiles
        if ((Get-Draft $second).Notice -ne '') { throw 'A first start gives a warning.' }
        $first.Save()
        $open = Get-Draft $second
        Assert-Notice $open.Notice @('The profile file does not have "', 'Select an aircraft')
        $open.Profiles.Save()
        if ((Load-Profiles).SelectedId -ne $first.SelectedId) { throw 'The first aircraft is lost.' }
    } finally { [IO.File]::WriteAllText($backup, $keptBackup) }
}

# This window started from the backup. A different window made the file again, so a save from Settings ends the warning.
function Test-DraftAfterBackup {
    Invoke-WithNotifications {
        [IO.File]::Delete($primary)
        $window = Load-Profiles; Invoke-CheckFile $window
        if ((Get-OldValuesNotice) -eq '') { throw 'The start from the backup gave no warning.' }
        [IO.File]::WriteAllText($primary, $validPrimary)
        (Get-Draft $window).Profiles.Save()
        $titles = @($service.Notifications | ForEach-Object { $_.Title }) -join '; '
        if ($titles -ne '') { throw ('A warning stayed: ' + $titles) }
    }
}

# One window changes a payload, the other one only its arrow keys. The file must get both, in each order.
function Test-ChoiceOfOtherWindow {
    foreach ($choiceFirst in @($true, $false)) {
        [IO.File]::WriteAllText($primary, $validPrimary)
        $choice = Load-Profiles; $payload = Load-Profiles
        $keys = -not $choice.Selected.Config.GimbalArrowKeysEnabled
        $choice.Selected.Config.GimbalArrowKeysEnabled = $keys; Set-Channel $payload 3
        if ($choiceFirst) { $choice.Save(); $payload.Save() } else { $payload.Save(); $choice.Save() }
        $file = (Load-Profiles).Selected.Config
        if ($file.GimbalArrowKeysEnabled -ne $keys -or $file.ActuatorDefinitions[0]['channel'].ToObject([int]) -ne 3) {
            throw 'A payload change and the arrow keys of the other window are not both in the file.'
        }
    }
}

# A change in flight must not make a new file from the old backup, because the next start would not warn then.
function Test-SaveAfterBackup {
    Invoke-WithNotifications {
        # The newest notification is the first one in the list, and the order is not a part of this case.
        function Get-Titles { return @($service.Notifications | ForEach-Object { $_.Title } | Sort-Object) -join '; ' }
        [IO.File]::Delete($primary)
        $profiles = Load-Profiles; Invoke-CheckFile $profiles
        $draft = $profiles.Clone(); $draft.Selected.Config.GimbalArrowKeysEnabled = $true
        Invoke-Hidden $draft 'SaveChoice' @('Arrow keys changed.')
        if ([IO.File]::Exists($primary)) { throw 'A change in flight made a new file from the backup.' }
        if ((Get-Titles) -ne 'Arrow keys changed. Not saved; Check the aircraft settings') { throw ('Wrong notices: ' + (Get-Titles)) }
        $shown = @($service.Notifications | ForEach-Object { $_.Message }) -join ' '
        foreach ($part in @('It is used now, but not saved', 'On the ground, open Settings and click Save', 'its backup of')) {
            if (-not $shown.Contains($part)) { throw ('The notice does not say ' + $part + ': ' + $shown) }
        }
        # The operator checked the aircraft in Settings.
        $draft.Save()
        if ((Get-Titles) -ne '') { throw ('The warning stayed after the save from Settings: ' + (Get-Titles)) }
        Invoke-CheckFile (Load-Profiles)
        if ((Get-Titles) -ne '') { throw 'A start with a good file gave a warning.' }
    }
}

# Mission Planner as administrator makes the lock with rights that a normal window does not have.
function Test-OtherRights {
    $profiles = Load-Profiles
    $rights = [Security.AccessControl.MutexSecurity]::new()
    $user = [Security.Principal.WindowsIdentity]::GetCurrent().User
    $rights.AddAccessRule([Security.AccessControl.MutexAccessRule]::new($user, 'FullControl', 'Deny'))
    $created = $false
    $lock = [Threading.Mutex]::new($false, (Get-WriterName), [ref]$created, $rights)
    try {
        if (-not $created) { throw 'The fixture did not make the lock.' }
        $clock = [Diagnostics.Stopwatch]::StartNew()
        Assert-SaveRefused $profiles @('saves the aircraft profiles now', 'Try again')
        if ($clock.ElapsedMilliseconds -lt 450) { throw 'The save did not try again within its wait.' }
        # Mission Planner as administrator has the lock only during its save.
        (New-WriterHolder ('Local\NOMAD-test-' + [guid]::NewGuid().ToString('N')) $true).Dispose()
        $refusal = [NomadWriterHolder]::DisposeAtRefusal($lock)
        $message = Get-SaveError $profiles
        if ($message -ne '') { throw ('A short save of an administrator window refused this save: ' + $message) }
        if (-not $refusal.WaitOne(0)) { throw 'The fixture did not refuse the first try.' }
    } finally { $lock.Dispose() }
}

# One Mission Planner raises a limit again and again. This process opens windows and changes the other aircraft.
function Test-TwoProcesses {
    $script = Join-Path $directory 'window.ps1'; $failure = Join-Path $directory 'window.txt'
    # A slow computer can hold the file for longer than one wait, and the operator would then try again.
    $save = @'
function Save-Window($Window) {
    foreach ($try in 1..20) {
        try { $Window.Save(); return }
        catch { if ($try -eq 20 -or -not $_.Exception.GetBaseException().Message.Contains('saves the aircraft profiles now')) { throw } }
    }
}
'@
    . ([scriptblock]::Create($save))
    $events = 'Local\NOMAD-test-' + [guid]::NewGuid().ToString('N')
    $half = [Threading.EventWaitHandle]::new($false, 'ManualReset', $events + 'half')
    $go = [Threading.EventWaitHandle]::new($false, 'ManualReset', $events + 'go')
    [IO.File]::WriteAllText($script, @'
param([string]$Tools, [string]$MissionPlanner, [string]$Plugin, [string]$Primary, [string]$Failure, [string]$Events)
$ErrorActionPreference = 'Stop'
__SAVE__
try {
    . $Tools
    [AppDomain]::CurrentDomain.add_AssemblyResolve((New-HostAssemblyResolver $MissionPlanner))
    [Reflection.Assembly]::LoadFrom((Join-Path $MissionPlanner 'Newtonsoft.Json.dll')) | Out-Null
    [Reflection.Assembly]::LoadFrom((Join-Path $MissionPlanner 'MissionPlanner.exe')) | Out-Null
    $assembly = [Reflection.Assembly]::LoadFrom($Plugin)
    $hidden = [Reflection.BindingFlags]'Static,NonPublic'
    $assembly.GetType('NOMAD.MissionPlanner.Log', $true).GetField('_logPath', $hidden).SetValue($null, $Failure + '.log')
    $window = $assembly.GetType('NOMAD.MissionPlanner.NOMADProfiles', $true).GetMethod('LoadFromPaths', $hidden).Invoke(
        $null, [object[]]@($Primary, ($Primary + '.bak')))
    $half = [Threading.EventWaitHandle]::OpenExisting($Events + 'half'); $go = [Threading.EventWaitHandle]::OpenExisting($Events + 'go')
    foreach ($limit in 61..80) {
        $window.Selected.Config.JoystickGimbalMaxRateDegSec = $limit
        Save-Window $window
        # The other process now saves between two saves of this one.
        if ($limit -eq 70) { [void]$half.Set(); if (-not $go.WaitOne(60000)) { throw 'The other process did not save.' } }
    }
} catch { [IO.File]::WriteAllText($Failure, $_.Exception.ToString()); exit 1 }
'@.Replace('__SAVE__', $save))
    $list = @('-NoProfile', '-STA', '-ExecutionPolicy', 'Bypass', '-File', $script, (Join-Path $PSScriptRoot 'windows_build_tools.ps1'),
        (Join-Path ${env:ProgramFiles(x86)} 'Mission Planner'), $Plugin.Location, $primary, $failure, $events) | ForEach-Object { '"' + $_ + '"' }
    $other = Start-Process powershell -ArgumentList $list -PassThru -WindowStyle Hidden
    [void]$other.Handle
    $clock = [Diagnostics.Stopwatch]::StartNew(); $last = 0; $count = 0; $between = 0
    try {
        do {
            $ended = $other.HasExited
            $window = Load-Profiles
            $limit = [int]$window.Selected.Config.JoystickGimbalMaxRateDegSec
            if ($last -gt 60 -and $limit -lt $last) { throw "The old limit $limit came back after $last." }
            $last = $limit
            $count++; $window.Aircraft[1].Config.ReceiverType = "Change $count"; Save-Window $window
            # The other process waits after its half. Then it goes on after 5 saves of this one.
            if ($half.WaitOne(0)) { $between++; if ($between -eq 5) { [void]$go.Set() } }
        } while (-not $ended -and $clock.Elapsed.TotalSeconds -lt 120)
        if (-not $ended) { throw 'The other process did not end.' }
        if ($other.ExitCode -ne 0) { throw ('The other process failed: ' + [IO.File]::ReadAllText($failure)) }
    } finally { if (-not $other.HasExited) { $other.Kill(); $other.WaitForExit() }; $other.Dispose(); $half.Dispose(); $go.Dispose() }
    if ($between -lt 5) { throw 'The two processes did not save between each other.' }
    $file = Load-Profiles
    if ($file.Selected.Config.JoystickGimbalMaxRateDegSec -ne 80 -or $file.Aircraft[1].Config.ReceiverType -ne "Change $count") {
        throw 'A change of one process is lost.'
    }
}

function Test-DamagedFileAtSave {
    $profiles = Load-Profiles
    [IO.File]::WriteAllText($primary, '{')
    Assert-SaveRefused $profiles @('profiles.json', 'Do not close this window', 'profiles.json.bak', 'for each export, click New, then load it')
}

function Read-FixtureLog {
    $flush = $Plugin.GetType('NOMAD.MissionPlanner.Log', $true).GetMethod('Flush', [Reflection.BindingFlags]'Static,NonPublic')
    if (-not $flush.Invoke($null, [object[]]@(30000))) { throw 'The log did not finish.' }
    return [IO.File]::ReadAllText($fixtureLogPath)
}

# Windows refuses the write or the read. The notification and the log have the cause, without the folder of the operator.
function Test-RefusedFileCause {
    $before = Read-FixtureLog
    $notify = $Plugin.GetType('NOMAD.MissionPlanner.Guard', $true).GetMethod('NotifyClick', [Reflection.BindingFlags]'Static,NonPublic')
    foreach ($case in @(@('Read', 'Configuration was not saved. '), @('None', 'NOMAD cannot read profiles.json. '))) {
        Invoke-WithNotifications {
            $profiles = Load-Profiles
            $held = [IO.File]::Open($primary, [IO.FileMode]::Open, [IO.FileAccess]::Read, [IO.FileShare]$case[0])
            $caught = $null
            try { $profiles.Save() } catch { $caught = $_.Exception.InnerException } finally { $held.Dispose() }
            if ($null -eq $caught) { throw 'Windows did not refuse the file.' }
            $notify.Invoke($null, [object[]]@('Fixture save', $caught)) | Out-Null
            $shown = [string]($service.Notifications | Where-Object { $_.Title -like 'Fixture save*' } | ForEach-Object { $_.Message })
            if (-not $shown.StartsWith($case[1]) -or $shown.Length -lt $case[1].Length + 10 -or $shown.Contains($directory) -or
                $shown.Contains('.tmp')) { throw ('The operator does not get the cause, or gets a path: ' + $shown) }
        }
    }
    $lines = (Read-FixtureLog).Substring($before.Length)
    foreach ($text in 'Configuration was not saved. ', 'NOMAD cannot read profiles.json. ') {
        if (-not $lines.Contains($text)) { throw ('The log does not have the cause: ' + $text) }
    }
    if ($lines.Contains($directory)) { throw 'The log has the folder of the operator.' }
}

function Invoke-AircraftProfileUiTests {
    param($Plugin, $ConfigType)

    $instance = [Reflection.BindingFlags]'Instance,NonPublic'
    $static = [Reflection.BindingFlags]'Static,NonPublic'
    $profilesType = $Plugin.GetType('NOMAD.MissionPlanner.NOMADProfiles', $true)
    $formType = $Plugin.GetType('NOMAD.MissionPlanner.NOMADSettingsForm', $true)
    $outputType = $Plugin.GetType('NOMAD.MissionPlanner.OutputController', $true)
    $gimbalType = $Plugin.GetType('NOMAD.MissionPlanner.GimbalController', $true)
    $alpha = Load-Config ('{"AircraftName":"Alpha UI",' +
        '"JoystickGimbalMaxRateDegSec":30,"FlightControllerModel":"Alpha controller"}')
    $arguments = New-Object object[] 1
    $arguments[0] = $alpha
    $profiles = $profilesType.GetConstructor([type[]]@($ConfigType)).Invoke($arguments)
    $alphaId = $profiles.SelectedId
    $beta = Load-Config ('{"AircraftName":"Beta UI","RouterLocalPort":14653,' +
        '"VideoInputs":[{"Name":"Camera","Url":"rtsp://beta-ui.invalid/stream"}],"SelectedVideoInputName":"Camera",' +
        '"FlightControllerModel":"Beta controller","ReceiverType":"Beta receiver",' +
        '"GimbalMountMode":3,"JoystickGimbalMaxRateDegSec":80,' +
        '"Inputs":[{"Id":"beta_input","Name":"Beta control","Device":"missing","Source":"Axis","Axis":"Rz","Action":"gimbal:pitch"}],' +
        '"ActuatorDefinitions":[{"id":"beta","name":"Beta","behavior":"RelayToggle","channel":0,"safe_pwm":1000}]}')
    $betaId = $profiles.Add($beta).Id
    $profiles.SelectedId = $alphaId
    $outputType.GetMethod('Initialize', $static).Invoke($null, [object[]]@($alpha)) | Out-Null
    $initialGeneration = $outputType.GetProperty('Generation', $static).GetValue($null)
    $gimbalType.GetMethod('ApplyProfile', $static).Invoke($null, [object[]]@($alpha)) | Out-Null
    $dispatchType = $Plugin.GetType('NOMAD.MissionPlanner.GimbalDispatch', $true)
    $angles = $dispatchType.GetConstructors($instance) | Where-Object { $_.GetParameters().Count -eq 4 }
    $sent = $angles.Invoke([object[]]@($null, [double]12, [double]18, [double]0))
    $binding = $gimbalType.GetProperty('BindingRevision', $static).GetValue($null)
    $gimbalType.GetMethod('Record', $static).Invoke($null, [object[]]@($binding, $sent)) | Out-Null
    $arguments[0] = $profiles
    $form = $formType.GetConstructor([type[]]@($profilesType)).Invoke($arguments)
    function Profile-Control([string]$Name) {
        return $formType.GetField($Name, $instance).GetValue($form)
    }
    try {
        $selector = Profile-Control '_cmbAircraft'
        (Profile-Control '_txtFlightController').Text = 'Alpha draft controller'
        $selector.SelectedItem = $form.Profiles.Aircraft[1]
        if ($form.Profiles.SelectedId -ne $betaId -or
            (Profile-Control '_txtFlightController').Text -ne 'Beta controller' -or
            (Profile-Control '_txtReceiver').Text -ne 'Beta receiver' -or
            [decimal](Profile-Control '_numRouterLocalPort').Text -ne 14653 -or
            (Profile-Control '_txtVideoUrl').Text -ne 'rtsp://beta-ui.invalid/stream') {
            throw 'Aircraft selection did not restore the selected notes and connection controls.'
        }
        if ((Profile-Control '_cmbGimbalMountMode').SelectedIndex -ne 3 -or
            [decimal](Profile-Control '_numJoyGimbalMaxRate').Text -ne 80 -or
            (Profile-Control '_inputList').Items.Count -ne 1 -or
            $form.Config.Inputs[0]['Axis'].Value -ne 'Rz' -or
            $form.Config.ActuatorDefinitions[0]['id'].ToString() -ne 'beta' -or
            (Profile-Control '_payloadList').Items.Count -ne 1) {
            throw 'Aircraft selection lost gimbal, actuator or unavailable-backend input settings.'
        }
        (Profile-Control '_numJoyGimbalMaxRate').Text = '90'
        $selector.SelectedItem = $form.Profiles.Aircraft[0]
        if ((Profile-Control '_txtFlightController').Text -ne 'Alpha draft controller' -or
            [decimal](Profile-Control '_numJoyGimbalMaxRate').Text -ne 30) {
            throw 'Returning to an aircraft did not restore its independent draft.'
        }
        $formType.GetMethod('AddAircraft', $instance).Invoke($form, [object[]]@($true)) | Out-Null
        if ($form.Profiles.Aircraft.Count -ne 3 -or $form.Profiles.SelectedId -eq $alphaId -or
            $form.Config.FlightControllerModel -ne 'Alpha draft controller') {
            throw 'Copy did not create an independent aircraft identity and configuration.'
        }
        $formType.GetMethod('RemoveAircraft', $instance).Invoke($form, @()) | Out-Null
        $formType.GetMethod('AddAircraft', $instance).Invoke($form, [object[]]@($false)) | Out-Null
        if ($form.Config.FlightControllerModel -ne '' -or
            $form.Config.ActuatorDefinitions.Count -ne 0) {
            throw 'New aircraft inherited another aircraft''s notes or actuator mappings.'
        }
        $formType.GetMethod('RemoveAircraft', $instance).Invoke($form, @()) | Out-Null
        $imported = Load-Config '{"AircraftName":"Imported UI"}'
        $formType.GetMethod('LoadAircraftConfiguration', $instance).Invoke($form, [object[]]@($imported)) | Out-Null
        $formType.GetMethod('LoadSettings', $instance).Invoke($form, @()) | Out-Null
        if ($form.Profiles.SelectedId -ne $alphaId -or (Profile-Control '_txtAircraftName').Text -ne 'Imported UI' -or
            $form.Profiles.Aircraft[1].Config.JoystickGimbalMaxRateDegSec -ne 90) {
            throw 'Import replaced another profile or lost independent draft edits.'
        }
        if ($profiles.Aircraft.Count -ne 2 -or $profiles.SelectedId -ne $alphaId -or
            $profiles.Selected.Config.FlightControllerModel -ne 'Alpha controller' -or
            $gimbalType.GetProperty('MaxRateDegSec').GetValue($null, $null) -ne 30 -or
            $gimbalType.GetProperty('TargetPitchDeg').GetValue($null, $null) -ne 12 -or
            $gimbalType.GetProperty('TargetRollDeg').GetValue($null, $null) -ne 18 -or
            $outputType.GetProperty('Generation', $static).GetValue($null) -ne $initialGeneration) {
            throw 'Draft profile changes affected the live collection, gimbal or native output generation before Save.'
        }
    } finally { $form.Dispose() }
    Write-Host 'Real aircraft selector, draft isolation, copy/new/remove, import and native output isolation checks passed.'
}
