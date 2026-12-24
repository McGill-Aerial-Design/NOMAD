# Development

Read [architecture](architecture.md) for code ownership and Mission Planner APIs.
Builds/tests never install the plugin or open operator aircraft connections.
Run commands from the repository root. Preserve operator profiles and ignored evidence.

## Build without installation

Windows needs the reviewed Mission Planner host from
[target metadata](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/release/mission-planner-target.json),
Visual Studio/MSBuild with Roslyn and the .NET Framework 4.8 targeting pack, plus Pixi.
The build checks the host version in `%ProgramFiles(x86)%\Mission Planner` before preparing assets or compiling.
Both plugin and worker use that verified folder, including the worker's copied support libraries.
Python/Pixi supports development, documentation and simulator tools.

```powershell
pixi run build-plugin-only
pixi run build-installer
pixi run test-plugin-installer
```

The first command produces `mission_planner/src/bin/Release/NOMADPlugin.dll` and
`build/release/plugin-build.json`, binding its hash to the base commit, product
source hashes (including compiled XAML), reviewed host and every embedded media bundle file. The release version lives in
`scripts/build/build_plugin_windows.ps1`. Host references are non-copy-local.
The installer build verifies that proof against the current source before
embedding the DLL and notices into `build/installer/NOMAD-version-Setup.exe`.
The script builds the media worker before embedding it in the plugin. Direct IDE
builds require a prepared bundle; use the script for checked artifacts.

`prepare_vision.ps1` verifies pinned archives and every asset before compilation.
The DLL embeds a hash-verified worker executable, configuration and existing private
managed dependencies. The worker embeds ONNX Runtime 1.24.4 (DirectML build), DirectML 1.15.4,
OpenCvSharp, YOLOX Nano, the EfficientTAM Ti512 export and license notices.
Detection uses the CPU provider; GPU Object tracking is explicit per camera.
The worker also embeds the pinned 0.7 MB ViTTrack CPU template model and Apache license
for small or poorly separated selections and box proposals on separated ones; this
requires no GPU or additional runtime.
`VisionPacker.cs` packs each file for the worker with LZMS from `cabinet.dll`, into `build/vision/packed`. On one
Windows version, equal inputs give equal bytes. The first build packs all files, which takes some minutes. A later build
packs only a file whose input, packer or packed bytes changed. The plugin and the installer do not compress the worker
again, because that saves almost nothing.
The build fails if the DLL is larger than `$maximumPluginBytes` in `scripts/build/build_plugin_windows.ps1`.
Increase this limit only when the team accepts a larger download.
The installed plugin extracts verified assets and performs no downloads. `VisionRuntime` unpacks a file when a feature
first needs it, and checks the unpacked bytes against the pinned SHA-256. The size of each file is also pinned: when an
input changes, update both in `VisionRuntime.Files` or `EfficientTamCore.Files`. The file gets its final name only after
the check. `VisionUnpacker` uses only the `cabinet.dll` in System32, and needs Windows 8 or later. Each part that it
unpacks starts the time budget of the operation again. If an extraction stops, the next start extracts the file again.
A cached file with a wrong hash is replaced, so the extraction does not force the bytes to the disk. If a vision file
cannot be written, the operator sees its name.
One load of vision files runs at a time. A load that waits for another load has no time limit, but a cancel stops it.
Each plugin version extracts the worker to its own folder in `media`, in the Mission Planner data folder. The folder
name is the hash of the bundle. The worker extracts each set of vision files to its own folder in `vision`. This
folder name ends with the hash of one file of the set. When only another file changes, the folder stays the same.
After the worker starts, `MediaWorkerFolders` removes the `media` and `vision` folders of other versions, and the parts
of stopped extractions that are older than 10 minutes. It keeps a folder that a process uses, a folder with other files
or another name, and each link. If the path to `media` or `vision` contains a link, it removes nothing there. The log
has one line for each old folder, with the reason if the folder stays.
An open file holds a folder against the cleanup of another version. From the first video start until it closes,
Mission Planner holds the `media` folder of its version. The worker holds each `vision` folder from before its first
file until the worker stops. If a folder refuses the hold, the log says so and the files in the folder still work.
`VisionRuntime` retains native C-runtime isolation inside the child (GStreamer can
also load a conflicting C runtime);
it requires an installed System32 Visual C++ runtime 14.44 or later.
Preserve that activation-context/load order when changing native dependencies.

Installation is a separate [closed-MP operation](operations.md#plugin-installation).

## Product checks

Run the focused check first, then relevant gates once for the final diff.
[Windows CI](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/.github/workflows/csharp.yml)
is the complete executable gate list. Host-dependent checks require reviewed MP
assemblies; UI checks run in isolated STA fixtures and router checks use loopback sockets.

| Change | Commands (`pixi run <task>`) |
|---|---|
| Build/tooling | `test-plugin-build-only`, `build-plugin-only`, `lint-plugin` |
| Core boundary (sources without host or UI types) | `test-plugin-core` |
| Profiles/configuration/storage | `test-plugin-config-validation` (includes aircraft profiles, storage, setup editors and health observations); `test-aircraft-profiles` for a focused run |
| Team repositories and flight logs | `test-plugin-team` (local Git repositories, no network) |
| Gimbal/payload/HID | `test-plugin-gimbal`, `test-plugin-payload`, `test-plugin-gimbal-ui` |
| UI and routing | `test-plugin-ui`, `test-plugin-router-ui`, `test-ground-router-logic` |
| Fence/editor | `test-plugin-geometry`, `test-plugin-fence` |
| Video/vision | `test-plugin-video`, `test-plugin-vision` |
| Alerts/version/termination | `test-plugin-audio`, `test-plugin-version`, `test-plugin-termination` |
| Simulation | `test-simulation-host`, `test-plugin-simulation` |
| Installer | `build-installer`, `test-plugin-installer` (includes package/resource checks) |

Fixtures establish known state, perform one action and observe independent results
with deadlines and diagnostic failures. Retain invalid, boundary and fault cases.
Use temporary storage and owned resources; no test should rewrite real profiles.
Report passed, failed, skipped and unavailable separately.

To review the UI, build the plugin and run `render-plugin-ui`. It draws each page and state off screen
in `build/ui-render/`. Open the `sheet-*.png` files first. `index.json` lists the images, layout and
accessibility findings, exclusions and unavailable states. `by_type` counts a defect in each image.
`distinct_by_type` counts it one time for each element, for all states, sizes and pages that show the element. A widget
that a page shows and that also has its own image counts two times. Findings do not fail the run. The run fails if a
new UI class has no image and no exclusion reason. A class that is collapsed in all states has no image.
`-Only <page text>` draws some pages only, and it deletes the images of the other pages. If no page matches, the run fails and keeps the images of the last run.

The video gate also starts the real embedded child with synthetic capture/inference
fixtures. It holds constructors, initialization, update, capture and teardown, checks
UI/preview deadlines at 30/60/120 FPS, injects process loss and verifies one plain-only
recovery, shared receiver ownership, native parent-module exclusion and actual worker
CPU inference. `-Filter <case substring>` runs a focused video case. Fixtures never
open a camera or real aircraft. The parent pixel pool is bounded to 512 MiB allocated
and 128 MiB idle; frame dimensions retain the existing 16,384/64M-pixel ceilings.

The video gate writes `PASS: <case>` or `FAIL: <case>` for each case. It ends with
one summary line: passed, failed and skipped counts, and the primary failure.
By default, the first failure skips all later cases. CI uses this default.
`-KeepGoing` runs all cases after a failure. The exit code is still 1.
In this mode, a later failure can come from the state of the primary failure.
Examine the primary failure first. `-Exact <case name>` runs one case, and
`-Except <case name>` leaves one out. CI runs `path planner forest benchmark` in a different job than all other video
cases. Both jobs fail if no case has that name.

A video case that does not end in 10 minutes fails. The gate prints the managed stack of each thread and the owners of
the locks, and then it ends the program. No later case runs. The longest case needs 3.5 minutes on a GitHub machine. The
other gates have no such limit: GitHub stops their job after 30 minutes and shows only the last lines.

The video gate also measures what stopped while its cases ran. It changes no check. Each kind of gap has a witness:

- `machine`: a second process of high priority. Only the computer can stop it.
- `disk(C:)`: a write of 4 kB to this drive, four times each second. The system drive and the drive of the temporary
  files each have a witness. If they are the same drive, there is one.
- `program`: a thread of highest priority in the test host. A stop of the process or a garbage collection stops it.
- `UI`: the UI thread runs no message.

After each failed case, the gate prints the gaps over 100 ms with the CPU load, page faults, garbage collections and
free memory. A UI gap also shows the CPU time, the wait reason and the stack of the UI thread. `disk use` names the
programs that read pages or files from the disk in the same seconds, also programs that do not belong to the tests.
At the end, one line starts with `Stalls:`. The lines below it show the UI gaps over 300 ms with an aircraft connected,
also in cases that passed. Some cases stop the UI thread on purpose. The case with the 3 s suspension always gives a
`program` gap of 3 s, which shows that the witness works. `no machine witness` tells that the second process did not
start or has ended, so nothing measured the computer and the disk. The soak summary has the `Stalls:` line of each run.

The **soak** workflow finds cases that fail only sometimes. It runs the simulation gate, the video gate with
`-KeepGoing` and the vision gate on 20 runners. Start it from the GitHub **Actions** tab, and select 1 to 40 runners.
A pull request that changes the workflow also starts it. The run summary counts the failures of each gate and of each
video case. A run with no result counts as a failure. A runner stops after 35 minutes.

The gates of both workflows use the action `.github/actions/quiet-runner`. It moves the temporary files to drive D: and
stops the start of Windows installations. The system drive of a GitHub machine is slow, and the video gate writes 3 GB of
temporary files. The action refuses to run on a computer that is not a Windows machine of GitHub. It changes no limit of a
test. It does not load files before the gates, because a slow first use is a fault of the plugin. If the machine has no
second drive with NTFS, the action shows a warning and the temporary files stay on the system drive.

**Re-run failed jobs** does not hide a failure. The summary reads all attempts of a run, and one failed attempt makes
the run a failure. It also counts the runs with more than one attempt. To measure again, start a new soak.

Each video case must pass alone. A case sets up the workers, selections and
frames that it needs. It does not use the state of an earlier case.
`scripts/build/test_plugin_video_alone.ps1` runs each case alone and lists the
cases that fail. Build the harness with `test-plugin-video` first.

The vision gate runs the embedded depth model on a fixture frame. It checks pooling, a finite grid and the CPU time.
The video case `obstacle pipeline latency` measures each stage from a camera frame to the MAVLink connection.
It fails when the p95 is more than about 1.5 times the measured value. Set `NOMAD_LATENCY_REPORT` to a file to keep
the report. Set `NOMAD_DEPTH_LOAD=1` to report the tracker update time while the real depth model runs at 0–30 Hz.
`-DepthOnly` runs only the depth cases.

`pixi run measure-plugin-performance` measures the built plugin on an idle Windows machine. It does not start Mission
Planner. It reports the package size, the startup time on the UI thread, the media worker start and the UI stalls.
It then plays 1080p test video for `-SoakMinutes` (default 2, maximum 180) and reports the growth of memory and handles.
The JSON report in `build/tests/perf` names what each section leaves out. Use 30 minutes or more to judge growth.

- UI stalls: five runs open each page. The report gives the median and the maximum of the largest gap in each phase.
  Compare the medians. One run can differ from another by more than 200 ms.
- `unexplained_ms` is the startup time that no step in the list explains. If its median is larger than the
  differences between its runs, `Init` has a step that the list does not have. Add the step to the list.
- If other programs use more than 15% of the CPU before the run, the report has `idle: false` and the command shows a
  warning. Do not compare those times.
- The command sets no limits on the times. It fails when it cannot measure a section. It also fails when the Video
  page shows less than 15 frames each second for 10 seconds, because the picture is then frozen or too slow.

`python scripts/simulation/follow_avoidance_sitl.py --sitl "<Mission Planner>/sitl"` runs Mission Planner's
ArduCopter SITL with the fly-follow message shapes. It checks avoidance, a clear-sector control and the guided timeout.
It also checks LOITER avoidance with the pitch stick held forward (RC override), and its clear-sector control.
The `goto` cases send a GUIDED position target past a pole, with and without BendyRuler (`OA_TYPE` = 1).
The `blind-turn` case hovers facing east with a trunk 28 m north, then sends a target 80 m north.
It sends only the trunks that the forward camera confirmed, with the obstacle memory rules.
`blind-turn-control` sends true sectors in all directions. Set the camera with `--hfov` and `--scan-hz`.
Set the trunk distance with `--trunk-m`.
The `forest` case flies a GUIDED target through a seeded trunk corridor (`--seeds`). It sends true sectors,
or the camera view with `--camera`. `--latency-ms` delays the sectors.
`--points` sends levelled `OBSTACLE_DISTANCE_3D` points, as the plugin does, in place of sectors.
`--plugin-points` sends points with the plugin rule: the nearest confirmed point in each 5-degree bin.
With `--camera`, these points come only from the camera view, and the memory keeps them for 10 s.
The forest cases also report the path length over the shortest path with the same clearance.
They also count stops and course reversals.
`--corridor-dir <folder>` reads each corridor from a JSON file in that folder.
If the file is missing, the script writes it. Other tools can then fly the same corridor.
`--results <file>` adds each forest result to the file as one JSON line.
`scripts/simulation/follow_planner_sitl.py --driver "dotnet GotoDriver.dll"` flies the NOMAD planner to the same goal.
Build the driver from `mission_planner/tests/goto` with the .NET 8 SDK. It runs on Linux and Windows.
Set the corridor with `--case` and `--corridor-dir`, and the speed with `--speed`.
The driver flies the NOMAD fly to here law, so the copter yaws to the course first.
`--face 180` turns the copter in place before the go-to, so the goal starts behind it.
`--plugin-points` sends ArduPilot the points of the camera view, 0.3 s late, so its simple avoidance acts.
Use it with `--param AVOID_MARGIN=<metres>`. `--variant <name>` names the rows in `--results`.
`--withhold` sends what the plugin sends: no proximity message while the go-to flies.
With `--driver`, `--stall <s>` stops the setpoints at that time.
`python scripts/simulation/planner_authority_sitl.py --sitl <arducopter> <case>` measures what ArduPilot does when
NOMAD's points stop and start again. The cases are `silence`, `start`, `resume`, `pilot`, `loiter` and `stall`.
`forest-open` adds 60 m of open ground and flies at `WP_SPD` 10 with the `OA_SPD_NEAR` limit. It needs the
NOMAD-built SITL, because Mission Planner's SITL does not have that parameter.
`forest-walled` puts walls beside the corridor and behind the start. BendyRuler does not pass it yet.
`--param NAME=VALUE` adds an ArduPilot parameter and checks its value.
It needs `pymavlink` and never opens a real aircraft.

The private worker checks frame progress at 2 s, selection initialization
at 5 s, cold media runtime/model preparation at 120 s and cleanup at 2 s. Parent Stop never waits
on these deadlines; background completion confirms resource retirement or owned
process exit and closes its process handle. Startup and control/handshake
deadlines do not require an available parent thread-pool worker. The video gate
exhausts a two-thread pool during startup and a stalled resource handshake,
then checks the existing one-recovery path and final handle retirement.
A new worker has 10 s to answer for the first time. After that, it has 2 s for each control request.
The worker starts with the priority of Mission Planner. With a lower one it cannot start when other programs fill the CPU.
After its first answer it has a lower priority, because the aircraft link goes before the video.
A stop during the start ends the start at once.
The load of a tracker also runs both trackers on drawings, so that the first tracking call reads no code from the disk. If a
tracker does not verify its drawing, it still loads, and `media-worker.log` has one line.
When a worker stops, `nomad.log` names the limit or the exit code, and the last operation of each resource.
The worker exits when the Mission Planner process ends, not when Mission Planner stops answering.
Windows can suspend Mission Planner for seconds while it writes a crash report. The video gate suspends
the test host for 3 s and checks that the worker still answers.
Missing upstream samples keep the capture polling and do not trigger
a restart loop. Cleanup and extraction preserve operator files.

The vision gate checks the pinned CPU detector and native runtime load order.
It also sweeps a rendered HD deer (from rest to about two body lengths per frame) and a textured
Object; both must stay verified on independent truth, and any verified aim elsewhere fails. A deer that
accelerates out of the frame must then report no target while its search coasts off-image.
Set `NOMAD_TEST_TAM_MODEL` to a prepared EfficientTAM export folder for the optional
NVIDIA/GPU cohort; otherwise that cohort explicitly skips. Optional
`-TrackingFrames` / `-TrackingGroundTruth` arguments accept an external 120-frame
replay with aligned truth. Keep private media/provenance in ignored storage.
Synthetic controller checks and positive replay coverage do not establish real-scene accuracy.
The vision gate also runs the embedded airframe model on two Iris frames from Gazebo. The cells it marks must match
the semantic labels (cell IoU 0.6 or more), DirectML must agree with the CPU, and a photo with no aircraft must stay
nearly unmarked.

#### Train the airframe model

The airframe model is NOMAD's own export. `prepare_vision.ps1` pins it as release asset `airframe-model-2`.
Its input is 640 x 480. At 320 x 240 the model cannot resolve thin legs at level side views.
Asset 2 is asset 1 fine-tuned at 640 x 480 for 5 epochs. The release notes give the settings.
To train a new model:

1. Run `python3 scripts/simulation/airframe_dataset.py --out local/airframe-data/train --worlds 120 --images 250`
   in WSL. Run it again with `--out local/airframe-data/val --worlds 12 --images 150 --seed 2`.
   Each world is a new procedural multirotor in a new scene. Run one generator at a time.
   Run it again with `--out local/airframe-data/near --near --worlds 24 --seed 3`: the aircraft hovers among dense
   trunks and poles. These worlds are a test only. A near trunk can look like a leg in one frame, and training on
   them teaches the model to miss legs. The two-heading learning removes near trunks instead (see [Video](video.md)).
2. Run the generator with `--ground` for aircraft that stand in a room, a parking lot or on grass:
   `--ground --out local/airframe-data/ground-train --worlds 300 --images 120 --seed 2001`, and
   `--ground --out local/airframe-data/ground-val --worlds 12 --images 100 --seed 3001`.
   For the benchmark, add `--sweep`: `--ground --sweep --out local/airframe-data/ground-test --worlds 60 --images 60 --seed 777`.
   Do not train on the benchmark worlds.
3. Run `python scripts/simulation/prepare_assets.py backgrounds` to get the pinned CC0 panoramas.
4. Run `pixi run -e train python scripts/simulation/train_airframe.py`. The model goes to `local/airframe-model`.
   The ArduPilot Iris frames of earlier rendered runs are the test set. Training never uses the Iris.
   The script skips a run with no airframe label.
   Each epoch gets the threshold with the best cell IoU on `ground-val`, from those that keep 1 false cell or fewer per
   view of the two validation panoramas.
   From the epochs that have a threshold, the script keeps the one with the best of these IoU values.
   The export moves that threshold to 0.5. If no epoch has a threshold, the script stops and writes no model.
5. Run `pixi run -e train python scripts/simulation/airframe_benchmark.py local/airframe-model/airframe.pt`.
   For each benchmark aircraft, it learns the mask as NOMAD does and scores it on random gimbal views.
   Use `truth` as the model name to score the mask geometry with perfect labels.
6. Publish `airframe_segmenter.onnx` as a new release asset. Update its URL and hash in `prepare_vision.ps1` and
   `AirframeSegmenter.ModelHash`.

For an explicit CPU performance check on the target computer:

```powershell
powershell -NoProfile -File scripts/build/test_plugin_vision.ps1 -BenchmarkTracking
```

This runs the production CPU trackers against moving/scaling Object, thin HD Object,
perspective Area and rendered/decode deer fixtures. Each cohort warms up for eight updates, then requires
120/120 independently correct aims and p95 update time at or below 33.3 ms. Reports
include median, p95, maximum and CPU time; initialization and fixture rendering are
outside the update measurement. It is separate from the ordinary CI gate because
timing depends on the target CPU and contention. The video gate also reports actual
CPU tracker latency across the private worker IPC on HD frames. Neither check measures
camera exposure, network latency, native ACK rate or physical mount response.
The `obstacle pipeline latency baseline` case paints a pole into 30 Hz synthetic frames.
Depth runs in the fixture worker, which uses mean cell brightness in place of the model.
The case reports the time from the pole frame to `OBSTACLE_DISTANCE_3D` and to a changed setpoint.
It checks only that each step reaches the wire. Set `NOMAD_LATENCY_REPORT` to a file path to keep the report.

The video gate also exercises the position-servo feedback controller against an
independent PWM plant with moving targets, aircraft turns, camera delay, mechanical
lag, deadband, reversed outputs and angle-calibration error. A loopback peer using
the reviewed MP helpers delays the initial servo ACKs, omits later ACKs and measures
fresh-frame command cadence. Busy, target-loss, recovery and Stop cases check state
reset and prevent replay. These checks do not qualify a physical servo's tuning.

The video gate's optional `-CaptureProbeRuntime <existing-gstreamer-prefix>` parses
the pipeline in NULL state and enumerates device metadata. It never starts a camera.
Real capture, exposure latency and mount response need separate acceptance.

## Manual native simulator acceptance

The optional **Testing & simulation** page uses a separately prepared WSL workspace.
[Simulation tools](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/simulation/README.md)
cover preparation, scenarios, owned headless/rendered checks and backend limits.
Normal plugin startup requires no simulator, WSL or Python.

The owned harness uses copied reviewed MP assemblies, isolated settings and fresh
SITL state. It exercises native connection/reader/controller APIs without starting
the installed MP application. It does not establish full application lifecycle.
Rendered checks must report missing truth, failed positive coverage and cleanup failure.

The separate `test-plugin-native-sitl` task starts the actual installed host against
pinned cached Copter/Plane simulators. It requires an explicitly installed reviewed DLL,
closed MP, disabled startup input/router/video owners, and explicit
`-ExpectedSource`, `-ExpectedPluginSha256` and `-Vehicle` arguments. Read
[the runner](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/build/test_plugin_native_sitl.ps1)
before an authorized run. It never builds or installs. Simulator outputs remain software evidence.

## Documentation and repository checks

```text
pixi run lint
pixi run format-check
pixi run test-python
pixi run docs-build
pixi run precommit
git diff --check
```

Docs explain implemented behavior and CONOPS obligations; proposed task approaches
belong in [Brainstorming](brainstorming.md). Keep run histories, plans and handoffs
in ignored `local/`. Link published pages to repository source with full repository
URLs. Link and CONOPS tests validate references/provenance, not competition compliance.

To refresh actual control renders after building:

```powershell
powershell -STA -NoProfile -File scripts/docs/capture_screenshots.ps1
```

It uses inactive example controls, writes `docs/images/` and puts identity metadata
under `build/screenshots/`. Review images visually; they are not a connected host session.
The images `controls.png` and `controls-test.png` show an example aircraft. Copy them from the states `different` and
`test` of `scripts/build/render_plugin_ui.ps1 -Only controls`.
For setup, use `scripts/docs/capture_installer_screenshot.ps1 -InstallerPath <built-exe>`.

The optional firmware has separate [build/release gates](native-termination.md#build-and-release-automation).
A release report must identify exact source, binaries and actual checks, including
local changes. Verify required checks/reviews on the PR before merge; software
evidence does not replace [aircraft acceptance](safety.md#aircraft-acceptance-remains-open).
