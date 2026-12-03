# Basic pick/place: one-command simulation and station candidate

Run from the simulation workstation:

```bash
cd /home/trs/kotek_ws
./basic_pick_place.sh
```

This verifies the source MCAP and candidate runtime fingerprints, checks explicit
joint coordinates, runs an isolated Isaac scene on domain 78, exercises dynamic
deadman/e-stop/feedback gates, and checks the complete two-box task. A new log and
result directory is created for every run. Failure returns a nonzero exit code.
It refuses another active Isaac source/replay process. It never publishes to the
real-arm topic or starts a hardware node. `./basic_pick_place.sh check` performs
only file/provenance validation.

## Recording and replay evidence

`src/bags/pick_place_05` is a new, unmodified recording: 89.3 MiB, 269,254
messages, 511.771 s recording wall time. Source MCAP SHA256:
`90540900c6c5a15330ecba0f86591fccaebc15ae93ed98e21a00a09b4a10e8e5`.
The derived full trajectory lasts 273.05 simulation seconds, including trailing
stationary feedback. Both source grasps and placements completed. Audit found
no invalid positions or backward timestamps; the base stayed parked.

Unlike recording 04, the source simulation itself used station's existing
`_process_real_target` before commanding Isaac: 10 Hz low-pass filtering,
1 rad/s arm target rate limit, 0.1 m/s jaw target rate limit, existing real
joint clamps, and `build_joint_ctrl_single` encoding/decoding at 60 Hz.
`isaac_bridge_station_capture.yaml` is opt-in; ordinary launches are unchanged.
Both `/capture/raw_joint_commands` and `/isaac_joint_commands` are recorded.
Export the **raw** topic with `--command-topic /capture/raw_joint_commands`;
exporting the processed output would apply filtering twice during replay.

The first two independent clean-scene replays passed: full trajectory complete,
both boxes lifted and retained, no slip events, both final drift readbacks
0.0000 m at log precision, and all five dynamic gate checks passed. A third
clean-scene replay using the control station's current source snapshot and
explicit J6 conversion also passed with the same physical outcome. These are
repeatability checks under the same simulated conditions, not a real-world
reliability estimate.

No acceptance threshold was loosened. Angular matching remains 0.03 rad, with
the existing bounded ±0.25 s correlated reference window, 3 mm jaw tolerance,
3 mm blocked-contact gap, 5 s tracking timeout, and 10 mm retention drift limit.
Transient tracking errors can exceed the angular tolerance: the existing state
machine freezes trajectory progress until feedback matches again, or aborts
after the timeout. Passing does not mean the maximum transient error was below
0.03 rad. First three trials recorded a maximum geometric error of 0.1815 rad
and recovered under this unchanged policy. Maximum base displacement was
1.18e-7 m. Hardware MOVE-J speed and effort dynamics are not simulated.

Evidence lives in `data/recording_pick_place_05/`, including audits, code/config
fingerprints, capture-adapter snapshot, trajectories and `replay_run_01/`,
`replay_run_02/`, `replay_run_03_station_axes/`. The one-command run uses the
actual prepared runtime in `data/station_replay_candidate_05/runtime/` and
creates a separate `one_click_*/result.json`.

The one-command entry was actually executed using the exact prepared runtime:
`one_click_20261124T060825880535Z/result.json` passed the complete task and all
five dynamic gates. It is the fourth successful full clean-scene trial; both
boxes were retained without reported slip. The source bag remains unchanged.

## Prepared station candidate

`data/station_replay_candidate_05/` contains the source bag, prepared JSON,
runtime, a disabled candidate parameter file, and isolated test results.
The node change is reviewable in `patches/station_command_reference_05.patch`.
It preserves the control station's updated guard diagnostics. The loader checks
source MCAP, mapping/state/node/adapter fingerprints and matching phase/contact
budgets. It rejects experimental target modes and implicit coordinate frames.
JSON targets explicitly use Isaac URDF coordinates; J6 is converted exactly
once using station's `JOINT_AXIS_SIGN`. The simulated driver applies the inverse
conversion to close the validation loop. Real start-pose matching still gates
execution.

Focused command/provenance/physical-verdict tests passed 43 cases. An isolated
Jazzy container with no network or robot device mounts passed 135 station
mapping, haptic/contact logic, replay and node-interlock tests. No node was
constructed or motors enabled in those tests. The candidate base-failure test
fixture supplies the diagnostic method added by the latest station source.

This is a **simulation-validated candidate for supervised station validation**.
The candidate profile keeps `bag_mapping_confirmed: false`. Its intended replay
rate is the tested 1x, with explicit MOVE-J speed 10% and effort 1 N·m; another
playback rate requires separate validation. The former 0.25x experiment on bag
04 failed and is not evidence for this candidate.

At candidate preparation, no active station configuration or service was changed.
Before real motion,
the actual robot/scene alignment, six-axis zero/direction mapping, start pose,
control ownership and physical stopping procedure must be confirmed onsite.
The station e-stop gate inhibits future targets; it does not guarantee stopping
the last firmware MOVE-J immediately. Software simulation cannot establish
those physical facts. Do not run `ros2 bag play` with a topic remap to control
the arm.

## Onsite service switch

After the user confirmed the onsite scene and physical-stop conditions and
adjusted the start pose, read-only checks passed for pose, fresh feedback,
stationary odometry, released deadman and clear e-stop. The old `station-bagplay`
container was no longer present; `station-armteleop` was running leader mode.
It was replaced, using the existing compose service and existing mounts, with
the candidate runtime via `onsite.override.yaml` in the candidate directory.
The immutable candidate profile remains disabled; the onsite command explicitly
sets `bag_mapping_confirmed:=true` for this confirmed session.

Live parameter reads confirmed bag 05 command-reference input, 1x playback,
explicit 10% MOVE-J speed, 0.03 rad / 3 mm tolerances, haptics disabled and
deadman required. Exactly one arm-command publisher was discovered. No motor
enable or `bag_start` call was made by the agent. The replacement node remains
idle until the explicit start service, then requires physical deadman input.
Hardware trajectory execution remains unvalidated. Deployment state is recorded
in `data/recording_pick_place_05/station_deployment_status.json`.

## First hardware trial: aborted during initial jaw opening

The explicit start request returned success with the physical deadman released.
After onsite deadman input, playback ran and then latched `tracking timeout`
at logged trajectory time 5.618 s. It must not be treated as hardware validated.
No automatic restart or tolerance change was made.

Read-only post-abort feedback matched the six-axis reference closely: maximum
correlated joint error was about 0.00188 rad, below the unchanged 0.03 rad limit.
Jaw feedback was 68.67 mm, versus recorded achieved opening about 73.544 mm
at the rounded logged time and outgoing opening command 79.872 mm. The jaw
tracking error was about 4.874 mm, exceeding the 3 mm tolerance. A further
4-second subscription collected 800 identical 68.67 mm opening readbacks and
observed zero new arm commands. This establishes a stable opening mismatch;
it does not independently establish the gripper's mechanical maximum or exclude
a calibration/driver-limit issue. Historical per-tick hardware feedback was not
recorded in this trial, so the comparison uses settled post-abort feedback and
the rounded trajectory timestamp.

The source `wall_mount.yaml` uses `gripper_open: 0.04` per finger, producing
approximately 80 mm total opening. Before another full hardware trial, confirm
the physical opening range and feedback calibration, then regenerate and
independently validate a recording within that range. Merely increasing the
3 mm tolerance or clipping the outgoing width while retaining the old feedback
reference would conceal the incompatibility.

Evidence: `data/recording_pick_place_05/hardware_abort_diagnosis.json` and
`hardware_gripper_plateau.json`. The controller remains aborted; diagnostics
only subscribed/read files and sent no movement, enable or restart requests.
