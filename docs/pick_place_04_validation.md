# New recordings and independent replay validation — 2026-11-24

**Neither new recording is approved for real-arm replay.** Both source tasks
completed two grasps and two placements, but independent replay did not complete.
No hardware commands were sent and no station configuration was changed in this
recording/validation session. The dedicated recording and replay processes exited.

| Recording | Source file/task checks | Independent replay |
| --- | --- | --- |
| `src/bags/pick_place_03` | Passed; 51.9 MiB, 155,629 messages | Latest trial aborted at 86.117 s: tracking timeout; second box not released |
| `src/bags/pick_place_04` | Passed; 78.7 MiB, 233,498 messages | Aborted at 60.200 s: tracking timeout; first box slipped about 14 mm; second box not executed |

The latest bag is `src/bags/pick_place_04/pick_place_04_0.mcap`, SHA256
`83bc3f84aca7cad6fcfaeb0341485fae70a7546956347d8d090194ddb89999ec`.
Its wall-clock recording duration is 469.863 s. The exported replay includes
221.267 s of simulation time, including trailing feedback. Source audit found
no invalid numeric messages or backward timestamps; maximum base displacement
was 8.43e-8 m. The original source run reported both boxes held on the wall.

## Interface compatibility and timing

Recording 03 commanded independent fingers with a midpoint offset up to 9.55 mm,
which a single gripper-width interface cannot represent. Recording 04 uses the
opt-in `isaac_bridge_capture.yaml` profile and
`symmetric_gripper_commands: true`. Explicit finger targets have zero midpoint;
opening and arm targets are preserved. The ordinary demo default remains false.
See [the compatibility explanation](recording_gripper_compatibility.md).

Raw bags are unchanged. Derived commands merge partial joint updates by name,
with the last received update per joint at an equal timestamp, then hold the
target until the next update. Recording 04 has 10,961 duplicate command stamps
and six changed joint updates at equal stamps. Recorded feedback remains a
separate reference; direct topic remapping is not the replay implementation.

## What validation establishes

The isolated Isaac replay exercises station callbacks and target processing with
a simulated driver, not CAN or a real arm. All five dynamic gate checks passed:
deadman release freezes output/time, resume avoids catch-up, e-stop remains
latched, stale feedback aborts, and stale deadman input pauses.

Angular tolerance stays 0.03 rad, width tolerance 3 mm, correlated six-joint
reference matching is bounded to ±0.25 s, and tracking timeout is 5 s. Closure
also requires blocked contact with a gap greater than 3 mm and a width within
the recorded object's holding envelope. Physical acceptance requires both
boxes lifted and retained, no slip event, and holding drift at most 10 mm.
The latter is checked explicitly so remaining in contact after sliding does
not count as success.

Recording 04 replay reached a maximum geometric joint error of 0.1587 rad.
Its base stayed parked (maximum displacement 7.01e-8 m), but only the first
box lifted. Gate success and a parked base do not establish task success.

Targeted checks passed: 16 bridge/conversion tests; 37 command/state/result
tests in the earlier focused run; and five result-verdict tests in the final
focused run (these overlap the earlier set and are not additive). This is not
a claim that the entire workspace test suite passed.

## Evidence and remaining work

`data/recording_pick_place_03/` and `data/recording_pick_place_04/` contain source
logs, audits, frame measurements, exported trajectories and validation status.
Latest replay evidence is respectively `replay_run_02/` and `replay_run_01/`,
including `result.json`, tracking CSV, input/code/config snapshots and logs.

The next engineering task is to isolate differences in command timing,
filtering/rate limiting and contact dynamics between the source run and replay.
Width normalization removed a demonstrated interface mismatch but did not solve
the complete replay. Re-recording alone has not resolved this issue. Real joint
axis calibration, firmware MOVE-J behavior, and physical stopping behavior remain
unvalidated by this simulation. Do not use either bag for real-arm motion yet.

## Follow-up: achieved-arm-path experiment

The first replay froze at trajectory time 60.200 s for about 4.9 s in the
sampled log. At that point, its outgoing recorded command was 0.11029 rad
from the nearest correlated recorded six-axis feedback within ±0.25 s.
Continuing to send that frozen command therefore does not necessarily converge
to the feedback corridor being checked. The numerical comparison is saved in
`data/recording_pick_place_04/tracking_freeze_diagnosis.json`. This is evidence
of a target/reference inconsistency, not proof of the sole cause of slipping.

A separate `arm_target_mode: recorded_feedback` experiment makes the six arm
targets follow the achieved recorded trajectory, while retaining the original
zero-order-held jaw squeeze/open commands. It preserves station filtering,
clamping, rate limiting, deadman, e-stop and all error thresholds. The default
remains `recorded_command`; the exporter exposes the experimental selection as
`--arm-target-mode recorded_feedback`. Neither mode is approved for hardware.

The corresponding input is `trajectory_feedback_arm_experiment.json` and the
trial is `replay_run_02/`. It progressed beyond the earlier failure and lifted
both boxes, but aborted at 108.800 s with tracking timeout, before releasing the
second box. First-box final drift was 42.1 mm and a slip event was reported.
Maximum geometric joint error was 0.0426 rad; final sampled error was still
0.0309 rad, exceeding the unchanged 0.03 rad threshold. All five dynamic gate
checks passed, and maximum base displacement was 8.19e-8 m.

**This experiment also fails the complete physical task.** It demonstrates
that replacing six-axis command targets alone is insufficient; source contact
pressure and replay dynamics still require investigation. No tolerance or
retention criterion was relaxed to count this run as successful. The focused
command-trajectory suite passed 21 tests, including default-mode preservation,
achieved-arm selection, retained squeeze and rejection of unknown modes.
