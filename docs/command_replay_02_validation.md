# Command-based replay validation of pick_place_02

This work runs only on the local Isaac host. It does not change the station
configuration or deploy a controller to hardware.

## Input and processing

Input is `src/bags/pick_place_02/pick_place_02_0.mcap`, SHA-256
`3085e29eb330093d0d65464878791dade08b116dac1589b1d208b3eb78151181`.
The original recording is unchanged and retains all 14,206 command messages.

`command_trajectory.py` merges partial arm/finger commands by name. At each
header timestamp, the last received update for each joint wins; independent
updates to other joints are retained. This is an explicit resampling policy,
not a claim that every original DDS publication was consumed by PhysX.
The 12 changed same-time joint updates remain in the original bag and audit
export. The replay input contains 4,861 complete target knots.

Commands are zero-order held until their next update. Interpolation across a
quiet dwell must not move the fingers before the recorded command. The
separate achieved-feedback track has 6,853 points and is interpolated for
comparison. A one-second recorded pre-roll gives an explicit start and a
stationary interval for gate tests. Total replay duration is 114.2 simulated
trajectory seconds, including the post-command recorded settling interval.

Both streams are checked against the existing station limit table. Matching
source hashes are checked before running. Each new run snapshots its adapter,
input trajectory and YAML so later edits cannot silently change its evidence.

## Contact and feedback semantics

Outgoing grip targets retain the commanded closure, rather than replace it
with the achieved opening. The recorded action feedback supplies two contact
windows: `[10.75, 43.0)` and `[58.883333333, 99.6)` seconds. These start at
`CLOSE_GRIPPER` completion and end at `OPEN_GRIPPER` start. Action feedback has
no header; its phase time uses the latest received `/clock` at receipt, so
there is clock/message scheduling uncertainty.

During verified holding phases, measured width must match the recorded object
opening within the existing 3 mm tolerance. This rejects an empty gripper
that closes to 18 mm when the original held object blocked it at ~36–37 mm.
During a free stroke, width must lie within the command/recorded-response
interval plus that same tolerance, permitting a different actuator lag.
These are new **experimental local-validation** semantics, not a deployed
hardware safety claim.

Arm feedback still uses the existing 0.03 rad tolerance to the current command.
No output limit, rate limit, deadman, e-stop, base gate, conflict check or
tracking-timeout setting is disabled. The existing station target processing
and gate callbacks are exercised through the Isaac-only driver adapter.

## Completed trials

| Trial | Result |
|---|---|
| `run_01` | Aborted at 3.033 s: checking exact recorded arm lag rejected an arm that had reached its command. Fixed to retain the original commanded-arm tolerance. |
| `run_02` | Aborted at 4.933 s: requiring exact recorded jaw lag during free opening rejected normal motion. Replaced with phase-aware bounded free-stroke checks and zero-order-held commands. |
| `run_03` | Contact and first-object carry succeeded; aborted at 23.183 s on arm tracking timeout. |

In run 03 the first box rose 90.76 mm, while target width was 18 mm and achieved
width about 37.1 mm. At the abort pose, joint4 command was -0.98838 rad, the
original recorded actual pose was -1.00020 rad, and replay actual was
-1.05720 rad. The replay was 0.0569996 rad from the original actual pose and
0.0688177 rad from the command. This is additional replay deviation, not merely
an original recorded error. The gate was not relaxed to continue.

All five dynamic callback checks passed in these trials: release freezes
time/output, resume does not catch up, e-stop clear does not restart, stale
follower feedback aborts, and stale deadman pauses. They are synthetic callback
inputs with live Isaac feedback, not tests of physical switches or network
loss on hardware.

The 32 targeted unit tests passed in the isolated Jazzy container. These cover
command merging/order, input validation, no premature interpolation, contact
and free-stroke checks, empty-gripper rejection, and the station replay state
machine. This does not claim the entire workspace suite passes; the existing
unrelated five trajectory-tool failures remain as previously reported.

## Slow-speed experiment

`run_04_slow` uses `bag_replay_validation_slow.yaml`: playback scale 0.25,
with the same target geometry and all the same limits/tolerances/timeouts.
Only the overall test duration budgets are extended. The experiment finished:
it aborted on tracking timeout at trajectory time 23.0792 s. Maximum arm
tracking error was 0.039996 rad, still above 0.03 rad. The first box rose
91.71 mm; both-box placement was not completed. All five gate checks passed.
Result: `data/command_replay_02/run_04_slow/result.json`. Slowing alone did not
resolve the tracking failure, and the tolerance was not relaxed.

## Station configuration update (disabled)

At the user's request, the optional station profile was updated to the new
command recording. `/home/trs/station/config/bag_replay.yaml` now points to
`/lab/experiments/mobile_hiveboard/data/arm_bags/pick_place_02/pick_place_02_0.mcap`
and `/isaac_joint_commands`. The bag was copied into the existing `/lab` share,
its checksum verified, and Humble read all 91,514 messages successfully.

`bag_mapping_confirmed` remains false. The configuration comments explicitly
state that the old feedback loader cannot decode the new partial command
stream. The new adapter was not deployed and no service was restarted. The
live arm service still loads only `/station/config/teleop.yaml`.
The previous optional profile is backed up at
`/home/trs/station/scratchpad/bag-config-backup.3fya9lsh/bag_replay.yaml`.

## Important limits

The simulation adapter decodes the station message and drives the two simulated
fingers symmetrically from total width. The original independent finger commands
had a maximum center offset of 5.75 mm, which a single real-jaw-width interface
cannot reproduce. This can change contact geometry and remains a transfer risk.
Firmware MOVE-J speed/effort and real stopping behavior are not modeled.
Sim time substitutes for the station callback's monotonic time.

Source, logs and derived data are under `data/command_replay_02/`. No trial
here is permission to run the recorded task on hardware. Before hardware
deployment, resolve physical playback tracking, review the new contact checks,
and validate the real scene/mapping and stopping mechanism on site.
