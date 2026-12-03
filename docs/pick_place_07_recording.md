# Hardware-width-compatible recording 07

The first hardware trial of bag 05 aborted at 5.618 s: arm joints matched
the reference but jaw feedback remained 68.67 mm against a recorded reference
of about 73.54 mm and an eventual 79.87 mm command. The user confirmed the
68.67 mm opening limit. Bag 05 is not approved for another hardware replay.

## Effective opening limit

Changing `gripper_open` alone did not change this task's opening: grasp,
release and recovery call `moveGripperNamed("open")`, which previously took
the unmodified SRDF named target. The initial parameter-only capture 06 was
stopped and rejected; its files remain available for diagnosis.

`gripper_named_open_max_width` now optionally caps the total width of the
named open target before planning. Zero preserves ordinary demo behavior.
The pure ROS-free helper never widens a smaller named target and retains its
midpoint; invalid/nonfinite caps are rejected. The node keeps all ROS I/O.
`wall_mount_capture_65mm.yaml` is a full opt-in profile with this cap set to
0.065 m. The original wall profile, closing target, magnetic force, collision
geometry and safety thresholds are unchanged. External SRDF/USD assets were
not edited. All normal/recovery calls to named open use this common path.

The five new pure helper tests passed alongside existing manipulation checks:
45 reported checks, zero failures/errors, six skipped. Compilation and the
MoveIt target integration were also exercised by the actual source task.

## Recording

Local original:

```text
/home/trs/kotek_ws/src/bags/pick_place_07/
  metadata.yaml
  pick_place_07_0.mcap
```

MCAP SHA256: `6c0624e698a152b9ff4d07c8e1aacbd85266d8d9873b01dd571a18fe643dabc5`.
Size 165.6 MiB; 490,792 messages; 983.388 s recording wall time. The full
derived trajectory is 456.383 s of simulation time, including a long idle
tail. Both source grasp and place actions succeeded. The base remained parked.

The source again uses the station target filter/limit/message-processing path.
Both raw `/capture/raw_joint_commands` and processed `/isaac_joint_commands`
are retained. Export selects the raw topic to avoid filtering twice. Equal
timestamps are merged per joint in receipt order only in the derived input;
the original bag is unchanged.

Audit of the actual recording confirmed a maximum commanded total opening
of **65.00 mm**, maximum achieved reference width **66.50 mm**, and zero
commanded finger midpoint. Both are within the confirmed 68.67 mm physical
opening limit. The 1.5 mm reference overshoot is not a larger command target.
See `data/recording_pick_place_07/opening_compatibility.json`.

## Validation and operation

`bag_replay_validation_65mm.yaml` changes only the test run budgets to allow
the full recording's idle tail. It retains 1x playback, explicit hardware
MOVE-J speed 10%, effort 1 N·m, 0.03 rad / 3 mm tolerances, bounded phase
matching, 5 s tracking timeout and the existing retention/safety gates.
The independent replay uses a reset scene on isolated domain 78; no motors,
CAN or hardware publishers are constructed.

`./basic_pick_place.sh` now targets candidate 07 and that validation profile;
`./basic_pick_place.sh check` verifies files without simulation or movement.
Evidence is in `data/recording_pick_place_07/`; the versioned candidate is
`data/station_replay_candidate_07/`. Final validation and station staging
status are recorded separately from hardware execution. The prior aborted
hardware controller is not automatically restarted or switched by recording.
Hardware compatibility of the width range does not establish grasp/contact
success on the physical arm; that still requires supervised validation.

## Completed validation and station staging

The full 456.383 s independent replay passed: both boxes lifted and retained,
no slip events, final drift readbacks 0.0000 m at log precision, stationary
base, and all five dynamic gates passed. No control tolerance was increased.

The new candidate was staged independently on the control station at:

```text
/home/trs/isaaclab-hiveboard/experiments/mobile_hiveboard/data/arm_bags/pick_place_07_candidate_20261124/
```

The original MCAP and metadata are in `source_bag/`. The Humble offline check
verified archive/file fingerprints, all 490,792 messages, the exact passing
simulation runtime/input proof, 65 mm maximum command and 66.5 mm maximum
reference width. The 135 isolated station tests passed. The new candidate
profile stays disabled; no controller replacement, motor enable or playback
start was performed during this re-recording session. Source/replay simulation
processes and their dedicated recording containers have exited.

Run `bash station_pick_place.sh check` from the staged directory for offline
checks only. The previous hardware controller may still refer to bag 05 and
must not be restarted with that incompatible data. A new onsite pose/safety
check is required before deliberately switching to 07. Simulation and Humble
success are not a claim that the physical pick/place task has passed.
