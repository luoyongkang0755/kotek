# Command and feedback recording: pick_place_02

Recorded on 2026-11-20 in the local Isaac wall scene, ROS domain 77.
Only the arm/MoveIt stack and the two-box wall task ran; no base navigation,
teleop, or real robot command path was started. Station files were not changed.

## Result

- Two grasp actions and two place actions succeeded; task ended `COMPLETE`.
- Both boxes were declared held by the physical magnet model and remained held
  through the post-task observation. No `SLIPPED` event occurred.
- Last printed face gap and drift were 0.0000 m for both boxes, at the log's
  precision. Final logged speeds were 0.0002 and 0.0001 m/s; these are not
  claims of mathematically zero motion.
- Maximum recorded horizontal base translation: 9.16159209314875e-8 m.
  Maximum horizontal speed: 0.00011163466227408641 m/s; yaw speed:
  0.00042996270349249244 rad/s. `/cmd_vel` had no publishers at preflight.
- Bag was closed normally with SIGINT and read successfully in a fresh
  `--network none` Jazzy container.
- All simulation and recording processes from this run have stopped.

## Data

Host directory: `/home/trs/kotek_ws/src/bags/pick_place_02/`.
Container equivalent: `/workspace/src/kotek/bags/pick_place_02/`.

```text
metadata.yaml
pick_place_02_0.mcap
```

MCAP size: 31.9 MiB. Wall duration: 290.507179704 seconds.
Total messages: 91,514.

| Topic | Messages |
|---|---:|
| `/isaac_joint_commands` | 14,206 |
| `/isaac_joint_states` | 19,316 |
| `/piper/joint_states` | 19,316 |
| `/clock` | 19,316 |
| `/odom` | 19,316 |
| `/piper/grasp_object/_action/feedback` | 20 |
| `/piper/place_object/_action/feedback` | 24 |

The original `pick_place_01` is unchanged. SHA-256 of the new MCAP:
`3085e29eb330093d0d65464878791dade08b116dac1589b1d208b3eb78151181`.

## Command audit and replay caveats

This recording adds the actual controller target stream absent in the first
bag. It contains 12,434 six-axis command messages and 1,772 two-finger command
messages. Names and positions are valid and finite; no backward command
header timestamps were detected.

Arm and gripper commands are separate, partial updates. Reconstruct complete
targets by holding unchanged joints at the last validated target. The offline
snapshot export initializes from complete pre-task feedback and records that
provenance; omitted names must never be filled with zero.

The command stream spans 101.733333333 simulation seconds between first and
last command. There are 4,859 distinct header timestamps among 14,206 messages.
Of the equal-timestamp updates, 12 joint values differ from an earlier update
to that joint at that timestamp. These are preserved, not dropped or rewritten.
The diagnostic snapshot export retains every message with sequence number,
header time, bag receipt time and updated names. A replay timing/order policy
must be selected and dynamically validated before execution.

The MCAP recorder warned that embedded definitions for the two custom action
feedback types were unavailable. Their messages are retained and can be
decoded with the built workspace's `kotek_msgs`; task logs are also retained.
The standard JointState, Clock and Odometry data were independently read.

This recording is not yet a validated hardware replay. The existing station
reader still expects complete feedback JointStates and cannot be pointed at
the partial command topic as a substitute without adaptation. In particular,
do not directly run `ros2 bag play` against `/joint_ctrl_single`.

## Logs and diagnostic export

```text
data/recording_pick_place_02/
├── ros_stack.log
├── isaac_stage.log
├── recorder.log
├── task.log
├── audit.log
├── audit_final.log
├── audit.json
├── audit_commands.json
└── recording_summary.json
```

The first audit conservatively flagged changed same-time commands as requiring
processing. The final audit distinguishes a complete recording from replay
readiness and preserves all 14,206 messages in the diagnostic export.

To repeat the offline audit:

```bash
docker run --rm --network none -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/trs/kotek_ws/src/bags/pick_place_02:/bag:ro \
  -v /home/trs/kotek_ws/src/kotek_trajectory_tools/scripts:/tools:ro \
  -v /home/trs/kotek_ws/data/recording_pick_place_02:/output:rw \
  --entrypoint bash kotek_ws:jazzy -lc '
    source /opt/ros/jazzy/setup.bash
    ros2 bag info /bag
    python3 /tools/audit_command_bag.py /bag/pick_place_02_0.mcap \
      --output /output/audit.json
  '
```

The next step is to adapt and test command-based replay in Isaac, retaining
the recorded gripper targets and the station safety gates. Do not infer the
original grip command from achieved finger opening.

Subsequent status: the bag has been transferred to the station at
`/home/trs/bags/pick_place_02` and copied into its existing `/lab` share. The
optional replay profile points to the new command topic but remains disabled.
Command-based local trials still hit tracking timeout at about 23 trajectory
seconds, including the 0.25x trial; see
[command replay validation](command_replay_02_validation.md). This is not a
hardware-ready recording/controller combination.
