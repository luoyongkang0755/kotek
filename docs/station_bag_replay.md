# Station bag replay: implementation and validation

This change targets `/home/trs/station` on `trs@10.240.16.251`, not the
simulation workspace's older `kotek_teleop`. The portable change is in
`patches/station_bag_replay.patch`. It does not change the active compose
command, restart services, enable motors, or send any arm/base command.

## What changes

`piper_leader_node` gains an opt-in `input_mode=bag`. `leader` remains the
default. Bag targets enter the same real-target filtering, station limit,
rate-limit, `build_joint_ctrl_single`, and publishing path as leader targets.
The bag branch does not open the leader CAN port or apply raw-CAN unit
conversion to recorded radians. Haptics must be disabled.

`bag_replay.py` separates MCAP decoding, trajectory validation/interpolation,
and a ROS-free replay state machine. `bag_inspect` reads the MCAP file directly
without ROS initialization, CAN access, subscriptions or publishers. This
avoids Humble's failure to parse the supplied Jazzy metadata v9/QoS layout.
Original recordings are never rewritten.

The state sequence is `idle -> ready -> running -> paused/complete`.
Faults go to `aborted`. Startup never automatically starts a trajectory.
An explicit `~/bag_start` request is required with a fresh released deadman,
a received clear e-stop state, complete fresh follower feedback, matching
first pose (including gripper), one arm publisher, and stationary base odometry.
Bag mode rejects rather than clips an out-of-range recorded trajectory.

While running, deadman release/staleness freezes playback time and inhibits
new targets. Resume requires the actual pose to match the paused trajectory
target; pause duration is never accumulated. E-stop, malformed/stale feedback,
base movement/stale odometry, nonzero `/cmd_vel`, competing arm publishers,
control scheduling gaps or prolonged tracking lag abort the replay. E-stop
reset alone cannot resume it. The complete state requires final-pose feedback
within the configured tolerances, and does not loop.

The existing e-stop behavior inhibits future publications. A previously sent
MOVE-J target may continue executing. This change does not claim to implement
an immediate physical stop or prevent another controller from driving the base.
The physical stop procedure and control ownership must be verified on site.

## Offline validation performed on 2026-11-20

Tests ran in `station/station:humble` with `--network none`, no CAN or input
device mounts, and read-only candidate/bag mounts. No real node was started.

- 135 tests passed: 22 new trajectory/interlock/integration tests plus existing
  mapping, haptic-law and contact-estimator tests.
- `colcon build --symlink-install --packages-select kotek_teleop` passed in a
  disposable workspace. Only existing setuptools `script-dir` deprecation
  warnings appeared.
- The installed `ros2 run kotek_teleop bag_inspect` command read the actual
  `/home/trs/bags/pick_place_01/pick_place_01_0.mcap` successfully.
- 20,072 joint records became 10,036 samples after merging 10,036 identical
  duplicate timestamps. Duration: 167.25 simulation seconds.
- Entire recorded arm/width trajectory passes the station's existing limits.
  This is not a collision, firmware-limit or physical-scene certification.
- Start: `[0, 0.0027, -0.0003, -0.0015, 0, 0]` rad, gripper width `0` m.
  End: `[0.5973, 1.9208, -0.8131, 1.2726, -0.415, -2.3279]` rad,
  width `0.0798` m. Width range: `0..0.08` m.

No hardware execution, axes/scene calibration, load/contact behavior or stop
distance has been validated. Existing real limits intentionally contain slack;
passing this table is not proof that firmware will execute every target.

## Files on the station

- Source: `/home/trs/station/src/kotek_teleop/`.
- Original bag: `/home/trs/bags/pick_place_01/`.
- Isolated tested candidate: `/home/trs/station/scratchpad/bag_replay_candidate/`.
- New optional profile: `/home/trs/station/config/bag_replay.yaml`.
- The running `station-armteleop` image is not replaced by editing host source.

## Offline inspection

The candidate can be inspected without connecting to the robot:

```bash
docker run --rm --network none \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v /home/trs/station/scratchpad/bag_replay_candidate:/candidate:ro \
  -v /home/trs/bags:/bags:ro \
  --entrypoint bash station/station:humble -lc '
    source /opt/ros/humble/setup.bash
    export PYTHONPATH=/candidate:$PYTHONPATH
    python3 -m kotek_teleop.bag_replay \
      /bags/pick_place_01/pick_place_01_0.mcap
  '
```

## Supervised deployment: not executed automatically

1. Review the diff and the sim-to-real joint-axis and jaw-width mapping with
   the station maintainer. The candidate computes width as `joint7 - joint8`.
   Confirm real jaw opening, joint zero references and object/wall geometry;
   this bag contains a two-box wall mounting task, including simulated magnetic
   retention. A real setup must supply the corresponding retention mechanism.
2. Build the station image using its existing build procedure. Do not modify
   the running container or start a second arm publisher. Arrange a supervised
   service replacement; do not run `station up` merely to inspect a bag.
3. Copy the bag into the station's existing `/lab` share if needed:

   ```bash
   mkdir -p /home/trs/isaaclab-hiveboard/experiments/mobile_hiveboard/data/arm_bags
   cp -a /home/trs/bags/pick_place_01 \
     /home/trs/isaaclab-hiveboard/experiments/mobile_hiveboard/data/arm_bags/
   ```

4. Review all values in `config/bag_replay.yaml`. The profile is not loaded by
   the live compose service. `bag_mapping_confirmed: false` deliberately prevents
   hardware-output initialization. Set it true only after the mapping and scene
   review. Tolerances and speed defaults are starting points, not measured safety
   limits. Keep the base parked and other motion tasks inactive.
5. During the arranged service replacement, add the optional profile AFTER the
   existing teleop profile to the existing arm commander invocation:

   ```text
   ros2 run kotek_teleop piper_leader_node --ros-args
     --params-file /station/config/teleop.yaml
     --params-file /station/config/bag_replay.yaml
     -p arm_target:=real
   ```

   This illustrates arguments for the sole commander; it is not an instruction
   to launch another foreground process alongside `station-armteleop`.
6. Verify the physical arm stop mechanism with the maintainer. Prepare the arm
   at the bag's first pose using the established supervised station procedure;
   replay never moves it into that pose. Check fresh `/joint_states_single` and
   `/odom`, release the deadman, and ensure the e-stop latch is clear only when
   the site is ready. Replay does not enable the motors or reset e-stop.
7. Once the approved bag-mode commander is the only owner, its explicit start
   request is:

   ```bash
   ros2 service call /piper_leader_node/bag_start std_srvs/srv/Trigger '{}'
   ```

   A successful response only arms playback. A held deadman then permits
   execution. It also enables the station's existing base teleop path, so do
   not deflect the SpaceMouse; base command/motion detection aborts this arm
   replay but is not a physical base lock.
8. `~/bag_abort` inhibits future targets and latches the replay abort. It is not
   a physical e-stop:

   ```bash
   ros2 service call /piper_leader_node/bag_abort std_srvs/srv/Trigger '{}'
   ```

9. First test a reviewed short segment under supervision before attempting the
   full task. Initial runtime behavior, tolerances, and feedback latency still
   require hardware validation. At speed scale 0.25, this full bag takes at least
   669 seconds of active time; feedback gating and pauses can extend it.

## Rollback

Restore the source backup recorded during installation, or reverse the patch
after checking that no later work depends on it. The existing compose service
configuration is unchanged. No rollback of a running service is needed until
someone explicitly rebuilds and deploys the image.
