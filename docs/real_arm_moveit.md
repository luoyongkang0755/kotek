# Reusing the simulated grasp program on the real Piper

## Status and scope

The user reports a successful real-arm bag pick/place run. That validates the
executed trajectory in that setup; it does not validate new online plans.

This change provides `kotek_real_arm/real_arm_bridge`, a separate launch and
hardware-free tests. It does not deploy to the station, replace the successful
bag runtime, enable motors, reset e-stops or execute a physical trajectory.
The simulation launch, external robot description and generated USD are not
changed. The base is monitored but never commanded.

```
original grasp/place program -> MoveIt
  -> /piper/arm_controller/follow_joint_trajectory
  -> /piper/gripper_controller/follow_joint_trajectory
  -> real_arm_bridge (one arm OR gripper goal at a time)
  -> station-compatible target processing and message encoding
  -> /joint_ctrl_single -> existing Piper driver

/joint_states_single -> inverse mapping -> /piper/joint_states -> MoveIt
```

`driver_contract.py` extracts the real-side constants, `clamp_real_joint` and
`build_joint_ctrl_single` verbatim from the archived bag-07 station
`leader_mapping.py`. `TargetProcessor` uses the same low-pass, clamp, slew
and seven-field encoding algorithm. It reanchors on measured feedback for
each goal and bounds integration dt to one nominal tick, avoiding the old
engagement-gap jump (see `data/teleop_incident_20261125/`). It additionally
caps opening commands at 65 mm and rejects out-of-limit plans.

This is a new execution owner implementing the gates around that shared
contract, not a claim that merely publishing to the driver inherits another
node's safety gates. The archived/deployed bag replay is deliberately not
rewritten by this change. Mapping/limit constants have a single implementation
inside the new bridge package; synchronization with a future station update
requires review.

## What is supported

* Complete six-joint arm goals or complete two-finger gripper goals; arbitrary
  name order is decoded by name. All driver commands include all six joints
  plus gripper, explicit MOVE-J speed and effort.
* Model/physical J6 sign conversion exactly once in each direction; driver
  radians are distinct from true radians. Gripper width = joint7 - joint8.
* Strictly increasing nonnegative trajectory times; immediate goals only.
  Position samples are linearly interpolated. Derivative fields are validated
  for shape/finite values but are not sent to the MOVE-J driver; this does not
  claim continuous acceleration tracking or ros2_control equivalence.
* Initial-state, segment-rate and target-bound checks; measured feedback
  completion, tracking timeout, settle timeout and scheduling-gap abort.
* Fresh advancing arm feedback with system-clock checks; fresh deadman; a
  received clear e-stop; fresh parked-base odometry; persistent base anchor
  across all goals. Competing command/state/action publishers cause rejection
  or abort. Discovery checks are not an atomic network-wide ownership lock.
* Cancellation and faults request a reviewed hardware stop and inhibit all
  further goals for the process lifetime. No automatic resume or recovery.
* Startup parameters are read-only. Unsupported per-goal tolerances and
  scheduled/multi-DOF goals are rejected instead of silently ignored.

## Two prerequisites before physical execution

### A real arm stop interface

The existing `/teleop/estop` was previously found to gate target publication;
it must not be presented as physically canceling the driver's last MOVE-J.
The bridge therefore refuses `execution_enabled: true` unless all review flags
are true and `stop_service` names an available `std_srvs/srv/Trigger` service
whose actual arm-stopping behavior has been verified on this station. There
is intentionally no guessed endpoint or motor-disable implementation here.
A verified adapter for a different existing interface can be added once that
interface is inspected. Do not substitute `/enable_flag`, an empty service
or `/cmd_vel` zeroing for a verified arm stop. Enabling/disabling the driver
can also change the gripper and must not be guessed.

On any active-goal fault, publication stops and that service is requested.
Failure/unavailability or no reply within one second is logged as requiring
the physical e-stop. A process crash, network loss or host failure still
requires the station/hardware watchdog; this Python node is not an independent
safety controller. No hardware execution is approved by offline tests.

### Physical grasp/contact completion

The Isaac bridge considers a stalled gripper successful. The real bridge
does NOT: it requires the measured target within tolerance. A valid grasp
that stops wider than the closing target will currently abort. This is
intentional until real contact evidence is integrated and validated.

Before a complete live grasp task, inspect actual successful-bag closing
feedback and the station's available effort/contact signals. Then implement
an explicit closing-only contact completion policy using validated evidence,
or a measured object-specific closing target if appropriate. Do not broaden
global tolerances or accept any stall. Opening and arm motion must always
require position completion. Success from this bridge alone is not proof
that an object is held; retain/validate the manipulator's post-close and
post-lift checks as well.

## Build and offline tests (development workstation)

This repository has ROS only inside Docker. The following container has no
network and no device mounts, and cannot access the physical robot:

```bash
cd /home/trs/kotek_ws
docker run --rm --network none \
  -e ROS_DOMAIN_ID=79 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$PWD/src:/workspace/src/kotek:ro" \
  kotek_ws:jazzy bash -lc '
    source /opt/ros/jazzy/setup.bash && cd /workspace &&
    colcon build --base-paths src/kotek/kotek_teleop src/kotek/kotek_real_arm \
      --symlink-install &&
    source install/setup.bash &&
    python3 -m pytest -q -p no:cacheprovider \
      src/kotek/kotek_real_arm/test src/kotek/kotek_teleop/test
  '
```

Tests use a fake feedback publisher, fake command consumer and fake stop
service on `/offline/*`; a fake stop acknowledgement is solely a test fixture,
never a station deployment candidate.

## Station commissioning order

1. Build the new package and launch dependencies in a separate control-machine
   workspace/container. The current development image is Jazzy; the earlier
   station image was Humble. Build and test there before switching anything;
   a Jazzy build is not a Humble validation. No new container privileges/CAN
   mounts are required. Keep a rollback to the successful bag runtime.
2. Confirm current DDS domain/profile and wired connectivity. Previously
   domain 111 was used; do not assume it remains correct. Stop the bag/leader
   command source deliberately before any execution commissioning, keeping
   station SpaceMouse deadman/e-stop services running. Do not weaken publisher
   guards to allow multiple owners.
3. Start the NEW launch with its DEFAULT bridge YAML. This is feedback/planning
   inspection only: it creates no `/joint_ctrl_single` publisher and rejects
   execution goals. In the built station ROS shell:

   ```bash
   ros2 launch kotek_bringup piper_real_moveit.launch.py
   ```

   Confirm model pose matches physical pose, including J6 and both fingers.
   Invalid/missing feedback must not be replaced by zero or cached sim state.
4. Load and inspect measured wall, table, base, payload and fixture collision
   geometry in MoveIt. The original task positions and manipulation profile
   are simulation-derived and require onsite calibration. Review the robot
   model, sign/zero offsets, planning velocity/acceleration bounds and all
   stage-specific scaling parameters. `scene_confirmed` is an operator review
   flag, not automatic scene validation. Keep `use_sim_time: false` everywhere.
5. Verify the real stop service, gripper contact completion and system-clock
   agreement. Create a separate reviewed bridge YAML; do not edit the default
   disabled profile or overwrite the working bag setup. Its execution flags
   must stay false until prerequisites are actually satisfied.
6. First commission one short unobstructed arm trajectory with supervision;
   check cancellation/deadman and actual stop behavior. Then test opening,
   validated contact closing and one grasp/place. Only then invoke the
   existing wall-mount task sequence. This document intentionally gives no
   full-task hardware start command before that integration is complete.

The dedicated launch starts MoveIt, model state publication and the real
bridge. `start_manipulator:=true` additionally exposes the original grasp/place
servers after review of `manipulation_config`. It does not start Isaac, an
autonomous base controller, the wall task or a sensor-pose simulator. It uses
the 65-mm capture manipulation profile as an explicit initial configuration,
not as proof that the physical scene has matching dimensions. In particular,
the capture profile has simulated-object TF/slip/tilt checks and a 60-mm
wall-press target. Real object tracking, fixture geometry, press/contact
behavior and force limits require explicit integration; these sim settings
must not be treated as a physical task configuration or disabled merely to
make the program finish.

## Validation record — 2026-12-02

* Built all 11 packages through `kotek_bringup` in a fresh Jazzy container.
* Final targeted pytest run: **114 passed in 28.17 s**, covering the new
  execution core/ROS bridge and existing teleop tests. No network or devices
  were available. Python E/F/W/C4 checks passed (99 columns, W503 excluded
  for the standard multiline boolean-expression style). `git diff --check`
  passed. Existing setuptools/CMake deprecation warnings remain.
* ROS integration checks include explicit J6/driver round trips, complete
  command fields, valid execution, excess-rate rejection, overlapping-goal
  rejection, deadman release, e-stop, odometry loss, base displacement,
  tracking failure, feedback loss, repeated feedback timestamps, competing
  publishers, cancel, disabled execution and missing stop prerequisites.
  Fault cases request the fake stop and do not resume when inputs recover.
* The real bridge starts disabled and exits cleanly on SIGINT. MoveGroup
  initializes its planning context. The **whole-stack startup/teardown check
  is not a clean pass**: the existing manipulator did not report ready in
  the 35-second isolated check; interrupting it produced an invalid-context
  exception, and the installed MoveGroup binary segfaulted on shutdown.
  These remain integration issues; do not describe the complete grasp
  program as ready for hardware execution. No grasp/place goal was sent.
* Read-only SSH inspection confirmed the station is still running the stock
  `piper_leader_node ... -p arm_target:=real`. No station containers were
  stopped/recreated. The inspected station `estop_node.py` only zeroes base
  velocity. The inspected robot Piper driver file exposes `enable_srv`, not
  a verified arm-stop service. Service graph inspection did not discover
  other nodes and therefore cannot establish an exhaustive service list.
* No packages/configs were uploaded, no station files changed, no motor
  enable/reset performed, and no commands were sent to physical hardware.

Saved local logs are under `data/real_arm_moveit_20261202/`. Remaining work is
station/Humble integration, whole-stack readiness and clean shutdown, a
verified physical arm stop, calibrated grasp/contact feedback and a reviewed
physical task/scene profile, followed by supervised single-segment execution.
