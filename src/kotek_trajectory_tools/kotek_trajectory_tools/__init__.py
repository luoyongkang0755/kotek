"""Recording and offline verification of sim trajectories for real-arm replay.

This package has two layers, per the workspace convention (pure logic is
ROS-free; nodes are thin wrappers):

- ``gripper_width`` -- sim finger joints (joint7/joint8) <-> gripper width.
- ``real_arm_command`` -- maps one recorded sample onto the real Piper's
  ``/joint_ctrl_single`` JointState layout (verified against the real robot's
  own bag, see docs/station_replay_integration.md). This is a *reference
  builder for offline verification and station-side integration*; nothing in
  this package publishes to real-robot topics.
- ``trajectory_check`` -- offline data-quality checks (joint completeness,
  finiteness, time ordering/jumps, duration, gripper conversion, base-park
  evidence).
- ``record_format`` -- (de)serialization of recorder samples, shared by the
  node and the tests.
- ``recorder_node`` / ``check_trajectory_cli`` -- thin rclpy entry points.
"""
