#include "kotek_manipulation/piper_manipulator.hpp"
#include "kotek_manipulation/gripper_opening.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>

#include <algorithm>

#include "geometry_msgs/msg/pose.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

namespace kotek_manipulation
{

namespace
{
geometry_msgs::msg::Pose toMsg(const Pose3 & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.position.x;
  msg.position.y = pose.position.y;
  msg.position.z = pose.position.z;
  msg.orientation.x = pose.orientation.x;
  msg.orientation.y = pose.orientation.y;
  msg.orientation.z = pose.orientation.z;
  msg.orientation.w = pose.orientation.w;
  return msg;
}

// Shared between moveGripperToWidth()'s post-close check and
// stillHoldingObject()'s post-lift recheck -- see moveGripperToWidth()'s
// comment for how this was calibrated against real live-run numbers.
constexpr double kContactTolerance = 0.0015;  // meters, joint7 units (half-width)
}  // namespace

PiperManipulator::PiperManipulator()
: rclcpp::Node("piper_manipulator"), params_(loadParams())
{
  action_server_ = rclcpp_action::create_server<GraspObject>(
    this, "grasp_object",
    std::bind(
      &PiperManipulator::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&PiperManipulator::handleCancel, this, std::placeholders::_1),
    std::bind(&PiperManipulator::handleAccepted, this, std::placeholders::_1));

  place_action_server_ = rclcpp_action::create_server<PlaceObject>(
    this, "place_object",
    std::bind(
      &PiperManipulator::handlePlaceGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&PiperManipulator::handlePlaceCancel, this, std::placeholders::_1),
    std::bind(&PiperManipulator::handlePlaceAccepted, this, std::placeholders::_1));
}

PiperManipulator::Params PiperManipulator::loadParams()
{
  Params p;
  p.arm_group = declare_parameter<std::string>("arm_group", p.arm_group);
  p.gripper_group = declare_parameter<std::string>("gripper_group", p.gripper_group);
  p.approach_distance = declare_parameter<double>("approach_distance", p.approach_distance);
  p.approach_height = declare_parameter<double>("approach_height", p.approach_height);
  p.place_approach_distance =
    declare_parameter<double>("place_approach_distance", p.place_approach_distance);
  p.place_approach_height =
    declare_parameter<double>("place_approach_height", p.place_approach_height);
  p.default_lift_height = declare_parameter<double>("lift_height", p.default_lift_height);
  p.lift_lateral_clearance =
    declare_parameter<double>("lift_lateral_clearance", p.lift_lateral_clearance);
  p.lift_lateral_column_band =
    declare_parameter<double>("lift_lateral_column_band", p.lift_lateral_column_band);
  p.lift_height_near_column_max =
    declare_parameter<double>("lift_height_near_column_max", p.lift_height_near_column_max);
  p.grasp_approach_height_near_column = declare_parameter<double>(
    "grasp_approach_height_near_column", p.grasp_approach_height_near_column);
  p.preplace_waypoint_height =
    declare_parameter<double>("preplace_waypoint_height", p.preplace_waypoint_height);
  p.grasp_width_near_column =
    declare_parameter<double>("grasp_width_near_column", p.grasp_width_near_column);
  p.grasp_eject_opening_max =
    declare_parameter<double>("grasp_eject_opening_max", p.grasp_eject_opening_max);
  p.gripper_open_near_column =
    declare_parameter<double>("gripper_open_near_column", p.gripper_open_near_column);
  p.default_retreat_height =
    declare_parameter<double>("retreat_height", p.default_retreat_height);
  p.grasp_width = declare_parameter<double>("grasp_width", p.grasp_width);
  p.gripper_open = declare_parameter<double>("gripper_open", p.gripper_open);
  p.gripper_named_open_max_width = declare_parameter<double>(
    "gripper_named_open_max_width", p.gripper_named_open_max_width);
  // Validate even when the cap would otherwise be skipped (negative/NaN).
  capNamedGripperOpening(0.0, 0.0, p.gripper_named_open_max_width);
  p.grasp_pitch = declare_parameter<double>("grasp_pitch", p.grasp_pitch);
  p.place_pitch = declare_parameter<double>("place_pitch", p.place_pitch);
  p.grasp_yaw_snap_step =
    declare_parameter<double>("grasp_yaw_snap_step", p.grasp_yaw_snap_step);
  p.grasp_align_object_yaw =
    declare_parameter<bool>("grasp_align_object_yaw", p.grasp_align_object_yaw);
  p.place_reorient = declare_parameter<bool>("place_reorient", p.place_reorient);
  p.min_cartesian_fraction =
    declare_parameter<double>("min_cartesian_fraction", p.min_cartesian_fraction);
  p.velocity_scaling = declare_parameter<double>("velocity_scaling", p.velocity_scaling);
  p.acceleration_scaling =
    declare_parameter<double>("acceleration_scaling", p.acceleration_scaling);
  p.lift_velocity_scaling =
    declare_parameter<double>("lift_velocity_scaling", p.lift_velocity_scaling);
  p.lift_acceleration_scaling =
    declare_parameter<double>("lift_acceleration_scaling", p.lift_acceleration_scaling);
  p.post_grasp_settle_time =
    declare_parameter<double>("post_grasp_settle_time", p.post_grasp_settle_time);
  p.release_settle_time =
    declare_parameter<double>("release_settle_time", p.release_settle_time);
  p.stow_after_lift = declare_parameter<bool>("stow_after_lift", p.stow_after_lift);
  p.min_lift_fraction = declare_parameter<double>("min_lift_fraction", p.min_lift_fraction);
  p.carry_velocity_scaling =
    declare_parameter<double>("carry_velocity_scaling", p.carry_velocity_scaling);
  p.carry_acceleration_scaling =
    declare_parameter<double>("carry_acceleration_scaling", p.carry_acceleration_scaling);
  p.planning_time = declare_parameter<double>("planning_time", p.planning_time);
  p.planning_attempts = declare_parameter<int>("planning_attempts", p.planning_attempts);
  p.move_action_result_timeout = declare_parameter<double>(
    "move_action_result_timeout", p.move_action_result_timeout);
  p.swing_distance_threshold = declare_parameter<double>(
    "swing_distance_threshold", p.swing_distance_threshold);
  p.swing_velocity_scaling = declare_parameter<double>(
    "swing_velocity_scaling", p.swing_velocity_scaling);
  p.swing_acceleration_scaling = declare_parameter<double>(
    "swing_acceleration_scaling", p.swing_acceleration_scaling);
  p.held_box_max_distance = declare_parameter<double>(
    "held_box_max_distance", p.held_box_max_distance);
  p.held_box_slip_margin = declare_parameter<double>(
    "held_box_slip_margin", p.held_box_slip_margin);
  p.held_box_max_tilt_deg = declare_parameter<double>(
    "held_box_max_tilt_deg", p.held_box_max_tilt_deg);
  p.grasp_kick_max_tilt_deg = declare_parameter<double>(
    "grasp_kick_max_tilt_deg", p.grasp_kick_max_tilt_deg);
  p.grasp_close_duration = declare_parameter<double>(
    "grasp_close_duration", p.grasp_close_duration);
  p.grasp_close_steps = declare_parameter<int>(
    "grasp_close_steps", p.grasp_close_steps);
  p.arm_mount_height = declare_parameter<double>(
    "arm_mount_height", p.arm_mount_height);
  p.arm_mount_x = declare_parameter<double>(
    "arm_mount_x", p.arm_mount_x);
  p.arm_mount_y = declare_parameter<double>(
    "arm_mount_y", p.arm_mount_y);
  p.attach_carried_box = declare_parameter<bool>(
    "attach_carried_box", p.attach_carried_box);
  p.carried_box_size_x = declare_parameter<double>(
    "carried_box_size_x", p.carried_box_size_x);
  p.carried_box_size_y = declare_parameter<double>(
    "carried_box_size_y", p.carried_box_size_y);
  p.carried_box_size_z = declare_parameter<double>(
    "carried_box_size_z", p.carried_box_size_z);
  p.press_dwell_time = declare_parameter<double>(
    "press_dwell_time", p.press_dwell_time);
  p.press_distance = declare_parameter<double>(
    "press_distance", p.press_distance);
  return p;
}

void PiperManipulator::init(const std::shared_ptr<PiperManipulator> & self)
{
  // Separate internal nodes for each MoveGroupInterface -- see the member
  // declarations' comment in piper_manipulator.hpp for why sharing `self`
  // between two instances deadlocks. Carry over `self`'s own parameter
  // overrides (robot_description/_semantic/_kinematics/_planning, all
  // bundled in via moveit_config.to_dict() at launch) so each internal
  // node can build the same RobotModel; global arguments (namespace
  // remapping to /piper, use_sim_time, etc.) are inherited automatically
  // via the default NodeOptions.
  std::vector<rclcpp::Parameter> overrides;
  const auto param_overrides = self->get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : param_overrides) {
    overrides.emplace_back(name, value);
  }
  // use_global_arguments(false): the process's own --ros-args carry a
  // GLOBAL `-r __node:=piper_manipulator` remap (from this node's own
  // launch entry), which by default (use_global_arguments defaults to
  // true) applies to EVERY rclcpp::Node constructed in the process --
  // silently renaming these "separate" internal nodes back to
  // "piper_manipulator" too, colliding with `self` and each other instead
  // of actually being distinct (confirmed directly: `ros2 node list`
  // showed FOUR nodes all named /piper/piper_manipulator, and
  // "piper_manipulator_arm_internal"/"_gripper_internal" never appeared at
  // all). Disabling global-argument inheritance and setting the namespace
  // explicitly (third constructor arg) keeps these nodes' own distinct
  // names while still landing under /piper, matching move_group's own
  // namespace so MoveGroupInterface resolves its action/service names
  // correctly.
  rclcpp::NodeOptions internal_opts;
  internal_opts.use_global_arguments(false);
  internal_opts.parameter_overrides(overrides);
  internal_opts.automatically_declare_parameters_from_overrides(true);
  move_group_node_arm_ =
    std::make_shared<rclcpp::Node>("piper_manipulator_arm_internal", "piper", internal_opts);
  move_group_node_gripper_ =
    std::make_shared<rclcpp::Node>("piper_manipulator_gripper_internal", "piper", internal_opts);

  // Spin both internal nodes ourselves too, as a robustness measure --
  // confirmed directly (a standalone rclcpp_action client against
  // move_group_node_arm_) that discovery of /piper/move_action works
  // correctly under our own spinning.
  internal_executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  internal_executor_->add_node(move_group_node_arm_);
  internal_executor_->add_node(move_group_node_gripper_);
  std::thread([executor = internal_executor_]() {executor->spin();}).detach();

  // MoveGroupInterfaceImpl's constructor targets
  // `rclcpp::names::append(opt_.move_group_namespace, move_group::MOVE_ACTION)`
  // for its action clients. `move_group_node_arm_`/`move_group_node_gripper_`
  // are ALREADY constructed in the "piper" namespace (above), so the
  // relative name "move_action" (i.e. Options' own default, empty
  // move_group_namespace) already resolves correctly against the node's own
  // namespace to /piper/move_action -- explicitly passing "piper" here (an
  // earlier attempt) double-namespaces it to /piper/piper/move_action,
  // which has no server and hangs forever. Confirmed directly both ways:
  // `ros2 action info /piper/piper/move_action` showed exactly our node as
  // the sole client with zero servers (the bug).
  //
  // Even after fixing that, MoveGroupInterface's own internal wait_for_
  // action_server (using its own dedicated callback_executor_/
  // callback_thread_, see moveit_ros_planning_interface's move_group_
  // interface.cpp) never returns -- gdb-confirmed, repeatedly, across many
  // variants (shared vs. separate nodes, with vs. without our own spinning,
  // with a startup delay to rule out a discovery race). This is despite a
  // bare rclcpp_action client constructed against the exact same node
  // finding /piper/move_action correctly in ~2s every time. This looks like
  // a genuine limitation/bug in this specific moveit_ros_planning_interface
  // 2.12.4 build's internal wait mechanism in this environment, not
  // something resolvable from this call site. Worked around with a finite
  // wait_for_servers timeout instead of the default "wait forever": the
  // action clients are still constructed correctly regardless (confirmed
  // via the standalone test above), so a plan()/execute() call later still
  // works even if this constructor-time readiness check itself can't be
  // trusted to return in this environment.
  move_group_arm_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    move_group_node_arm_, params_.arm_group, std::shared_ptr<tf2_ros::Buffer>(),
    rclcpp::Duration::from_seconds(10.0));
  move_group_gripper_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    move_group_node_gripper_, params_.gripper_group, std::shared_ptr<tf2_ros::Buffer>(),
    rclcpp::Duration::from_seconds(10.0));

  move_group_arm_->setMaxVelocityScalingFactor(params_.velocity_scaling);
  move_group_arm_->setMaxAccelerationScalingFactor(params_.acceleration_scaling);
  move_group_arm_->setPlanningTime(params_.planning_time);
  move_group_arm_->setNumPlanningAttempts(params_.planning_attempts);

  // Built on `self` (the original, launch-provided node -- already
  // correctly named/namespaced, not one of the internal-node workarounds
  // above), with the default callback group -- see the member declarations'
  // comment for why this is required instead of using MoveGroupInterface's
  // own action clients. `self` isn't spun yet at this point in init() (see
  // main()), but that's fine: these clients are only ever *used* later,
  // from inside execute()/executePlace() (which only run once a
  // grasp_object/place_object goal arrives, i.e. after main()'s
  // executor.spin() -- which spins `self` -- is already running).
  raw_move_client_ = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(
    self, "move_action");
  raw_execute_client_ = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(
    self, "execute_trajectory");
  raw_cartesian_path_client_ =
    self->create_client<moveit_msgs::srv::GetCartesianPath>("compute_cartesian_path");
  raw_gripper_traj_client_ =
    rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
    self, "gripper_controller/follow_joint_trajectory");

  // Task 2b: TF listener for the stage-published sensor_cam_N box frames
  // (see Params::held_box_max_distance). Like the raw clients above this is
  // built on `self`, whose executor only starts spinning after init()
  // returns -- fine, the buffer is only queried from inside executePlace().
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(self->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, self, false);

  // Realism pass: PlanningScene diff publisher for the carried-box
  // attachment (see Params::attach_carried_box).
  planning_scene_pub_ = self->create_publisher<moveit_msgs::msg::PlanningScene>(
    "planning_scene", rclcpp::QoS(10));

  RCLCPP_INFO(
    get_logger(), "piper_manipulator ready: arm_group=%s gripper_group=%s planning_frame=%s",
    params_.arm_group.c_str(), params_.gripper_group.c_str(),
    move_group_arm_->getPlanningFrame().c_str());
  // Scout->arm mount offset actually in effect for every TF lookup below
  // (2026-10-13 guard: a silent 0 here with the wall stage's arm mounted
  // forward made grasp[1] unplannable 12/12 -- platform_layout_smoke run 1;
  // the layout's orientation was corrected 2026-10-14 and the arm now sits
  // at scout x=+0.06). Non-zero values must match build_wall_stage.py's
  // ARM_MOUNT_PLATFORM_OFFSET_X/Y; pick-and-delivery stages log 0.0/0.0.
  RCLCPP_INFO(
    get_logger(), "piper_manipulator arm-mount TF correction: x=%.3f y=%.3f z=%.3f",
    params_.arm_mount_x, params_.arm_mount_y, params_.arm_mount_height);
}

rclcpp_action::GoalResponse PiperManipulator::handleGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const GraspObject::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PiperManipulator::handleCancel(
  const std::shared_ptr<GoalHandle>)
{
  // Motion already in flight through MoveGroupInterface::execute() cannot
  // be interrupted mid-call by this simple synchronous implementation; we
  // still accept the cancel request so the action reports it, and the
  // in-progress stage is allowed to finish before the next stage checks
  // for it (not currently checked -- documented limitation, see README).
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PiperManipulator::handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  std::thread{std::bind(&PiperManipulator::execute, this, goal_handle)}.detach();
}

void PiperManipulator::publishStageFeedback(
  const std::shared_ptr<GoalHandle> & goal_handle, const std::string & stage, double progress)
{
  auto feedback = std::make_shared<GraspObject::Feedback>();
  feedback->stage = stage;
  feedback->progress = progress;
  goal_handle->publish_feedback(feedback);
}

bool PiperManipulator::sendMoveGroupRequest(
  const moveit_msgs::msg::MotionPlanRequest & request, std::string & error_out)
{
  // See the header comment: transient single-shot MoveIt flakes (instant
  // status=6 aborts, result timeouts that leave the executor briefly
  // wedged) are retried rather than failing the whole action. The pause
  // gives a still-draining previous trajectory time to finish so the retry
  // isn't rejected with "Cannot push a new trajectory while another is
  // being executed" -- a live corner-3 STOW failure showed that blocker
  // clearing only ~10s after the first attempt (the slow 0.08-scaled lift
  // trajectory's controller goal outliving its own action result), so the
  // retry window must comfortably exceed that: 4 attempts x 5s covers 15s.
  constexpr int kMoveGroupAttempts = 4;
  constexpr auto kRetryPause = std::chrono::seconds(5);
  for (int attempt = 1;; ++attempt) {
    if (attempt > 1) {
      // The previous attempt's goal may STILL be planning/executing inside
      // move_group even though we already timed out waiting for its result
      // (this stage's plan+execute legitimately exceeds the result timeout;
      // see Params::move_action_result_timeout). Sending a second goal while
      // that trajectory is still executing does not get queued -- it segfaults
      // move_group ("Cannot push a new trajectory while another is being
      // executed" -> process exit -11, reproduced on every E2E run,
      // 2026-09-13). Cancel whatever is still in flight and give its
      // trajectory_execution_manager a beat to wind down before retrying.
      raw_move_client_->async_cancel_all_goals();
      std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    if (sendMoveGroupRequestOnce(request, error_out)) {
      return true;
    }
    if (attempt >= kMoveGroupAttempts) {
      return false;
    }
    RCLCPP_WARN(
      get_logger(), "move_action attempt %d/%d failed (%s); retrying",
      attempt, kMoveGroupAttempts, error_out.c_str());
    std::this_thread::sleep_for(kRetryPause);
  }
}

bool PiperManipulator::sendMoveGroupRequestOnce(
  const moveit_msgs::msg::MotionPlanRequest & request, std::string & error_out)
{
  // Advisory only -- see the member declaration's comment: this specific
  // readiness check is unreliable in this environment even when the
  // underlying goal send works, so a false result here is logged, not
  // treated as fatal.
  if (!raw_move_client_->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_WARN(
      get_logger(),
      "move_action server not confirmed ready after 5s; sending goal anyway");
  }

  moveit_msgs::action::MoveGroup::Goal goal;
  goal.request = request;
  goal.planning_options.plan_only = false;

  using MoveGroupClient = rclcpp_action::Client<moveit_msgs::action::MoveGroup>;
  auto goal_handle_future =
    raw_move_client_->async_send_goal(goal, MoveGroupClient::SendGoalOptions());
  if (goal_handle_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
    error_out = "move_action goal send timed out";
    return false;
  }
  const auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    error_out = "move_action goal rejected";
    return false;
  }

  auto result_future = raw_move_client_->async_get_result(goal_handle);
  if (result_future.wait_for(std::chrono::duration<double>(params_.move_action_result_timeout)) !=
    std::future_status::ready)
  {
    error_out = "move_action result timed out";
    return false;
  }
  const auto wrapped_result = result_future.get();
  if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    error_out = "move_action did not succeed (status=" +
      std::to_string(static_cast<int>(wrapped_result.code)) + ")";
    return false;
  }
  if (wrapped_result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    error_out =
      "move_action failed (code=" + std::to_string(wrapped_result.result->error_code.val) + ")";
    return false;
  }
  return true;
}

bool PiperManipulator::sendExecuteTrajectory(
  const moveit_msgs::msg::RobotTrajectory & trajectory, std::string & error_out)
{
  // Small transient-failure retry (see sendMoveGroupRequest's header
  // comment). Kept to 2 attempts: a stale-start-state rejection can only
  // be fixed by REPLANNING, which cartesianMoveTo's own outer loop does --
  // deep retries of an unchanged trajectory just burn time (observed: the
  // same stale trajectory rejected 4x in a row).
  constexpr int kExecuteAttempts = 2;
  constexpr auto kRetryPause = std::chrono::seconds(5);
  for (int attempt = 1;; ++attempt) {
    if (sendExecuteTrajectoryOnce(trajectory, error_out)) {
      return true;
    }
    if (attempt >= kExecuteAttempts) {
      return false;
    }
    RCLCPP_WARN(
      get_logger(), "execute_trajectory attempt %d/%d failed (%s); retrying",
      attempt, kExecuteAttempts, error_out.c_str());
    std::this_thread::sleep_for(kRetryPause);
  }
}

bool PiperManipulator::sendExecuteTrajectoryOnce(
  const moveit_msgs::msg::RobotTrajectory & trajectory, std::string & error_out)
{
  if (!raw_execute_client_->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_WARN(
      get_logger(),
      "execute_trajectory server not confirmed ready after 5s; sending goal anyway");
  }

  moveit_msgs::action::ExecuteTrajectory::Goal goal;
  goal.trajectory = trajectory;

  auto goal_handle_future = raw_execute_client_->async_send_goal(
    goal, rclcpp_action::Client<moveit_msgs::action::ExecuteTrajectory>::SendGoalOptions());
  if (goal_handle_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
    error_out = "execute_trajectory goal send timed out";
    return false;
  }
  const auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    error_out = "execute_trajectory goal rejected";
    return false;
  }

  // A live run's own full grasp sequence (pregrasp move, gripper open,
  // cartesian-to-grasp, close, cartesian-lift) completed end to end in
  // ~9s total, each individual execute_trajectory leg taking ~1s -- 60s
  // is a generous multiple of that, not a tight bound.
  auto result_future = raw_execute_client_->async_get_result(goal_handle);
  if (result_future.wait_for(std::chrono::seconds(60)) != std::future_status::ready) {
    error_out = "execute_trajectory result timed out";
    return false;
  }
  const auto wrapped_result = result_future.get();
  if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    error_out = "execute_trajectory did not succeed (status=" +
      std::to_string(static_cast<int>(wrapped_result.code)) + ")";
    return false;
  }
  if (wrapped_result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    error_out = "execute_trajectory failed (code=" +
      std::to_string(wrapped_result.result->error_code.val) + ")";
    return false;
  }
  return true;
}

double PiperManipulator::computeCartesianPathRaw(
  const geometry_msgs::msg::Pose & pose, moveit_msgs::msg::RobotTrajectory & trajectory_out,
  std::string & error_out, double velocity_scaling, double acceleration_scaling)
{
  if (!raw_cartesian_path_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_WARN(
      get_logger(),
      "compute_cartesian_path service not confirmed ready after 5s; calling anyway");
  }

  auto request = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
  request->header.frame_id = move_group_arm_->getPlanningFrame();
  request->header.stamp = now();
  request->group_name = params_.arm_group;
  request->waypoints = {pose};
  request->max_step = 0.01;
  request->avoid_collisions = true;
  request->max_velocity_scaling_factor = velocity_scaling;
  request->max_acceleration_scaling_factor = acceleration_scaling;

  auto future = raw_cartesian_path_client_->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
    error_out = "compute_cartesian_path service call timed out";
    return 0.0;
  }
  const auto response = future.get();
  if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    error_out =
      "compute_cartesian_path failed (code=" + std::to_string(response->error_code.val) + ")";
    return 0.0;
  }
  trajectory_out = response->solution;
  return response->fraction;
}

bool PiperManipulator::moveArmToPose(
  const geometry_msgs::msg::Pose & pose, std::string & error_out,
  double velocity_scaling, double acceleration_scaling)
{
  if (velocity_scaling <= 0.0) {
    velocity_scaling = params_.velocity_scaling;
  }
  if (acceleration_scaling <= 0.0) {
    acceleration_scaling = params_.acceleration_scaling;
  }
  geometry_msgs::msg::PoseStamped target;
  target.header.frame_id = move_group_arm_->getPlanningFrame();
  target.header.stamp = now();
  target.pose = pose;
  move_group_arm_->setPoseTarget(target);

  // Same set-then-restore pattern as retreatToSafe(): the scalings live on
  // the shared MoveGroupInterface, so leave it at the normal speeds for
  // whoever plans next.
  move_group_arm_->setMaxVelocityScalingFactor(velocity_scaling);
  move_group_arm_->setMaxAccelerationScalingFactor(acceleration_scaling);
  moveit_msgs::msg::MotionPlanRequest request;
  move_group_arm_->constructMotionPlanRequest(request);
  move_group_arm_->setMaxVelocityScalingFactor(params_.velocity_scaling);
  move_group_arm_->setMaxAccelerationScalingFactor(params_.acceleration_scaling);
  if (sendMoveGroupRequest(request, error_out)) {
    return true;
  }
  const std::string pose_error = error_out;

  // 2026-10-13 joint-goal fallback: OMPL samples a pose goal's IK with
  // RANDOM seeds, and near the arm column the reachable set can be a thin
  // island that random sampling never finds -- place[2] preplace failed
  // 12/12 with "unable to sample any valid states for goal tree"
  // (platform_layout_smoke7) while a current-state-seeded IK solve finds a
  // solution for the very same pose instantly (ik_probe6: 36/36 cells,
  // with the carried box attached and collision checking on). Convert the
  // seeded IK solution into a JOINT-space goal and re-plan: OMPL then
  // plans to a known-reachable configuration, no goal-side IK sampling.
  moveit::core::RobotStatePtr seeded = move_group_arm_->getCurrentState();
  bool replanned = false;
  const moveit::core::JointModelGroup * jmg =
    seeded ? seeded->getJointModelGroup(params_.arm_group) : nullptr;
  if (seeded && jmg && seeded->setFromIK(
      jmg, target.pose, move_group_arm_->getEndEffectorLink(), 5.0))
  {
    move_group_arm_->setJointValueTarget(*seeded);
    move_group_arm_->setMaxVelocityScalingFactor(velocity_scaling);
    move_group_arm_->setMaxAccelerationScalingFactor(acceleration_scaling);
    moveit_msgs::msg::MotionPlanRequest joint_request;
    move_group_arm_->constructMotionPlanRequest(joint_request);
    move_group_arm_->setMaxVelocityScalingFactor(params_.velocity_scaling);
    move_group_arm_->setMaxAccelerationScalingFactor(params_.acceleration_scaling);
    replanned = sendMoveGroupRequest(joint_request, error_out);
  }
  if (!replanned) {
    error_out = pose_error + " (joint-goal fallback also failed: " + error_out + ")";
    return false;
  }
  RCLCPP_WARN(
    get_logger(), "moveArmToPose: pose-goal OMPL sampling failed; succeeded via "
    "seeded joint-goal fallback");
  return true;
}

bool PiperManipulator::cartesianMoveTo(
  const geometry_msgs::msg::Pose & pose, std::string & error_out, double velocity_scaling,
  double acceleration_scaling, double min_fraction)
{
  if (velocity_scaling <= 0.0) {
    velocity_scaling = params_.velocity_scaling;
  }
  if (acceleration_scaling <= 0.0) {
    acceleration_scaling = params_.acceleration_scaling;
  }
  if (min_fraction <= 0.0 || min_fraction > 1.0) {
    min_fraction = params_.min_cartesian_fraction;
  }
  // Recompute-and-execute per attempt: the path is planned from the
  // CURRENT state, and at slow-settling poses (the twisted rear-corner
  // grasps) the arm can still be drifting when execution validates the
  // start point ("Invalid Trajectory: start point deviates from current
  // robot state more than 0.01 at joint 'joint1'", observed rejecting the
  // SAME stale trajectory 4x in a live run). Re-sending an unchanged
  // trajectory can never clear that -- only replanning from wherever the
  // arm actually is now can, and the pause lets the drift finish first.
  constexpr int kCartesianAttempts = 3;
  constexpr auto kSettlePause = std::chrono::seconds(2);
  for (int attempt = 1;; ++attempt) {
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double fraction = computeCartesianPathRaw(
      pose, trajectory, error_out, velocity_scaling, acceleration_scaling);
    if (fraction < min_fraction) {
      if (error_out.empty()) {
        error_out = "cartesian path only " + std::to_string(fraction) +
          " complete (need >= " + std::to_string(min_fraction) + ")";
      }
    } else {
      if (fraction < 1.0) {
        RCLCPP_WARN(
          get_logger(), "cartesian move accepted at partial fraction %.3f (floor %.3f)",
          fraction, min_fraction);
      }
      if (sendExecuteTrajectory(trajectory, error_out)) {
        return true;
      }
    }
    if (attempt >= kCartesianAttempts) {
      return false;
    }
    RCLCPP_WARN(
      get_logger(), "cartesian move attempt %d/%d failed (%s); replanning from current state",
      attempt, kCartesianAttempts, error_out.c_str());
    std::this_thread::sleep_for(kSettlePause);
  }
}

bool PiperManipulator::moveGripperNamed(const std::string & name, std::string & error_out)
{
  if (name == "open" && params_.gripper_named_open_max_width > 0.0) {
    auto targets = move_group_gripper_->getNamedTargetValues(name);
    if (targets.count("joint7") == 0 || targets.count("joint8") == 0) {
      error_out = "named open target is missing a finger joint";
      return false;
    }
    const auto capped = capNamedGripperOpening(
      targets.at("joint7"), targets.at("joint8"), params_.gripper_named_open_max_width);
    targets["joint7"] = capped.first;
    targets["joint8"] = capped.second;
    if (!move_group_gripper_->setJointValueTarget(targets)) {
      error_out = "capped open target is outside gripper bounds";
      return false;
    }
  } else {
    move_group_gripper_->setNamedTarget(name);
  }
  moveit_msgs::msg::MotionPlanRequest request;
  move_group_gripper_->constructMotionPlanRequest(request);
  return sendMoveGroupRequest(request, error_out);
}

bool PiperManipulator::moveGripperToWidth(
  double width, std::string & error_out, bool & contact_detected_out)
{
  const double target_joint7 = width / 2.0;
  move_group_gripper_->setJointValueTarget("joint7", target_joint7);
  move_group_gripper_->setJointValueTarget("joint8", -target_joint7);
  moveit_msgs::msg::MotionPlanRequest request;
  move_group_gripper_->constructMotionPlanRequest(request);
  // A non-SUCCESS result here (e.g. a genuine planning/execution fault) is
  // treated as a real failure at this level. Note this is NOT how a
  // contact stall is reported: isaac_joint_bridge's own stall-detection
  // already converts "stopped short of target due to contact" into a
  // SUCCESSFUL FollowJointTrajectory result (plan section 9) -- which is
  // exactly why motion success alone can't tell a real grasp from closing
  // on empty air, and why the readback below is needed.
  if (!sendMoveGroupRequest(request, error_out)) {
    return false;
  }

  // Read back the ACTUAL achieved joint7 position -- see
  // gripperContactReadback()'s calibrated kContactTolerance rationale.
  return gripperContactReadback(target_joint7, contact_detected_out);
}

bool PiperManipulator::gripperContactReadback(
  double target_joint7, bool & contact_detected_out)
{
  // Read back the ACTUAL achieved joint7 position -- a plain
  // CurrentStateMonitor read via getCurrentState(), confirmed in section
  // 4.15 to be unaffected by the action/service dispatch bug the raw_*
  // clients exist to work around. If the fingers stopped meaningfully
  // short of the fully-closed commanded target, something was between
  // them (contact => grasped); if they reached (~)the full commanded
  // width, nothing was there (missed).
  double actual_joint7 = target_joint7;
  const auto current_state = move_group_gripper_->getCurrentState(1.0);
  if (current_state) {
    const double * pos = current_state->getJointPositions("joint7");
    if (pos != nullptr) {
      actual_joint7 = pos[0];
    } else {
      RCLCPP_WARN(get_logger(), "gripper contact check: joint7 not found in current state");
    }
  } else {
    RCLCPP_WARN(get_logger(), "gripper contact check: getCurrentState() timed out");
  }
  // joint7 moves from the open position down toward target_joint7 as the
  // gripper closes (params_.gripper_open > params_.grasp_width, both
  // expressed here as their /2 joint targets) -- an object between the
  // fingers stops it above target_joint7. kContactTolerance absorbs
  // normal trajectory-execution slop around the commanded target.
  //
  // Calibrated directly against real live-run numbers (docs/
  // pick_and_delivery_report.md section 4.16), after the orientation,
  // finger-offset, and odom->arm-frame Z fixes were all in place: a
  // confirmed total miss (fingers closing on empty air, object nowhere
  // near) left a residual of 0.0002-0.0006m -- pure trajectory-execution
  // noise. A real, physical (if light/grazing) contact against the
  // object left a residual of 0.0026m -- 4-13x the miss noise floor, but
  // BELOW the original 0.003 threshold, so that grasp was wrongly
  // classified as a miss. 0.0015m sits between the two, comfortably
  // above the noise floor and comfortably below the observed real-contact
  // signal. (kContactTolerance lives at file scope -- shared with
  // stillHoldingObject()'s post-lift recheck below.)
  contact_detected_out = actual_joint7 > (target_joint7 + kContactTolerance);
  RCLCPP_INFO(
    get_logger(), "gripper contact check: target_joint7=%.5f actual_joint7=%.5f contact=%s",
    target_joint7, actual_joint7, contact_detected_out ? "true" : "false");
  return true;
}

bool PiperManipulator::moveGripperToWidthTimed(
  double width, double duration, int steps, std::string & error_out, bool & contact_detected_out)
{
  const double target_joint7 = width / 2.0;

  // Start from the CURRENT joint positions (not the last commanded) -- the
  // arm may still be settling after MOVE_ARM_TO_GRASP, and a start point
  // behind the real position would make the bridge's interpolation lurch.
  double start_joint7 = target_joint7;
  double start_joint8 = -target_joint7;
  const auto current_state = move_group_gripper_->getCurrentState(1.0);
  if (current_state) {
    const double * p7 = current_state->getJointPositions("joint7");
    const double * p8 = current_state->getJointPositions("joint8");
    if (p7 != nullptr && p8 != nullptr) {
      start_joint7 = *p7;
      start_joint8 = *p8;
    }
  } else {
    RCLCPP_WARN(get_logger(), "timed gripper close: getCurrentState() timed out -- "
      "commanding from the target as start (legacy behavior)");
  }

  control_msgs::action::FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = {"joint7", "joint8"};
  goal.trajectory.points.resize(static_cast<size_t>(steps));
  for (int k = 1; k <= steps; ++k) {
    const double frac = static_cast<double>(k) / static_cast<double>(steps);
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {
      start_joint7 + (target_joint7 - start_joint7) * frac,
      start_joint8 + (-target_joint7 - start_joint8) * frac};
    point.time_from_start = rclcpp::Duration::from_seconds(duration * frac);
    goal.trajectory.points[static_cast<size_t>(k - 1)] = point;
  }

  using Client = rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>;
  if (!raw_gripper_traj_client_->wait_for_action_server(std::chrono::seconds(5))) {
    error_out = "gripper follow_joint_trajectory server not ready";
    return false;
  }
  auto goal_handle_future = raw_gripper_traj_client_->async_send_goal(goal);
  if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    error_out = "gripper follow_joint_trajectory goal send timed out";
    return false;
  }
  const auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    error_out = "gripper follow_joint_trajectory goal rejected";
    return false;
  }
  // Duration + the bridge's settle window (goal_time_tolerance) + margin.
  const auto result_timeout = std::chrono::seconds(
    static_cast<int>(std::ceil(duration)) + 15);
  const auto result_future = raw_gripper_traj_client_->async_get_result(goal_handle);
  if (result_future.wait_for(result_timeout) != std::future_status::ready) {
    raw_gripper_traj_client_->async_cancel_goal(goal_handle);
    error_out = "timed gripper close result timeout";
    return false;
  }
  const auto wrapped = result_future.get();
  if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
    error_out = "timed gripper close did not succeed (result code " +
      std::to_string(static_cast<int>(wrapped.code)) + ")";
    return false;
  }

  return gripperContactReadback(target_joint7, contact_detected_out);
}

bool PiperManipulator::stillHoldingObject()
{
  // Re-reads joint7 with NO new commanded motion -- catches a grip that
  // registered real contact in moveGripperToWidth() (closing the fingers
  // stopped meaningfully short of grasp_width's target) but then slipped
  // free during the LIFT_OBJECT cartesian move, which a one-shot check
  // right after CLOSE_GRIPPER can't see. Observed directly in a real live
  // run (docs/pick_and_delivery_report.md section 4.16): CLOSE_GRIPPER
  // reported contact=true, LIFT_OBJECT's motion itself reported success,
  // but a screenshot afterward showed the object back on the ground next
  // to the pedestal -- it had been knocked loose, not securely held.
  const double target_joint7 = params_.grasp_width / 2.0;
  const auto current_state = move_group_gripper_->getCurrentState(1.0);
  if (!current_state) {
    RCLCPP_WARN(get_logger(), "post-lift grip check: getCurrentState() timed out");
    return false;
  }
  const double * pos = current_state->getJointPositions("joint7");
  if (pos == nullptr) {
    RCLCPP_WARN(get_logger(), "post-lift grip check: joint7 not found in current state");
    return false;
  }
  const double actual_joint7 = pos[0];
  const bool holding = actual_joint7 > (target_joint7 + kContactTolerance);
  RCLCPP_INFO(
    get_logger(), "post-lift grip check: target_joint7=%.5f actual_joint7=%.5f holding=%s",
    target_joint7, actual_joint7, holding ? "true" : "false");
  return holding;
}

bool PiperManipulator::heldBoxNearTcp(
  const std::string & object_frame, bool latch, std::string & why_not)
{
  // See the declaration and Params::held_box_* for the measured rationale
  // (50-run slip analysis + TF-domain debugging + five smoke runs,
  // 2026-09-18). TF positions come back in the planning frame directly --
  // verified against the authored riser corners to 3 decimals -- so the
  // only math here is a plain distance. The check is a RIGID-LINK test:
  // while held, the box keeps a CONSTANT box-center-to-TCP distance through
  // every wrist orientation, so latch d0 at place start and fail before
  // release if the distance has grown by more than the slip margin. This
  // was settled on after nearest-frame-guessing (riser boxes won by mm at
  // the stow pose, smoke2/5) and pose-based fingertip metrics (the 0.13503
  // offset direction proved pose-dependent and ambiguous, smoke4/5) both
  // failed in smoke testing.
  if (!latch && carried_box_frame_.empty()) {
    return true;  // nothing latched (no frame given / TF absent) -- passive
  }
  const std::string frame = latch ? object_frame : carried_box_frame_;
  if (frame.empty()) {
    return true;  // goal carries no object identity (legacy demos) -- passive
  }

  const auto tcp = move_group_arm_->getCurrentPose().pose;
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_buffer_->lookupTransform(
      move_group_arm_->getPlanningFrame(), frame, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    if (!box_check_warned_) {
      RCLCPP_WARN(
        get_logger(),
        "held-box check: TF for %s not available (%s) -- check stays passive",
        frame.c_str(), e.what());
      box_check_warned_ = true;
    }
    return true;
  }

  const double dx = t.transform.translation.x - params_.arm_mount_x - tcp.position.x;
  const double dy = t.transform.translation.y - params_.arm_mount_y - tcp.position.y;
  const double dz =
    (t.transform.translation.z - params_.arm_mount_height) - tcp.position.z;
  const double d = std::sqrt(dx * dx + dy * dy + dz * dz);

  if (latch) {
    RCLCPP_INFO(
      get_logger(),
      "held-box check (latch): frame=%s tcp=(%.3f,%.3f,%.3f) box=(%.3f,%.3f,%.3f) d0=%.3f m (sanity limit %.3f)",
      frame.c_str(), tcp.position.x, tcp.position.y, tcp.position.z,
      t.transform.translation.x - params_.arm_mount_x,
      t.transform.translation.y - params_.arm_mount_y,
      t.transform.translation.z - params_.arm_mount_height,
      d, params_.held_box_max_distance);
    if (d > params_.held_box_max_distance) {
      why_not = "held-box check failed at place start: " + frame + " is " +
        std::to_string(d) + " m from the TCP (sanity limit " +
        std::to_string(params_.held_box_max_distance) + ") -- box not in hand";
      return false;
    }
    carried_box_frame_ = frame;
    carried_box_d0_ = d;
    return true;
  }

  const double growth = d - carried_box_d0_;
  RCLCPP_INFO(
    get_logger(),
    "held-box check (pre-release): frame=%s d=%.3f m (d0=%.3f, growth %+.3f, limit %+.3f)",
    frame.c_str(), d, carried_box_d0_, growth, params_.held_box_slip_margin);
  if (growth > params_.held_box_slip_margin) {
    why_not = "held-box check failed before release: " + frame + " moved " +
      std::to_string(growth) + " m away from the TCP since place start " +
      "(limit " + std::to_string(params_.held_box_slip_margin) +
      ") -- box lost or slipping";
    return false;
  }

  // Grasp-orientation sanity (2026-09-20, measured -- see
  // Params::held_box_max_tilt_deg): a box the grasp-close kick rotated in
  // the gripper is held rigidly (passes the distance check) but its magnet
  // face points away from the wall, so capture fails and it falls. With
  // place_reorient the healthy carried orientation is KNOWN -- the box -Z
  // aligns with the reorient approach_dir -- so this is an absolute check.
  if (params_.place_reorient) {
    const double tilt = 1.5707963267948966 - params_.grasp_pitch + 0.415;
    const tf2::Vector3 expected(
      std::cos(tilt), 0.0, -std::sin(tilt));
    tf2::Quaternion box_q;
    tf2::fromMsg(t.transform.rotation, box_q);
    const tf2::Vector3 box_neg_z =
      tf2::Matrix3x3(box_q) * tf2::Vector3(0.0, 0.0, -1.0);
    const double dot = std::max(
      -1.0, std::min(1.0, box_neg_z.x() * expected.x() +
        box_neg_z.y() * expected.y() + box_neg_z.z() * expected.z()));
    const double tilt_err_deg = std::acos(dot) * 180.0 / M_PI;
    RCLCPP_INFO(
      get_logger(),
      "held-box check (orientation): frame=%s magnet-face tilt error %.1f deg (limit %.1f)",
      frame.c_str(), tilt_err_deg, params_.held_box_max_tilt_deg);
    if (tilt_err_deg > params_.held_box_max_tilt_deg) {
      why_not = "held-box orientation check failed: " + frame +
        " magnet face is " + std::to_string(tilt_err_deg) +
        " deg off the wall approach direction (limit " +
        std::to_string(params_.held_box_max_tilt_deg) +
        ") -- grasp-close kick rotated the box in the gripper";
      return false;
    }
  }
  return true;
}

void PiperManipulator::attachCarriedBox(const std::string & object_frame)
{
  if (!params_.attach_carried_box) {
    return;
  }
  const std::string link = move_group_arm_->getEndEffectorLink();
  geometry_msgs::msg::TransformStamped t;
  try {
    // Box pose relative to the attach link (TF lookup covers it; the
    // arm links are published by robot_state_publisher).
    t = tf_buffer_->lookupTransform(link, object_frame, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN(
      get_logger(), "attachCarriedBox: TF %s->%s failed (%s) -- carrying "
      "WITHOUT a collision object", link.c_str(), object_frame.c_str(), e.what());
    return;
  }
  carried_box_name_ = "carried_box";

  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = link;
  // Touch links = the robot's ENTIRE kinematic chain (2026-10-14): the box
  // is clamped rigidly -- arm planning holds joints 7/8 fixed, so no
  // box-vs-arm relative motion is physically possible -- while the measured
  // attach pose carries the close-kick's tilt error (up to
  // grasp_kick_max_tilt_deg), making model-space box-vs-arm contacts false
  // positives. First pass listed link1-8 only and MISSED base_link: at the
  // closer near-target place poses (wall 0.35, _WALL_X 0.28, v15) the
  // tilt-attached box's corner dips into the arm column's collision
  // geometry and OMPL rejects EVERY goal sample ("unable to sample any
  // valid states for goal tree" -- place[1] descend, pose-goal AND seeded
  // joint-goal fallback). The box still collides normally against
  // world/scene objects (the wall), which is the reason it is attached at
  // all.
  aco.touch_links = {"base_link", "link1", "link2", "link3", "link4", "link5",
    link, "link7", "link8"};
  aco.object.id = carried_box_name_;
  aco.object.header.frame_id = link;
  aco.object.pose.position.x = t.transform.translation.x;
  aco.object.pose.position.y = t.transform.translation.y;
  aco.object.pose.position.z = t.transform.translation.z;
  aco.object.pose.orientation = t.transform.rotation;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::BOX;
  prim.dimensions = {params_.carried_box_size_x, params_.carried_box_size_y,
    params_.carried_box_size_z};
  aco.object.primitives = {prim};
  // Primitive pose is IDENTITY within the object frame -- the object pose
  // above already carries the link->box transform (a second copy would
  // double-apply it).
  geometry_msgs::msg::Pose identity;
  identity.orientation.w = 1.0;
  aco.object.primitive_poses = {identity};
  aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;

  moveit_msgs::msg::PlanningScene ps;
  ps.is_diff = true;
  ps.robot_state.is_diff = true;
  ps.robot_state.attached_collision_objects = {aco};
  planning_scene_pub_->publish(ps);
  RCLCPP_INFO(
    get_logger(), "carried box attached to %s as '%s' (%.3fx%.3fx%.3f m)",
    link.c_str(), carried_box_name_.c_str(), params_.carried_box_size_x,
    params_.carried_box_size_y, params_.carried_box_size_z);
}

void PiperManipulator::removeCarriedBox()
{
  if (!params_.attach_carried_box || carried_box_name_.empty()) {
    return;
  }
  moveit_msgs::msg::AttachedCollisionObject rm;
  rm.link_name = move_group_arm_->getEndEffectorLink();
  rm.object.id = carried_box_name_;
  rm.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
  moveit_msgs::msg::PlanningScene ps;
  ps.is_diff = true;
  ps.robot_state.is_diff = true;
  ps.robot_state.attached_collision_objects = {rm};
  // Also drop any world copy of the same id (defensive -- the box only
  // ever lived attached).
  moveit_msgs::msg::CollisionObject w = rm.object;
  ps.world.collision_objects = {w};
  planning_scene_pub_->publish(ps);
  RCLCPP_INFO(get_logger(), "carried box '%s' detached", carried_box_name_.c_str());
  carried_box_name_.clear();
}

bool PiperManipulator::retreatToSafe()
{
  // 'zero' is a named joint-space group_state defined for the 'arm' group
  // in the SRDF (plan section 1.5); the gripper group has no equivalent,
  // so only the arm is retreated.
  //
  // Uses the same slower lift_velocity_scaling/lift_acceleration_scaling as
  // LIFT_OBJECT's cartesian move, not the normal (faster)
  // velocity_scaling/acceleration_scaling -- this is STOW_OBJECT's own
  // motion (execute()'s primary retreatToSafe() call) as well as every
  // other failure path's safety retreat, several of which can still be
  // carrying a just-grasped object (section 4.19). Restored immediately
  // after planning so later calls on this same move_group_arm_ (a fresh
  // grasp attempt's MOVE_ARM_TO_PREGRASP, etc.) go back to full speed.
  move_group_arm_->setMaxVelocityScalingFactor(params_.lift_velocity_scaling);
  move_group_arm_->setMaxAccelerationScalingFactor(params_.lift_acceleration_scaling);
  move_group_arm_->setNamedTarget("zero");
  moveit_msgs::msg::MotionPlanRequest request;
  move_group_arm_->constructMotionPlanRequest(request);
  move_group_arm_->setMaxVelocityScalingFactor(params_.velocity_scaling);
  move_group_arm_->setMaxAccelerationScalingFactor(params_.acceleration_scaling);
  std::string error;
  const bool ok = sendMoveGroupRequest(request, error);
  if (!ok) {
    RCLCPP_ERROR(get_logger(), "retreat-to-safe failed: %s", error.c_str());
  }
  return ok;
}

void PiperManipulator::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<GraspObject::Result>();

  // Defensive: drop any attachment leaked by a previously aborted grasp/place
  // (the failure paths only began detaching in the 2026-10-13 fix; a stale
  // carried_box makes the start state colliding and poisons every plan --
  // platform_layout_smoke3 run 1 attempts 2/3). removeCarriedBox() is a no-op
  // when nothing is attached, and after a successful place the box was
  // already removed at release, so this cannot double-detach.
  removeCarriedBox();

  Point3 object_arm{
    goal->object_pose.pose.position.x, goal->object_pose.pose.position.y,
    goal->object_pose.pose.position.z};
  // Task 2c (2026-09-28): heading of the box's footprint, filled from the
  // same live TF lookup below (the wall-mount stage publishes the
  // sensor_cam_N frames from Isaac ground truth, so this is perception-
  // grade data in sim and a drop-in slot for a real estimator later).
  double object_yaw = 0.0;
  bool object_yaw_ok = false;
  if (!goal->object_frame.empty()) {
    // Grasp where the box ACTUALLY is, not where it was authored: a
    // kick-reject releases a rotated box that lands displaced from its
    // riser corner (measured 2026-09-20 -- the retry batch's contact-misses:
    // attempts 2/3 after a kick closed on empty space at the old corner
    // while the box sat centimeters away). The retry loop in
    // wall_mount_task re-sends the same authored corner, so without this
    // the re-grasp usually misses again.
    try {
      const auto t = tf_buffer_->lookupTransform(
        move_group_arm_->getPlanningFrame(), goal->object_frame, tf2::TimePointZero);
      // Task 2c: the box's heading comes along for free with the same
      // transform. It is planning_frame -> object_frame; the stage hangs
      // the box frames under the scout's base_link (name-collides with the
      // arm planning frame), but the scout never rotates in this task
      // (parked at its spawn pose), so this yaw IS the box's world heading.
      double roll = 0.0, pitch = 0.0;
      quaternionToRPY(
        Quaternion{t.transform.rotation.x, t.transform.rotation.y,
          t.transform.rotation.z, t.transform.rotation.w},
        roll, pitch, object_yaw);
      // Only trust the heading while the box lies flat: for a rolled or
      // tumbling box the ZYX yaw is not the footprint heading, and the
      // axis-aligned snap fallback is the safer guess.
      object_yaw_ok = std::abs(roll) < 0.35 && std::abs(pitch) < 0.35;
      // Scout frame -> arm frame: x/y share the origin ONLY while the arm is
      // mounted at scout x=0 (true for the pick-and-delivery stage, false
      // since the 2026-10-13 platform layout moved the wall-stage arm
      // forward -- scout x=+0.11 pre-correction, +0.06 after the 2026-10-14
      // orientation fix -- see Params::arm_mount_x/y); z differs by the arm
      // mount height (see Params::arm_mount_height -- the TF name collision
      // makes raw lookups come back in the scout frame).
      const Point3 actual{
        t.transform.translation.x - params_.arm_mount_x,
        t.transform.translation.y - params_.arm_mount_y,
        t.transform.translation.z - params_.arm_mount_height};
      const double shift = std::sqrt(
        std::pow(actual.x - object_arm.x, 2) + std::pow(actual.y - object_arm.y, 2));
      // Sanity window: only follow a displacement the arm can actually
      // grasp. A kick-rejected box sometimes falls OFF the riser onto the
      // chassis (measured 2026-09-20: retry target z=-0.43 arm frame,
      // unplannable, and the weird approach state then made the FOLLOWING
      // preplace fail 4x with status=6 -- e2e10_final_v2 runs 2/4/5/8/10).
      // Beyond ~0.15 m lateral or outside the arm's workspace z band the
      // box is ungraspable anyway: keep the authored corner and let the
      // contact check report the miss.
      const bool sane =
        shift<0.15 && actual.z>-0.05 && actual.z < 0.45;
      if (sane) {
        if (shift > 0.005) {
          RCLCPP_INFO(
            get_logger(),
            "grasp target adjusted to %s current position (%.3f,%.3f,%.3f), "
            "%.3f m off the authored corner",
            goal->object_frame.c_str(), actual.x, actual.y, actual.z, shift);
        }
        object_arm = actual;
      } else {
        RCLCPP_WARN(
          get_logger(),
          "grasp target: %s reports (%.3f,%.3f,%.3f) -- outside the sane "
          "grasp window (lateral %.3f m, z band [-0.05,0.45]); keeping the "
          "authored corner (box likely fell off the riser)",
          goal->object_frame.c_str(), actual.x, actual.y, actual.z, shift);
        // Position fell back to the authored corner -- the far-away box's
        // heading must not steer the jaws either.
        object_yaw_ok = false;
      }
    } catch (const tf2::TransformException &) {
      RCLCPP_WARN(
        get_logger(),
        "grasp target: TF for %s unavailable, using the authored corner",
        goal->object_frame.c_str());
    }
  }
  double approach_yaw_local = std::atan2(object_arm.y, object_arm.x);
  if (params_.grasp_align_object_yaw && object_yaw_ok) {
    // Task 2c: close the jaws parallel to the box's ACTUAL edges, not to
    // the authored axis. A kick-rejected re-grasp lands on a rotated box;
    // the axis-aligned snap then pinches diagonally across a corner and
    // re-kicks it (run7-style chains, e2e10_holddown_rubber run 7). The
    // branch nearest the radial default is chosen so the arm keeps a
    // natural configuration; place_reorient's fixed TCP frame is
    // unaffected (see Params::grasp_align_object_yaw).
    const double aligned = computeBoxAlignedApproachYaw(object_yaw, approach_yaw_local);
    RCLCPP_INFO(
      get_logger(),
      "grasp approach yaw aligned to %s actual yaw %.3f rad: %.3f (radial "
      "default %.3f, axis snap suppressed)",
      goal->object_frame.c_str(), object_yaw, aligned, approach_yaw_local);
    approach_yaw_local = aligned;
  } else if (params_.grasp_yaw_snap_step > 0.0) {
    // Anti-V-grip snap (see Params::grasp_yaw_snap_step): round the
    // approach yaw to a multiple of the step so the jaws close parallel to
    // the object's edges instead of diagonally across a corner. The result
    // is clamped to +-step as a sanity bound only. wall_mount.yaml uses
    // step=pi: candidates are {0, +-180 deg} -- approach along +-X, jaw
    // opening along Y -- which straddles this box's 3.5cm Y width (its only
    // dimension under the gripper's 4cm max opening). Do NOT use step=pi/2
    // here: +-90deg points the opening along X, and straddling the box's
    // 8cm X edge is geometrically impossible for this gripper.
    approach_yaw_local =
      std::round(approach_yaw_local / params_.grasp_yaw_snap_step) * params_.grasp_yaw_snap_step;
    approach_yaw_local =
      std::clamp(approach_yaw_local, -params_.grasp_yaw_snap_step, params_.grasp_yaw_snap_step);
  }
  // 2026-10-13 real-robot platform layout: never reach across the arm column
  // (arm-frame x=0 plane). Written when the near riser pair still sat BEHIND
  // the column (x=-0.026, pre-correction orientation) and the snap mapped
  // its 103.5 deg radial to pi -- putting the wrist (TCP) on the opposite
  // side of the column from the box. The 2026-10-14 orientation correction
  // moved the near pair IN FRONT of the column (x=+0.074), where the snap's
  // yaw=0 keeps wrist and box on the same side -- but the wrist then sits
  // BETWEEN the column and the box, folding over the column (self-collision,
  // ik_probe15). The near-band block below re-flips it BEYOND the box.
  Pose3 grasp_pose = computeGraspPose(object_arm, approach_yaw_local, params_.grasp_pitch);
  if (grasp_pose.position.x * object_arm.x < -1e-9) {
    RCLCPP_INFO(
      get_logger(),
      "grasp approach yaw flipped %.3f -> %.3f to keep the wrist on the box's "
      "side of the arm column (box x=%.3f, tcp x=%.3f)",
      approach_yaw_local, approach_yaw_local + M_PI, object_arm.x, grasp_pose.position.x);
    approach_yaw_local += M_PI;
    grasp_pose = computeGraspPose(object_arm, approach_yaw_local, params_.grasp_pitch);
  }
  // Near-column band (2026-10-14 corrected layout, live probes ik_probe9-17):
  // the near pair sits 7.4cm in front of the arm column, inside a narrow
  // feasible tube. Two constraints apply ONLY here (the far pair's wrist
  // between column and box is validated-clean at the global height,
  // ik_probe17 -- do NOT generalize these):
  //   1. the wrist must sit BEYOND the box (farther from the column than the
  //      box center), i.e. yaw=pi -- the mirror of the validated
  //      pre-correction near grasp; and
  //   2. the pregrasp height must stay <=0.03: at the global 0.04 the
  //      yaw=pi pregrasp (z 0.185) has no IK; at 0.03 (z 0.175) the whole
  //      descent line is collision-free with ~1cm fingertip clearance.
  double approach_height = params_.approach_height;
  if (std::abs(object_arm.x) < params_.lift_lateral_column_band &&
    params_.grasp_approach_height_near_column > 0.0)
  {
    if (std::abs(grasp_pose.position.x) < std::abs(object_arm.x) + 1e-9) {
      RCLCPP_INFO(
        get_logger(),
        "near-column grasp yaw flipped %.3f -> %.3f to put the wrist beyond the "
        "box away from the column (box x=%.3f, tcp x=%.3f)",
        approach_yaw_local, approach_yaw_local + M_PI, object_arm.x, grasp_pose.position.x);
      approach_yaw_local += M_PI;
      grasp_pose = computeGraspPose(object_arm, approach_yaw_local, params_.grasp_pitch);
    }
    approach_height = std::min(approach_height, params_.grasp_approach_height_near_column);
  }
  const Pose3 approach_pose = computeApproachPose(
    grasp_pose, params_.approach_distance, approach_height, approach_yaw_local);
  const double lift_height =
    goal->lift_height > 0.0 ? goal->lift_height : params_.default_lift_height;
  Pose3 lift_pose = computeLiftPose(grasp_pose, lift_height);
  // Near-column band (2026-10-14 corrected layout, live-diagnosed): with
  // the wrist-beyond-box grasp the attached carried-box model collides in
  // the EXECUTED IK branch (the elbow-down solution OMPL picks for the
  // pregrasp), so the vertical lift returns 0.000 (first stop-at-contact
  // run, attempts 1-2). The FK-verified elbow-up branch is fully clear, but
  // rather than gamble on OMPL's branch choice the near band RETRACES the
  // approach channel -- the exact straight line physics just traveled DOWN
  // during MOVE_ARM_TO_GRASP -- by targeting the approach (pregrasp) pose
  // itself. The path is arm-only (attach deferred to the top; see
  // LIFT_OBJECT), so it is clean in EITHER branch, and it moves the box out
  // along the forearm direction (the lateral bias's original intent, now
  // with a verified-clean target: the approach pose IS ik_probe16-verified).
  const bool near_band_lift = std::abs(object_arm.x) < params_.lift_lateral_column_band &&
    params_.grasp_approach_height_near_column > 0.0;
  if (near_band_lift) {
    lift_pose = approach_pose;
  } else if (std::abs(object_arm.x) < params_.lift_lateral_column_band) {
    // Near-column box (real-robot platform layout): the grasp wrist
    // orientation has no IK above z~0.18 near the arm column (measured,
    // see Params::lift_height_near_column_max), so the legacy 0.12m lift
    // truncates at ~30% and fails. Cap the lift just enough to clear the
    // riser top; the following MOVE_ARM_TO_PREPLACE is a free OMPL plan.
    const double capped = std::min(lift_height, params_.lift_height_near_column_max);
    if (capped < lift_height) {
      lift_pose = computeLiftPose(grasp_pose, capped);
      RCLCPP_INFO(
        get_logger(), "lift height capped %.3f -> %.3f near the arm column (box x=%.3f)",
        lift_height, capped, object_arm.x);
    }
    if (params_.lift_lateral_clearance > 0.0) {
      // Retained for the smoke3-6 diagnostic trail; measured to have no
      // effect on the IK-ceiling truncation (see the hpp comment).
      lift_pose.position.x += std::copysign(
        params_.lift_lateral_clearance, object_arm.x == 0.0 ? 1.0 : object_arm.x);
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "grasp diagnostics: object_arm=(%.4f,%.4f,%.4f) approach_yaw=%.4f "
    "grasp_pose.position=(%.4f,%.4f,%.4f) grasp_pose.orientation=(%.4f,%.4f,%.4f,%.4f)",
    object_arm.x, object_arm.y, object_arm.z, approach_yaw_local, grasp_pose.position.x,
    grasp_pose.position.y, grasp_pose.position.z, grasp_pose.orientation.x,
    grasp_pose.orientation.y, grasp_pose.orientation.z, grasp_pose.orientation.w);

  std::string error;

  publishStageFeedback(goal_handle, "MOVE_ARM_TO_PREGRASP", 0.0);
  if (!moveArmToPose(toMsg(approach_pose), error)) {
    RCLCPP_ERROR(get_logger(), "MOVE_ARM_TO_PREGRASP failed: %s", error.c_str());
    retreatToSafe();
    result->success = false;
    result->message = "MOVE_ARM_TO_PREGRASP failed: " + error;
    goal_handle->abort(result);
    return;
  }
  // Near-column band: open WIDER than the regular gripper_open before the
  // close (2026-10-13, smoke14/15 telemetry). The regular 0.04 rad open
  // leaves only ~1.4mm per side of clearance to the 35mm box, and the
  // timed close then kicks the fingers wide open past the box (measured
  // 0.037 -> 0.049/0.059 excursions) and ejects it. The extra clearance
  // lets the finger controller settle before first contact.
  const bool near_column_grasp = params_.gripper_open_near_column > 0.0 &&
    std::abs(object_arm.x) < params_.lift_lateral_column_band;
  bool gripper_opened = false;
  if (near_column_grasp) {
    bool dummy_contact = false;
    gripper_opened = moveGripperToWidth(
      params_.gripper_open_near_column, error, dummy_contact);
  } else {
    gripper_opened = moveGripperNamed("open", error);
  }
  if (!gripper_opened) {
    RCLCPP_ERROR(get_logger(), "opening gripper failed: %s", error.c_str());
    retreatToSafe();
    result->success = false;
    result->message = "failed to open gripper before grasp: " + error;
    goal_handle->abort(result);
    return;
  }
  publishStageFeedback(goal_handle, "MOVE_ARM_TO_PREGRASP", 1.0);

  publishStageFeedback(goal_handle, "MOVE_ARM_TO_GRASP", 0.0);
  if (!cartesianMoveTo(toMsg(grasp_pose), error)) {
    RCLCPP_ERROR(get_logger(), "MOVE_ARM_TO_GRASP failed: %s", error.c_str());
    retreatToSafe();
    result->success = false;
    result->message = "MOVE_ARM_TO_GRASP failed: " + error;
    goal_handle->abort(result);
    return;
  }
  publishStageFeedback(goal_handle, "MOVE_ARM_TO_GRASP", 1.0);
  {
    // Ground truth of where the arm ACTUALLY ended up, vs. the commanded
    // grasp_pose above -- getCurrentPose() is a plain state-monitor read
    // (see moveGripperToWidth()'s getCurrentState() comment), so this is
    // unaffected by the action/service dispatch bug.
    const auto actual = move_group_arm_->getCurrentPose().pose;
    RCLCPP_INFO(
      get_logger(), "grasp diagnostics: actual EE pose after MOVE_ARM_TO_GRASP=(%.4f,%.4f,%.4f)",
      actual.position.x, actual.position.y, actual.position.z);
  }

  publishStageFeedback(goal_handle, "CLOSE_GRIPPER", 0.0);
  // Near-column band (2026-10-13 real-robot platform layout): close to a
  // width that stops AT the box instead of through it. Measured on the
  // near pair (gripper telemetry, smoke14): the regular 0.018 close first
  // kicked the fingers OPEN past the box (0.037 -> 0.048 over 3s) and then
  // closed THROUGH the box's space to the target -- a rigid 35mm box cannot
  // survive a close to 18mm, so it was ejected and the task carried an
  // empty gripper until the held-box check fired at the wall. Far-pair /
  // pedestal behavior is untouched (0 = use grasp_width).
  double close_width = params_.grasp_width;
  if (params_.grasp_width_near_column > 0.0 &&
    std::abs(object_arm.x) < params_.lift_lateral_column_band)
  {
    close_width = params_.grasp_width_near_column;
    RCLCPP_INFO(
      get_logger(), "near-column grasp: closing to %.3f instead of %.3f (box x=%.3f)",
      close_width, params_.grasp_width, object_arm.x);
  }
  bool contact_detected = false;
  const bool closed =
    params_.grasp_close_duration > 0.0 ?
    moveGripperToWidthTimed(
    close_width, params_.grasp_close_duration, params_.grasp_close_steps, error,
    contact_detected) :
    moveGripperToWidth(close_width, error, contact_detected);
  if (!closed) {
    RCLCPP_ERROR(get_logger(), "CLOSE_GRIPPER failed: %s", error.c_str());
    retreatToSafe();
    result->success = false;
    result->message = "CLOSE_GRIPPER failed: " + error;
    goal_handle->abort(result);
    return;
  }
  const bool near_column_band = params_.grasp_width_near_column > 0.0 &&
    std::abs(object_arm.x) < params_.lift_lateral_column_band;
  if (!contact_detected && !(near_column_band && params_.grasp_eject_opening_max > 0.0)) {
    // Motion succeeded (the fingers reached the fully-closed commanded
    // width) but the readback in moveGripperToWidth() found nothing
    // stopped them short -- the object isn't between the fingers. This is
    // a real failure of the grasp, not a motion fault; reuse the existing
    // failure path (plan section 10 part C) rather than adding a new
    // result field, so task_coordinator's existing grasp_goal_success
    // handling -- now with a retry, see TaskFsm -- picks it up unchanged.
    RCLCPP_WARN(
      get_logger(), "CLOSE_GRIPPER: fingers reached the closed target without contact");
    retreatToSafe();
    result->success = false;
    result->message = "gripper closed without contacting the object";
    goal_handle->abort(result);
    return;
  }
  if (!contact_detected) {
    // Near-column at-box-width close (2026-10-13): the stall semantics
    // invert here -- the fingers are SUPPOSED to stall at the box width,
    // which is at/below the commanded target, so the old check's
    // "actual > target + tol" test false-negatives (smoke20: actual 0.0186
    // vs target 0.0185). The ejection guard below owns the contact
    // decision for this band (min-opening floor + settled-vs-target cap).
    RCLCPP_WARN(
      get_logger(), "CLOSE_GRIPPER: stall check false-negative at box-width close "
      "(near column) -- deferring to the ejection guard");
  }
  publishStageFeedback(goal_handle, "CLOSE_GRIPPER", 1.0);

  if (params_.post_grasp_settle_time > 0.0) {
    // See Params::post_grasp_settle_time's comment -- diagnostic dwell for
    // the wall-mount task's LIFT_OBJECT slip, testing whether the grip is
    // still physically developing when the lift starts pulling on it.
    std::this_thread::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(params_.post_grasp_settle_time)));
  }

  // Ejection guard (2026-10-13, smoke14-19 telemetry): the stall-based
  // contact check reads the fingers BEFORE the close completes. Two
  // distinct ejection mechanisms were measured since: (a) the close kicks
  // the fingers open past the box then through-closes within ~2s
  // (smoke14/15), and (b) with a close target BELOW the box width the
  // controller never stops pushing and slowly creeps through over 4-6s
  // AFTER the close action returns (smoke19: guard window saw min 0.0368,
  // then the opening crept 0.0368 -> 0.030 over the next ~4s). So this
  // guard polls for 8 s and takes the MINIMUM opening: a held 35mm box
  // keeps the opening at the box width for the whole window; any
  // through-close must pass down through the threshold on its way to the
  // target and is caught. Requires grasp_width_near_column >= box width
  // (the controller then stops pushing at first contact, so no creep).
  if (params_.grasp_eject_opening_max > 0.0) {
    double min_opening = std::numeric_limits<double>::max();
    double settled_opening = 0.0;
    for (int k = 0; k < 80; ++k) {
      const auto post_state = move_group_gripper_->getCurrentState(1.0);
      if (post_state) {
        const double * p7 = post_state->getJointPositions("joint7");
        const double * p8 = post_state->getJointPositions("joint8");
        if (p7 != nullptr && p8 != nullptr) {
          settled_opening = *p7 - *p8;
          min_opening = std::min(min_opening, settled_opening);
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    // Reached-command trip, both directions (smoke23/24 anatomy): a held
    // box stalls the fingers AWAY from the command (pad stops at the box
    // surface); if the settled opening reached the command -- from above
    // (command below box width) or below (command at/above it, smoke23's
    // zero-motion case) -- nothing stopped the fingers. |settled - cmd|
    // covers both with one test.
    const bool dipped_below = min_opening < params_.grasp_eject_opening_max;
    const bool reached_command = std::abs(settled_opening - close_width) <= 0.0012;
    if (dipped_below || reached_command) {
      RCLCPP_ERROR(
        get_logger(),
        "CLOSE_GRIPPER ejection guard: min %.4f / settled %.4f vs command %.4f "
        "-- %s, aborting grasp for retry",
        min_opening, settled_opening, close_width,
        dipped_below ? "through-close dip (box ejected)" : "reached command (no stall)");
      std::string ignored;
      moveGripperNamed("open", ignored);  // release any partially-held/kicked box (2026-10-14)
      retreatToSafe();
      result->success = false;
      result->message = "box ejected during gripper close (through-close)";
      goal_handle->abort(result);
      return;
    }
    RCLCPP_INFO(
      get_logger(), "ejection guard: min %.4f, settled %.4f clearly off command %.4f (box held)",
      min_opening, settled_opening, close_width);
  }

  // Grasp-kick orientation check (2026-09-20, measured -- see
  // Params::grasp_kick_max_tilt_deg and the e2e10_task2 batches): the
  // grasp-close contact kick rotates the box in the fingers 30-50% of the
  // time on this stage (chaotic point-contact dynamics; the rate varies
  // with machine load). A kicked box is held rigidly -- every downstream
  // distance check passes -- but its magnet face points away from the wall
  // at place time and capture fails. Catching it HERE means the box is
  // still on the riser (pre-lift), so the caller can simply re-grasp.
  // A healthy grasp leaves the flat-lying box's -Z (magnet face) pointing
  // straight down.
  if (!goal->object_frame.empty()) {
    try {
      const auto t = tf_buffer_->lookupTransform(
        move_group_arm_->getPlanningFrame(), goal->object_frame, tf2::TimePointZero);
      tf2::Quaternion box_q;
      tf2::fromMsg(t.transform.rotation, box_q);
      const tf2::Vector3 box_neg_z =
        tf2::Matrix3x3(box_q) * tf2::Vector3(0.0, 0.0, -1.0);
      const double dot = std::max(
        -1.0, std::min(1.0, -box_neg_z.z()));  // vs straight down (0,0,-1)
      const double kick_deg = std::acos(dot) * 180.0 / M_PI;
      RCLCPP_INFO(
        get_logger(),
        "grasp-kick check: frame=%s magnet-face off vertical %.1f deg (limit %.1f)",
        goal->object_frame.c_str(), kick_deg, params_.grasp_kick_max_tilt_deg);
      if (kick_deg > params_.grasp_kick_max_tilt_deg) {
        std::string ignored;
        moveGripperNamed("open", ignored);  // release the rotated box back onto the riser
        retreatToSafe();
        result->success = false;
        result->message = "grasp-close kick rotated the box " +
          std::to_string(kick_deg) + " deg in the gripper (re-grasp needed)";
        goal_handle->abort(result);
        return;
      }
    } catch (const tf2::TransformException &) {
      if (!box_check_warned_) {
        RCLCPP_WARN(
          get_logger(),
          "grasp-kick check: TF for %s not available -- check stays passive",
          goal->object_frame.c_str());
        box_check_warned_ = true;
      }
    }
  }

  publishStageFeedback(goal_handle, "LIFT_OBJECT", 0.0);
  // Realism pass: the box is confirmed held and healthy -- from here until
  // OPEN_GRIPPER the planner must see it (see Params::attach_carried_box).
  // Near-column band exception (2026-10-14): the lift retraces the approach
  // channel ARM-ONLY (see the lift_pose block above) because the attached
  // model collides in the executed IK branch; the box is attached at the
  // top, right after the lift verifies the box is still held.
  if (!near_band_lift) {
    attachCarriedBox(goal->object_frame);
  }
  // Slower than the default velocity/acceleration scaling -- this cartesian
  // move carries a just-grasped, marginally-held object, and its
  // acceleration was previously unscaled entirely (see
  // computeCartesianPathRaw()'s doc comment) -- a likely real contributor
  // to the object slipping free mid-lift (section 4.19).
  if (!cartesianMoveTo(
      toMsg(lift_pose), error, params_.lift_velocity_scaling, params_.lift_acceleration_scaling,
      params_.min_lift_fraction))
  {
    RCLCPP_ERROR(get_logger(), "LIFT_OBJECT failed: %s", error.c_str());
    if (near_band_lift) {
      // Release the (possibly) held box back onto the riser before
      // retreating -- measured 2026-10-14 (first stop-at-contact run):
      // retreating with the box still pinched leaves it in the gripper, and
      // every retry then operates on a displaced/held box (the ejection
      // guard on the next attempt measured the OLD box and false-"held").
      // The kick-tilt abort path above already does this; the lift failure
      // and slip paths did not.
      std::string ignored;
      moveGripperNamed("open", ignored);
    }
    // Detach BEFORE retreating: the attached box makes the current state
    // colliding (carried_box - link3), so every plan from here -- including
    // this retreat and any retry of this grasp -- fails in
    // CheckStartStateCollision until the attachment is removed (measured:
    // platform_layout_smoke3 run 1, attempts 2/3 poisoned by attempt 1's
    // stale carried_box).
    removeCarriedBox();
    retreatToSafe();
    result->success = false;
    result->message = "LIFT_OBJECT failed: " + error;
    goal_handle->abort(result);
    return;
  }
  if (!stillHoldingObject()) {
    // The lift motion itself succeeded, but the object is no longer
    // between the fingers -- it registered real contact at CLOSE_GRIPPER
    // (this function wouldn't have reached here otherwise) and then
    // slipped free during the lift. Same failure path as a CLOSE_GRIPPER
    // miss, so task_coordinator's existing retry (TaskFsm) picks it up
    // unchanged -- see stillHoldingObject()'s doc comment.
    RCLCPP_WARN(get_logger(), "LIFT_OBJECT: object slipped out of the gripper during the lift");
    if (near_band_lift) {
      std::string ignored;
      moveGripperNamed("open", ignored);  // same release-on-failure as the lift-failure path
    }
    removeCarriedBox();  // same stale-attachment poisoning as the LIFT failure above
    retreatToSafe();
    result->success = false;
    result->message = "object slipped out of the gripper during the lift";
    goal_handle->abort(result);
    return;
  }
  if (near_band_lift) {
    // Attach at the top of the retrace (see the deferred-attach comment at
    // LIFT_OBJECT start). The approach pose is FK-clear of all links in the
    // clean branch (ik_probe16); if the executed branch still collides, the
    // place's MOVE_ARM_TO_PREPLACE fails loudly at its start-state check --
    // which is the correct, loud failure mode (no silent box drag).
    attachCarriedBox(goal->object_frame);
  }
  publishStageFeedback(goal_handle, "LIFT_OBJECT", 1.0);

  publishStageFeedback(goal_handle, "STOW_OBJECT", 0.0);
  // lift_pose alone leaves the grasped object at roughly the lidar's own
  // mount height (LIDAR_LOCAL_POS z=0.35 in import_robots.py), directly
  // in its forward scan cone -- confirmed directly with a live /scan read
  // during a real DRIVE_TO_DELIVERY: the forward cone read ~0.10-0.11m
  // (the lidar's own range_min, i.e. something touching it) the entire
  // time the arm sat in lift_pose, which is exactly why
  // applyObstacleAvoidance() (kotek_base_control) zeroed forward velocity
  // for the whole leg. 'zero' is the SAME pose retreatToSafe() already
  // uses for every other failure path in this function and puts link6
  // clear of the lidar: /piper/compute_fk at the all-zero joint
  // configuration gives link6 at z=0.494m in the scout's own base_link
  // frame (0.203m in the arm's local frame + the 0.29101m arm-mount
  // offset), comfortably above the lidar's fixed mount point at z=0.35m
  // (LIDAR_LOCAL_POS in import_robots.py) -- reusing this proven-safe
  // pose rather than inventing a new one.
  // stow_after_lift=false (wall_mount.yaml) skips the retract entirely --
  // see the Params comment: the stow swing exists for the pedestal task's
  // driving leg, and from the wall task's twisted rear-corner lift poses it
  // physically knocks the (planning-scene-invisible) held box out of the
  // gripper. PlaceObject's own MOVE_ARM_TO_PREPLACE then plans directly
  // from the lift pose.
  if (params_.stow_after_lift) {
    if (!retreatToSafe()) {
      RCLCPP_ERROR(get_logger(), "STOW_OBJECT failed: could not retract to 'zero'");
      removeCarriedBox();  // grasp failed -- do not leak the attachment into the next goal
      result->success = false;
      result->message = "STOW_OBJECT failed: could not retract to 'zero'";
      goal_handle->abort(result);
      return;
    }
    if (!stillHoldingObject()) {
      // The stow motion itself succeeded, but it's the same kind of
      // uncontrolled, non-collision-aware move retreatToSafe() always was
      // (the grasped object isn't registered as an attached collision
      // object, so MoveIt has no reason to avoid swinging it into the
      // chassis on the way to 'zero') -- confirm the object survived the
      // trip before declaring success, same reasoning as the post-lift
      // recheck above.
      RCLCPP_WARN(get_logger(), "STOW_OBJECT: object slipped out of the gripper while stowing");
      result->success = false;
      result->message = "object slipped out of the gripper while stowing";
      goal_handle->abort(result);
      return;
    }
  }
  publishStageFeedback(goal_handle, "STOW_OBJECT", 1.0);

  result->success = true;
  result->message = "grasp complete";
  goal_handle->succeed(result);
}

rclcpp_action::GoalResponse PiperManipulator::handlePlaceGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const PlaceObject::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PiperManipulator::handlePlaceCancel(
  const std::shared_ptr<PlaceGoalHandle>)
{
  // See handleCancel()'s comment above -- same limitation applies here.
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PiperManipulator::handlePlaceAccepted(const std::shared_ptr<PlaceGoalHandle> goal_handle)
{
  std::thread{std::bind(&PiperManipulator::executePlace, this, goal_handle)}.detach();
}

void PiperManipulator::publishPlaceStageFeedback(
  const std::shared_ptr<PlaceGoalHandle> & goal_handle, const std::string & stage,
  double progress)
{
  auto feedback = std::make_shared<PlaceObject::Feedback>();
  feedback->stage = stage;
  feedback->progress = progress;
  goal_handle->publish_feedback(feedback);
}

void PiperManipulator::executePlace(const std::shared_ptr<PlaceGoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<PlaceObject::Result>();

  // Same geometry as the grasp sequence's approach/grasp/lift poses --
  // "place" is just "grasp" with the roles of pre-pose and post-pose
  // swapped (approach from above before placing, retreat upward after
  // releasing instead of lifting immediately after closing).
  const Point3 place_arm{
    goal->place_pose.pose.position.x, goal->place_pose.pose.position.y,
    goal->place_pose.pose.position.z};
  const double approach_yaw_local = std::atan2(place_arm.y, place_arm.x);
  Pose3 place_pose = computeGraspPose(place_arm, approach_yaw_local, params_.place_pitch);
  if (params_.place_reorient) {
    // Wall-mount place reorientation (2026-09-13, measured): the carried
    // box must end with its magnet face (local -Z) toward the wall (+X),
    // 8cm edge vertical. The TCP target frame is a FIXED absolute frame
    // (independent of the grasp leg): opening axis along -Y, +Z (fingertip
    // axis) pointing at the wall and tilted DOWN -- see the measured tilt
    // derivation below. The relative rotation from either snapped grasp
    // orientation (yaw 0 or pi, see grasp_yaw_snap_step) to this frame is
    // approximately the box's required flat->vertical rotation: at the
    // exact box-correct tilt (90deg - grasp_pitch) it IS exact (verified
    // column-by-column for both yaw signs: cycles 0/1 compose Ry(-90) x
    // Rz(180), cycles 2/3 compose Ry(-90); both map box -Z -> +X and box
    // X -> +/-Z vertical). The downward finger tilt also keeps link6 above
    // the arm's measured lower workspace boundary (link6 z ~ -0.05 m, live
    // OMPL sweep): the upward-tilt variant (plain Ry(-90)) put link6 at
    // -0.17 m -- unplannable.
    // The downward tilt was swept empirically (2026-09-13, live one-shot IK
    // over tilt x roll x position): the exact box-correct tilt (90deg -
    // grasp_pitch = 21deg here) is UNREACHABLE at the wall standoff
    // (0/30 IK seeds), 29deg works only at the outer targets, 37deg only at
    // some, 45deg works everywhere (12/12 seeds at every target AND the
    // full production-leg chain reaches fraction 1.0 on every leg, sweep
    // ik_sweep2.py). The resulting 24deg magnet-face error is inside the
    // dipole capture cone (measured >=30deg
    // recovery, probe_magnet_tuning.py --mode misaligned) and the weld gate
    // (WELD_MAX_MISALIGN_DEG=15) simply defers welding until the alignment
    // torque settles the box below 15deg -- measured settle 30deg -> 1.9deg.
    // Capture distance, not reachability, sets the ceiling on this trade:
    // the box releases ~7cm above its patch, so MAGNET_ATTRACT_RANGE went
    // 0.08 -> 0.10 (physics_tuning.py) to keep the arrival inside the range.
    const double tilt = 1.5707963267948966 - params_.grasp_pitch + 0.415;
    const Point3 approach_dir{std::cos(tilt), 0.0, -std::sin(tilt)};
    const Point3 opening_axis{0.0, -1.0, 0.0};
    const Point3 third_axis = vecCross(approach_dir, opening_axis);
    place_pose.orientation = quaternionFromAxes(opening_axis, third_axis, approach_dir);
    // Recompute link6's origin so the FINGERTIPS (0.13503m along the new
    // local +Z) land on the commanded place point -- same offset math as
    // computeGraspPose's own backing-off.
    constexpr double kFingertipOffsetFromLink6 = 0.13503;  // meters, piper_description.urdf
    place_pose.position.x = place_arm.x - kFingertipOffsetFromLink6 * approach_dir.x;
    place_pose.position.y = place_arm.y - kFingertipOffsetFromLink6 * approach_dir.y;
    place_pose.position.z = place_arm.z - kFingertipOffsetFromLink6 * approach_dir.z;
    RCLCPP_INFO(
      get_logger(),
      "place reorient: absolute TCP target (opening -Y, fingertips tilted down), "
      "place_pose.position=(%.4f,%.4f,%.4f) fingertip_axis=(%.3f,%.3f,%.3f)",
      place_pose.position.x, place_pose.position.y, place_pose.position.z,
      approach_dir.x, approach_dir.y, approach_dir.z);
  }
  const Pose3 preplace_pose = computeApproachPose(
    place_pose, params_.place_approach_distance, params_.place_approach_height,
    approach_yaw_local);
  const double retreat_height =
    goal->retreat_height > 0.0 ? goal->retreat_height : params_.default_retreat_height;
  const Pose3 retreat_pose = computeLiftPose(place_pose, retreat_height);

  // Mirrors the grasp path's diagnostics line. Its absence here is exactly why
  // a MOVE_ARM_TO_PREPLACE failure was previously opaque: the coordinator logs
  // the place POINT, but the pose actually handed to the planner is two
  // transforms downstream of it.
  RCLCPP_INFO(
    get_logger(),
    "place diagnostics: place_arm=(%.4f,%.4f,%.4f) approach_yaw=%.4f "
    "place_pose.position=(%.4f,%.4f,%.4f) preplace_pose.position=(%.4f,%.4f,%.4f) "
    "place_radius=%.4f preplace_radius=%.4f",
    place_arm.x, place_arm.y, place_arm.z, approach_yaw_local,
    place_pose.position.x, place_pose.position.y, place_pose.position.z,
    preplace_pose.position.x, preplace_pose.position.y, preplace_pose.position.z,
    std::hypot(place_pose.position.x, place_pose.position.y),
    std::hypot(preplace_pose.position.x, preplace_pose.position.y));

  std::string error;

  // A lost box used to sail through the whole place leg silently (the arm
  // "placed" air and reported success while the box lay back on the riser
  // or the floor) -- fail loudly instead, before moving anywhere.
  if (!stillHoldingObject()) {
    RCLCPP_ERROR(get_logger(), "place aborted: no object held at place start");
    result->success = false;
    result->message = "no object held at place start (lost during carry?)";
    goal_handle->abort(result);
    return;
  }
  // Task 2b second line of defense: the joint7 width check above cannot see
  // a box knocked out of stationary fingers (fingers keep their stall
  // width -- all 32 baseline-batch slips passed it). Verify against the
  // stage-published box TF and remember which box is carried.
  carried_box_frame_.clear();
  {
    std::string why_not;
    if (!heldBoxNearTcp(goal->object_frame, true /*latch*/, why_not)) {
      RCLCPP_ERROR(get_logger(), "place aborted: %s", why_not.c_str());
      {
        // Same release-on-abort as the preplace descent path (2026-10-14):
        // the held-box failure means the box is slipping/lost mid-carry;
        // whatever is still between the fingers must not ride the retreat
        // into the retry (v8's deterministic 90deg re-kick chain).
        std::string ignored;
        moveGripperNamed("open", ignored);
      }
      retreatToSafe();
      result->success = false;
      result->message = why_not;
      goal_handle->abort(result);
      return;
    }
  }

  // Task 2a: distance-gated extra slowdown on the LONG preplace swing only
  // (see Params::swing_*). The 50-run batch's slip traces show the box being
  // worked loose over the whole carry; the stow->preplace swing is its
  // longest segment. Short carries keep carry_*_scaling untouched.
  double preplace_v = params_.carry_velocity_scaling;
  double preplace_a = params_.carry_acceleration_scaling;
  {
    const auto cur = move_group_arm_->getCurrentPose().pose;
    const double swing_dist = std::sqrt(
      std::pow(preplace_pose.position.x - cur.position.x, 2) +
      std::pow(preplace_pose.position.y - cur.position.y, 2) +
      std::pow(preplace_pose.position.z - cur.position.z, 2));
    if (swing_dist > params_.swing_distance_threshold) {
      preplace_v = params_.swing_velocity_scaling;
      preplace_a = params_.swing_acceleration_scaling;
    }
    RCLCPP_INFO(
      get_logger(), "preplace swing distance %.3f m (threshold %.3f): scaling %.2f/%.2f",
      swing_dist, params_.swing_distance_threshold, preplace_v, preplace_a);
  }

  publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PREPLACE", 0.0);
  if (params_.preplace_waypoint_height > 0.0) {
    // Waypoint carry (see Params::preplace_waypoint_height): level high
    // OMPL swing to above the preplace, then a straight cartesian descent.
    Pose3 waypoint = preplace_pose;
    waypoint.position.z += params_.preplace_waypoint_height;
    RCLCPP_INFO(
      get_logger(), "preplace waypoint carry: swing to (%.3f,%.3f,%.3f) then descend %.3f m",
      waypoint.position.x, waypoint.position.y, waypoint.position.z,
      params_.preplace_waypoint_height);
    if (!moveArmToPose(toMsg(waypoint), error, preplace_v, preplace_a)) {
      RCLCPP_ERROR(get_logger(), "MOVE_ARM_TO_PREPLACE (waypoint) failed: %s", error.c_str());
      {
        // Release-on-abort, same reasoning as the descent path below
        // (2026-10-14): a still-pinched box must not ride the retreat into
        // the retry.
        std::string ignored;
        moveGripperNamed("open", ignored);
      }
      removeCarriedBox();
      retreatToSafe();
      result->success = false;
      result->message = "MOVE_ARM_TO_PREPLACE failed: " + error;
      goal_handle->abort(result);
      return;
    }
    publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PREPLACE", 0.5);
    if (!cartesianMoveTo(
        toMsg(preplace_pose), error, params_.carry_velocity_scaling,
        params_.carry_acceleration_scaling, 0.85))
    {
      // 2026-10-14: seeded joint-goal fallback (the same trick as
      // moveArmToPose): the short near-target swing can leave the arm in an
      // elbow configuration from which the 6cm straight descent has no IK
      // continuation (measured v8: cartesian 0.000 at the +0.09 near
      // target after a short swing; the long swing to -0.19 always
      // arrives in a descent-compatible configuration). Solving IK from
      // the CURRENT state and planning in joint space reaches the same
      // pose through whatever configuration actually works.
      RCLCPP_WARN(
        get_logger(),
        "preplace descent cartesian failed (%s) -- trying seeded joint-goal fallback",
        error.c_str());
      moveit::core::RobotStatePtr seeded = move_group_arm_->getCurrentState();
      bool replanned = false;
      std::string fallback_error;
      const moveit::core::JointModelGroup * jmg =
        seeded ? seeded->getJointModelGroup(params_.arm_group) : nullptr;
      if (seeded && jmg && seeded->setFromIK(
          jmg, toMsg(preplace_pose), move_group_arm_->getEndEffectorLink(), 5.0))
      {
        move_group_arm_->setJointValueTarget(*seeded);
        move_group_arm_->setMaxVelocityScalingFactor(params_.carry_velocity_scaling);
        move_group_arm_->setMaxAccelerationScalingFactor(params_.carry_acceleration_scaling);
        moveit_msgs::msg::MotionPlanRequest joint_request;
        move_group_arm_->constructMotionPlanRequest(joint_request);
        move_group_arm_->setMaxVelocityScalingFactor(params_.velocity_scaling);
        move_group_arm_->setMaxAccelerationScalingFactor(params_.acceleration_scaling);
        replanned = sendMoveGroupRequest(joint_request, fallback_error);
      }
      if (!replanned) {
        RCLCPP_ERROR(
          get_logger(), "MOVE_ARM_TO_PREPLACE (descent) failed: %s (fallback: %s)",
          error.c_str(), fallback_error.c_str());
        {
          // Release any still-held box BEFORE retreating (2026-10-14,
          // measured v8 retry chain): retreating with the box pinched
          // leaves it in the gripper at stow, and the task's cycle retry
          // then re-grasps the already-held toppled box -- deterministic
          // 90deg re-kicks every attempt. A released box lands somewhere
          // ungraspable but the demo continues; a held one poisons every
          // retry.
          std::string ignored;
          moveGripperNamed("open", ignored);
        }
        removeCarriedBox();
        retreatToSafe();
        result->success = false;
        result->message = "MOVE_ARM_TO_PREPLACE failed: " + error;
        goal_handle->abort(result);
        return;
      }
    }
  } else if (!moveArmToPose(
      toMsg(preplace_pose), error, preplace_v, preplace_a))
  {
    RCLCPP_ERROR(get_logger(), "MOVE_ARM_TO_PREPLACE failed: %s", error.c_str());
    removeCarriedBox();
    retreatToSafe();
    result->success = false;
    result->message = "MOVE_ARM_TO_PREPLACE failed: " + error;
    goal_handle->abort(result);
    return;
  }
  publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PREPLACE", 1.0);

  publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PLACE", 0.0);
  // Contact-placement: the press target sits ~1cm "inside" the wall plane
  // (the fingertip-point fiction, see wall_mount_task.py's _WALL_X note),
  // so the cartesian solver cannot always complete the last percent of
  // the path against the attached-box/wall contact -- and does not need
  // to: the magnet closes the final millimeters once the face is pressed
  // (contact-triggered force law), and the post-release confirmation
  // guards the outcome. 0.85 floor measured in contact-place batch 4.
  // 2026-10-13 vertical-then-horizontal split (smoke17): the single
  // diagonal line (3cm toward the wall + 10cm down) dead-ended at 9% from
  // the waypoint-descended state, and the old fallback then planned a
  // FULL-SPEED OMPL move that shook the held box loose (measured: held-box
  // growth +0.35m during the fallback). Each split leg is short and
  // branch-stable: a pure vertical descent 3cm clear of the wall, then a
  // pure horizontal approach at the bottom where wall contact is brief.
  {
    Pose3 descend_pose = preplace_pose;
    descend_pose.position.z = place_pose.position.z;
    // The descent is planned in JOINT space (OMPL + seeded joint-goal
    // fallback), not cartesian: smoke17/18 measured the cartesian
    // dead-ending at 9-10% from the waypoint-descended state regardless of
    // path shape (vertical or diagonal) -- the current branch dies one step
    // below and computeCartesianPath cannot switch branches. OMPL plans
    // between the two close poses at carry scalings; the 3cm clearance to
    // the wall means no contact can occur on this leg.
    if (!moveArmToPose(
        toMsg(descend_pose), error, params_.carry_velocity_scaling,
        params_.carry_acceleration_scaling))
    {
      RCLCPP_ERROR(get_logger(), "MOVE_ARM_TO_PLACE failed: %s", error.c_str());
      {
        // Release-on-abort (2026-10-14, measured v12): without this the
        // still-pinched box rides the retreat to stow, and the task's
        // cycle retry then plans a grasp for a box held in the gripper at
        // an ungraspable spot (v12: box TF at (0.144,0.002,0.199) arm-frame
        // at the column, pregrasp OMPL failing 3/3 there).
        std::string ignored;
        moveGripperNamed("open", ignored);
      }
      removeCarriedBox();
      retreatToSafe();
      result->success = false;
      result->message = "MOVE_ARM_TO_PLACE failed: " + error;
      goal_handle->abort(result);
      return;
    }
    publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PLACE", 0.5);
    // Final approach: pure horizontal, brief wall contact. Cartesion
    // preferred for its straight-line press behavior; on a dead-end the
    // PRESS_TO_WALL stage below closes the last millimeters anyway, so a
    // failure here is a warning, not an abort.
    if (!cartesianMoveTo(
        toMsg(place_pose), error, params_.carry_velocity_scaling,
        params_.carry_acceleration_scaling, 0.85))
    {
      RCLCPP_WARN(
        get_logger(), "MOVE_ARM_TO_PLACE horizontal approach incomplete (%s) -- "
        "continuing to press (wall-side outcome is guarded downstream)", error.c_str());
    }
  }
  publishPlaceStageFeedback(goal_handle, "MOVE_ARM_TO_PLACE", 1.0);

  // Task 2b release gate: the latched carried box must still be at the TCP.
  // Catches everything the place-start check can't -- a box worked loose
  // DURING the preplace swing or the place descent (the baseline batch's
  // dominant failure: box on the floor, arm "placing air", task COMPLETE).
  // In the contact-placement flow THIS is the "position confirmed" gate:
  // the arm is at the commanded pose and the box is rigidly in hand, so
  // box-in-hand == box-at-patch.
  {
    std::string why_not;
    if (!heldBoxNearTcp("", false /*pre-release*/, why_not)) {
      RCLCPP_ERROR(get_logger(), "place aborted before release: %s", why_not.c_str());
      retreatToSafe();
      result->success = false;
      result->message = why_not;
      goal_handle->abort(result);
      return;
    }
  }

  // "Press to stick" (2026-09-23, contact-holddown era): the magnet only
  // exists once the box face touches the wall, and THIS press is the
  // engage moment -- a deliberate short push along the wall normal that
  // builds contact pressure so the contact-triggered holddown takes the
  // load. The box is at rest and position-confirmed; a failed press is
  // not fatal (the box may already be in firm contact from the place),
  // so a low fraction is accepted and we proceed to the dwell.
  if (params_.press_distance > 0.0) {
    Pose3 press_pose = place_pose;
    press_pose.position.x += params_.press_distance;
    publishPlaceStageFeedback(goal_handle, "PRESS_TO_WALL", 0.0);
    if (!cartesianMoveTo(
        toMsg(press_pose), error, params_.carry_velocity_scaling,
        params_.carry_acceleration_scaling, 0.5))
    {
      RCLCPP_WARN(
        get_logger(), "PRESS_TO_WALL incomplete (%s) -- box likely already in "
        "firm contact; proceeding", error.c_str());
    }
    publishPlaceStageFeedback(goal_handle, "PRESS_TO_WALL", 1.0);
  }

  if (params_.press_dwell_time > 0.0) {
    // See Params::press_dwell_time -- after the press, come fully to rest
    // (box + arm + magnet + wall contact) BEFORE the fingers move.
    std::this_thread::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(params_.press_dwell_time)));
  }

  publishPlaceStageFeedback(goal_handle, "OPEN_GRIPPER", 0.0);
  if (!moveGripperNamed("open", error)) {
    RCLCPP_ERROR(get_logger(), "OPEN_GRIPPER failed: %s", error.c_str());
    retreatToSafe();
    result->success = false;
    result->message = "OPEN_GRIPPER failed: " + error;
    goal_handle->abort(result);
    return;
  }
  publishPlaceStageFeedback(goal_handle, "OPEN_GRIPPER", 1.0);
  // Realism pass: fingers are open -- the box is either captured by the
  // magnet or falling; either way it is no longer carried, so drop the
  // collision object before the retreat plans its path.
  removeCarriedBox();

  if (params_.release_settle_time > 0.0) {
    // See Params::release_settle_time's comment -- the magnet begins
    // capturing the box while the fingers are still open around it; give
    // that capture a chance to finish before the retreat moves the arm
    // back up through the box's airspace.
    std::this_thread::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(params_.release_settle_time)));
  }

  // Post-release confirmation (2026-09-22, contact-placement rework):
  // with the grip-open weld gate the box should now be magnet-held or
  // welded against the wall. Verify it DIDN'T fall -- a release can pass
  // every pre-release check and still drop the box (the 2026-09-21
  // realism batch had a COMPLETE-with-0-welds run). The box's TF must sit
  // within a loose window of its patch; otherwise abort loudly instead of
  // retreating and reporting success. Skipped when no object_frame/TF
  // (legacy demos).
  if (!carried_box_frame_.empty()) {
    try {
      const auto t = tf_buffer_->lookupTransform(
        move_group_arm_->getPlanningFrame(), carried_box_frame_, tf2::TimePointZero);
      const double bx = t.transform.translation.x - params_.arm_mount_x;
      const double by = t.transform.translation.y - params_.arm_mount_y;
      const double bz = t.transform.translation.z - params_.arm_mount_height;
      const double patch_x = 0.40 - params_.arm_mount_x;  // wall face, arm frame (world 0.40)
      const double patch_y = place_arm.y;
      const double patch_z = 0.35 - 0.18 - params_.arm_mount_height;  // 0.35 world patch
      const bool held =
        std::abs(bx - patch_x) < 0.15 && std::abs(by - patch_y) < 0.10 &&
        std::abs(bz - patch_z) < 0.15;
      RCLCPP_INFO(
        get_logger(),
        "post-release check: %s at (%.3f,%.3f,%.3f) vs patch (%.3f,%.3f,%.3f) -> %s",
        carried_box_frame_.c_str(), bx, by, bz, patch_x, patch_y, patch_z,
        held ? "HELD" : "LOST");
      if (!held) {
        retreatToSafe();
        result->success = false;
        result->message = "box lost after release (not held at the wall)";
        goal_handle->abort(result);
        return;
      }
    } catch (const tf2::TransformException &) {
      RCLCPP_WARN(
        get_logger(), "post-release check: TF for %s unavailable -- skipping",
        carried_box_frame_.c_str());
    }
  }

  publishPlaceStageFeedback(goal_handle, "RETREAT_ARM", 0.0);
  // Realism pass (2026-09-21, smoke_r3-measured): with the release point
  // now ~2.5cm from the wall, the straight-up cartesian retreat line
  // collides with the wall (fraction 0.15) -- the arm is at full forward
  // extension there and its links graze the face on the way up. A
  // joint-space OMPL plan (default scalings) routes around it.
  if (!moveArmToPose(toMsg(retreat_pose), error)) {
    RCLCPP_WARN(
      get_logger(), "RETREAT_ARM OMPL plan failed (%s) -- falling back to "
      "cartesian straight-up", error.c_str());
    if (!cartesianMoveTo(toMsg(retreat_pose), error)) {
      RCLCPP_ERROR(get_logger(), "RETREAT_ARM failed: %s", error.c_str());
      retreatToSafe();
      result->success = false;
      result->message = "RETREAT_ARM failed: " + error;
      goal_handle->abort(result);
      return;
    }
  }
  publishPlaceStageFeedback(goal_handle, "RETREAT_ARM", 1.0);

  result->success = true;
  result->message = "place complete";
  goal_handle->succeed(result);
}

}  // namespace kotek_manipulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<kotek_manipulation::PiperManipulator>();
  node->init(node);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
