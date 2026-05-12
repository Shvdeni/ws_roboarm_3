// Straight-line tool_tip mover.
// Variables are command-line arguments: x, y, z, frame, execute, eef_step,
// min_fraction, velocity_scale, acceleration_scale.
// The code samples the XYZ line, solves each sample with Joint_4_Link local X
// kept vertical, adds trajectory timing, and executes only when execute is 1.

#include <cmath>
#include <cstdlib>
#include <limits>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
double read_arg(int argc, char ** argv, const std::string & name, double default_value)
{
  const std::string prefix = "--" + name + "=";
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--" + name && i + 1 < argc) {
      return std::stod(argv[i + 1]);
    }
    if (arg.rfind(prefix, 0) == 0) {
      return std::stod(arg.substr(prefix.size()));
    }
  }
  return default_value;
}

std::string read_arg(int argc, char ** argv, const std::string & name, const std::string & default_value)
{
  const std::string prefix = "--" + name + "=";
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--" + name && i + 1 < argc) {
      return argv[i + 1];
    }
    if (arg.rfind(prefix, 0) == 0) {
      return arg.substr(prefix.size());
    }
  }
  return default_value;
}

struct SolverResult
{
  std::vector<double> joints;
  Eigen::Vector3d tip_position;
  double position_error;
  double vertical_error;
};

Eigen::Matrix<double, 6, 1> objective(
  const moveit::core::RobotState & reference_state,
  const moveit::core::JointModelGroup * joint_group,
  const std::vector<double> & q,
  const Eigen::Vector3d & target)
{
  moveit::core::RobotState state(reference_state);
  state.setJointGroupPositions(joint_group, q);
  state.updateLinkTransforms();

  const auto & tip_transform = state.getGlobalLinkTransform("tool_tip");
  const auto & joint4_transform = state.getGlobalLinkTransform("Joint_4_Link");
  const Eigen::Vector3d tip_error = tip_transform.translation() - target;
  const Eigen::Vector3d vertical_error =
    joint4_transform.linear().col(0).cross(Eigen::Vector3d::UnitZ());

  Eigen::Matrix<double, 6, 1> residual;
  residual.head<3>() = 20.0 * tip_error;
  residual.tail<3>() = 5.0 * vertical_error;
  return residual;
}

void clamp_to_bounds(
  std::vector<double> & q,
  const std::vector<double> & lower,
  const std::vector<double> & upper)
{
  for (std::size_t i = 0; i < q.size(); ++i) {
    q[i] = std::max(lower[i], std::min(upper[i], q[i]));
  }
}

void refine_seed(
  const moveit::core::RobotState & reference_state,
  const moveit::core::JointModelGroup * joint_group,
  const Eigen::Vector3d & target,
  const std::vector<double> & lower,
  const std::vector<double> & upper,
  std::vector<double> & q)
{
  clamp_to_bounds(q, lower, upper);
  double lambda = 1.0e-3;

  for (int iter = 0; iter < 120; ++iter) {
    const auto residual = objective(reference_state, joint_group, q, target);
    const double current_cost = residual.squaredNorm();

    Eigen::Matrix<double, 6, 4> jacobian;
    for (int joint = 0; joint < 4; ++joint) {
      std::vector<double> q_step = q;
      const double step = 1.0e-5;
      q_step[joint] = std::max(lower[joint], std::min(upper[joint], q_step[joint] + step));
      const auto step_residual = objective(reference_state, joint_group, q_step, target);
      jacobian.col(joint) = (step_residual - residual) / (q_step[joint] - q[joint]);
    }

    const Eigen::Matrix4d normal =
      jacobian.transpose() * jacobian + lambda * Eigen::Matrix4d::Identity();
    const Eigen::Vector4d gradient = jacobian.transpose() * residual;
    const Eigen::Vector4d delta = normal.ldlt().solve(-gradient);

    bool accepted = false;
    for (double scale = 1.0; scale >= 0.03125; scale *= 0.5) {
      std::vector<double> candidate = q;
      for (int joint = 0; joint < 4; ++joint) {
        candidate[joint] += scale * delta[joint];
      }
      clamp_to_bounds(candidate, lower, upper);
      const double candidate_cost =
        objective(reference_state, joint_group, candidate, target).squaredNorm();
      if (candidate_cost < current_cost) {
        q = candidate;
        lambda = std::max(1.0e-6, lambda * 0.5);
        accepted = true;
        break;
      }
    }

    if (!accepted) {
      lambda = std::min(1.0e3, lambda * 10.0);
    }
    if (objective(reference_state, joint_group, q, target).norm() < 0.05) {
      break;
    }
  }
}

SolverResult solve_joint4_x_vertical_target(
  const moveit::core::RobotState & reference_state,
  const moveit::core::JointModelGroup * joint_group,
  const Eigen::Vector3d & target,
  const std::vector<double> & previous_joints)
{
  std::vector<double> lower;
  std::vector<double> upper;
  const auto & names = joint_group->getVariableNames();
  for (const auto & name : names) {
    const auto & bounds = reference_state.getRobotModel()->getVariableBounds(name);
    lower.push_back(bounds.min_position_);
    upper.push_back(bounds.max_position_);
  }

  std::vector<std::vector<double>> seeds;
  seeds.push_back(previous_joints);
  seeds.push_back({0.0, 0.0, 0.0, 0.0});
  seeds.push_back({0.0, 0.0, -1.2, -1.0});

  std::mt19937 rng(7);
  for (int i = 0; i < 32; ++i) {
    std::vector<double> seed;
    for (std::size_t joint = 0; joint < lower.size(); ++joint) {
      std::uniform_real_distribution<double> dist(lower[joint], upper[joint]);
      seed.push_back(dist(rng));
    }
    seeds.push_back(seed);
  }

  SolverResult best;
  best.position_error = std::numeric_limits<double>::infinity();
  best.vertical_error = std::numeric_limits<double>::infinity();

  for (auto seed : seeds) {
    refine_seed(reference_state, joint_group, target, lower, upper, seed);

    moveit::core::RobotState state(reference_state);
    state.setJointGroupPositions(joint_group, seed);
    state.updateLinkTransforms();
    const auto & tip_transform = state.getGlobalLinkTransform("tool_tip");
    const auto & joint4_transform = state.getGlobalLinkTransform("Joint_4_Link");
    const double position_error = (tip_transform.translation() - target).norm();
    const double vertical_error =
      joint4_transform.linear().col(0).cross(Eigen::Vector3d::UnitZ()).norm();
    const double score = 20.0 * position_error + 5.0 * vertical_error;
    const double best_score = 20.0 * best.position_error + 5.0 * best.vertical_error;

    if (score < best_score) {
      best.joints = seed;
      best.tip_position = tip_transform.translation();
      best.position_error = position_error;
      best.vertical_error = vertical_error;
    }
  }

  return best;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const double x = read_arg(argc, argv, "x", 0.0);
  const double y = read_arg(argc, argv, "y", 0.0);
  const double z = read_arg(argc, argv, "z", 1.0);
  const std::string frame = read_arg(argc, argv, "frame", "world");
  const bool execute = read_arg(argc, argv, "execute", 1.0) > 0.5;
  const double eef_step = read_arg(argc, argv, "eef_step", 0.01);
  const double min_fraction = read_arg(argc, argv, "min_fraction", 0.995);
  const double velocity_scale = read_arg(argc, argv, "velocity_scale", 0.15);
  const double acceleration_scale = read_arg(argc, argv, "acceleration_scale", 0.15);

  auto node = std::make_shared<rclcpp::Node>(
    "move_tool_tip_straight",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface move_group(node, "arm");
  move_group.setPoseReferenceFrame(frame);
  move_group.setEndEffectorLink("tool_tip");
  move_group.setMaxVelocityScalingFactor(velocity_scale);
  move_group.setMaxAccelerationScalingFactor(acceleration_scale);
  move_group.startStateMonitor();

  auto current_state = move_group.getCurrentState(5.0);
  if (!current_state) {
    RCLCPP_ERROR(node->get_logger(), "Timed out waiting for the current robot joint state.");
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  if (frame != "world") {
    RCLCPP_ERROR(node->get_logger(), "Straight mode currently expects frame 'world'.");
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  const auto * joint_group = current_state->getJointModelGroup("arm");
  const Eigen::Vector3d start =
    current_state->getGlobalLinkTransform("tool_tip").translation();
  const Eigen::Vector3d target(x, y, z);
  const double distance = (target - start).norm();
  const int sample_count = std::max(1, static_cast<int>(std::ceil(distance / eef_step)));

  std::vector<double> previous_joints;
  current_state->copyJointGroupPositions(joint_group, previous_joints);

  robot_trajectory::RobotTrajectory robot_trajectory(move_group.getRobotModel(), "arm");
  robot_trajectory.addSuffixWayPoint(*current_state, 0.0);

  moveit::core::RobotState sample_state(*current_state);
  int solved_count = 0;
  for (int sample = 1; sample <= sample_count; ++sample) {
    const double t = static_cast<double>(sample) / static_cast<double>(sample_count);
    const Eigen::Vector3d point = start + t * (target - start);
    const auto solution =
      solve_joint4_x_vertical_target(sample_state, joint_group, point, previous_joints);

    if (solution.position_error > 0.006 || solution.vertical_error > 0.05) {
      RCLCPP_ERROR(
        node->get_logger(),
        "Straight sample %d/%d failed near (%.3f, %.3f, %.3f). Best errors: position %.4f m, vertical %.4f rad.",
        sample, sample_count, point.x(), point.y(), point.z(),
        solution.position_error, solution.vertical_error);
      break;
    }

    sample_state.setJointGroupPositions(joint_group, solution.joints);
    sample_state.updateLinkTransforms();
    robot_trajectory.addSuffixWayPoint(sample_state, 0.0);
    previous_joints = solution.joints;
    solved_count = sample;
  }

  const double fraction = static_cast<double>(solved_count) / static_cast<double>(sample_count);
  if (fraction < min_fraction) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Straight line to tool_tip target (%.3f, %.3f, %.3f) solved only %.1f%%. Required %.1f%%.",
      x, y, z, fraction * 100.0, min_fraction * 100.0);
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
  if (!time_parameterization.computeTimeStamps(
        robot_trajectory, velocity_scale, acceleration_scale))
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to add timing to the straight trajectory.");
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  moveit_msgs::msg::RobotTrajectory trajectory_msg;
  robot_trajectory.getRobotTrajectoryMsg(trajectory_msg);

  RCLCPP_INFO(
    node->get_logger(),
    "Planned straight sampled path to tool_tip target (%.3f, %.3f, %.3f) with %d samples.",
    x, y, z, sample_count);

  if (execute) {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory = trajectory_msg;
    const auto exec_result = move_group.execute(plan);
    if (exec_result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "Straight sampled trajectory execution failed.");
      executor.cancel();
      spinner.join();
      rclcpp::shutdown();
      return EXIT_FAILURE;
    }
    RCLCPP_INFO(node->get_logger(), "Straight sampled trajectory execution complete.");
  } else {
    RCLCPP_INFO(node->get_logger(), "Dry run complete. Re-run with --execute 1 to execute.");
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
