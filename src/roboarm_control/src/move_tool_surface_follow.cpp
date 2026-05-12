// Closed-loop tool follower for table objects.
// The code follows commanded X/Y targets in small steps, reads a Gazebo
// distance topic at each step, adjusts Z to keep constant clearance, solves
// joint positions with the tool frame vertical, and executes each small move.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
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
#include <sensor_msgs/msg/laser_scan.hpp>

namespace
{
const char * TOOL_LINK = "tool_tip";
const char * ORIENTATION_LINK = "Joint_4_Link";
const char * MOVE_GROUP_NAME = "arm";
const double POSITION_WEIGHT = 20.0;
const double VERTICAL_WEIGHT = 5.0;
const double POSITION_TOLERANCE_M = 0.010;
const double VERTICAL_TOLERANCE_RAD = 0.05;
const int REFINE_ITERATIONS = 120;
const int RANDOM_SEED_COUNT = 32;
const int RANGE_WAIT_MS = 5000;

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
  Eigen::Vector3d tool_position;
  double position_error;
  double vertical_error;
};

class DistanceReader
{
public:
  DistanceReader(const rclcpp::Node::SharedPtr & node, const std::string & topic)
  {
    subscription_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        double best_range = std::numeric_limits<double>::infinity();
        for (const float range : msg->ranges) {
          if (std::isfinite(range) && range >= msg->range_min && range <= msg->range_max) {
            best_range = std::min(best_range, static_cast<double>(range));
          }
        }

        std::lock_guard<std::mutex> lock(mutex_);
        latest_range_m_ = best_range;
        has_finite_range_ = std::isfinite(best_range);
        has_message_ = true;
      });
  }

  bool wait_for_message() const
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(RANGE_WAIT_MS);
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_message_) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  bool get_latest_range(double & range_m) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_finite_range_) {
      range_m = latest_range_m_;
      return true;
    }
    return false;
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  mutable std::mutex mutex_;
  double latest_range_m_ = std::numeric_limits<double>::infinity();
  bool has_message_ = false;
  bool has_finite_range_ = false;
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

  const auto & tool_transform = state.getGlobalLinkTransform(TOOL_LINK);
  const auto & orientation_transform = state.getGlobalLinkTransform(ORIENTATION_LINK);
  const Eigen::Vector3d position_error = tool_transform.translation() - target;
  const Eigen::Vector3d vertical_error =
    orientation_transform.linear().col(0).cross(Eigen::Vector3d::UnitZ());

  Eigen::Matrix<double, 6, 1> residual;
  residual.head<3>() = POSITION_WEIGHT * position_error;
  residual.tail<3>() = VERTICAL_WEIGHT * vertical_error;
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

  for (int iter = 0; iter < REFINE_ITERATIONS; ++iter) {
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

SolverResult solve_tool_target(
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
  for (int i = 0; i < RANDOM_SEED_COUNT; ++i) {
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
    const auto & tool_transform = state.getGlobalLinkTransform(TOOL_LINK);
    const auto & orientation_transform = state.getGlobalLinkTransform(ORIENTATION_LINK);
    const double position_error = (tool_transform.translation() - target).norm();
    const double vertical_error =
      orientation_transform.linear().col(0).cross(Eigen::Vector3d::UnitZ()).norm();
    const double score = POSITION_WEIGHT * position_error + VERTICAL_WEIGHT * vertical_error;
    const double best_score =
      POSITION_WEIGHT * best.position_error + VERTICAL_WEIGHT * best.vertical_error;

    if (score < best_score) {
      best.joints = seed;
      best.tool_position = tool_transform.translation();
      best.position_error = position_error;
      best.vertical_error = vertical_error;
    }
  }

  return best;
}

bool execute_step(
  moveit::planning_interface::MoveGroupInterface & move_group,
  const moveit::core::RobotState & start_state,
  const moveit::core::RobotState & target_state,
  double velocity_scale,
  double acceleration_scale)
{
  robot_trajectory::RobotTrajectory trajectory(move_group.getRobotModel(), MOVE_GROUP_NAME);
  trajectory.addSuffixWayPoint(start_state, 0.0);
  trajectory.addSuffixWayPoint(target_state, 0.0);

  trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
  if (!time_parameterization.computeTimeStamps(trajectory, velocity_scale, acceleration_scale)) {
    return false;
  }

  moveit_msgs::msg::RobotTrajectory trajectory_msg;
  trajectory.getRobotTrajectoryMsg(trajectory_msg);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory = trajectory_msg;
  return move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const double target_x = read_arg(argc, argv, "x", 0.0);
  const double target_y = read_arg(argc, argv, "y", 0.0);
  const std::string frame = read_arg(argc, argv, "frame", "world");
  const std::string distance_topic = read_arg(argc, argv, "distance_topic", "/surface_distance");
  const bool execute = read_arg(argc, argv, "execute", 1.0) > 0.5;
  const double xy_step = read_arg(argc, argv, "xy_step", 0.01);
  const double clearance = read_arg(argc, argv, "clearance", 0.10);
  const double z_gain = read_arg(argc, argv, "z_gain", 1.0);
  const double max_z_step = read_arg(argc, argv, "max_z_step", 0.02);
  const double velocity_scale = read_arg(argc, argv, "velocity_scale", 0.12);
  const double acceleration_scale = read_arg(argc, argv, "acceleration_scale", 0.12);

  auto node = std::make_shared<rclcpp::Node>(
    "move_tool_surface_follow",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  DistanceReader distance_reader(node, distance_topic);
  moveit::planning_interface::MoveGroupInterface move_group(node, MOVE_GROUP_NAME);
  move_group.setPoseReferenceFrame(frame);
  move_group.setEndEffectorLink(TOOL_LINK);
  move_group.setMaxVelocityScalingFactor(velocity_scale);
  move_group.setMaxAccelerationScalingFactor(acceleration_scale);
  move_group.startStateMonitor();

  if (frame != "world") {
    RCLCPP_ERROR(node->get_logger(), "Surface follow mode expects frame 'world'.");
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  if (!distance_reader.wait_for_message()) {
    RCLCPP_ERROR(node->get_logger(), "Timed out waiting for distance topic '%s'.", distance_topic.c_str());
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  auto current_state = move_group.getCurrentState(5.0);
  if (!current_state) {
    RCLCPP_ERROR(node->get_logger(), "Timed out waiting for the current robot joint state.");
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  const auto * joint_group = current_state->getJointModelGroup(MOVE_GROUP_NAME);
  std::vector<double> previous_joints;
  current_state->copyJointGroupPositions(joint_group, previous_joints);

  const Eigen::Vector3d start = current_state->getGlobalLinkTransform(TOOL_LINK).translation();
  const Eigen::Vector2d start_xy(start.x(), start.y());
  const Eigen::Vector2d target_xy(target_x, target_y);
  const double xy_distance = (target_xy - start_xy).norm();
  const int step_count = std::max(1, static_cast<int>(std::ceil(xy_distance / xy_step)));
  moveit::core::RobotState dry_run_state(*current_state);

  RCLCPP_INFO(
    node->get_logger(),
    "Following surface to X/Y target (%.3f, %.3f) in %d steps using '%s'.",
    target_x, target_y, step_count, distance_topic.c_str());

  for (int step = 1; step <= step_count; ++step) {
    if (!distance_reader.wait_for_message()) {
      RCLCPP_ERROR(node->get_logger(), "Lost distance messages on topic '%s'.", distance_topic.c_str());
      executor.cancel();
      spinner.join();
      rclcpp::shutdown();
      return EXIT_FAILURE;
    }

    if (execute) {
      current_state = move_group.getCurrentState(2.0);
      if (!current_state) {
        RCLCPP_ERROR(node->get_logger(), "Timed out waiting for current state during surface follow.");
        executor.cancel();
        spinner.join();
        rclcpp::shutdown();
        return EXIT_FAILURE;
      }
    } else {
      current_state = std::make_shared<moveit::core::RobotState>(dry_run_state);
    }

    const Eigen::Vector3d current_tool =
      current_state->getGlobalLinkTransform(TOOL_LINK).translation();
    const double t = static_cast<double>(step) / static_cast<double>(step_count);
    const Eigen::Vector2d xy = start_xy + t * (target_xy - start_xy);
    double range = 0.0;
    double z_error = -max_z_step;
    if (distance_reader.get_latest_range(range)) {
      z_error = std::clamp((range - clearance) * z_gain, -max_z_step, max_z_step);
    }
    const Eigen::Vector3d target(xy.x(), xy.y(), current_tool.z() + z_error);

    const auto solution = solve_tool_target(*current_state, joint_group, target, previous_joints);
    if (solution.position_error > POSITION_TOLERANCE_M || solution.vertical_error > VERTICAL_TOLERANCE_RAD) {
      RCLCPP_ERROR(
        node->get_logger(),
        "Step %d/%d failed near (%.3f, %.3f, %.3f). Best errors: position %.4f m, vertical %.4f rad.",
        step, step_count, target.x(), target.y(), target.z(),
        solution.position_error, solution.vertical_error);
      executor.cancel();
      spinner.join();
      rclcpp::shutdown();
      return EXIT_FAILURE;
    }

    moveit::core::RobotState target_state(*current_state);
    target_state.setJointGroupPositions(joint_group, solution.joints);
    target_state.updateLinkTransforms();
    previous_joints = solution.joints;

    if (execute && !execute_step(move_group, *current_state, target_state, velocity_scale, acceleration_scale)) {
      RCLCPP_ERROR(node->get_logger(), "Surface follow step execution failed.");
      executor.cancel();
      spinner.join();
      rclcpp::shutdown();
      return EXIT_FAILURE;
    }
    if (!execute) {
      dry_run_state = target_state;
    }
  }

  RCLCPP_INFO(node->get_logger(), "Surface follow segment complete.");
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
