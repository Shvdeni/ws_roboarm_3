# Moves the tool in an S-shaped X/Y path while Z follows live distance data.
# Edit the top variables to set the path, clearance, distance topic, timing,
# and execution settings.

# S path variables.
START_X_M = -0.25  # First pass start X coordinate.
START_Y_M = -0.25  # First pass start Y coordinate.
ROW_SHIFT_M = -0.10  # Shift 10 cm between passes along table Y.
PASS_COUNT = 2  # Number of long passes across the table.
END_X_M = 0.25  # Last X coordinate on each long pass.
PATH_MOVEMENT_COUNT = (PASS_COUNT * 2) - 1  # Long passes plus row shifts.
PATH_WAYPOINT_COUNT = PATH_MOVEMENT_COUNT + 1  # Number of generated targets.

# Motion settings.
FRAME = "world"  # Target frame used by move_tool_surface_follow.
EXECUTE = "1"  # 1 executes motion, 0 only plans.
USE_SIM_TIME = "true"  # Use Gazebo simulation clock.
MOVEIT_START_DELAY = "6.0"  # Seconds to wait before the first move.
STEP_DELAY = "0.5"  # Small pause between finished moves.
DISTANCE_TOPIC = "/surface_distance"  # ROS LaserScan topic from the Gazebo range sensor.
CLEARANCE = "0.10"  # Desired object clearance in meters.
XY_STEP = "0.01"  # X/Y sampling step in meters.
Z_GAIN = "1.0"  # Z correction gain from measured distance error.
MAX_Z_STEP = "0.02"  # Maximum Z correction per X/Y sample.
VELOCITY_SCALE = "0.12"  # Closed-loop step speed scale.
ACCELERATION_SCALE = "0.12"  # Closed-loop step acceleration scale.

import os
import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def format_meter(value):
    return f"{value:.3f}"


def make_waypoints():
    if PASS_COUNT < 1:
        raise ValueError("PASS_COUNT must be at least 1.")

    waypoints = []
    for pass_index in range(PASS_COUNT):
        y = START_Y_M + (pass_index * ROW_SHIFT_M)
        if pass_index % 2 == 0:
            pass_points = (START_X_M, END_X_M)
        else:
            pass_points = (END_X_M, START_X_M)

        if pass_index == 0:
            waypoints.append((pass_points[0], y))
        else:
            previous_x = waypoints[-1][0]
            waypoints.append((previous_x, y))

        waypoints.append((pass_points[1], y))

    return [
        (f"s_move_{index + 1}", format_meter(x), format_meter(y))
        for index, (x, y) in enumerate(waypoints)
    ]


def load_yaml(package_name, relative_path):
    package_path = get_package_share_directory(package_name)
    absolute_path = os.path.join(package_path, relative_path)
    with open(absolute_path, "r", encoding="utf-8") as file:
        return yaml.safe_load(file)


def load_text(package_name, relative_path):
    package_path = get_package_share_directory(package_name)
    absolute_path = os.path.join(package_path, relative_path)
    with open(absolute_path, "r", encoding="utf-8") as file:
        return file.read()


def make_mover(_name, x, y, parameters):
    return Node(
        package="roboarm_control",
        executable="move_tool_surface_follow",
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--frame",
            LaunchConfiguration("frame"),
            "--execute",
            LaunchConfiguration("execute"),
            "--distance_topic",
            LaunchConfiguration("distance_topic"),
            "--clearance",
            LaunchConfiguration("clearance"),
            "--xy_step",
            LaunchConfiguration("xy_step"),
            "--z_gain",
            LaunchConfiguration("z_gain"),
            "--max_z_step",
            LaunchConfiguration("max_z_step"),
            "--velocity_scale",
            LaunchConfiguration("velocity_scale"),
            "--acceleration_scale",
            LaunchConfiguration("acceleration_scale"),
        ],
        parameters=parameters,
        output="screen",
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    moveit_start_delay = LaunchConfiguration("moveit_start_delay")
    step_delay = LaunchConfiguration("step_delay")

    waypoints = make_waypoints()

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    PathJoinSubstitution(
                        [FindPackageShare("roboarm_description"), "urdf", "roboarm.urdf.xacro"]
                    ),
                ]
            ),
            value_type=str,
        )
    }
    robot_description_semantic = {
        "robot_description_semantic": load_text(
            "roboarm_moveit_config", "config/roboarm.srdf"
        )
    }
    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml(
            "roboarm_moveit_config", "config/kinematics.yaml"
        )
    }
    joint_limits = {
        "robot_description_planning": load_yaml(
            "roboarm_moveit_config", "config/joint_limits.yaml"
        )
    }
    mover_parameters = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        joint_limits,
        {"use_sim_time": use_sim_time},
    ]

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("roboarm_moveit_config"),
                        "launch",
                        "move_group.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments={
            "use_rviz": "false",
            "use_joint_state_publisher": "false",
            "use_sim_time": use_sim_time,
        }.items(),
    )

    movers = [
        make_mover(name, x, y, mover_parameters)
        for name, x, y in waypoints
    ]

    actions = [
        DeclareLaunchArgument("frame", default_value=FRAME),
        DeclareLaunchArgument("execute", default_value=EXECUTE),
        DeclareLaunchArgument("use_sim_time", default_value=USE_SIM_TIME),
        DeclareLaunchArgument("moveit_start_delay", default_value=MOVEIT_START_DELAY),
        DeclareLaunchArgument("step_delay", default_value=STEP_DELAY),
        DeclareLaunchArgument("distance_topic", default_value=DISTANCE_TOPIC),
        DeclareLaunchArgument("clearance", default_value=CLEARANCE),
        DeclareLaunchArgument("xy_step", default_value=XY_STEP),
        DeclareLaunchArgument("z_gain", default_value=Z_GAIN),
        DeclareLaunchArgument("max_z_step", default_value=MAX_Z_STEP),
        DeclareLaunchArgument("velocity_scale", default_value=VELOCITY_SCALE),
        DeclareLaunchArgument("acceleration_scale", default_value=ACCELERATION_SCALE),
        move_group,
        TimerAction(period=moveit_start_delay, actions=[movers[0]]),
    ]

    for current_mover, next_mover in zip(movers, movers[1:]):
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=current_mover,
                    on_exit=[TimerAction(period=step_delay, actions=[next_mover])],
                )
            )
        )

    actions.append(
        RegisterEventHandler(
                OnProcessExit(
                    target_action=movers[-1],
                    on_exit=[Shutdown(reason="S shape surface follow path finished")],
                )
        )
    )

    return LaunchDescription(actions)
