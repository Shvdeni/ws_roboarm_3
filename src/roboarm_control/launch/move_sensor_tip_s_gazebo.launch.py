# Moves sensor_tip in an S path over the Gazebo world's centered ramp prism.
# Edit the top variables to set one start point, row shift, pass count,
# sensor clearance, timing, and execution settings.

# Prism settings.
PRISM_LENGTH_M = 1.00  # Prism length along world X.
PRISM_WIDTH_M = 0.50  # Prism width along world Y.
PRISM_HEIGHT_M = 0.20  # Prism high edge above the table.
PRISM_CENTER_X_M = -0.20  # Table center X.
PRISM_CENTER_Y_M = 1.00  # Table center Y.
TABLE_TOP_Z_M = 1.00  # Table top height in the world frame.
PRISM_LOW_X_M = PRISM_CENTER_X_M - PRISM_LENGTH_M / 2.0
PRISM_HIGH_X_M = PRISM_CENTER_X_M + PRISM_LENGTH_M / 2.0

# S path variables.
START_X_M = -0.25  # First pass start X coordinate.
START_Y_M = -0.25  # First pass start Y coordinate.
ROW_SHIFT_M = -0.10  # Shift 10 cm between passes along table Y.
PASS_COUNT = 2  # Number of long passes across the table.
SENSOR_CLEARANCE_M = 0.10  # Constant distance above the prism surface.
END_X_M = (2.0 * PRISM_CENTER_X_M) - START_X_M  # Symmetric X on other side.
PATH_MOVEMENT_COUNT = (PASS_COUNT * 2) - 1  # Long passes plus row shifts.
PATH_WAYPOINT_COUNT = PATH_MOVEMENT_COUNT + 1  # Number of generated targets.

# Motion settings.
FRAME = "world"  # Target frame used by move_sensor_tip_straight.
EXECUTE = "1"  # 1 executes motion, 0 only plans.
USE_SIM_TIME = "true"  # Use Gazebo simulation clock.
MOVEIT_START_DELAY = "6.0"  # Seconds to wait before the first move.
STEP_DELAY = "0.5"  # Small pause between finished moves.
EEF_STEP = "0.01"  # Cartesian interpolation step in meters.
MIN_FRACTION = "0.995"  # Required completed fraction of each straight segment.
VELOCITY_SCALE = "0.15"  # Straight-line speed scale.
ACCELERATION_SCALE = "0.15"  # Straight-line acceleration scale.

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


def prism_surface_z(x):
    ramp_fraction = (x - PRISM_LOW_X_M) / PRISM_LENGTH_M
    ramp_fraction = max(0.0, min(1.0, ramp_fraction))
    return TABLE_TOP_Z_M + ramp_fraction * PRISM_HEIGHT_M


def sensor_target_z(x):
    return prism_surface_z(x) + SENSOR_CLEARANCE_M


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
            waypoints.append((pass_points[0], y, sensor_target_z(pass_points[0])))
        else:
            previous_x = waypoints[-1][0]
            waypoints.append((previous_x, y, sensor_target_z(previous_x)))

        waypoints.append((pass_points[1], y, sensor_target_z(pass_points[1])))

    return [
        (f"s_move_{index + 1}", format_meter(x), format_meter(y), format_meter(z))
        for index, (x, y, z) in enumerate(waypoints)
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


def make_mover(_name, x, y, z, parameters):
    return Node(
        package="roboarm_control",
        executable="move_sensor_tip_straight",
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--z",
            z,
            "--frame",
            LaunchConfiguration("frame"),
            "--execute",
            LaunchConfiguration("execute"),
            "--eef_step",
            LaunchConfiguration("eef_step"),
            "--min_fraction",
            LaunchConfiguration("min_fraction"),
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
        make_mover(name, x, y, z, mover_parameters)
        for name, x, y, z in waypoints
    ]

    actions = [
        DeclareLaunchArgument("frame", default_value=FRAME),
        DeclareLaunchArgument("execute", default_value=EXECUTE),
        DeclareLaunchArgument("use_sim_time", default_value=USE_SIM_TIME),
        DeclareLaunchArgument("moveit_start_delay", default_value=MOVEIT_START_DELAY),
        DeclareLaunchArgument("step_delay", default_value=STEP_DELAY),
        DeclareLaunchArgument("eef_step", default_value=EEF_STEP),
        DeclareLaunchArgument("min_fraction", default_value=MIN_FRACTION),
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
                on_exit=[Shutdown(reason="S shape sensor_tip path finished")],
            )
        )
    )

    return LaunchDescription(actions)
