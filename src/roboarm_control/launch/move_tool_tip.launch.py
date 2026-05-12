import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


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


def generate_launch_description():
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")
    frame = LaunchConfiguration("frame")
    execute = LaunchConfiguration("execute")
    use_sim_time = LaunchConfiguration("use_sim_time")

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

    return LaunchDescription(
        [
            DeclareLaunchArgument("x", default_value="0.20"),
            DeclareLaunchArgument("y", default_value="-0.45"),
            DeclareLaunchArgument("z", default_value="1.25"),
            DeclareLaunchArgument("frame", default_value="world"),
            DeclareLaunchArgument("execute", default_value="1"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="roboarm_control",
                executable="move_tool_tip",
                arguments=[
                    "--x",
                    x,
                    "--y",
                    y,
                    "--z",
                    z,
                    "--frame",
                    frame,
                    "--execute",
                    execute,
                ],
                parameters=[
                    robot_description,
                    robot_description_semantic,
                    robot_description_kinematics,
                    joint_limits,
                    {"use_sim_time": use_sim_time},
                ],
                output="screen",
            ),
        ]
    )
