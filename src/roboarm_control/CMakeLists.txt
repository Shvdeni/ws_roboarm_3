cmake_minimum_required(VERSION 3.8)
project(roboarm_control)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(move_tool_tip src/move_tool_tip.cpp)
ament_target_dependencies(move_tool_tip
  geometry_msgs
  moveit_ros_planning_interface
  rclcpp
)

add_executable(move_tool_tip_straight src/move_tool_tip_straight.cpp)
ament_target_dependencies(move_tool_tip_straight
  geometry_msgs
  moveit_ros_planning_interface
  rclcpp
)

add_executable(move_tool_surface_follow src/move_tool_surface_follow.cpp)
ament_target_dependencies(move_tool_surface_follow
  moveit_ros_planning_interface
  rclcpp
  sensor_msgs
)

install(TARGETS move_tool_tip move_tool_tip_straight move_tool_surface_follow
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
