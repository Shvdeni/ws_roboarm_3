cmake_minimum_required(VERSION 3.8)
project(roboarm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/supervised_move_group.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
