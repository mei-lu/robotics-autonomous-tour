cmake_minimum_required(VERSION 3.8)
project(hw3_waypoint)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/DriveToPose.action"
  DEPENDENCIES action_msgs
)

install(PROGRAMS scripts/waypoint_server.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME waypoint_server
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
