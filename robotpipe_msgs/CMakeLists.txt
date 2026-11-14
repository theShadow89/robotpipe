cmake_minimum_required(VERSION 3.22)
project(robotpipe_msgs LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecuteSkill.action"
  DEPENDENCIES action_msgs builtin_interfaces
)

ament_package()
