cmake_minimum_required(VERSION 3.22)
project(robotpipe_ros LANGUAGES CXX)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_get_typesupport_target(robotpipe_msgs_typesupport_target robotpipe_msgs "rosidl_typesupport_cpp")

set(robotpipe_msgs_ALL_TARGETS
    ${robotpipe_msgs_typesupport_target}
    robotpipe_msgs__rosidl_typesupport_fastrtps_cpp
    robotpipe_msgs__rosidl_typesupport_introspection_cpp
)

add_library(robotpipe_ros
    src/skill_runner_node.cpp
    src/skill_action_bridge.cpp
)

target_include_directories(robotpipe_ros
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(robotpipe_ros
    PUBLIC
        robotpipe_core
        robotpipe_graph
        rclcpp::rclcpp
        rclcpp_lifecycle::rclcpp_lifecycle
        rclcpp_action::rclcpp_action
        ${robotpipe_msgs_ALL_TARGETS}
        ${std_msgs_TARGETS}
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
)

set_target_properties(robotpipe_ros PROPERTIES
    BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_msgs"
)

target_compile_features(robotpipe_ros PUBLIC cxx_std_20)

install(TARGETS robotpipe_ros
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
