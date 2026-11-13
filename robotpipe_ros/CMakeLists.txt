cmake_minimum_required(VERSION 3.22)
project(robotpipe_ros LANGUAGES CXX)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(robotpipe_ros
    src/skill_runner_node.cpp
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
        ${std_msgs_TARGETS}
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
)

target_compile_features(robotpipe_ros PUBLIC cxx_std_20)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
