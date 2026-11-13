cmake_minimum_required(VERSION 3.22)
project(robotpipe_skills LANGUAGES CXX)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(robotpipe_skills
    src/register_skills.cpp
)

target_include_directories(robotpipe_skills
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(robotpipe_skills
    PUBLIC
        robotpipe_core
        robotpipe_graph
        robotpipe_ros
        rclcpp::rclcpp
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
)

target_compile_features(robotpipe_skills PUBLIC cxx_std_20)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
