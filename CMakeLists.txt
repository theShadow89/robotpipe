cmake_minimum_required(VERSION 3.22)
project(robotpipe VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Compiler warning flags
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Wnon-virtual-dtor
    )
endif()

# Build options
# Skill packages register their Calculators by being loaded at runtime, so every library
# must share one CalculatorRegistry: this requires shared libraries.
option(BUILD_SHARED_LIBS "Build shared libraries" ON)
option(ROBOTPIPE_BUILD_TESTS "Build RobotPipe unit tests" ON)

if(ROBOTPIPE_BUILD_TESTS)
    enable_testing()
endif()

# Subdirectories
add_subdirectory(robotpipe_core)
add_subdirectory(robotpipe_graph)

find_package(pybind11 QUIET)
if(pybind11_FOUND)
    message(STATUS "pybind11 detected. Building robotpipe_py Python bindings.")
    add_subdirectory(robotpipe_py)
else()
    message(WARNING "pybind11 not found. Skipping robotpipe_py.")
endif()

find_package(Python3 COMPONENTS Interpreter QUIET)
find_package(rclcpp QUIET)
if(rclcpp_FOUND)
    message(STATUS "ROS 2 environment detected. Building robotpipe_msgs, robotpipe_ros and robotpipe_skills.")
    add_subdirectory(robotpipe_msgs)
    add_subdirectory(robotpipe_ros)
    add_subdirectory(robotpipe_skills)
else()
    message(WARNING "ROS 2 environment not detected. Skipping robotpipe_ros and robotpipe_skills.")
endif()
