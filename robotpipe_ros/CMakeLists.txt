cmake_minimum_required(VERSION 3.22)
project(robotpipe_ros LANGUAGES CXX)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_get_typesupport_target(robotpipe_msgs_typesupport_target robotpipe_msgs "rosidl_typesupport_cpp")

set(robotpipe_msgs_ALL_TARGETS
    ${robotpipe_msgs_typesupport_target}
    robotpipe_msgs__rosidl_typesupport_fastrtps_cpp
    robotpipe_msgs__rosidl_typesupport_introspection_cpp
)

add_library(robotpipe_ros
    src/skill_runner_node.cpp
    src/skill_action_bridge.cpp
    src/ros_bridge_registry.cpp
    src/skill_manifest_loader.cpp
    src/safety_watchdog.cpp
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
        ${diagnostic_msgs_TARGETS}
    PRIVATE
        ament_index_cpp::ament_index_cpp
        tf2_ros::tf2_ros
        ${CMAKE_DL_LIBS}
)

set_target_properties(robotpipe_ros PROPERTIES
    BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_msgs"
)

target_compile_features(robotpipe_ros PUBLIC cxx_std_20)

add_executable(robotpipe_skill_runner
    src/robotpipe_skill_runner_main.cpp
)
target_link_libraries(robotpipe_skill_runner PRIVATE robotpipe_ros)
set_target_properties(robotpipe_skill_runner PROPERTIES
    BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_msgs"
)
install(TARGETS robotpipe_skill_runner
    RUNTIME DESTINATION lib/robotpipe
)

# Lets "ros2 run robotpipe <executable>" find the executables in lib/robotpipe and
# "package://robotpipe_skills/..." the files in share/robotpipe_skills
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ament_marker" "")
foreach(name robotpipe robotpipe_skills)
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/ament_marker"
        DESTINATION share/ament_index/resource_index/packages
        RENAME ${name}
    )
endforeach()

# Adds the install prefix to AMENT_PREFIX_PATH in a colcon workspace (see colcon.pkg)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ament_prefix_path.dsv"
    "prepend-non-duplicate;AMENT_PREFIX_PATH;\n")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/ament_prefix_path.sh"
    "_colcon_prepend_unique_value AMENT_PREFIX_PATH \"$COLCON_CURRENT_PREFIX\"\n")
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/ament_prefix_path.dsv"
    "${CMAKE_CURRENT_BINARY_DIR}/ament_prefix_path.sh"
    DESTINATION share/robotpipe/environment
)

install(TARGETS robotpipe_ros
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
