cmake_minimum_required(VERSION 3.22)
project(robotpipe_skills LANGUAGES CXX)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)

add_library(robotpipe_skills
    src/register_skills.cpp
    src/yolo_detector_calculator.cpp
    src/hand_gesture_detector_calculator.cpp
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
        cv_bridge::cv_bridge
        ${OpenCV_LIBRARIES}
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
)

target_compile_features(robotpipe_skills PUBLIC cxx_std_20)

add_executable(visual_servoing_node
    src/visual_servoing_node.cpp
)

target_link_libraries(visual_servoing_node
    PRIVATE
        robotpipe_skills
)

add_executable(gesture_control_node
    src/gesture_control_node.cpp
)

target_link_libraries(gesture_control_node
    PRIVATE
        robotpipe_skills
)

install(TARGETS robotpipe_skills
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(TARGETS visual_servoing_node gesture_control_node
    RUNTIME DESTINATION lib/robotpipe
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch worlds DESTINATION share/robotpipe_skills)

# Lets the runner find these skills as robotpipe_skills/<skill>
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/skill_index"
"visual_servoing share/robotpipe_skills/config/visual_servoing/skill.yaml
gesture_control share/robotpipe_skills/config/gesture_control/skill.yaml
")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/skill_index"
    DESTINATION share/ament_index/resource_index/robotpipe_skills
    RENAME robotpipe_skills
)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
