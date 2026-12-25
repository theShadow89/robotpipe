add_compile_definitions(ROBOTPIPE_SKILLS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../config")

add_executable(test_visual_servoing_skill
    test_visual_servoing_skill.cpp
)

target_link_libraries(test_visual_servoing_skill
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

add_test(NAME visual_servoing_skill_test COMMAND test_visual_servoing_skill)
include(GoogleTest)
gtest_discover_tests(test_visual_servoing_skill)

add_executable(test_benchmark
    test_benchmark.cpp
)

target_link_libraries(test_benchmark
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

add_test(NAME benchmark_test COMMAND test_benchmark)
gtest_discover_tests(test_benchmark)

add_executable(test_real_sensor_integration
    test_real_sensor_integration.cpp
)

target_link_libraries(test_real_sensor_integration
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

add_test(NAME real_sensor_integration_test COMMAND test_real_sensor_integration)
gtest_discover_tests(test_real_sensor_integration)

add_executable(test_gesture_robot_control
    test_gesture_robot_control.cpp
)

target_link_libraries(test_gesture_robot_control
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

add_test(NAME gesture_robot_control_test COMMAND test_gesture_robot_control)
gtest_discover_tests(test_gesture_robot_control)

add_executable(test_visual_inertial_fusion
    test_visual_inertial_fusion.cpp
)

target_link_libraries(test_visual_inertial_fusion
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

add_test(NAME visual_inertial_fusion_test COMMAND test_visual_inertial_fusion)
gtest_discover_tests(test_visual_inertial_fusion)

add_executable(test_reference_skills
    test_reference_skills.cpp
)

target_link_libraries(test_reference_skills
    PRIVATE
        robotpipe_skills
        GTest::gtest_main
)

gtest_discover_tests(test_reference_skills)
