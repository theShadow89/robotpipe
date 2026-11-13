add_executable(test_robotpipe_ros
    test_skill_runner_node.cpp
)

target_link_libraries(test_robotpipe_ros
    PRIVATE
        robotpipe_ros
        GTest::gtest_main
)

add_test(NAME ros_tests COMMAND test_robotpipe_ros)
include(GoogleTest)
gtest_discover_tests(test_robotpipe_ros)
