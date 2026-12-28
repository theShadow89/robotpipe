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

add_executable(test_skill_action_bridge
    test_skill_action_bridge.cpp
)

target_link_libraries(test_skill_action_bridge
    PRIVATE
        robotpipe_ros
        GTest::gtest_main
)

set_target_properties(test_skill_action_bridge PROPERTIES
    BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_msgs"
)

add_test(NAME action_bridge_tests COMMAND test_skill_action_bridge)
set_tests_properties(action_bridge_tests PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}/robotpipe_msgs:$ENV{LD_LIBRARY_PATH}"
)

gtest_discover_tests(test_skill_action_bridge
    PROPERTIES
        ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}/robotpipe_msgs:$ENV{LD_LIBRARY_PATH}"
)

foreach(name IN ITEMS test_skill_manifest test_safety_watchdog test_skill_preflight)
    add_executable(${name} ${name}.cpp)
    target_link_libraries(${name}
        PRIVATE
            robotpipe_ros
            GTest::gtest_main
    )
    set_target_properties(${name} PROPERTIES
        BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_msgs"
    )
    # Tests of one executable share topics: ctest must not run them in parallel
    gtest_discover_tests(${name}
        PROPERTIES
            RESOURCE_LOCK skill_test_topics
            ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}/robotpipe_msgs:$ENV{LD_LIBRARY_PATH}"
    )
endforeach()
target_link_libraries(test_skill_preflight PRIVATE tf2_ros::tf2_ros)
