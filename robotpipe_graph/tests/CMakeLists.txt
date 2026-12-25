add_executable(test_robotpipe_graph
    test_graph.cpp
    test_graph_runtime.cpp
    test_yaml_parser.cpp
    test_delay1_calculator.cpp
    test_enhanced_graph_validator.cpp
    test_graph_telemetry.cpp
    test_record_replay.cpp
    test_subgraph_nesting.cpp
)

target_link_libraries(test_robotpipe_graph
    PRIVATE
        robotpipe_graph
        GTest::gtest_main
)

add_test(NAME graph_tests COMMAND test_robotpipe_graph)
include(GoogleTest)
gtest_discover_tests(test_robotpipe_graph)
