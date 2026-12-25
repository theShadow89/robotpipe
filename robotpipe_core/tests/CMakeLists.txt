include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
)
# For Windows / MSVC compatibility if needed
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(test_robotpipe_core
    test_timestamp.cpp
    test_packet.cpp
    test_calculator.cpp
    test_packet_queue.cpp
    test_packet_queue_fanout.cpp
    test_sync_handlers.cpp
)

target_link_libraries(test_robotpipe_core
    PRIVATE
        robotpipe_core
        GTest::gtest_main
)

add_test(NAME core_tests COMMAND test_robotpipe_core)
include(GoogleTest)
gtest_discover_tests(test_robotpipe_core)
