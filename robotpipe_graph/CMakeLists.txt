cmake_minimum_required(VERSION 3.22)
project(robotpipe_graph LANGUAGES CXX)

find_package(yaml-cpp REQUIRED)

add_library(robotpipe_graph
    src/calculator_registry.cpp
    src/yaml_parser.cpp
    src/graph_exporter.cpp
    src/packet_codec.cpp
    src/graph_recorder.cpp
    src/subgraph_calculator.cpp
)

target_include_directories(robotpipe_graph
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(robotpipe_graph
    PUBLIC
        robotpipe_core
        yaml-cpp
)

target_compile_features(robotpipe_graph PUBLIC cxx_std_20)

install(TARGETS robotpipe_graph
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(ROBOTPIPE_BUILD_TESTS)
    add_subdirectory(tests)
endif()
