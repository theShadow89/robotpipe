cmake_minimum_required(VERSION 3.22)
project(robotpipe_core LANGUAGES CXX)

add_library(robotpipe_core
    src/status.cpp
    src/timestamp.cpp
    src/packet.cpp
    src/calculator_contract.cpp
)

target_include_directories(robotpipe_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_features(robotpipe_core PUBLIC cxx_std_20)

install(TARGETS robotpipe_core
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(ROBOTPIPE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
