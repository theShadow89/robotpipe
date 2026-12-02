find_package(pybind11 REQUIRED)

# Build the C++ extension module
pybind11_add_module(_robotpipe
    src/bindings.cpp
    src/bind_core.cpp
    src/bind_graph.cpp
)

target_link_libraries(_robotpipe
    PRIVATE
        robotpipe_core
        robotpipe_graph
)

set_target_properties(_robotpipe PROPERTIES
    OUTPUT_NAME "_robotpipe"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/robotpipe"
    BUILD_RPATH "${CMAKE_BINARY_DIR}/robotpipe_core;${CMAKE_BINARY_DIR}/robotpipe_graph"
    INSTALL_RPATH "$ORIGIN/../../..;$ORIGIN"
)

install(TARGETS _robotpipe
    LIBRARY DESTINATION lib/python3/dist-packages/robotpipe
)
install(DIRECTORY python/robotpipe/
    DESTINATION lib/python3/dist-packages/robotpipe
)

# Copy python package files to build directory so import robotpipe works directly from build dir
add_custom_target(copy_robotpipe_py ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/python/robotpipe"
        "${CMAKE_CURRENT_BINARY_DIR}/robotpipe"
    DEPENDS _robotpipe
)

if(ROBOTPIPE_BUILD_TESTS)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(
            NAME python_tests
            COMMAND ${Python3_EXECUTABLE} -m pytest "${CMAKE_CURRENT_SOURCE_DIR}/tests" -v
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        )
        set_tests_properties(python_tests PROPERTIES
            ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH};LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}/robotpipe_core:${CMAKE_BINARY_DIR}/robotpipe_graph:$ENV{LD_LIBRARY_PATH}"
        )
    endif()
endif()
