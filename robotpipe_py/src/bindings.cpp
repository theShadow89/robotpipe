#include "bindings.hpp"

namespace py = pybind11;

namespace robotpipe::graph {
void RegisterCoreCalculators();
}

PYBIND11_MODULE(_robotpipe, m) {
    m.doc() = "RobotPipe: MediaPipe-inspired C++20 dataflow framework for ROS 2 robot skills";

    robotpipe::graph::RegisterCoreCalculators();
    robotpipe::python::BindCore(m);
    robotpipe::python::BindGraph(m);
}
