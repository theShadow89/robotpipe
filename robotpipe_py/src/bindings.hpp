#pragma once

#include <pybind11/pybind11.h>
#include "robotpipe/core/status.hpp"
#include "robotpipe/core/calculator.hpp"
#include "robotpipe/core/calculator_contract.hpp"
#include "robotpipe/core/calculator_context.hpp"
#include "robotpipe/core/input_stream_handler.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/exact_time_sync_handler.hpp"
#include "robotpipe/core/approximate_time_sync_handler.hpp"
#include "robotpipe/core/latest_only_handler.hpp"

#include <memory>
#include <string>

namespace py = pybind11;

namespace robotpipe::python {

// Abstract Handler Factory for Python bindings
class PyHandler {
public:
    virtual ~PyHandler() = default;
    [[nodiscard]] virtual std::unique_ptr<core::InputStreamHandler> CreateHandler() const = 0;
};

class PyPassThroughHandler : public PyHandler {
public:
    [[nodiscard]] std::unique_ptr<core::InputStreamHandler> CreateHandler() const override {
        return std::make_unique<core::PassThroughHandler>();
    }
};

class PyExactTimeSyncHandler : public PyHandler {
public:
    [[nodiscard]] std::unique_ptr<core::InputStreamHandler> CreateHandler() const override {
        return std::make_unique<core::ExactTimeSyncHandler>();
    }
};

class PyApproximateTimeSyncHandler : public PyHandler {
public:
    explicit PyApproximateTimeSyncHandler(int64_t slop_ns) : slop_ns_(slop_ns) {}
    [[nodiscard]] int64_t GetSlopNs() const noexcept { return slop_ns_; }
    [[nodiscard]] std::unique_ptr<core::InputStreamHandler> CreateHandler() const override {
        return std::make_unique<core::ApproximateTimeSyncHandler>(slop_ns_);
    }
private:
    int64_t slop_ns_;
};

class PyLatestOnlyHandler : public PyHandler {
public:
    explicit PyLatestOnlyHandler(std::string trigger_tag, bool require_all = false)
        : trigger_tag_(std::move(trigger_tag)), require_all_(require_all) {}
    [[nodiscard]] const std::string& GetTriggerTag() const noexcept { return trigger_tag_; }
    [[nodiscard]] std::unique_ptr<core::InputStreamHandler> CreateHandler() const override {
        return std::make_unique<core::LatestOnlyHandler>(trigger_tag_, require_all_);
    }
private:
    std::string trigger_tag_;
    bool require_all_;
};

// Adapter that allows any Python Calculator class to execute inside C++ GraphNode
class PyCalculatorAdapter : public core::Calculator {
public:
    explicit PyCalculatorAdapter(py::object py_calc) : py_calc_(std::move(py_calc)) {}
    ~PyCalculatorAdapter() override {
        py::gil_scoped_acquire acquire;
        py_calc_ = py::object();
    }

    core::Status InitContract(core::CalculatorContract* contract) override {
        py::gil_scoped_acquire acquire;
        if (py::hasattr(py_calc_, "InitContract")) {
            return py_calc_.attr("InitContract")(contract).cast<core::Status>();
        }
        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        py::gil_scoped_acquire acquire;
        if (py::hasattr(py_calc_, "Open")) {
            return py_calc_.attr("Open")(ctx).cast<core::Status>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        py::gil_scoped_acquire acquire;
        return py_calc_.attr("Process")(ctx).cast<core::Status>();
    }

    core::Status Close(core::CalculatorContext* ctx) override {
        py::gil_scoped_acquire acquire;
        if (py::hasattr(py_calc_, "Close")) {
            return py_calc_.attr("Close")(ctx).cast<core::Status>();
        }
        return core::Status::Ok();
    }

private:
    py::object py_calc_;
};

void BindCore(pybind11::module_& m);
void BindGraph(pybind11::module_& m);

} // namespace robotpipe::python
