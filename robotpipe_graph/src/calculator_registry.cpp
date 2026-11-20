#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/core/delay1_calculator.hpp"

namespace robotpipe::graph {

CalculatorRegistry& CalculatorRegistry::Instance() {
    static CalculatorRegistry instance;
    return instance;
}

void RegisterCoreCalculators() {
    CalculatorRegistry::Instance().Register("Delay1Calculator", []() {
        return std::make_unique<core::Delay1Calculator>();
    });
}

namespace {
const bool _core_delay1_registered = []() {
    RegisterCoreCalculators();
    return true;
}();
} // namespace

} // namespace robotpipe::graph
