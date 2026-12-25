#pragma once

#include "robotpipe/core/calculator_contract.hpp"
#include "robotpipe/core/calculator_context.hpp"
#include "robotpipe/core/status.hpp"

namespace robotpipe::core {

class Calculator {
public:
    virtual ~Calculator() = default;

    // Phase 1: Contract declaration (static stream & side packet verification)
    virtual Status InitContract(CalculatorContract* contract) = 0;

    // Phase 2: Resource allocation, model loading, memory pre-allocation.
    // Called again on the same instance when a graph is restarted: reset any state and
    // fall back to defaults for side packets that are absent.
    virtual Status Open(CalculatorContext* /*ctx*/) {
        return Status::Ok();
    }

    // Phase 3: Cyclic processing at timestamp t
    virtual Status Process(CalculatorContext* ctx) = 0;

    // Phase 4: Teardown, hardware disconnection, resource release
    virtual Status Close(CalculatorContext* /*ctx*/) {
        return Status::Ok();
    }
};

} // namespace robotpipe::core
