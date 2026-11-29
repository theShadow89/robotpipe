#include "robotpipe/graph/subgraph_calculator.hpp"
#include <chrono>

namespace robotpipe::graph {

SubgraphCalculator::SubgraphCalculator(std::shared_ptr<Graph> subgraph,
                                       std::unordered_map<std::string, std::string> input_map,
                                       std::unordered_map<std::string, std::string> output_map,
                                       std::string subgraph_name)
    : subgraph_(std::move(subgraph)),
      input_map_(std::move(input_map)),
      output_map_(std::move(output_map)),
      subgraph_name_(std::move(subgraph_name)) {}

core::Status SubgraphCalculator::InitContract(core::CalculatorContract* contract) {
    if (!subgraph_) {
        return core::Status::FailedPrecondition("SubgraphCalculator '" + subgraph_name_ + "' has null Graph");
    }

    for (const auto& [port_tag, inner_stream] : input_map_) {
        if (!subgraph_->GetStream(inner_stream)) {
            return core::Status::NotFound(
                "Subgraph '" + subgraph_name_ + "' mapped input port '" + port_tag +
                "' to missing internal stream '" + inner_stream + "'");
        }
        auto s = contract->AddAnyInput(port_tag);
        if (!s.ok()) return s;
    }

    for (const auto& [port_tag, inner_stream] : output_map_) {
        if (!subgraph_->GetStream(inner_stream)) {
            return core::Status::NotFound(
                "Subgraph '" + subgraph_name_ + "' mapped output port '" + port_tag +
                "' to missing internal stream '" + inner_stream + "'");
        }
        auto s = contract->AddAnyOutput(port_tag);
        if (!s.ok()) return s;
    }

    return core::Status::Ok();
}

core::Status SubgraphCalculator::Open(core::CalculatorContext* /*ctx*/) {
    if (!subgraph_) {
        return core::Status::FailedPrecondition("SubgraphCalculator '" + subgraph_name_ + "' has null Graph");
    }
    return subgraph_->Open();
}

core::Status SubgraphCalculator::Process(core::CalculatorContext* ctx) {
    if (!subgraph_) {
        return core::Status::FailedPrecondition("SubgraphCalculator '" + subgraph_name_ + "' has null Graph");
    }

    for (const auto& [port_tag, inner_stream] : input_map_) {
        if (ctx->HasInput(port_tag)) {
            auto push_status = subgraph_->PushInput(inner_stream, ctx->Input(port_tag));
            if (!push_status.ok()) {
                return push_status;
            }
        }
    }

    // Deterministically drain all ready nodes inside the subgraph
    constexpr size_t kMaxSteps = 10000;
    size_t steps = 0;
    while (subgraph_->Step()) {
        if (++steps >= kMaxSteps) {
            return core::Status::Internal(
                "Subgraph '" + subgraph_name_ + "' exceeded max synchronous step limit");
        }
    }

    for (const auto& [port_tag, inner_stream] : output_map_) {
        core::Packet out_pkt;
        while (subgraph_->PopOutput(inner_stream, out_pkt, std::chrono::milliseconds(0))) {
            auto emit_status = ctx->Output(port_tag, std::move(out_pkt));
            if (!emit_status.ok()) {
                return emit_status;
            }
        }
    }

    return core::Status::Ok();
}

core::Status SubgraphCalculator::Close(core::CalculatorContext* /*ctx*/) {
    if (subgraph_) {
        subgraph_->Stop();
    }
    return core::Status::Ok();
}

} // namespace robotpipe::graph
