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
    // Dedicated readers, so that mapped outputs may also be consumed inside the subgraph
    output_readers_.clear();
    for (const auto& [port_tag, inner_stream] : output_map_) {
        output_readers_[port_tag] = subgraph_->GetReader(inner_stream, "subgraph_output:" + port_tag);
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
    core::Status first_error;
    core::Status step_error;
    while (subgraph_->StepWithStatus(step_error)) {
        if (first_error.ok()) first_error = step_error;
        if (++steps >= kMaxSteps) {
            return core::Status::Internal(
                "Subgraph '" + subgraph_name_ + "' exceeded max synchronous step limit");
        }
    }

    for (const auto& [port_tag, reader] : output_readers_) {
        core::Packet out_pkt;
        while (reader && reader->TryPop(out_pkt)) {
            auto emit_status = ctx->Output(port_tag, std::move(out_pkt));
            if (!emit_status.ok()) {
                return emit_status;
            }
        }
    }

    // Surface inner failures in the parent telemetry; outputs of this cycle are discarded
    return first_error;
}

core::Status SubgraphCalculator::Close(core::CalculatorContext* /*ctx*/) {
    if (subgraph_) {
        subgraph_->Stop();
    }
    return core::Status::Ok();
}

// Defined here because they descend into subgraphs, which graph.hpp cannot see.

core::Status Graph::SetSidePacketOverride(const std::string& node_id, const std::string& tag, core::Packet packet) {
    auto* node = GetNode(node_id);
    if (!node) {
        return core::Status::NotFound("Node not found: " + node_id);
    }
    if (auto* sub = dynamic_cast<SubgraphCalculator*>(node->GetCalculator()); sub && sub->GetSubgraph()) {
        if (const auto dot = tag.find('.'); dot != std::string::npos) {
            return sub->GetSubgraph()->SetSidePacketOverride(tag.substr(0, dot), tag.substr(dot + 1), std::move(packet));
        }
        sub->GetSubgraph()->SetGlobalSidePacketOverride(tag, std::move(packet));
        return core::Status::Ok();
    }
    node->SetSidePacketOverride(tag, std::move(packet));
    return core::Status::Ok();
}

void Graph::SetGlobalSidePacketOverride(const std::string& tag, core::Packet packet) {
    for (auto& node : nodes_) {
        (void)SetSidePacketOverride(node->GetId(), tag, packet);
    }
}

void Graph::ClearSidePacketOverrides() {
    for (auto& node : nodes_) {
        if (auto* sub = dynamic_cast<SubgraphCalculator*>(node->GetCalculator()); sub && sub->GetSubgraph()) {
            sub->GetSubgraph()->ClearSidePacketOverrides();
        }
        node->ClearSidePacketOverrides();
    }
}

} // namespace robotpipe::graph
