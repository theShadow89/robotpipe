#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/graph/graph.hpp"
#include <memory>
#include <string>
#include <unordered_map>

namespace robotpipe::graph {

/**
 * @brief Encapsulates a complete Graph as a reusable Calculator node
 *        inside a parent Graph, enabling hierarchical composition and nesting.
 *
 * Ports on the parent node are mapped to streams inside the child Graph:
 *   - input_map:  parent_input_tag  -> child_stream_name
 *   - output_map: parent_output_tag -> child_stream_name
 */
class SubgraphCalculator : public core::Calculator {
public:
    SubgraphCalculator(std::shared_ptr<Graph> subgraph,
                       std::unordered_map<std::string, std::string> input_map,
                       std::unordered_map<std::string, std::string> output_map,
                       std::string subgraph_name = "subgraph");

    core::Status InitContract(core::CalculatorContract* contract) override;
    core::Status Open(core::CalculatorContext* ctx) override;
    core::Status Process(core::CalculatorContext* ctx) override;
    core::Status Close(core::CalculatorContext* ctx) override;

    [[nodiscard]] std::shared_ptr<Graph> GetSubgraph() const noexcept { return subgraph_; }
    [[nodiscard]] const std::string& GetSubgraphName() const noexcept { return subgraph_name_; }
    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetInputMap() const noexcept { return input_map_; }
    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetOutputMap() const noexcept { return output_map_; }

private:
    std::shared_ptr<Graph> subgraph_;
    std::unordered_map<std::string, std::string> input_map_;
    std::unordered_map<std::string, std::string> output_map_;
    std::string subgraph_name_;
    std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>> output_readers_;
};

} // namespace robotpipe::graph
