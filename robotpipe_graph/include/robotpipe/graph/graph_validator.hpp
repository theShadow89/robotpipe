#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/core/delay1_calculator.hpp"
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <string>
#include <queue>
#include <typeindex>

namespace robotpipe::graph {

struct ValidationOptions {
    bool allow_multiple_producers{false};
    bool enforce_type_consistency{true};
    bool check_mandatory_side_packets{true};
    bool check_unconnected_mandatory_inputs{true};
    bool check_undeclared_ports{true};
};

class GraphValidator {
public:
    /**
     * @brief Performs structural and static type analysis on a Graph before execution.
     * Validates:
     *  1. Mandatory input port connections and contract adherence
     *  2. Undeclared port connection attempts (dangling tags)
     *  3. Mandatory side-packets declaration and presence
     *  4. Static type consistency between producing output ports and consuming input ports
     *  5. Absence of illegal causal dependency cycles (while allowing Z^-1 delay loops)
     */
    static core::Status Validate(const Graph& graph, ValidationOptions options = ValidationOptions()) {
        const auto& nodes = graph.GetNodes();
        if (nodes.empty()) {
            return core::Status::Ok();
        }

        std::vector<std::string> node_ids;
        node_ids.reserve(nodes.size());
        std::unordered_set<std::string> delay_node_ids;

        // 1. Initialize contracts on all nodes
        for (const auto& node : nodes) {
            auto s = node->InitContract();
            if (!s.ok()) {
                return core::Status::FailedPrecondition(
                    "Failed to initialize contract for node '" + node->GetId() + "': " + s.ToString());
            }
        }

        // 2. Validate Node Output Ports & Register Stream Producers
        std::unordered_map<std::string, std::pair<std::string, const std::type_info*>> stream_producer_types;
        std::unordered_map<std::string, std::vector<std::string>> stream_producers;

        for (const auto& node : nodes) {
            const std::string& id = node->GetId();
            node_ids.push_back(id);

            // Detect explicit delay operators (Z^-1)
            if (dynamic_cast<const core::Delay1Calculator*>(node->GetCalculator()) != nullptr) {
                delay_node_ids.insert(id);
            }

            const auto& contract = node->GetContract();

            // Check output connections against contract
            for (const auto& [tag, stream_name] : node->GetOutputConnections()) {
                if (options.check_undeclared_ports && !contract.HasOutput(tag)) {
                    return core::Status::InvalidArgument(
                        "Node '" + id + "' connected output tag '" + tag +
                        "' which is not declared in calculator contract.");
                }

                if (!graph.GetStream(stream_name)) {
                    return core::Status::NotFound(
                        "Node '" + id + "' outputs to undeclared stream: " + stream_name);
                }

                const auto* type_info = contract.HasOutput(tag)
                    ? contract.GetOutputs().at(tag).type_info
                    : nullptr;

                if (stream_producer_types.contains(stream_name)) {
                    if (!options.allow_multiple_producers) {
                        return core::Status::AlreadyExists(
                            "Multiple producers detected for stream '" + stream_name +
                            "': '" + stream_producer_types[stream_name].first + "' and '" + id + "'");
                    }
                    if (options.enforce_type_consistency) {
                        const auto* existing_type = stream_producer_types[stream_name].second;
                        if (existing_type && type_info && *existing_type != *type_info) {
                            return core::Status::InvalidArgument(
                                "Conflicting output types for stream '" + stream_name +
                                "': producer '" + stream_producer_types[stream_name].first + "' emits " +
                                existing_type->name() + " while '" + id + "' emits " + type_info->name());
                        }
                    }
                } else {
                    stream_producer_types[stream_name] = {id, type_info};
                }
                stream_producers[stream_name].push_back(id);
            }

            // Check mandatory side-packets
            if (options.check_mandatory_side_packets) {
                for (const auto& [tag, spec] : contract.GetSidePackets()) {
                    if (!spec.is_optional && !node->GetSidePackets().contains(tag)) {
                        return core::Status::InvalidArgument(
                            "Node '" + id + "' is missing mandatory side-packet: " + tag);
                    }
                    if (node->GetSidePackets().contains(tag) && spec.type_info != nullptr) {
                        const auto& pkt = node->GetSidePackets().at(tag);
                        if (!pkt.IsEmpty() && pkt.RawTypeInfo() != nullptr) {
                            if (*spec.type_info != *pkt.RawTypeInfo()) {
                                return core::Status::InvalidArgument(
                                    "Side-packet type mismatch on node '" + id + "' for tag '" + tag +
                                    "': expected " + spec.type_info->name() + " but got " + pkt.RawTypeInfo()->name());
                            }
                        }
                    }
                }
            }
        }

        // 3. Validate Node Input Ports & Type Consistency with Producers
        std::unordered_map<std::string, std::vector<std::string>> adjacency_list;

        for (const auto& node : nodes) {
            const std::string& consumer_id = node->GetId();
            const auto& contract = node->GetContract();

            // Check that connected inputs are declared
            for (const auto& [tag, stream_name] : node->GetInputConnections()) {
                if (options.check_undeclared_ports && !contract.HasInput(tag)) {
                    return core::Status::InvalidArgument(
                        "Node '" + consumer_id + "' connected input tag '" + tag +
                        "' which is not declared in calculator contract.");
                }

                if (!graph.GetStream(stream_name)) {
                    return core::Status::NotFound(
                        "Node '" + consumer_id + "' expects undeclared input stream: " + stream_name);
                }

                // Check type consistency with producer if known
                if (options.enforce_type_consistency && stream_producer_types.contains(stream_name)) {
                    const auto* producer_type = stream_producer_types[stream_name].second;
                    const auto* consumer_type = contract.HasInput(tag)
                        ? contract.GetInputs().at(tag).type_info
                        : nullptr;

                    if (producer_type && consumer_type && *producer_type != *consumer_type) {
                        return core::Status::InvalidArgument(
                            "Type mismatch on stream '" + stream_name + "': producer node '" +
                            stream_producer_types[stream_name].first + "' outputs " +
                            producer_type->name() + ", but consumer node '" + consumer_id +
                            "' expects " + consumer_type->name());
                    }
                }

                // Build adjacency list edges: producer -> consumer
                auto it = stream_producers.find(stream_name);
                if (it != stream_producers.end()) {
                    for (const auto& producer_id : it->second) {
                        adjacency_list[producer_id].push_back(consumer_id);
                    }
                }
            }

            // Check that all mandatory contract inputs are connected
            if (options.check_unconnected_mandatory_inputs) {
                for (const auto& [tag, spec] : contract.GetInputs()) {
                    if (!spec.is_optional && !node->GetInputConnections().contains(tag)) {
                        return core::Status::InvalidArgument(
                            "Node '" + consumer_id + "' is missing mandatory input connection for tag: " + tag);
                    }
                }
            }
        }

        // 4. Validate Topological Invariants & Cycles (with Z^-1 delay loop decoupling)
        return CheckCycles(node_ids, adjacency_list, delay_node_ids);
    }

    /**
     * @brief Topological Sort / Cycle Detection using Kahn's algorithm.
     * Edges originating from explicit delay nodes (Z^-1) are decoupled from instantaneous
     * causality, allowing closed-loop recurrence without deadlocks.
     */
    static core::Status CheckCycles(
        const std::vector<std::string>& node_ids,
        const std::unordered_map<std::string, std::vector<std::string>>& adjacency_list,
        const std::unordered_set<std::string>& delay_node_ids = {}) {

        std::unordered_map<std::string, int> in_degree;
        for (const auto& id : node_ids) {
            in_degree[id] = 0;
        }

        for (const auto& [u, neighbors] : adjacency_list) {
            if (delay_node_ids.contains(u)) {
                continue;
            }
            for (const auto& v : neighbors) {
                in_degree[v]++;
            }
        }

        std::queue<std::string> q;
        for (const auto& id : node_ids) {
            if (in_degree[id] == 0) {
                q.push(id);
            }
        }

        size_t visited_count = 0;
        while (!q.empty()) {
            std::string u = q.front();
            q.pop();
            visited_count++;

            if (delay_node_ids.contains(u)) {
                continue;
            }

            auto it = adjacency_list.find(u);
            if (it != adjacency_list.end()) {
                for (const auto& v : it->second) {
                    in_degree[v]--;
                    if (in_degree[v] == 0) {
                        q.push(v);
                    }
                }
            }
        }

        if (visited_count != node_ids.size()) {
            return core::Status::FailedPrecondition("Graph contains an invalid cycle without explicit delay.");
        }

        return core::Status::Ok();
    }
};

} // namespace robotpipe::graph
