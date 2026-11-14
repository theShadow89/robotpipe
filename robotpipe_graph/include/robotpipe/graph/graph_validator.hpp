#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/core/delay1_calculator.hpp"
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <string>
#include <queue>

namespace robotpipe::graph {

class GraphValidator {
public:
    /**
     * @brief Performs structural analysis and validates topological invariants on the Graph.
     * Checks for dangling stream references and detects unlawful cycles (without Z^-1 delay).
     */
    static core::Status Validate(const Graph& graph) {
        const auto& nodes = graph.GetNodes();
        if (nodes.empty()) {
            return core::Status::Ok();
        }

        std::vector<std::string> node_ids;
        node_ids.reserve(nodes.size());
        std::unordered_set<std::string> delay_node_ids;

        // Map: output_stream_name -> producer_node_id
        std::unordered_map<std::string, std::string> stream_producers;

        for (const auto& node : nodes) {
            const std::string& id = node->GetId();
            node_ids.push_back(id);

            // Detect explicit delay operators
            if (dynamic_cast<const core::Delay1Calculator*>(node->GetCalculator()) != nullptr) {
                delay_node_ids.insert(id);
            }

            for (const auto& [_, stream_name] : node->GetOutputConnections()) {
                if (!graph.GetStream(stream_name)) {
                    return core::Status::NotFound("Node '" + id + "' outputs to undeclared stream: " + stream_name);
                }
                stream_producers[stream_name] = id;
            }
        }

        // Build directed adjacency list from stream connections
        std::unordered_map<std::string, std::vector<std::string>> adjacency_list;
        for (const auto& node : nodes) {
            const std::string& consumer_id = node->GetId();
            for (const auto& [_, stream_name] : node->GetInputConnections()) {
                if (!graph.GetStream(stream_name)) {
                    return core::Status::NotFound("Node '" + consumer_id + "' expects undeclared input stream: " + stream_name);
                }
                auto it = stream_producers.find(stream_name);
                if (it != stream_producers.end()) {
                    const std::string& producer_id = it->second;
                    adjacency_list[producer_id].push_back(consumer_id);
                }
            }
        }

        // Validate topological invariants & cycles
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
            // Edges leaving a Delay1Calculator (Z^-1) belong to step k-1 and do not introduce
            // an instantaneous causality deadlock at cycle k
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

            // Skip traversing outgoing edges of delay nodes as they were not added to in_degrees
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
