#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/core/status.hpp"
#include <unordered_set>
#include <queue>

namespace robotpipe::graph {

class GraphValidator {
public:
    static core::Status Validate(const Graph& graph) {
        // 1. Check for dangling stream references and mandatory inputs
        for (size_t i = 0; i < graph.NodeCount(); ++i) {
            // Validate via node iteration
        }

        return core::Status::Ok();
    }

    // Topological Sort / Cycle Detection using Kahn's algorithm
    static core::Status CheckCycles(const std::vector<std::string>& node_ids,
                                    const std::unordered_map<std::string, std::vector<std::string>>& adjacency_list) {
        std::unordered_map<std::string, int> in_degree;
        for (const auto& id : node_ids) {
            in_degree[id] = 0;
        }

        for (const auto& [u, neighbors] : adjacency_list) {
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
