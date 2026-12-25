#pragma once

#include "robotpipe/core/timestamp.hpp"
#include "robotpipe/core/packet_queue.hpp"
#include <string>
#include <unordered_map>
#include <cstdint>

namespace robotpipe::graph {

struct NodeTelemetry {
    std::string node_id;
    std::string calculator_type;
    uint64_t execution_count{0};
    uint64_t total_execution_time_ns{0};
    uint64_t last_execution_time_ns{0};
    uint64_t min_execution_time_ns{0};
    uint64_t max_execution_time_ns{0};
    core::Timestamp last_input_timestamp{core::Timestamp::Unset()};
    uint64_t error_count{0};      // Process() failures, including thrown exceptions
    std::string last_error;

    [[nodiscard]] double MeanExecutionTimeUs() const noexcept {
        if (execution_count == 0) return 0.0;
        return static_cast<double>(total_execution_time_ns) / (1000.0 * static_cast<double>(execution_count));
    }

    [[nodiscard]] double LastExecutionTimeUs() const noexcept {
        return static_cast<double>(last_execution_time_ns) / 1000.0;
    }

    [[nodiscard]] double MinExecutionTimeUs() const noexcept {
        return static_cast<double>(min_execution_time_ns) / 1000.0;
    }

    [[nodiscard]] double MaxExecutionTimeUs() const noexcept {
        return static_cast<double>(max_execution_time_ns) / 1000.0;
    }
};

struct StreamTelemetry {
    std::string stream_name;
    size_t current_size{0};
    size_t max_capacity{0};
    size_t dropped_count{0};
    core::OverflowPolicy policy{core::OverflowPolicy::kDropOldest};

    [[nodiscard]] std::string PolicyString() const {
        switch (policy) {
            case core::OverflowPolicy::kDropOldest: return "DropOldest";
            case core::OverflowPolicy::kDropNewest: return "DropNewest";
            case core::OverflowPolicy::kBlock: return "Block";
        }
        return "Unknown";
    }
};

struct GraphTelemetry {
    std::unordered_map<std::string, NodeTelemetry> nodes;
    std::unordered_map<std::string, StreamTelemetry> streams;
    uint64_t total_node_executions{0};
    bool is_open{false};
    bool is_running{false};
};

} // namespace robotpipe::graph
