#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/ros/skill_manifest.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace robotpipe::ros {

/**
 * @brief Detects stalled inputs and synchronization nodes of a running Graph and publishes
 *        its state on /diagnostics.
 *
 * It has its own thread: a callback blocking the ROS executor must not disable it.
 * The first fault ends the monitoring until the next Start().
 */
class SafetyWatchdog {
public:
    struct Options {
        std::string skill_name;
        SafetyConfig safety;
        std::vector<std::string> required_streams; // Subject to input_timeout_ms
        std::vector<std::string> optional_streams; // Other inputs that can move the robot
        std::chrono::milliseconds check_period{50};
    };

    struct Callbacks {
        // Both run on the watchdog thread and must not call Start() or Stop()
        std::function<void(const std::string& reason)> on_fault;
        std::function<void()> on_check;
    };

    // graph must outlive the watchdog; its topology must not change while started.
    SafetyWatchdog(rclcpp_lifecycle::LifecycleNode& node, const graph::Graph& graph,
                   Options options, Callbacks callbacks);
    ~SafetyWatchdog();

    SafetyWatchdog(const SafetyWatchdog&) = delete;
    SafetyWatchdog& operator=(const SafetyWatchdog&) = delete;

    void Start(const std::string& execution_id);
    void Stop();

private:
    using Clock = std::chrono::steady_clock;

    struct WatchedInput {
        std::string stream;
        std::shared_ptr<core::PacketQueue> queue;
        bool required{true};
        uint64_t push_count{0};
        Clock::time_point last_push;
    };

    struct WatchedNode {
        std::string path; // "<subgraph_node>.<inner_node>" when nested
        const graph::GraphNode* node{nullptr};
        std::vector<std::shared_ptr<core::PacketQueue>> inputs;
        uint64_t executions{0};
        uint64_t arrivals{0};
        std::optional<Clock::time_point> waiting_since;
    };

    void CollectSyncNodes(const graph::Graph& graph, const std::string& prefix);
    void Run();
    std::string FindFault(Clock::time_point now); // Empty if healthy
    void PublishDiagnostics(const std::string& fault);

    rclcpp_lifecycle::LifecycleNode& node_;
    const graph::Graph& graph_;
    Options options_;
    Callbacks callbacks_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;

    std::string execution_id_;
    std::vector<WatchedInput> inputs_;
    Clock::time_point started_;
    bool input_seen_{false}; // Since Start(), on any input
    std::vector<WatchedNode> sync_nodes_;
    uint64_t reported_errors_{0};

    std::thread thread_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool stop_{false};
};

} // namespace robotpipe::ros
