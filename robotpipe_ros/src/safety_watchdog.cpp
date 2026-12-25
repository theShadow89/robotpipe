#include "robotpipe/ros/safety_watchdog.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"

#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/create_publisher.hpp>
#include <utility>

namespace robotpipe::ros {

namespace {

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;

uint64_t Executions(const graph::GraphNode& node) {
    const auto telemetry = node.GetTelemetry();
    return telemetry.execution_count + telemetry.error_count;
}

uint64_t Arrivals(const std::vector<std::shared_ptr<core::PacketQueue>>& queues) {
    uint64_t total = 0;
    for (const auto& queue : queues) {
        total += queue->PushCount();
    }
    return total;
}

} // namespace

SafetyWatchdog::SafetyWatchdog(rclcpp_lifecycle::LifecycleNode& node, const graph::Graph& graph,
                               Options options, Callbacks callbacks)
    : node_(node), graph_(graph), options_(std::move(options)), callbacks_(std::move(callbacks)) {
    // A plain publisher: the fault must still be reported once the node is inactive
    publisher_ = rclcpp::create_publisher<DiagnosticArray>(node_, "/diagnostics", rclcpp::QoS(10));
}

SafetyWatchdog::~SafetyWatchdog() {
    Stop();
}

void SafetyWatchdog::CollectSyncNodes(const graph::Graph& graph, const std::string& prefix) {
    for (const auto& node : graph.GetNodes()) {
        const auto path = prefix + node->GetId();
        if (node->GetInputConnections().size() > 1) {
            WatchedNode watched;
            watched.path = path;
            watched.node = node.get();
            for (const auto& [_, stream] : node->GetInputConnections()) {
                if (auto queue = graph.GetStream(stream)) {
                    watched.inputs.push_back(std::move(queue));
                }
            }
            watched.executions = Executions(*node);
            watched.arrivals = Arrivals(watched.inputs);
            sync_nodes_.push_back(std::move(watched));
        }
        if (const auto* sub = dynamic_cast<const graph::SubgraphCalculator*>(node->GetCalculator());
            sub && sub->GetSubgraph()) {
            CollectSyncNodes(*sub->GetSubgraph(), path + ".");
        }
    }
}

void SafetyWatchdog::Start(const std::string& execution_id) {
    Stop();
    execution_id_ = execution_id;
    reported_errors_ = 0;
    stop_ = false;

    const auto now = Clock::now();
    inputs_.clear();
    for (const auto& stream : options_.required_streams) {
        if (auto queue = graph_.GetStream(stream)) {
            const auto count = queue->PushCount();
            inputs_.push_back({stream, std::move(queue), count, now});
        }
    }
    sync_nodes_.clear();
    CollectSyncNodes(graph_, "");

    thread_ = std::thread([this]() { Run(); });
}

void SafetyWatchdog::Stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) {
        thread_.join();
    }
}

void SafetyWatchdog::Run() {
    const double rate = options_.safety.diagnostics_rate_hz;
    auto next_diagnostics = Clock::now();

    std::unique_lock<std::mutex> lock(mutex_);
    while (!cv_.wait_for(lock, options_.check_period, [this]() { return stop_; })) {
        lock.unlock();
        const auto now = Clock::now();
        const auto fault = FindFault(now);
        if (!fault.empty()) {
            callbacks_.on_fault(fault);
            PublishDiagnostics(fault);
            return;
        }
        if (callbacks_.on_check) {
            callbacks_.on_check();
        }
        if (rate > 0.0 && now >= next_diagnostics) {
            PublishDiagnostics("");
            next_diagnostics = now + std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / rate));
        }
        lock.lock();
    }
}

std::string SafetyWatchdog::FindFault(Clock::time_point now) {
    const auto& safety = options_.safety;

    if (safety.input_timeout_ms > 0) {
        for (auto& input : inputs_) {
            const auto count = input.queue->PushCount();
            if (count != input.push_count) {
                input.push_count = count;
                input.last_push = now;
            } else if (now - input.last_push > std::chrono::milliseconds(safety.input_timeout_ms)) {
                return "input stream '" + input.stream + "' received nothing for more than " +
                       std::to_string(safety.input_timeout_ms) + " ms";
            }
        }
    }

    if (safety.sync_stall_timeout_ms > 0) {
        for (auto& watched : sync_nodes_) {
            const auto executions = Executions(*watched.node);
            const auto arrivals = Arrivals(watched.inputs);
            if (executions != watched.executions) {
                watched.executions = executions;
                watched.arrivals = arrivals;
                watched.waiting_since.reset();
            } else if (!watched.waiting_since) {
                if (arrivals != watched.arrivals) {
                    watched.waiting_since = now;
                }
            } else if (now - *watched.waiting_since > std::chrono::milliseconds(safety.sync_stall_timeout_ms)) {
                return "node '" + watched.path + "' receives packets but has not matched any for more than " +
                       std::to_string(safety.sync_stall_timeout_ms) + " ms";
            }
        }
    }
    return "";
}

void SafetyWatchdog::PublishDiagnostics(const std::string& fault) {
    const auto telemetry = graph_.GetTelemetry();

    DiagnosticStatus status;
    status.name = std::string(node_.get_name()) + ": " + options_.skill_name;
    auto add = [&status](const std::string& key, const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(std::move(kv));
    };

    add("skill_execution_id", execution_id_);
    for (const auto& [name, stream] : telemetry.streams) {
        add("stream." + name + ".queued", std::to_string(stream.current_size));
        add("stream." + name + ".dropped", std::to_string(stream.dropped_count));
    }
    uint64_t errors = 0;
    std::string last_error;
    for (const auto& [id, node] : telemetry.nodes) {
        add("node." + id + ".executions", std::to_string(node.execution_count));
        add("node." + id + ".errors", std::to_string(node.error_count));
        add("node." + id + ".mean_time_us", std::to_string(node.MeanExecutionTimeUs()));
        errors += node.error_count;
        if (node.error_count > 0) last_error = node.last_error;
    }

    if (!fault.empty()) {
        status.level = DiagnosticStatus::ERROR;
        status.message = "Safe stop: " + fault;
    } else if (errors > reported_errors_) {
        status.level = DiagnosticStatus::WARN;
        status.message = "Node failures: " + last_error;
    } else {
        status.level = DiagnosticStatus::OK;
        status.message = "Running";
    }
    reported_errors_ = errors;

    DiagnosticArray array;
    array.header.stamp = node_.now();
    array.status.push_back(std::move(status));
    publisher_->publish(array);
}

} // namespace robotpipe::ros
