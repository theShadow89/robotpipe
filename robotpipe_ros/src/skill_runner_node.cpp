#include "robotpipe/ros/skill_runner_node.hpp"
#include <chrono>

namespace robotpipe::ros {

SkillRunnerNode::SkillRunnerNode(const std::string& node_name, const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode(node_name, options) {
    this->declare_parameter<std::string>("skill_yaml_path", "");
    this->declare_parameter<int>("num_worker_threads", 2);
    this->declare_parameter<double>("sink_spin_rate_hz", 100.0);
}

SkillRunnerNode::~SkillRunnerNode() {
    graph_.Stop();
}

CallbackReturn SkillRunnerNode::on_configure(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Configuring SkillRunnerNode...");

    std::string yaml_path = this->get_parameter("skill_yaml_path").as_string();
    num_workers_ = static_cast<int>(this->get_parameter("num_worker_threads").as_int());
    sink_rate_hz_ = this->get_parameter("sink_spin_rate_hz").as_double();

    // 1. Load and parse skill YAML if available
    core::Status status = core::Status::Ok();
    if (!inline_yaml_.empty()) {
        status = graph::YamlParser::ParseString(inline_yaml_, graph_);
    } else if (!yaml_path.empty()) {
        status = graph::YamlParser::ParseFile(yaml_path, graph_);
    }

    if (!status.ok()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse skill topology: %s", status.ToString().c_str());
        return CallbackReturn::FAILURE;
    }

    // 2. Instantiate boundary adapters
    for (const auto& creator : source_creators_) {
        creator();
    }
    for (const auto& creator : sink_creators_) {
        creator();
    }

    // 3. Open graph (wires streams and initializes calculators)
    status = graph_.Open();
    if (!status.ok()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open graph: %s", status.ToString().c_str());
        return CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode configured successfully. (%zu nodes, %zu streams)",
                graph_.NodeCount(), graph_.StreamCount());
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_activate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Activating SkillRunnerNode...");

    // 1. Activate boundary adapters
    for (auto& sink : sink_adapters_) {
        sink->Activate();
    }
    for (auto& source : source_adapters_) {
        source->Activate();
    }

    // 2. Start graph asynchronous execution scheduler
    auto status = graph_.Start(static_cast<size_t>(num_workers_));
    if (!status.ok()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start graph workers: %s", status.ToString().c_str());
        return CallbackReturn::FAILURE;
    }

    // 3. Start timer for flushing output sinks
    auto period_ns = static_cast<int64_t>(1e9 / sink_rate_hz_);
    sink_timer_ = this->create_wall_timer(
        std::chrono::nanoseconds(period_ns),
        [this]() { SpinSinks(); });

    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode activated.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_deactivate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Deactivating SkillRunnerNode...");

    // 1. Cancel sink timer
    if (sink_timer_) {
        sink_timer_->cancel();
        sink_timer_.reset();
    }

    // 2. Deactivate adapters (pauses incoming sensor topics)
    for (auto& source : source_adapters_) {
        source->Deactivate();
    }
    for (auto& sink : sink_adapters_) {
        sink->Deactivate();
    }

    // 3. Stop graph execution
    graph_.Stop();

    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode deactivated.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Cleaning up SkillRunnerNode...");
    graph_.Stop();
    source_adapters_.clear();
    sink_adapters_.clear();
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_shutdown(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Shutting down SkillRunnerNode...");
    graph_.Stop();
    source_adapters_.clear();
    sink_adapters_.clear();
    return CallbackReturn::SUCCESS;
}

void SkillRunnerNode::SpinSinks() {
    for (auto& sink : sink_adapters_) {
        sink->SpinOnce();
    }
}

} // namespace robotpipe::ros
