#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/ros_adapters.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <vector>
#include <memory>
#include <string>

namespace robotpipe::ros {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SkillRunnerNode : public rclcpp_lifecycle::LifecycleNode {
public:
    explicit SkillRunnerNode(const std::string& node_name = "skill_runner_node",
                             const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    ~SkillRunnerNode() override;

    // ROS 2 Lifecycle Transitions
    CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

    // Programmatic Bridge Registration
    template <typename MsgT>
    void RegisterSourceBridge(const std::string& topic,
                              const std::string& stream_name,
                              rclcpp::QoS qos = rclcpp::QoS(10)) {
        source_creators_.push_back([this, topic, stream_name, qos]() {
            auto queue = graph_.GetStream(stream_name);
            if (!queue) {
                RCLCPP_ERROR(this->get_logger(), "Cannot register source: stream '%s' not found.", stream_name.c_str());
                return;
            }
            source_adapters_.push_back(
                std::make_unique<RosSourceAdapter<MsgT>>(this, topic, stream_name, queue, qos));
        });
    }

    template <typename MsgT>
    void RegisterSinkBridge(const std::string& topic,
                            const std::string& stream_name,
                            rclcpp::QoS qos = rclcpp::QoS(10)) {
        sink_creators_.push_back([this, topic, stream_name, qos]() {
            auto queue = graph_.GetStream(stream_name);
            if (!queue) {
                RCLCPP_ERROR(this->get_logger(), "Cannot register sink: stream '%s' not found.", stream_name.c_str());
                return;
            }
            sink_adapters_.push_back(
                std::make_unique<RosSinkAdapter<MsgT>>(this, topic, stream_name, queue, qos));
        });
    }

    // Direct access to internal graph
    [[nodiscard]] graph::Graph& GetGraph() noexcept { return graph_; }
    [[nodiscard]] const graph::Graph& GetGraph() const noexcept { return graph_; }

    void SetInlineYaml(std::string yaml_content) {
        inline_yaml_ = std::move(yaml_content);
    }

private:
    void SpinSinks();

    graph::Graph graph_;
    std::string inline_yaml_;

    std::vector<std::function<void()>> source_creators_;
    std::vector<std::function<void()>> sink_creators_;

    std::vector<std::unique_ptr<SourceAdapterInterface>> source_adapters_;
    std::vector<std::unique_ptr<SinkAdapterInterface>> sink_adapters_;

    rclcpp::TimerBase::SharedPtr sink_timer_;
    int num_workers_{2};
    double sink_rate_hz_{100.0};
};

} // namespace robotpipe::ros
