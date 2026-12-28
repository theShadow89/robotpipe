#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/ros_adapters.hpp"
#include "robotpipe/ros/safety_watchdog.hpp"
#include "robotpipe/ros/skill_manifest.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <atomic>
#include <chrono>
#include <functional>
#include <vector>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace tf2 {
class BufferCore;
}
namespace tf2_ros {
class TransformListener;
}

namespace robotpipe::ros {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

struct SidePacketOverride {
    std::string node_id; // Empty: every node
    std::string tag;     // For a subgraph node: "<inner_node>.<TAG>"
    core::Packet packet;
};

/**
 * @brief Runs a skill as a ROS 2 lifecycle node.
 *
 * The "skill_yaml_path" parameter selects a skill.yaml manifest: a file or an installed
 * "<package>/<skill>". Single-file v0.1 YAMLs still work, with bridges registered in C++.
 * Each manifest parameter is also a ROS parameter "skill_parameters.<key>", read by
 * configure().
 */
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
            auto queue = graph_.GetReader(stream_name, "sink:" + topic);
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

    [[nodiscard]] bool HasInlineYaml() const noexcept { return !inline_yaml_.empty(); }

    // Side packets for the next run only, replacing any previous overrides. Applied by
    // the next configure() or activate(); must not be called while active.
    void SetSidePacketOverrides(std::vector<SidePacketOverride> overrides);

    // Manifest loaded by the last configure()
    [[nodiscard]] const SkillManifest& GetManifest() const noexcept { return manifest_; }

    // Identifies one activation in logs, diagnostics and action results. Set it before
    // activate() to use an external identifier; otherwise a random UUID is generated.
    void SetExecutionId(std::string execution_id);
    [[nodiscard]] std::string GetExecutionId() const;

    // Reason of the watchdog fault that stopped the current run; empty if none
    [[nodiscard]] std::string GetFault() const;

    // Why the last configure() or activate() failed
    [[nodiscard]] std::string GetLastError() const;

private:
    struct SinkSafety {
        SinkAdapterInterface* sink{nullptr};
        std::chrono::milliseconds command_timeout{0};
        uint64_t published{0};
        std::chrono::steady_clock::time_point last_command;
        bool moving{false};
    };

    CallbackReturn Fail(const std::string& message);
    core::Status LoadSkill();
    core::Status LoadManifestParameters();
    core::Status CreateManifestBridges();
    core::Status CheckBoundaryTypes() const;
    core::Status CheckSidePacketTargets() const;
    core::Status WaitForTransforms() const;
    // Problem of a bound topic whose peers are known but all incompatible, e.g. for their
    // QoS; empty if none. Peers can still appear later.
    template <typename Binding>
    std::string FindTopicProblem(const Binding& binding, bool is_source);
    std::vector<std::string> FindTopicProblems(bool include_optional);
    void ReportTopicProblems();
    void CreateWatchdog();
    void CheckCommandTimeouts();
    void HandleFault(const std::string& cause);
    void StopOutputs();
    void SpinSinks();
    void ReportNodeErrors();
    core::Status ApplySidePacketOverrides();
    void ReleaseGraph();

    graph::Graph graph_;
    std::string inline_yaml_;
    bool graph_from_yaml_{false};
    SkillManifest manifest_;
    std::vector<SidePacketOverride> manifest_side_packets_;
    std::vector<std::string> declared_parameters_;
    std::string declared_for_; // Skill that declared_parameters_ belong to

    std::vector<SidePacketOverride> side_packet_overrides_;
    bool overrides_dirty_{false};

    std::vector<std::function<void()>> source_creators_;
    std::vector<std::function<void()>> sink_creators_;

    std::vector<std::unique_ptr<SourceAdapterInterface>> source_adapters_;
    std::vector<std::unique_ptr<SinkAdapterInterface>> sink_adapters_;

    // Serializes publishing on the sinks: after a safe stop no older command may follow
    std::mutex output_mutex_;
    bool outputs_enabled_{false};
    std::vector<SinkSafety> safe_sinks_;
    std::unique_ptr<SafetyWatchdog> watchdog_;

    std::unique_ptr<tf2::BufferCore> tf_buffer_; // Only with required_transforms
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::vector<std::string> reported_topic_problems_;

    mutable std::mutex info_mutex_;
    std::string execution_id_;
    bool execution_id_preset_{false};
    std::string fault_;
    std::string last_error_;

    rclcpp::TimerBase::SharedPtr sink_timer_;
    rclcpp::TimerBase::SharedPtr fault_timer_;
    rclcpp::TimerBase::SharedPtr error_report_timer_;
    std::unordered_map<std::string, uint64_t> reported_errors_;
    int num_workers_{2};
    double sink_rate_hz_{100.0};
};

} // namespace robotpipe::ros
