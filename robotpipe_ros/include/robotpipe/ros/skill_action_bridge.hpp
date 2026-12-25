#pragma once

#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe_msgs/action/execute_skill.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <thread>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <chrono>

namespace robotpipe::ros {

using ExecuteSkill = robotpipe_msgs::action::ExecuteSkill;
using GoalHandleExecuteSkill = rclcpp_action::ServerGoalHandle<ExecuteSkill>;

struct ActionBridgeOptions {
    std::string action_name{"execute_skill"};
    std::string feedback_stream_name{"telemetry_error"};
    std::string termination_stream_name{""};
    double feedback_rate_hz{20.0};
    double convergence_threshold{0.01};
    int required_convergence_cycles{5};
    std::chrono::milliseconds timeout{std::chrono::milliseconds(10000)};
};

class SkillActionBridge {
public:
    using FeedbackCustomizer = std::function<void(const core::Packet& latest_packet, ExecuteSkill::Feedback& feedback)>;
    using TerminationEvaluator = std::function<bool(const core::Packet& latest_packet, double elapsed_sec, bool& success, std::string& message)>;

    explicit SkillActionBridge(SkillRunnerNode* runner_node,
                               ActionBridgeOptions options = ActionBridgeOptions());
    ~SkillActionBridge();

    void SetFeedbackCustomizer(FeedbackCustomizer customizer) {
        feedback_customizer_ = std::move(customizer);
    }

    void SetTerminationEvaluator(TerminationEvaluator evaluator) {
        termination_evaluator_ = std::move(evaluator);
    }

    [[nodiscard]] bool IsActive() const noexcept {
        return is_active_.load();
    }

private:
    rclcpp_action::GoalResponse HandleGoal(
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const ExecuteSkill::Goal> goal);

    rclcpp_action::CancelResponse HandleCancel(
        const std::shared_ptr<GoalHandleExecuteSkill> goal_handle);

    void HandleAccepted(const std::shared_ptr<GoalHandleExecuteSkill> goal_handle);

    static core::Packet ParseSidePacket(const std::string& text);

    // Apply goal parameters and activate the runner. Returns an error message, or "".
    std::string PrepareRunner(const ExecuteSkill::Goal& goal);

    // Wait for a transition started by another thread. Returns the resulting state id.
    uint8_t WaitForPrimaryState() const;

    void ExecuteGoal(const std::shared_ptr<GoalHandleExecuteSkill>& goal_handle);

    SkillRunnerNode* runner_node_{nullptr};
    ActionBridgeOptions options_;
    rclcpp_action::Server<ExecuteSkill>::SharedPtr action_server_;

    FeedbackCustomizer feedback_customizer_;
    TerminationEvaluator termination_evaluator_;

    std::atomic<bool> is_active_{false};
    std::thread execution_thread_;
};

} // namespace robotpipe::ros
