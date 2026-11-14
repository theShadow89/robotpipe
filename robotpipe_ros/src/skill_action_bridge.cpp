#include "robotpipe/ros/skill_action_bridge.hpp"
#include <cmath>
#include <algorithm>

namespace robotpipe::ros {

SkillActionBridge::SkillActionBridge(SkillRunnerNode* runner_node, ActionBridgeOptions options)
    : runner_node_(runner_node), options_(std::move(options)) {
    if (!runner_node_) {
        throw std::invalid_argument("SkillActionBridge requires a non-null SkillRunnerNode.");
    }

    action_server_ = rclcpp_action::create_server<ExecuteSkill>(
        runner_node_->get_node_base_interface(),
        runner_node_->get_node_clock_interface(),
        runner_node_->get_node_logging_interface(),
        runner_node_->get_node_waitables_interface(),
        options_.action_name,
        [this](const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const ExecuteSkill::Goal> goal) {
            return HandleGoal(uuid, goal);
        },
        [this](const std::shared_ptr<GoalHandleExecuteSkill> goal_handle) {
            return HandleCancel(goal_handle);
        },
        [this](const std::shared_ptr<GoalHandleExecuteSkill> goal_handle) {
            HandleAccepted(goal_handle);
        }
    );

    RCLCPP_INFO(runner_node_->get_logger(), "SkillActionBridge initialized on action '%s'.",
                options_.action_name.c_str());
}

SkillActionBridge::~SkillActionBridge() {
    is_active_.store(false);
    if (execution_thread_.joinable()) {
        execution_thread_.join();
    }
}

rclcpp_action::GoalResponse SkillActionBridge::HandleGoal(
    const rclcpp_action::GoalUUID& /*uuid*/,
    std::shared_ptr<const ExecuteSkill::Goal> /*goal*/) {
    if (is_active_.load()) {
        RCLCPP_WARN(runner_node_->get_logger(),
                    "Rejecting new goal: another skill execution is currently in progress.");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SkillActionBridge::HandleCancel(
    const std::shared_ptr<GoalHandleExecuteSkill> /*goal_handle*/) {
    RCLCPP_INFO(runner_node_->get_logger(), "SkillActionBridge received cancel request.");
    return rclcpp_action::CancelResponse::ACCEPT;
}

void SkillActionBridge::HandleAccepted(const std::shared_ptr<GoalHandleExecuteSkill> goal_handle) {
    if (execution_thread_.joinable()) {
        execution_thread_.join();
    }
    execution_thread_ = std::thread(&SkillActionBridge::ExecuteGoal, this, goal_handle);
}

void SkillActionBridge::ExecuteGoal(const std::shared_ptr<GoalHandleExecuteSkill>& goal_handle) {
    is_active_.store(true);
    auto start_time = std::chrono::steady_clock::now();
    const auto goal = goal_handle->get_goal();

    RCLCPP_INFO(runner_node_->get_logger(), "Starting execution for skill '%s'...", goal->skill_name.c_str());

    // 1. Inject Side Packets from Goal parameters
    size_t param_count = std::min(goal->side_packet_keys.size(), goal->side_packet_values.size());
    for (size_t i = 0; i < param_count; ++i) {
        const auto& key = goal->side_packet_keys[i];
        const auto& val_str = goal->side_packet_values[i];

        core::Packet packet;
        try {
            size_t idx = 0;
            double d = std::stod(val_str, &idx);
            if (idx == val_str.size()) {
                if (val_str.find('.') == std::string::npos &&
                    val_str.find('e') == std::string::npos &&
                    val_str.find('E') == std::string::npos) {
                    int64_t v = std::stoll(val_str);
                    packet = core::Packet::MakeCopy<int64_t>(v, core::Timestamp::Unset());
                } else {
                    packet = core::Packet::MakeCopy<double>(d, core::Timestamp::Unset());
                }
            } else {
                packet = core::Packet::MakeCopy<std::string>(val_str, core::Timestamp::Unset());
            }
        } catch (...) {
            packet = core::Packet::MakeCopy<std::string>(val_str, core::Timestamp::Unset());
        }

        auto slash_pos = key.find('/');
        if (slash_pos != std::string::npos) {
            std::string node_id = key.substr(0, slash_pos);
            std::string tag = key.substr(slash_pos + 1);
            runner_node_->GetGraph().SetSidePacket(node_id, tag, packet);
        } else {
            runner_node_->GetGraph().SetGlobalSidePacket(key, packet);
        }
    }

    // 2. Lifecycle transitions: Unconfigured -> Inactive -> Active
    auto current_id = runner_node_->get_current_state().id();
    if (current_id == 1) { // PRIMARY_STATE_UNCONFIGURED
        auto s = runner_node_->configure();
        if (s.id() != 2) {
            auto result = std::make_shared<ExecuteSkill::Result>();
            result->success = false;
            result->message = "Failed to configure SkillRunnerNode";
            goal_handle->abort(result);
            is_active_.store(false);
            return;
        }
    }

    current_id = runner_node_->get_current_state().id();
    if (current_id == 2) { // PRIMARY_STATE_INACTIVE
        auto s = runner_node_->activate();
        if (s.id() != 3) {
            auto result = std::make_shared<ExecuteSkill::Result>();
            result->success = false;
            result->message = "Failed to activate SkillRunnerNode";
            goal_handle->abort(result);
            is_active_.store(false);
            return;
        }
    }

    // 3. Execution & Telemetry Loop
    int convergence_count = 0;
    while (rclcpp::ok() && is_active_.load()) {
        // A. Handle cancellation
        if (goal_handle->is_canceling()) {
            runner_node_->deactivate();
            auto result = std::make_shared<ExecuteSkill::Result>();
            result->success = false;
            result->message = "Goal canceled by client.";
            result->execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - start_time).count();
            goal_handle->canceled(result);
            is_active_.store(false);
            return;
        }

        // B. Handle timeout
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        if (elapsed > options_.timeout) {
            runner_node_->deactivate();
            auto result = std::make_shared<ExecuteSkill::Result>();
            result->success = false;
            result->message = "Skill execution timed out.";
            result->execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
            goal_handle->abort(result);
            is_active_.store(false);
            return;
        }

        // C. Fetch latest feedback telemetry packet
        core::Packet latest_packet;
        bool has_packet = false;
        if (!options_.feedback_stream_name.empty()) {
            auto stream = runner_node_->GetGraph().GetStream(options_.feedback_stream_name);
            if (stream) {
                while (stream->Pop(latest_packet, std::chrono::milliseconds(0))) {
                    has_packet = true;
                }
            }
        }

        auto feedback = std::make_shared<ExecuteSkill::Feedback>();
        feedback->current_state = runner_node_->get_current_state().label();

        if (has_packet && feedback_customizer_) {
            feedback_customizer_(latest_packet, *feedback);
        } else if (has_packet && latest_packet.ValidateType<double>()) {
            feedback->metric_value = latest_packet.Get<double>();
            feedback->progress = std::clamp(1.0 - feedback->metric_value, 0.0, 1.0);
        }

        goal_handle->publish_feedback(feedback);

        // D. Evaluate termination condition
        bool terminated = false;
        bool success = false;
        std::string term_msg;

        if (termination_evaluator_) {
            double elapsed_sec = std::chrono::duration<double>(elapsed).count();
            terminated = termination_evaluator_(latest_packet, elapsed_sec, success, term_msg);
        } else if (has_packet && latest_packet.ValidateType<double>()) {
            double err = latest_packet.Get<double>();
            if (std::abs(err) <= options_.convergence_threshold) {
                convergence_count++;
                if (convergence_count >= options_.required_convergence_cycles) {
                    terminated = true;
                    success = true;
                    term_msg = "Convergence threshold reached.";
                }
            } else {
                convergence_count = 0;
            }
        }

        if (terminated) {
            runner_node_->deactivate();
            auto result = std::make_shared<ExecuteSkill::Result>();
            result->success = success;
            result->message = term_msg;
            result->execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - start_time).count();
            if (success) {
                goal_handle->succeed(result);
            } else {
                goal_handle->abort(result);
            }
            is_active_.store(false);
            return;
        }

        auto sleep_ms = static_cast<int>(1000.0 / std::max(1.0, options_.feedback_rate_hz));
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }

    is_active_.store(false);
}

} // namespace robotpipe::ros
