#include "robotpipe/ros/skill_action_bridge.hpp"
#include <cmath>
#include <algorithm>
#include <lifecycle_msgs/msg/state.hpp>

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
    std::shared_ptr<const ExecuteSkill::Goal> goal) {
    if (goal->side_packet_keys.size() != goal->side_packet_values.size()) {
        RCLCPP_WARN(runner_node_->get_logger(),
                    "Rejecting new goal: side_packet_keys and side_packet_values differ in length.");
        return rclcpp_action::GoalResponse::REJECT;
    }
    // Reserve the runner here, so that two goals cannot both be accepted
    if (is_active_.exchange(true)) {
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

core::Packet SkillActionBridge::ParseSidePacket(const std::string& text) {
    try {
        size_t idx = 0;
        const double d = std::stod(text, &idx);
        if (idx == text.size()) {
            if (text.find_first_not_of("+-0123456789") == std::string::npos) {
                return core::Packet::MakeCopy<int64_t>(std::stoll(text), core::Timestamp::Unset());
            }
            return core::Packet::MakeCopy<double>(d, core::Timestamp::Unset());
        }
    } catch (const std::exception&) {
        // Not a number
    }
    if (text == "true" || text == "True" || text == "false" || text == "False") {
        return core::Packet::MakeCopy<bool>(text == "true" || text == "True", core::Timestamp::Unset());
    }
    return core::Packet::MakeCopy<std::string>(text, core::Timestamp::Unset());
}

uint8_t SkillActionBridge::WaitForPrimaryState() const {
    using lifecycle_msgs::msg::State;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    auto id = runner_node_->get_current_state().id();
    while (id > State::PRIMARY_STATE_FINALIZED && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        id = runner_node_->get_current_state().id();
    }
    return id;
}

std::string SkillActionBridge::PrepareRunner(const ExecuteSkill::Goal& goal) {
    using lifecycle_msgs::msg::State;
    auto state = [this]() { return runner_node_->get_current_state().id(); };

    std::vector<SidePacketOverride> overrides;
    for (size_t i = 0; i < goal.side_packet_keys.size(); ++i) {
        const auto& key = goal.side_packet_keys[i];
        const auto slash = key.find_first_of("/."); // As in skill.yaml, '.' also works
        overrides.push_back(SidePacketOverride{
            slash == std::string::npos ? "" : key.substr(0, slash),
            slash == std::string::npos ? key : key.substr(slash + 1),
            ParseSidePacket(goal.side_packet_values[i])});
    }

    const bool change_yaml = !goal.skill_yaml_path.empty() &&
        goal.skill_yaml_path != runner_node_->get_parameter("skill_yaml_path").as_string();
    if (change_yaml && runner_node_->HasInlineYaml()) {
        return "skill_yaml_path cannot replace the inline YAML of this SkillRunnerNode";
    }

    // Parameters and topology can only change while the graph is not running
    if (state() == State::PRIMARY_STATE_ACTIVE && (change_yaml || !overrides.empty())) {
        runner_node_->deactivate();
    }
    if (change_yaml) {
        if (state() == State::PRIMARY_STATE_INACTIVE) {
            runner_node_->cleanup();
        }
        runner_node_->set_parameter(rclcpp::Parameter("skill_yaml_path", goal.skill_yaml_path));
    }
    if (state() != State::PRIMARY_STATE_ACTIVE) {
        runner_node_->SetSidePacketOverrides(std::move(overrides));
    }

    if (state() == State::PRIMARY_STATE_UNCONFIGURED &&
        runner_node_->configure().id() != State::PRIMARY_STATE_INACTIVE) {
        return runner_node_->GetLastError();
    }
    if (state() == State::PRIMARY_STATE_INACTIVE &&
        runner_node_->activate().id() != State::PRIMARY_STATE_ACTIVE) {
        return runner_node_->GetLastError();
    }
    return "";
}

void SkillActionBridge::ExecuteGoal(const std::shared_ptr<GoalHandleExecuteSkill>& goal_handle) {
    const auto start_time = std::chrono::steady_clock::now();
    const auto goal = goal_handle->get_goal();
    const auto execution_id = rclcpp_action::to_string(goal_handle->get_goal_id());

    // Stop the skill, restore its default parameters and accept new goals before
    // publishing the result: a client may send the next goal as soon as it gets it.
    enum class Outcome { kSucceeded, kAborted, kCanceled };
    auto finish = [&](Outcome outcome, const std::string& message) {
        if (WaitForPrimaryState() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
            runner_node_->deactivate();
            WaitForPrimaryState();
        }
        runner_node_->SetSidePacketOverrides({});
        auto result = std::make_shared<ExecuteSkill::Result>();
        result->success = outcome == Outcome::kSucceeded;
        result->message = message + " (skill_execution_id: " + execution_id + ")";
        result->execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - start_time).count();
        is_active_.store(false);
        switch (outcome) {
            case Outcome::kSucceeded: goal_handle->succeed(result); break;
            case Outcome::kAborted: goal_handle->abort(result); break;
            case Outcome::kCanceled: goal_handle->canceled(result); break;
        }
    };

    RCLCPP_INFO(runner_node_->get_logger(), "Starting execution for skill '%s'... (skill_execution_id: %s)",
                goal->skill_name.c_str(), execution_id.c_str());

    // 1. Apply goal parameters and bring the runner to the active state
    runner_node_->SetExecutionId(execution_id);
    if (const auto error = PrepareRunner(*goal); !error.empty()) {
        finish(Outcome::kAborted, error);
        return;
    }

    // Own reader: the feedback stream may also feed a sink topic or another node
    std::shared_ptr<core::PacketQueue> feedback_queue;
    if (!options_.feedback_stream_name.empty()) {
        feedback_queue = runner_node_->GetGraph().GetReader(
            options_.feedback_stream_name, "action:" + options_.action_name);
    }

    // 2. Execution & Telemetry Loop
    int convergence_count = 0;
    while (rclcpp::ok() && is_active_.load()) {
        // A. Handle cancellation
        if (goal_handle->is_canceling()) {
            finish(Outcome::kCanceled, "Goal canceled by client.");
            return;
        }

        // B. Handle a safety stop or an external deactivation
        if (const auto fault = runner_node_->GetFault(); !fault.empty()) {
            finish(Outcome::kAborted, "Safe stop: " + fault);
            return;
        }
        if (runner_node_->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
            finish(Outcome::kAborted, "Skill was deactivated.");
            return;
        }

        // C. Handle timeout
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        if (elapsed > options_.timeout) {
            finish(Outcome::kAborted, "Skill execution timed out.");
            return;
        }

        // D. Fetch latest feedback telemetry packet
        core::Packet latest_packet;
        bool has_packet = false;
        while (feedback_queue && feedback_queue->TryPop(latest_packet)) {
            has_packet = true;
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

        // E. Evaluate termination condition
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
            finish(success ? Outcome::kSucceeded : Outcome::kAborted, term_msg);
            return;
        }

        auto sleep_ms = static_cast<int>(1000.0 / std::max(1.0, options_.feedback_rate_hz));
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }

    is_active_.store(false);
}

} // namespace robotpipe::ros
