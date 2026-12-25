// Runs any skill described by a skill.yaml:
//   ros2 run robotpipe robotpipe_skill_runner --ros-args -p skill_yaml_path:=<path or package/skill>
//
// With an "action" section the skill waits for ExecuteSkill goals; otherwise it starts at once.

#include "robotpipe/ros/skill_action_bridge.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <csignal>
#include <memory>
#include <thread>

namespace {
volatile std::sig_atomic_t g_stop = 0;
void HandleSignal(int /*signal*/) { g_stop = 1; }
} // namespace

int main(int argc, char* argv[]) {
    using lifecycle_msgs::msg::State;

    // rclcpp's own handler shuts the context down immediately, and the safe stop could no
    // longer be published on Ctrl+C
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    int exit_code = 0;
    {
        auto node = std::make_shared<robotpipe::ros::SkillRunnerNode>("robotpipe_skill_runner");
        std::unique_ptr<robotpipe::ros::SkillActionBridge> bridge;

        if (node->get_parameter("skill_yaml_path").as_string().empty()) {
            RCLCPP_ERROR(node->get_logger(), "Missing parameter: -p skill_yaml_path:=<path or package/skill>");
            exit_code = 1;
        } else if (node->configure().id() != State::PRIMARY_STATE_INACTIVE) {
            exit_code = 1;
        } else if (const auto& action = node->GetManifest().action) {
            robotpipe::ros::ActionBridgeOptions options;
            options.action_name = action->name;
            options.feedback_stream_name = action->feedback_stream;
            options.feedback_rate_hz = action->feedback_rate_hz;
            options.convergence_threshold = action->convergence_threshold;
            options.required_convergence_cycles = action->required_convergence_cycles;
            options.timeout = std::chrono::milliseconds(action->timeout_ms);
            bridge = std::make_unique<robotpipe::ros::SkillActionBridge>(node.get(), options);
            RCLCPP_INFO(node->get_logger(), "Waiting for goals on action '%s'.", action->name.c_str());
        } else if (node->activate().id() != State::PRIMARY_STATE_ACTIVE) {
            exit_code = 1;
        }

        if (exit_code == 0) {
            rclcpp::executors::MultiThreadedExecutor executor;
            executor.add_node(node->get_node_base_interface());
            std::thread spinner([&executor]() { executor.spin(); });
            while (!g_stop && rclcpp::ok()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            if (node->get_current_state().id() == State::PRIMARY_STATE_ACTIVE) {
                node->deactivate();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Let the safe stop go out
            bridge.reset();
            executor.cancel();
            spinner.join();
        }
    }
    rclcpp::shutdown();
    return exit_code;
}
