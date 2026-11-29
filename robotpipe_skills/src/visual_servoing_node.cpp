#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/skills/register_skills.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <memory>
#include <string>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    robotpipe::skills::RegisterBuiltinSkills();

    auto node = std::make_shared<robotpipe::ros::SkillRunnerNode>("visual_servoing_skill");

    node->declare_parameter<std::string>("image_topic", "/camera/image_raw");
    node->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    node->declare_parameter<std::string>("image_stream", "camera_frames");
    node->declare_parameter<std::string>("cmd_vel_stream", "robot_cmd_vel");

    const std::string image_topic = node->get_parameter("image_topic").as_string();
    const std::string cmd_vel_topic = node->get_parameter("cmd_vel_topic").as_string();
    const std::string image_stream = node->get_parameter("image_stream").as_string();
    const std::string cmd_vel_stream = node->get_parameter("cmd_vel_stream").as_string();

    node->RegisterSourceBridge<sensor_msgs::msg::Image>(image_topic, image_stream, rclcpp::SensorDataQoS());
    node->RegisterSinkBridge<geometry_msgs::msg::Twist>(cmd_vel_topic, cmd_vel_stream, rclcpp::QoS(10));

    // Auto-transition lifecycle to ACTIVE for standalone / launch execution
    auto state = node->configure();
    if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        RCLCPP_ERROR(node->get_logger(), "Failed to configure visual_servoing_skill node");
        rclcpp::shutdown();
        return 1;
    }

    state = node->activate();
    if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        RCLCPP_ERROR(node->get_logger(), "Failed to activate visual_servoing_skill node");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(node->get_node_base_interface());

    node->deactivate();
    node->cleanup();
    rclcpp::shutdown();
    return 0;
}
