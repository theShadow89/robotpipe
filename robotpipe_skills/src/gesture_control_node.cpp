#include "robotpipe/graph/graph_recorder.hpp"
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

    auto node = std::make_shared<robotpipe::ros::SkillRunnerNode>("gesture_control_node");

    node->declare_parameter<std::string>("image_topic", "/camera/image_raw");
    node->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    node->declare_parameter<std::string>("image_stream", "camera_frames");
    node->declare_parameter<std::string>("cmd_vel_stream", "robot_cmd_vel");
    node->declare_parameter<std::string>("record_gestures_path", "");
    node->declare_parameter<std::string>("record_stream", "detected_gestures");

    const std::string image_topic = node->get_parameter("image_topic").as_string();
    const std::string cmd_vel_topic = node->get_parameter("cmd_vel_topic").as_string();
    const std::string image_stream = node->get_parameter("image_stream").as_string();
    const std::string cmd_vel_stream = node->get_parameter("cmd_vel_stream").as_string();
    const std::string record_path = node->get_parameter("record_gestures_path").as_string();
    const std::string record_stream = node->get_parameter("record_stream").as_string();

    node->RegisterSourceBridge<sensor_msgs::msg::Image>(image_topic, image_stream, rclcpp::SensorDataQoS());
    node->RegisterSinkBridge<geometry_msgs::msg::Twist>(cmd_vel_topic, cmd_vel_stream, rclcpp::QoS(10));

    auto state = node->configure();
    if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        RCLCPP_ERROR(node->get_logger(), "Failed to configure gesture_control_node");
        rclcpp::shutdown();
        return 1;
    }

    std::shared_ptr<robotpipe::graph::GraphRecorder> recorder;
    if (!record_path.empty()) {
        recorder = std::make_shared<robotpipe::graph::GraphRecorder>();
        auto rec_status = recorder->Start(record_path);
        if (!rec_status.ok()) {
            RCLCPP_ERROR(node->get_logger(), "Failed to open recording file '%s': %s",
                         record_path.c_str(), rec_status.ToString().c_str());
        } else {
            node->GetGraph().AttachRecorder(recorder, {record_stream});
            RCLCPP_INFO(node->get_logger(), "Recording stream '%s' to '%s'",
                        record_stream.c_str(), record_path.c_str());
        }
    }

    state = node->activate();
    if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        RCLCPP_ERROR(node->get_logger(), "Failed to activate gesture_control_node");
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(node->get_node_base_interface());

    if (recorder && recorder->IsRecording()) {
        recorder->Stop();
        node->GetGraph().DetachRecorder();
        RCLCPP_INFO(node->get_logger(), "Saved %zu recorded gesture packets.", recorder->RecordedCount());
    }

    node->deactivate();
    node->cleanup();
    rclcpp::shutdown();
    return 0;
}
