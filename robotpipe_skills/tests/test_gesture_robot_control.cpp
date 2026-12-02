#include <gtest/gtest.h>

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_recorder.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/skills/hand_gesture.hpp"
#include "robotpipe/skills/register_skills.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mutex>
#include <thread>

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace robotpipe::skills;

namespace {

sensor_msgs::msg::Image RenderHandGestureImage(GestureType gesture, const Timestamp& ts) {
    // Bright background with dark hand silhouette (matching SEGMENTATION_MODE: "dark")
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(240, 240, 240));
    const cv::Scalar hand_color(20, 20, 20);
    const cv::Point palm(320, 290);

    switch (gesture) {
        case GestureType::kFist: {
            cv::circle(frame, palm, 55, hand_color, cv::FILLED);
            break;
        }
        case GestureType::kOpenPalm: {
            cv::circle(frame, palm, 52, hand_color, cv::FILLED);
            // 5 spread fingers radiating upward
            const std::vector<cv::Point> tips = {
                {230, 175}, {275, 130}, {320, 115}, {365, 130}, {410, 175}
            };
            for (const auto& tip : tips) {
                cv::line(frame, palm, tip, hand_color, 18, cv::LINE_AA);
            }
            break;
        }
        case GestureType::kVictory: {
            cv::circle(frame, palm, 50, hand_color, cv::FILLED);
            // 2 fingers in a V shape
            cv::line(frame, palm, cv::Point(260, 130), hand_color, 20, cv::LINE_AA);
            cv::line(frame, palm, cv::Point(380, 130), hand_color, 20, cv::LINE_AA);
            break;
        }
        case GestureType::kPointLeft: {
            cv::circle(frame, palm, 45, hand_color, cv::FILLED);
            // Long finger pointing left
            cv::line(frame, palm, cv::Point(130, 285), hand_color, 20, cv::LINE_AA);
            break;
        }
        case GestureType::kPointRight: {
            cv::circle(frame, palm, 45, hand_color, cv::FILLED);
            // Long finger pointing right
            cv::line(frame, palm, cv::Point(510, 285), hand_color, 20, cv::LINE_AA);
            break;
        }
        case GestureType::kNone:
        default:
            break;
    }

    std_msgs::msg::Header header;
    header.stamp.sec = static_cast<int32_t>(ts.nanoseconds() / 1000000000LL);
    header.stamp.nanosec = static_cast<uint32_t>(ts.nanoseconds() % 1000000000LL);
    header.frame_id = "hand_camera_frame";

    return *cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, frame).toImageMsg();
}

} // namespace

TEST(GestureRobotControlTest, GestureClassificationFromImages) {
    RegisterBuiltinSkills();

    const std::string yaml = R"(
skill_name: "GesturePerceptionOnly"
version: "1.0.0"
streams:
  - name: "cam"
  - name: "gestures"
nodes:
  - id: "detector"
    calculator: "HandGestureDetectorCalculator"
    inputs:
      IMAGE: "cam"
    outputs:
      GESTURE: "gestures"
    side_packets:
      MIN_AREA: 1200.0
      SEGMENTATION_MODE: "dark"
)";

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseString(yaml, graph).ok());
    ASSERT_TRUE(graph.Open().ok());

    const std::vector<GestureType> cases = {
        GestureType::kFist,
        GestureType::kOpenPalm,
        GestureType::kVictory,
        GestureType::kPointLeft,
        GestureType::kPointRight,
        GestureType::kNone,
    };

    for (size_t i = 0; i < cases.size(); ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(static_cast<int64_t>(i + 1) * 50);
        auto img = RenderHandGestureImage(cases[i], ts);
        ASSERT_TRUE(graph.PushInput("cam", Packet::MakeCopy(img, ts)).ok());
        while (graph.Step()) {}

        Packet pkt;
        ASSERT_TRUE(graph.PopOutput("gestures", pkt, std::chrono::milliseconds(100)));
        const auto& detected = pkt.Get<HandGesture>();
        EXPECT_EQ(detected.type, cases[i])
            << "Mismatch at index " << i << ": expected " << GestureToString(cases[i])
            << " but got " << GestureToString(detected.type);
    }

    graph.Stop();
}

TEST(GestureRobotControlTest, HierarchicalRosGestureRobotNavigation) {
    RegisterBuiltinSkills();

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

    auto runner = std::make_shared<robotpipe::ros::SkillRunnerNode>("gesture_robot_runner");
    runner->set_parameter(rclcpp::Parameter(
        "skill_yaml_path",
        "/workspaces/robotpipe/robotpipe_skills/config/gesture_robot_control.yaml"));
    runner->set_parameter(rclcpp::Parameter("sink_spin_rate_hz", 50.0));

    runner->RegisterSourceBridge<sensor_msgs::msg::Image>(
        "/hand_cam/image_raw", "camera_frames", rclcpp::QoS(10));
    runner->RegisterSinkBridge<geometry_msgs::msg::Twist>(
        "/robot/cmd_vel", "robot_cmd_vel", rclcpp::QoS(10));

    ASSERT_EQ(runner->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(runner->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    // Verify hierarchical subgraph Mermaid export
    std::string mermaid = runner->GetGraph().ToMermaid();
    EXPECT_NE(mermaid.find("Subgraph(hand_perception)"), std::string::npos);
    EXPECT_NE(mermaid.find("Subgraph(motion_controller)"), std::string::npos);

    auto sim_node = std::make_shared<rclcpp::Node>("gesture_user_and_robot_sim");
    auto cam_pub = sim_node->create_publisher<sensor_msgs::msg::Image>("/hand_cam/image_raw", 10);

    std::mutex cmd_mutex;
    geometry_msgs::msg::Twist latest_cmd;
    std::atomic<int> cmd_count{0};

    auto cmd_sub = sim_node->create_subscription<geometry_msgs::msg::Twist>(
        "/robot/cmd_vel", 10,
        [&](const geometry_msgs::msg::Twist::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            latest_cmd = *msg;
            cmd_count.fetch_add(1);
        });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(runner->get_node_base_interface());
    exec.add_node(sim_node);

    // Simulated 2D robot pose (x, y, theta)
    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_theta = 0.0;
    constexpr double dt = 0.1;
    int64_t step_idx = 0;

    auto run_gesture_phase = [&](GestureType gesture, int frames) {
        for (int f = 0; f < frames; ++f) {
            ++step_idx;
            Timestamp ts = Timestamp::FromMilliseconds(step_idx * 100);
            cam_pub->publish(RenderHandGestureImage(gesture, ts));

            for (int s = 0; s < 5; ++s) {
                exec.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(8));
            }

            geometry_msgs::msg::Twist cmd;
            {
                std::lock_guard<std::mutex> lock(cmd_mutex);
                cmd = latest_cmd;
            }
            robot_x += cmd.linear.x * std::cos(robot_theta) * dt;
            robot_y += cmd.linear.x * std::sin(robot_theta) * dt;
            robot_theta += cmd.angular.z * dt;
        }
    };

    // 1. Open palm -> drive forward (+X)
    run_gesture_phase(GestureType::kOpenPalm, 6);
    EXPECT_GT(robot_x, 0.15);
    EXPECT_NEAR(robot_theta, 0.0, 0.05);

    // 2. Point left -> turn left (+theta)
    run_gesture_phase(GestureType::kPointLeft, 6);
    EXPECT_GT(robot_theta, 0.3);

    // 3. Open palm -> drive forward along new heading (+Y increases)
    double y_before_turn_move = robot_y;
    run_gesture_phase(GestureType::kOpenPalm, 6);
    EXPECT_GT(robot_y, y_before_turn_move + 0.05);

    // 4. Fist -> stop completely
    run_gesture_phase(GestureType::kFist, 4);
    geometry_msgs::msg::Twist stop_cmd;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex);
        stop_cmd = latest_cmd;
    }
    EXPECT_DOUBLE_EQ(stop_cmd.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(stop_cmd.angular.z, 0.0);

    EXPECT_GE(cmd_count.load(), 15);

    auto telemetry = runner->GetGraph().GetTelemetry();
    EXPECT_GE(telemetry.nodes.at("perception_stage").execution_count, 15u);
    EXPECT_GE(telemetry.nodes.at("control_stage").execution_count, 15u);

    runner->deactivate();
    runner->cleanup();
    rclcpp::shutdown();
}

TEST(GestureRobotControlTest, RosCameraTopicRecordsGesturesAndReplaysControl) {
    RegisterBuiltinSkills();

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

    const std::filesystem::path rec_path =
        std::filesystem::temp_directory_path() / "robotpipe_recorded_gestures.rprec";
    std::filesystem::remove(rec_path);

    auto runner = std::make_shared<robotpipe::ros::SkillRunnerNode>("gesture_record_runner");
    runner->set_parameter(rclcpp::Parameter(
        "skill_yaml_path",
        "/workspaces/robotpipe/robotpipe_skills/config/gesture_robot_control.yaml"));
    runner->set_parameter(rclcpp::Parameter("sink_spin_rate_hz", 50.0));

    runner->RegisterSourceBridge<sensor_msgs::msg::Image>(
        "/rec_cam/image_raw", "camera_frames", rclcpp::QoS(10));
    runner->RegisterSinkBridge<geometry_msgs::msg::Twist>(
        "/rec_bot/cmd_vel", "robot_cmd_vel", rclcpp::QoS(10));

    ASSERT_EQ(runner->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    // Attach GraphRecorder on the internal "detected_gestures" stream
    auto recorder = std::make_shared<GraphRecorder>();
    ASSERT_TRUE(recorder->Start(rec_path.string()).ok());
    runner->GetGraph().AttachRecorder(recorder, {"detected_gestures"});

    ASSERT_EQ(runner->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    auto sim_node = std::make_shared<rclcpp::Node>("rec_cam_publisher");
    auto cam_pub = sim_node->create_publisher<sensor_msgs::msg::Image>("/rec_cam/image_raw", 10);

    std::atomic<int> twist_count{0};
    auto cmd_sub = sim_node->create_subscription<geometry_msgs::msg::Twist>(
        "/rec_bot/cmd_vel", 10,
        [&](const geometry_msgs::msg::Twist::SharedPtr) { twist_count.fetch_add(1); });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(runner->get_node_base_interface());
    exec.add_node(sim_node);

    for (int i = 0; i < 5; ++i) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const std::vector<GestureType> seq = {
        GestureType::kOpenPalm,
        GestureType::kPointLeft,
        GestureType::kFist,
    };

    for (size_t i = 0; i < seq.size(); ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(static_cast<int64_t>(i + 1) * 100);
        cam_pub->publish(RenderHandGestureImage(seq[i], ts));
        for (int s = 0; s < 5; ++s) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    recorder->Stop();
    runner->GetGraph().DetachRecorder();
    EXPECT_GE(twist_count.load(), 3);
    EXPECT_EQ(recorder->RecordedCount(), 3u);

    runner->deactivate();
    runner->cleanup();
    rclcpp::shutdown();

    // Verify recorded HandGesture packets can be loaded and decoded deterministically
    GraphReplayer replayer;
    ASSERT_TRUE(replayer.LoadFromFile(rec_path.string()).ok());
    ASSERT_EQ(replayer.RecordCount(), 3u);

    const auto& records = replayer.GetRecords();
    EXPECT_EQ(records[0].stream_name, "detected_gestures");
    EXPECT_EQ(records[0].packet.Get<HandGesture>().type, GestureType::kOpenPalm);
    EXPECT_EQ(records[1].packet.Get<HandGesture>().type, GestureType::kPointLeft);
    EXPECT_EQ(records[2].packet.Get<HandGesture>().type, GestureType::kFist);

    std::filesystem::remove(rec_path);
}
