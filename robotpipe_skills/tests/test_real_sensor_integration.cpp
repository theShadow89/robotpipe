#include <gtest/gtest.h>

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/skills/bounding_box.hpp"
#include "robotpipe/skills/register_skills.hpp"
#include "robotpipe/skills/yolo_detector_calculator.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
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
#include <memory>
#include <mutex>
#include <thread>

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace robotpipe::skills;

namespace {

sensor_msgs::msg::Image MakeSyntheticTargetImage(
    int width, int height,
    double box_cx, double box_cy,
    double box_w, double box_h,
    const Timestamp& ts) {
    cv::Mat frame(height, width, CV_8UC3, cv::Scalar(200, 200, 200));

    int x1 = std::max(0, static_cast<int>(std::round(box_cx - box_w * 0.5)));
    int y1 = std::max(0, static_cast<int>(std::round(box_cy - box_h * 0.5)));
    int x2 = std::min(width - 1, static_cast<int>(std::round(box_cx + box_w * 0.5)));
    int y2 = std::min(height - 1, static_cast<int>(std::round(box_cy + box_h * 0.5)));

    // BGR red rectangle representing target cylinder
    cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(15, 15, 230), cv::FILLED);

    std_msgs::msg::Header header;
    header.stamp.sec = static_cast<int32_t>(ts.nanoseconds() / 1000000000LL);
    header.stamp.nanosec = static_cast<uint32_t>(ts.nanoseconds() % 1000000000LL);
    header.frame_id = "camera_optical_frame";

    return *cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, frame).toImageMsg();
}

} // namespace

TEST(RealSensorIntegrationTest, YoloDetectorDirectImageDetection) {
    RegisterBuiltinSkills();

    const std::string yaml = R"(
skill_name: "DetectorTest"
version: "1.0.0"
streams:
  - name: "camera_frames"
    capacity: 10
    policy: "DropOldest"
  - name: "object_boxes"
    capacity: 10
    policy: "DropOldest"
  - name: "target_poses"
    capacity: 10
    policy: "DropOldest"
nodes:
  - id: "yolo_detector"
    calculator: "YoloDetectorCalculator"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      BOXES: "object_boxes"
    side_packets:
      BACKEND: "color_blob"
      TARGET_LABEL: "target_cylinder"
      TARGET_COLOR: "red"
    sync_policy: "PassThrough"
  - id: "pose_estimator"
    calculator: "PoseEstimatorCalculator"
    inputs:
      BOXES: "object_boxes"
    outputs:
      TARGET_POSE: "target_poses"
    side_packets:
      FX: 525.0
      FY: 525.0
      CX: 320.0
      CY: 240.0
      REAL_OBJECT_WIDTH: 0.30
    sync_policy: "PassThrough"
)";

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseString(yaml, graph).ok());
    ASSERT_TRUE(graph.Start(1).ok());

    const Timestamp ts = Timestamp::FromMilliseconds(100);
    auto img = MakeSyntheticTargetImage(640, 480, 400.0, 200.0, 80.0, 120.0, ts);
    ASSERT_TRUE(graph.PushInput("camera_frames", Packet::MakeCopy(img, ts)).ok());

    Packet pose_pkt;
    ASSERT_TRUE(graph.PopOutput("target_poses", pose_pkt, std::chrono::seconds(2)));
    const auto& pose = pose_pkt.Get<geometry_msgs::msg::PoseStamped>();
    // Expected Z = (525.0 * 0.30) / 80.0 = 1.96875 m
    // Expected X = ((400.0 - 320.0) * 1.96875) / 525.0 = 0.30 m
    EXPECT_NEAR(pose.pose.position.z, 1.96875, 0.12);
    EXPECT_NEAR(pose.pose.position.x, 0.30, 0.05);
    EXPECT_EQ(pose.header.frame_id, "camera_optical_frame");

    // Verify per-node telemetry shows both detector and pose_estimator ran
    auto telemetry = graph.GetTelemetry();
    ASSERT_TRUE(telemetry.nodes.contains("yolo_detector"));
    EXPECT_EQ(telemetry.nodes.at("yolo_detector").execution_count, 1u);
    ASSERT_TRUE(telemetry.nodes.contains("pose_estimator"));
    EXPECT_EQ(telemetry.nodes.at("pose_estimator").execution_count, 1u);

    graph.Stop();
}

// 80 classes (COCO), one object of class 7 with confidence 0.9
TEST(YoloDecoderTest, ReadsBothLayouts) {
    const int v5_size[] = {1, 25200, 85};
    cv::Mat v5(3, v5_size, CV_32F, cv::Scalar(0));
    const float box[] = {320, 240, 100, 50};
    for (int i = 0; i < 4; ++i) v5.at<float>(0, 1000, i) = box[i];
    v5.at<float>(0, 1000, 4) = 1.0f;
    v5.at<float>(0, 1000, 5 + 7) = 0.9f;

    const int v8_size[] = {1, 84, 8400};
    cv::Mat v8(3, v8_size, CV_32F, cv::Scalar(0));
    for (int i = 0; i < 4; ++i) v8.at<float>(0, i, 1000) = box[i];
    v8.at<float>(0, 4 + 7, 1000) = 0.9f;

    for (const auto& [output, format] : {std::pair{v5, YoloFormat::kAuto}, {v5, YoloFormat::kYoloV5},
                                         {v8, YoloFormat::kAuto}, {v8, YoloFormat::kYoloV8}}) {
        const auto found = DecodeYoloOutput(output, format, 0.45f);
        ASSERT_EQ(found.size(), 1u);
        EXPECT_FLOAT_EQ(found[0].cx, 320.0f);
        EXPECT_FLOAT_EQ(found[0].h, 50.0f);
        EXPECT_FLOAT_EQ(found[0].confidence, 0.9f);
        EXPECT_EQ(found[0].class_id, 7);
        EXPECT_EQ(DecodeYoloOutput(output, format, 0.45f, 7).size(), 1u);
        EXPECT_TRUE(DecodeYoloOutput(output, format, 0.45f, 6).empty());
        EXPECT_TRUE(DecodeYoloOutput(output, format, 0.95f).empty());
    }
}

TEST(RealSensorIntegrationTest, MissingOnnxModelFailsCleanly) {
    RegisterBuiltinSkills();

    const std::string yaml = R"(
skill_name: "BadOnnxTest"
version: "1.0.0"
streams:
  - name: "camera_frames"
    capacity: 5
    policy: "DropOldest"
  - name: "object_boxes"
    capacity: 5
    policy: "DropOldest"
nodes:
  - id: "yolo_detector"
    calculator: "YoloDetectorCalculator"
    inputs:
      IMAGE: "camera_frames"
    outputs:
      BOXES: "object_boxes"
    side_packets:
      BACKEND: "onnx"
      MODEL_PATH: "/tmp/definitely_missing_yolo_model.onnx"
    sync_policy: "PassThrough"
)";

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseString(yaml, graph).ok());
    auto open_status = graph.Open();
    EXPECT_FALSE(open_status.ok());
}

TEST(RealSensorIntegrationTest, ClosedLoopRosVisualServoingSimulation) {
    RegisterBuiltinSkills();

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

    auto runner = std::make_shared<robotpipe::ros::SkillRunnerNode>("test_yolo_servoing_runner");
    runner->set_parameter(rclcpp::Parameter(
        "skill_yaml_path",
        std::string(ROBOTPIPE_SKILLS_CONFIG_DIR) + "/yolo_visual_servoing_skill.yaml"));
    runner->set_parameter(rclcpp::Parameter("sink_spin_rate_hz", 50.0));

    runner->RegisterSourceBridge<sensor_msgs::msg::Image>(
        "/sim_cam/image_raw", "camera_frames", rclcpp::QoS(10));
    runner->RegisterSinkBridge<geometry_msgs::msg::Twist>(
        "/sim_bot/cmd_vel", "robot_cmd_vel", rclcpp::QoS(10));

    ASSERT_EQ(runner->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(runner->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    auto sim_node = std::make_shared<rclcpp::Node>("sim_camera_bot");
    auto img_pub = sim_node->create_publisher<sensor_msgs::msg::Image>("/sim_cam/image_raw", 10);

    std::mutex cmd_mutex;
    geometry_msgs::msg::Twist latest_cmd;
    std::atomic<int> cmd_count{0};

    auto cmd_sub = sim_node->create_subscription<geometry_msgs::msg::Twist>(
        "/sim_bot/cmd_vel", 10,
        [&](const geometry_msgs::msg::Twist::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            latest_cmd = *msg;
            cmd_count.fetch_add(1);
        });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(runner->get_node_base_interface());
    exec.add_node(sim_node);

    // Simulated target in camera frame: 1.6 m ahead, 0.25 m to the right
    double target_z = 1.6;
    double target_x = 0.25;
    const double initial_z = target_z;
    const double initial_abs_x = std::abs(target_x);
    constexpr double fx = 525.0;
    constexpr double cx = 320.0;
    constexpr double cy = 240.0;
    constexpr double real_w = 0.30;
    constexpr double dt = 0.1;

    for (int step = 1; step <= 40; ++step) {
        double w_px = (fx * real_w) / std::max(0.3, target_z);
        double u_px = cx + (fx * target_x) / std::max(0.3, target_z);

        Timestamp ts = Timestamp::FromMilliseconds(step * 100);
        auto img_msg = MakeSyntheticTargetImage(640, 480, u_px, cy, w_px, w_px * 1.5, ts);
        img_pub->publish(img_msg);

        // Spin ROS 2 briefly so SkillRunnerNode processes the image and publishes cmd_vel
        for (int s = 0; s < 5; ++s) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }

        geometry_msgs::msg::Twist cmd;
        {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            cmd = latest_cmd;
        }

        // Integrate simplified kinematics in camera frame
        target_z -= cmd.linear.x * dt;
        target_x += cmd.angular.z * target_z * dt;
    }

    EXPECT_GT(cmd_count.load(), 10);
    // Robot should have approached desired distance (0.8 m) from 1.6 m
    EXPECT_LT(target_z, initial_z - 0.5);
    EXPECT_NEAR(target_z, 0.8, 0.20);
    // Lateral offset should have decreased toward 0
    EXPECT_LT(std::abs(target_x), initial_abs_x);

    runner->deactivate();
    runner->cleanup();
    rclcpp::shutdown();
}
