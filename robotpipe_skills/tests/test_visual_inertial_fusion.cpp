#include <gtest/gtest.h>

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/skills/register_skills.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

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

sensor_msgs::msg::Image MakeRedTargetFrame(const Timestamp& ts) {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(200, 200, 200));
    // Red target at center-right, width=80px -> Z = 525 * 0.30 / 80 = 1.96875 m
    cv::rectangle(frame, cv::Point(330, 180), cv::Point(410, 300), cv::Scalar(15, 15, 230), cv::FILLED);

    std_msgs::msg::Header header;
    header.stamp.sec = static_cast<int32_t>(ts.nanoseconds() / 1000000000LL);
    header.stamp.nanosec = static_cast<uint32_t>(ts.nanoseconds() % 1000000000LL);
    header.frame_id = "camera_optical_frame";

    return *cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, frame).toImageMsg();
}

sensor_msgs::msg::Imu MakeTiltedImu(double roll_rad, const Timestamp& ts) {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp.sec = static_cast<int32_t>(ts.nanoseconds() / 1000000000LL);
    imu.header.stamp.nanosec = static_cast<uint32_t>(ts.nanoseconds() % 1000000000LL);
    imu.header.frame_id = "imu_link";

    // Pure rotation around X axis by roll_rad
    imu.orientation.x = std::sin(roll_rad * 0.5);
    imu.orientation.y = 0.0;
    imu.orientation.z = 0.0;
    imu.orientation.w = std::cos(roll_rad * 0.5);
    return imu;
}

} // namespace

TEST(VisualInertialFusionTest, DirectApproximateSyncAndTiltCompensation) {
    RegisterBuiltinSkills();

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseFile(
        "/workspaces/robotpipe/robotpipe_skills/config/visual_inertial_fusion.yaml", graph).ok());
    ASSERT_TRUE(graph.Open().ok());

    // Simulate 100 Hz IMU (every 10 ms) and 30 Hz Camera (every 33 ms)
    constexpr double roll_rad = M_PI / 6.0; // 30 degrees tilt
    for (int t_ms = 0; t_ms <= 200; t_ms += 10) {
        Timestamp imu_ts = Timestamp::FromMilliseconds(t_ms);
        ASSERT_TRUE(graph.PushInput("imu_data", Packet::MakeCopy(MakeTiltedImu(roll_rad, imu_ts), imu_ts)).ok());
    }

    // Push 5 camera frames at 33, 66, 99, 132, 165 ms (offset from 10ms IMU ticks!)
    const int cam_times_ms[] = {33, 66, 99, 132, 165};
    for (int cam_ms : cam_times_ms) {
        Timestamp cam_ts = Timestamp::FromMilliseconds(cam_ms);
        ASSERT_TRUE(graph.PushInput("camera_frames", Packet::MakeCopy(MakeRedTargetFrame(cam_ts), cam_ts)).ok());
    }

    while (graph.Step()) {}

    int fused_count = 0;
    Packet tilt_pkt;
    while (graph.PopOutput("tilt_angles", tilt_pkt, std::chrono::milliseconds(10))) {
        EXPECT_NEAR(tilt_pkt.Get<double>(), roll_rad, 1e-4);
        fused_count++;
    }
    EXPECT_EQ(fused_count, 5);

    auto tel = graph.GetTelemetry();
    EXPECT_EQ(tel.nodes.at("imu_fusion").execution_count, 5u);
    EXPECT_EQ(tel.nodes.at("visual_servoing").execution_count, 5u);

    graph.Stop();
}

TEST(VisualInertialFusionTest, OutOfSlopPacketsDoNotFuse) {
    RegisterBuiltinSkills();

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseFile(
        "/workspaces/robotpipe/robotpipe_skills/config/visual_inertial_fusion.yaml", graph).ok());
    ASSERT_TRUE(graph.Open().ok());

    // Camera at t = 100ms, IMU at t = 250ms (150ms apart > slop_ms=20)
    Timestamp cam_ts = Timestamp::FromMilliseconds(100);
    Timestamp imu_ts = Timestamp::FromMilliseconds(250);
    ASSERT_TRUE(graph.PushInput("camera_frames", Packet::MakeCopy(MakeRedTargetFrame(cam_ts), cam_ts)).ok());
    ASSERT_TRUE(graph.PushInput("imu_data", Packet::MakeCopy(MakeTiltedImu(0.2, imu_ts), imu_ts)).ok());

    while (graph.Step()) {}

    Packet out_pkt;
    EXPECT_FALSE(graph.PopOutput("tilt_angles", out_pkt, std::chrono::milliseconds(20)));
    EXPECT_EQ(graph.GetTelemetry().nodes.at("imu_fusion").execution_count, 0u);

    graph.Stop();
}

TEST(VisualInertialFusionTest, HeterogeneousRosTopicsEndToEnd) {
    RegisterBuiltinSkills();

    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }

    auto runner = std::make_shared<robotpipe::ros::SkillRunnerNode>("visual_inertial_runner");
    runner->set_parameter(rclcpp::Parameter(
        "skill_yaml_path",
        "/workspaces/robotpipe/robotpipe_skills/config/visual_inertial_fusion.yaml"));
    runner->set_parameter(rclcpp::Parameter("sink_spin_rate_hz", 50.0));

    runner->RegisterSourceBridge<sensor_msgs::msg::Image>(
        "/vi_cam/image_raw", "camera_frames", rclcpp::QoS(30));
    runner->RegisterSourceBridge<sensor_msgs::msg::Imu>(
        "/vi_imu/data", "imu_data", rclcpp::QoS(100));
    runner->RegisterSinkBridge<geometry_msgs::msg::Twist>(
        "/vi_bot/cmd_vel", "robot_cmd_vel", rclcpp::QoS(30));

    ASSERT_EQ(runner->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(runner->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    auto sim_node = std::make_shared<rclcpp::Node>("vi_sensor_sim");
    auto cam_pub = sim_node->create_publisher<sensor_msgs::msg::Image>("/vi_cam/image_raw", 30);
    auto imu_pub = sim_node->create_publisher<sensor_msgs::msg::Imu>("/vi_imu/data", 100);

    std::atomic<int> cmd_count{0};
    double last_vx = 0.0;
    std::mutex cmd_mtx;
    auto cmd_sub = sim_node->create_subscription<geometry_msgs::msg::Twist>(
        "/vi_bot/cmd_vel", 30,
        [&](const geometry_msgs::msg::Twist::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(cmd_mtx);
            last_vx = msg->linear.x;
            cmd_count.fetch_add(1);
        });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(runner->get_node_base_interface());
    exec.add_node(sim_node);

    // Allow brief DDS discovery before publishing sensor streams
    for (int i = 0; i < 5; ++i) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Publish 400ms of 100Hz IMU (every 10ms) + ~30Hz Camera (every 33ms, starting at 1000ms)
    for (int t_ms = 1000; t_ms <= 1400; t_ms += 10) {
        Timestamp ts = Timestamp::FromMilliseconds(t_ms);
        imu_pub->publish(MakeTiltedImu(0.25, ts));
        if (((t_ms - 1000) % 30) == 0) {
            // Camera timestamp slightly offset (+3ms) from IMU tick to exercise ApproximateTimeSync
            Timestamp cam_ts = Timestamp::FromMilliseconds(t_ms + 3);
            cam_pub->publish(MakeRedTargetFrame(cam_ts));
        }
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Drain remaining callbacks
    for (int i = 0; i < 15; ++i) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    EXPECT_GE(cmd_count.load(), 4);
    {
        std::lock_guard<std::mutex> lock(cmd_mtx);
        EXPECT_GT(last_vx, 0.0);
    }

    runner->deactivate();
    runner->cleanup();
    rclcpp::shutdown();
}
