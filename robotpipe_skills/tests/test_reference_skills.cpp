// The reference skills must behave like the single-file YAMLs they were split from

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/skills/register_skills.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace robotpipe;
using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;
using lifecycle_msgs::msg::State;
using sensor_msgs::msg::Image;

namespace {

const std::string kConfig = ROBOTPIPE_SKILLS_CONFIG_DIR;

Image ToImage(const cv::Mat& frame) {
    return *cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
}

// Far enough from the goal to move, close enough not to saturate the speed limits
Image RedTarget() {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::rectangle(frame, cv::Rect(285, 180, 150, 120), cv::Scalar(0, 0, 255), cv::FILLED);
    return ToImage(frame);
}

Image OpenPalm() {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(240, 240, 240));
    const cv::Scalar hand(20, 20, 20);
    const cv::Point palm(320, 290);
    cv::circle(frame, palm, 52, hand, cv::FILLED);
    for (const auto& tip : {cv::Point(230, 175), cv::Point(275, 130), cv::Point(320, 115),
                            cv::Point(365, 130), cv::Point(410, 175)}) {
        cv::line(frame, palm, tip, hand, 18, cv::LINE_AA);
    }
    return ToImage(frame);
}

Twist LegacyCommand(const std::string& file, const Image& image) {
    graph::Graph graph;
    core::Packet packet;
    EXPECT_TRUE(graph::YamlParser::ParseFile(kConfig + "/" + file, graph).ok());
    EXPECT_TRUE(graph.Open().ok());
    EXPECT_TRUE(graph.PushInput("camera_frames",
                                core::Packet::MakeCopy(image, core::Timestamp::FromMilliseconds(1))).ok());
    while (graph.Step()) {}
    if (!graph.PopOutput("robot_cmd_vel", packet, 100ms)) {
        ADD_FAILURE() << file << " produced no command";
        return Twist();
    }
    return packet.Get<Twist>();
}

class ReferenceSkillsTest : public ::testing::Test {
protected:
    void SetUp() override {
        rclcpp::init(0, nullptr);
        skills::RegisterBuiltinSkills();
    }
    void TearDown() override { rclcpp::shutdown(); }

    // Runs a skill on a camera showing `image`; returns the commands, the last ones after its stop
    static std::vector<Twist> Run(const std::string& skill, const Image& image,
                                  std::vector<rclcpp::Parameter> params = {}) {
        const std::string camera = "/test/" + skill + "/image";
        const std::string cmd_vel = "/test/" + skill + "/cmd_vel";
        params.emplace_back("skill_yaml_path", kConfig + "/" + skill + "/skill.yaml");
        auto runner = std::make_shared<ros::SkillRunnerNode>(
            "test_" + skill,
            rclcpp::NodeOptions().parameter_overrides(params).arguments(
                {"--ros-args", "-r", "/camera/image_raw:=" + camera, "-r", "/cmd_vel:=" + cmd_vel}));

        std::vector<Twist> commands;
        auto peer = std::make_shared<rclcpp::Node>("test_" + skill + "_peer");
        auto publisher = peer->create_publisher<Image>(camera, rclcpp::SensorDataQoS());
        auto subscription = peer->create_subscription<Twist>(
            cmd_vel, 50, [&](const Twist& msg) { commands.push_back(msg); });

        if (runner->configure().id() != State::PRIMARY_STATE_INACTIVE ||
            runner->activate().id() != State::PRIMARY_STATE_ACTIVE) {
            ADD_FAILURE() << runner->GetLastError();
            return commands;
        }

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(runner->get_node_base_interface());
        executor.add_node(peer);
        auto spin_until = [&](const auto& done, const Image* frame) {
            const auto deadline = std::chrono::steady_clock::now() + 5s;
            while (!done() && std::chrono::steady_clock::now() < deadline) {
                if (frame) {
                    Image stamped = *frame;
                    stamped.header.stamp = peer->now();
                    publisher->publish(stamped);
                }
                executor.spin_some();
                std::this_thread::sleep_for(20ms);
            }
        };
        spin_until([&]() { return !commands.empty(); }, &image);
        runner->deactivate();
        // Commands sent before the stop may still be in flight
        spin_until([&]() { return !commands.empty() && commands.back() == Twist(); }, nullptr);
        return commands;
    }
};

void ExpectSameThenStop(const std::vector<Twist>& commands, const Twist& expected) {
    ASSERT_GE(commands.size(), 2u);
    EXPECT_NEAR(commands.front().linear.x, expected.linear.x, 1e-9);
    EXPECT_NEAR(commands.front().angular.z, expected.angular.z, 1e-9);
    EXPECT_EQ(commands.back(), Twist());
}

} // namespace

TEST_F(ReferenceSkillsTest, VisualServoingMatchesLegacyAndStops) {
    const auto expected = LegacyCommand("yolo_visual_servoing_skill.yaml", RedTarget());
    EXPECT_GT(expected.linear.x, 0.0);
    EXPECT_LT(expected.linear.x, 0.3); // Not saturated: parameters matter
    ExpectSameThenStop(Run("visual_servoing", RedTarget()), expected);
}

TEST_F(ReferenceSkillsTest, GestureControlMatchesLegacyAndStops) {
    const auto expected = LegacyCommand("gesture_robot_control.yaml", OpenPalm());
    EXPECT_DOUBLE_EQ(expected.linear.x, 0.4);
    ExpectSameThenStop(Run("gesture_control", OpenPalm()), expected);
}

TEST_F(ReferenceSkillsTest, ParameterInsideSubgraphCanBeOverridden) {
    const auto commands = Run("gesture_control", OpenPalm(),
                              {{"skill_parameters.control_stage.gesture_mapper.LINEAR_SPEED", 0.1}});
    ASSERT_FALSE(commands.empty());
    EXPECT_DOUBLE_EQ(commands.front().linear.x, 0.1);
}
