#include <gtest/gtest.h>
#include "robotpipe/ros/timestamp_bridge.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace robotpipe::ros;

// --- Test Calculator for ROS 2 Twist Messages ---

class VelocityScalingCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<geometry_msgs::msg::Twist>("TWIST_IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<geometry_msgs::msg::Twist>("TWIST_OUT");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<double>("SCALE", true);
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        if (ctx->HasSidePacket("SCALE")) {
            scale_ = ctx->SidePacket("SCALE").Get<double>();
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        const auto& in_twist = ctx->Input("TWIST_IN").Get<geometry_msgs::msg::Twist>();

        geometry_msgs::msg::Twist out_twist = in_twist;
        out_twist.linear.x *= scale_;
        out_twist.angular.z *= scale_;

        return ctx->Output("TWIST_OUT", Packet::MakeCopy(out_twist, ctx->InputTimestamp()));
    }

private:
    double scale_{2.0};
};

ROBOTPIPE_REGISTER_CALCULATOR("VelocityScalingCalculator", VelocityScalingCalculator);

// --- Test Fixture ---

class RosIntegrationTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }
};

TEST_F(RosIntegrationTest, TimestampBridgeConversions) {
    rclcpp::Time ros_time(1234, 5678, RCL_ROS_TIME);
    Timestamp ts = FromRosTime(ros_time);

    EXPECT_EQ(ts.nanoseconds(), 1234'000'005'678LL);

    rclcpp::Time back = ToRosTime(ts);
    EXPECT_EQ(back.nanoseconds(), ros_time.nanoseconds());

    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = 100;
    time_msg.nanosec = 200;

    Timestamp from_msg = FromRosTimeMsg(time_msg);
    EXPECT_EQ(from_msg.nanoseconds(), 100'000'000'200LL);

    builtin_interfaces::msg::Time msg_back = ToRosTimeMsg(from_msg);
    EXPECT_EQ(msg_back.sec, 100);
    EXPECT_EQ(msg_back.nanosec, 200);
}

TEST_F(RosIntegrationTest, SkillRunnerLifecycleAndDataflow) {
    const std::string skill_yaml = R"(
skill_name: "VelocityScalerSkill"
version: "1.0"

streams:
  - name: "vel_input_stream"
    capacity: 10
    policy: "DropOldest"
  - name: "vel_output_stream"
    capacity: 10
    policy: "DropOldest"

nodes:
  - id: "vel_scaler"
    calculator: "VelocityScalingCalculator"
    inputs:
      TWIST_IN: "vel_input_stream"
    outputs:
      TWIST_OUT: "vel_output_stream"
    side_packets:
      SCALE: 2.5
    sync_policy: "PassThrough"
)";

    auto runner_node = std::make_shared<SkillRunnerNode>("test_skill_runner");
    runner_node->SetInlineYaml(skill_yaml);

    // Register ROS 2 Source and Sink boundary bridges
    runner_node->RegisterSourceBridge<geometry_msgs::msg::Twist>("/cmd_vel_raw", "vel_input_stream");
    runner_node->RegisterSinkBridge<geometry_msgs::msg::Twist>("/cmd_vel_amplified", "vel_output_stream");

    // 1. Transition: Configure
    ASSERT_EQ(runner_node->configure().label(), "inactive");

    // 2. Transition: Activate
    ASSERT_EQ(runner_node->activate().label(), "active");

    // 3. Create helper test node to publish and subscribe
    auto test_client_node = std::make_shared<rclcpp::Node>("test_client_node");
    auto pub = test_client_node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_raw", 10);

    std::atomic<bool> received{false};
    geometry_msgs::msg::Twist received_twist;

    auto sub = test_client_node->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_amplified",
        10,
        [&](std::shared_ptr<const geometry_msgs::msg::Twist> msg) {
            received_twist = *msg;
            received = true;
        });

    // Publish input Twist (linear.x = 2.0, angular.z = 1.0)
    geometry_msgs::msg::Twist input_twist;
    input_twist.linear.x = 2.0;
    input_twist.angular.z = 1.0;
    pub->publish(input_twist);

    // Spin both nodes to process the message through ROS -> Graph -> ROS
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(runner_node->get_node_base_interface());
    executor.add_node(test_client_node->get_node_base_interface());

    auto start_time = std::chrono::steady_clock::now();
    while (!received && (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(2))) {
        executor.spin_some(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(received) << "Timed out waiting for amplified Twist from SkillRunnerNode";
    // Expected: 2.0 * 2.5 = 5.0, 1.0 * 2.5 = 2.5
    EXPECT_DOUBLE_EQ(received_twist.linear.x, 5.0);
    EXPECT_DOUBLE_EQ(received_twist.angular.z, 2.5);

    // 4. Transition: Deactivate
    ASSERT_EQ(runner_node->deactivate().label(), "inactive");

    // 5. Transition: Cleanup
    ASSERT_EQ(runner_node->cleanup().label(), "unconfigured");
}
