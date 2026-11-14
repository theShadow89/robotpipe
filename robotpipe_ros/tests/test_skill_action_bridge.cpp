#include <gtest/gtest.h>
#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/ros/skill_action_bridge.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <chrono>
#include <future>
#include <thread>

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace robotpipe::ros;

// --- Mock Calculator that simulates convergence to target error ---
class ErrorConvergenceCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("TICK");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<double>("ERROR_VAL");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<double>("INITIAL_ERROR", true);
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        if (ctx->HasSidePacket("INITIAL_ERROR")) {
            current_error_ = ctx->SidePacket("INITIAL_ERROR").Get<double>();
        } else {
            current_error_ = 1.0;
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        // Decrease error on each tick
        current_error_ = std::max(0.0, current_error_ - 0.25);
        return ctx->Output("ERROR_VAL", Packet::MakeCopy(current_error_, ctx->InputTimestamp()));
    }

private:
    double current_error_{1.0};
};

ROBOTPIPE_REGISTER_CALCULATOR("ErrorConvergenceCalculator", ErrorConvergenceCalculator);

// --- Test Fixture ---
class ActionBridgeTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }
};

TEST_F(ActionBridgeTest, SuccessfulGoalExecutionAndConvergence) {
    const std::string skill_yaml = R"(
skill_name: "ConvergenceSkill"
version: "1.0"

streams:
  - name: "tick_stream"
    capacity: 20
    policy: "DropOldest"
  - name: "telemetry_error"
    capacity: 20
    policy: "DropOldest"

nodes:
  - id: "error_node"
    calculator: "ErrorConvergenceCalculator"
    inputs:
      TICK: "tick_stream"
    outputs:
      ERROR_VAL: "telemetry_error"
    side_packets:
      INITIAL_ERROR: 0.5
    sync_policy: "PassThrough"
)";

    auto server_node = std::make_shared<SkillRunnerNode>("test_action_server_node");
    server_node->SetInlineYaml(skill_yaml);

    ActionBridgeOptions options;
    options.action_name = "test_execute_skill";
    options.feedback_stream_name = "telemetry_error";
    options.feedback_rate_hz = 50.0;
    options.convergence_threshold = 0.05;
    options.required_convergence_cycles = 2;
    options.timeout = std::chrono::milliseconds(3000);

    SkillActionBridge bridge(server_node.get(), options);
    EXPECT_FALSE(bridge.IsActive());

    auto client_node = std::make_shared<rclcpp::Node>("test_action_client_node");
    auto action_client = rclcpp_action::create_client<ExecuteSkill>(client_node, "test_execute_skill");

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(server_node->get_node_base_interface());
    executor->add_node(client_node);

    std::thread spin_thread([executor]() {
        executor->spin();
    });

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(3)));

    // Prepare goal
    ExecuteSkill::Goal goal;
    goal.skill_name = "ConvergenceSkill";
    goal.side_packet_keys = {"error_node/INITIAL_ERROR"};
    goal.side_packet_values = {"0.4"}; // will take ~2 ticks to reach 0.0

    std::vector<double> received_feedbacks;
    auto send_goal_options = rclcpp_action::Client<ExecuteSkill>::SendGoalOptions();
    send_goal_options.feedback_callback =
        [&received_feedbacks](auto,
                              const std::shared_ptr<const ExecuteSkill::Feedback> feedback) {
            received_feedbacks.push_back(feedback->metric_value);
        };

    auto goal_handle_future = action_client->async_send_goal(goal, send_goal_options);
    ASSERT_EQ(goal_handle_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    auto goal_handle = goal_handle_future.get();
    ASSERT_NE(goal_handle, nullptr);

    // Feed ticks in background to trigger error convergence
    std::atomic<bool> stop_ticks{false};
    std::thread ticker_thread([&server_node, &stop_ticks]() {
        int64_t tick = 0;
        while (!stop_ticks.load()) {
            Timestamp ts = Timestamp::FromNanoseconds(tick * 50'000'000LL);
            server_node->GetGraph().PushInput("tick_stream", Packet::MakeCopy(static_cast<int>(tick), ts));
            tick++;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });

    auto result_future = action_client->async_get_result(goal_handle);
    ASSERT_EQ(result_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    auto wrapped_result = result_future.get();

    stop_ticks.store(true);
    if (ticker_thread.joinable()) ticker_thread.join();

    EXPECT_EQ(wrapped_result.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(wrapped_result.result->success);
    EXPECT_GT(wrapped_result.result->execution_time_ns, 0);
    EXPECT_FALSE(bridge.IsActive());

    // Verify node transitioned back to Inactive
    EXPECT_EQ(server_node->get_current_state().label(), "inactive");

    executor->cancel();
    if (spin_thread.joinable()) spin_thread.join();
}

TEST_F(ActionBridgeTest, GoalCancellation) {
    const std::string skill_yaml = R"(
skill_name: "CancelTestSkill"
version: "1.0"

streams:
  - name: "tick_stream"
    capacity: 20
    policy: "DropOldest"
  - name: "telemetry_error"
    capacity: 20
    policy: "DropOldest"

nodes:
  - id: "error_node"
    calculator: "ErrorConvergenceCalculator"
    inputs:
      TICK: "tick_stream"
    outputs:
      ERROR_VAL: "telemetry_error"
    side_packets:
      INITIAL_ERROR: 10.0
    sync_policy: "PassThrough"
)";

    auto server_node = std::make_shared<SkillRunnerNode>("cancel_test_server_node");
    server_node->SetInlineYaml(skill_yaml);

    ActionBridgeOptions options;
    options.action_name = "test_cancel_action";
    options.feedback_stream_name = "telemetry_error";
    options.feedback_rate_hz = 50.0;
    options.timeout = std::chrono::milliseconds(5000);

    SkillActionBridge bridge(server_node.get(), options);

    auto client_node = std::make_shared<rclcpp::Node>("cancel_test_client_node");
    auto action_client = rclcpp_action::create_client<ExecuteSkill>(client_node, "test_cancel_action");

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(server_node->get_node_base_interface());
    executor->add_node(client_node);

    std::thread spin_thread([executor]() {
        executor->spin();
    });

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(3)));

    ExecuteSkill::Goal goal;
    goal.skill_name = "CancelTestSkill";

    auto goal_handle_future = action_client->async_send_goal(goal);
    ASSERT_EQ(goal_handle_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    auto goal_handle = goal_handle_future.get();
    ASSERT_NE(goal_handle, nullptr);

    // Wait until bridge is active
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_TRUE(bridge.IsActive());

    // Request cancel
    auto cancel_future = action_client->async_cancel_goal(goal_handle);
    ASSERT_EQ(cancel_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

    auto result_future = action_client->async_get_result(goal_handle);
    ASSERT_EQ(result_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    auto wrapped_result = result_future.get();

    EXPECT_EQ(wrapped_result.code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_FALSE(wrapped_result.result->success);
    EXPECT_FALSE(bridge.IsActive());
    EXPECT_EQ(server_node->get_current_state().label(), "inactive");

    executor->cancel();
    if (spin_thread.joinable()) spin_thread.join();
}

TEST_F(ActionBridgeTest, GoalTimeout) {
    const std::string skill_yaml = R"(
skill_name: "TimeoutTestSkill"
version: "1.0"

streams:
  - name: "telemetry_error"
    capacity: 20
    policy: "DropOldest"

nodes: []
)";

    auto server_node = std::make_shared<SkillRunnerNode>("timeout_test_server_node");
    server_node->SetInlineYaml(skill_yaml);

    ActionBridgeOptions options;
    options.action_name = "test_timeout_action";
    options.feedback_stream_name = "telemetry_error";
    options.feedback_rate_hz = 50.0;
    options.timeout = std::chrono::milliseconds(200); // very short timeout

    SkillActionBridge bridge(server_node.get(), options);

    auto client_node = std::make_shared<rclcpp::Node>("timeout_test_client_node");
    auto action_client = rclcpp_action::create_client<ExecuteSkill>(client_node, "test_timeout_action");

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(server_node->get_node_base_interface());
    executor->add_node(client_node);

    std::thread spin_thread([executor]() {
        executor->spin();
    });

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(3)));

    ExecuteSkill::Goal goal;
    goal.skill_name = "TimeoutTestSkill";

    auto goal_handle_future = action_client->async_send_goal(goal);
    ASSERT_EQ(goal_handle_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    auto goal_handle = goal_handle_future.get();
    ASSERT_NE(goal_handle, nullptr);

    auto result_future = action_client->async_get_result(goal_handle);
    ASSERT_EQ(result_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
    auto wrapped_result = result_future.get();

    EXPECT_EQ(wrapped_result.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(wrapped_result.result->success);
    EXPECT_FALSE(bridge.IsActive());

    executor->cancel();
    if (spin_thread.joinable()) spin_thread.join();
}
