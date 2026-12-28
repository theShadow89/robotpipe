#include "skill_test_utils.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mutex>

using namespace skill_test;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;

class SafetyWatchdogTest : public SkillTest {
protected:
    void Launch(const std::string& skill, const char* pipeline) {
        runner_ = MakeRunner(skill, pipeline);
        peer_ = std::make_shared<rclcpp::Node>("test_peer");
        pub_ = peer_->create_publisher<std_msgs::msg::Float64>("/test/speed", 10);
        cmd_sub_ = peer_->create_subscription<geometry_msgs::msg::Twist>(
            "/test/cmd", 100, [this](std::shared_ptr<const geometry_msgs::msg::Twist> msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                commands_.push_back(msg->linear.x);
            });
        diag_sub_ = peer_->create_subscription<DiagnosticArray>(
            "/diagnostics", 100, [this](std::shared_ptr<const DiagnosticArray> msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                level_ = msg->status.at(0).level;
                message_ = msg->status.at(0).message;
                (level_ == DiagnosticStatus::OK ? saw_ok_ : saw_error_) = true;
            });
        ASSERT_EQ(runner_->configure().label(), "inactive") << runner_->GetLastError();
        ASSERT_TRUE(WaitFor([&]() { return cmd_sub_->get_publisher_count() > 0; }));
        ASSERT_EQ(runner_->activate().label(), "active");
        spinner_ = std::make_unique<Spinner>(std::vector{runner_->get_node_base_interface(),
                                                         peer_->get_node_base_interface()});
        ASSERT_TRUE(WaitFor([&]() { return pub_->get_subscription_count() > 0; }));
    }

    void TearDown() override {
        spinner_.reset();
        runner_.reset();
        SkillTest::TearDown();
    }

    void Publish(double speed) {
        std_msgs::msg::Float64 msg;
        msg.data = speed;
        pub_->publish(msg);
    }

    std::vector<double> Commands() {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    bool LastCommandIs(double value) {
        const auto commands = Commands();
        return !commands.empty() && commands.back() == value;
    }

    std::string State() { return runner_->get_current_state().label(); }

    std::shared_ptr<robotpipe::ros::SkillRunnerNode> runner_;
    rclcpp::Node::SharedPtr peer_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<DiagnosticArray>::SharedPtr diag_sub_;
    std::unique_ptr<Spinner> spinner_;

    std::mutex mutex_;
    std::vector<double> commands_;
    uint8_t level_{DiagnosticStatus::STALE};
    std::string message_;
    bool saw_ok_{false};
    bool saw_error_{false};
};

TEST_F(SafetyWatchdogTest, InputTimeoutStopsRobotAndReportsError) {
    Launch(Bindings() + "safety: {input_timeout_ms: 300, diagnostics_rate_hz: 20}\n", kPipeline);
    for (int i = 0; i < 30; ++i) { // 600 ms, longer than the timeout
        Publish(1.0);
        std::this_thread::sleep_for(20ms);
    }
    EXPECT_EQ(State(), "active");
    EXPECT_TRUE(LastCommandIs(1.0));

    EXPECT_TRUE(WaitFor([&]() { return State() == "inactive"; }));
    EXPECT_TRUE(WaitFor([&]() { return LastCommandIs(0.0); }));
    EXPECT_NE(runner_->GetFault().find("'speed'"), std::string::npos);
    EXPECT_TRUE(WaitFor([&]() { std::lock_guard<std::mutex> lock(mutex_); return saw_error_; }));
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_TRUE(saw_ok_);
    EXPECT_EQ(level_, DiagnosticStatus::ERROR);
    EXPECT_NE(message_.find("'speed'"), std::string::npos);
}

TEST_F(SafetyWatchdogTest, FirstInputHasItsOwnTimeout) {
    Launch(Bindings() + "safety: {input_timeout_ms: 100, startup_timeout_ms: 1500}\n", kPipeline);
    std::this_thread::sleep_for(500ms); // Well beyond input_timeout_ms
    EXPECT_EQ(State(), "active") << runner_->GetFault();
    EXPECT_TRUE(Commands().empty());

    EXPECT_TRUE(WaitFor([&]() { return State() == "inactive"; }));
    EXPECT_NE(runner_->GetFault().find("1500 ms"), std::string::npos) << runner_->GetFault();
}

TEST_F(SafetyWatchdogTest, StartupTimeoutEndsWithTheFirstInput) {
    // 'speed' drives the robot while the required 'ref' never arrives
    const std::string skill = R"(
skill_name: TestSkill
pipeline: pipeline.yaml
ros_bindings:
  sources:
    - {stream: speed, topic: /test/speed, msg_type: std_msgs/msg/Float64, required: false}
    - {stream: ref, topic: /test/ref, msg_type: std_msgs/msg/Float64}
  sinks:
    - {stream: cmd, topic: /test/cmd, msg_type: geometry_msgs/msg/Twist, safe_stop_value: zero}
safety: {input_timeout_ms: 200, startup_timeout_ms: 60000}
)";
    Launch(skill, kPipeline);
    EXPECT_TRUE(WaitFor([&]() { Publish(1.0); std::this_thread::sleep_for(10ms); return State() == "inactive"; }));
    EXPECT_NE(runner_->GetFault().find("'ref'"), std::string::npos) << runner_->GetFault();
    EXPECT_NE(runner_->GetFault().find("200 ms"), std::string::npos) << runner_->GetFault();
    EXPECT_TRUE(WaitFor([&]() { return LastCommandIs(0.0); }));
}

TEST_F(SafetyWatchdogTest, SyncStallIsDetectedWhileInputsKeepArriving) {
    Launch(Bindings() + "safety: {input_timeout_ms: 2000, sync_stall_timeout_ms: 200}\n", kSyncPipeline);
    EXPECT_TRUE(WaitFor([&]() { Publish(1.0); return State() == "inactive"; }));
    EXPECT_NE(runner_->GetFault().find("'controller'"), std::string::npos);
    EXPECT_TRUE(WaitFor([&]() { return LastCommandIs(0.0); }));
}

TEST_F(SafetyWatchdogTest, MissingCommandsStopRobotWithoutDeactivating) {
    Launch(Bindings("safe_stop_value: zero, command_timeout_ms: 200"), kPipeline);
    Publish(1.0);
    ASSERT_TRUE(WaitFor([&]() { return LastCommandIs(1.0); }));
    ASSERT_TRUE(WaitFor([&]() { return LastCommandIs(0.0); }));
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(Commands().size(), 2u); // The stop is published once
    EXPECT_EQ(State(), "active");
    Publish(2.0);
    EXPECT_TRUE(WaitFor([&]() { return LastCommandIs(2.0); }));
}

TEST_F(SafetyWatchdogTest, DeactivationStopsRobotAndSkillCanRestart) {
    Launch(Bindings(), kPipeline);
    Publish(1.0);
    ASSERT_TRUE(WaitFor([&]() { return LastCommandIs(1.0); }));
    const auto first_id = runner_->GetExecutionId();
    EXPECT_EQ(first_id.size(), 36u);
    ASSERT_EQ(runner_->deactivate().label(), "inactive");
    EXPECT_TRUE(WaitFor([&]() { return LastCommandIs(0.0); }));

    ASSERT_EQ(runner_->activate().label(), "active");
    EXPECT_NE(runner_->GetExecutionId(), first_id);
    EXPECT_TRUE(WaitFor([&]() { Publish(3.0); std::this_thread::sleep_for(10ms); return LastCommandIs(3.0); }));
}
