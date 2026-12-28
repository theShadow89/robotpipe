// Checks that keep a skill from moving a robot on late data or in the wrong setup

#include "skill_test_utils.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

using namespace skill_test;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::Twist;
using std_msgs::msg::Float64;

namespace {

// CMD.linear.x = POSE.position.x, after DELAY_MS
class PoseCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* c) override {
        if (auto s = c->AddInput<PoseStamped>("POSE"); !s.ok()) return s;
        if (auto s = c->AddOutput<Twist>("CMD"); !s.ok()) return s;
        return c->AddSidePacket<int>("DELAY_MS", true);
    }
    core::Status Open(core::CalculatorContext* ctx) override {
        delay_ms_ = ctx->HasSidePacket("DELAY_MS") ? ctx->SidePacket("DELAY_MS").Get<int>() : 0;
        return core::Status::Ok();
    }
    core::Status Process(core::CalculatorContext* ctx) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms_));
        Twist cmd;
        cmd.linear.x = ctx->Input("POSE").Get<PoseStamped>().pose.position.x;
        return ctx->Output("CMD", core::Packet::MakeCopy(cmd, ctx->InputTimestamp()));
    }

private:
    int delay_ms_{0};
};
ROBOTPIPE_REGISTER_CALCULATOR("TestPoseCalculator", PoseCalculator);

const char* const kPosePipeline = R"(
streams: [{name: pose}, {name: cmd}]
nodes:
  - {id: controller, calculator: TestPoseCalculator, inputs: {POSE: pose}, outputs: {CMD: cmd}}
)";

std::string PoseSkill(const std::string& source_extra, const std::string& sink_extra, const std::string& rest) {
    return R"(
skill_name: TestSkill
pipeline: pipeline.yaml
ros_bindings:
  sources:
    - {stream: pose, topic: /test/pose, msg_type: geometry_msgs/msg/PoseStamped)" + source_extra + R"(}
  sinks:
    - {stream: cmd, topic: /test/cmd, msg_type: geometry_msgs/msg/Twist, safe_stop_value: zero)" + sink_extra +
           "}\n" + rest;
}

} // namespace

class SkillPreflightTest : public SkillTest {
protected:
    void SetUp() override {
        SkillTest::SetUp();
        peer_ = std::make_shared<rclcpp::Node>("test_peer");
    }
    void TearDown() override {
        spinner_.reset();
        runner_.reset();
        peer_.reset();
        SkillTest::TearDown();
    }

    void Configure(const std::string& skill, const char* pipeline = kPipeline) {
        runner_ = MakeRunner(skill, pipeline);
        ASSERT_EQ(runner_->configure().label(), "inactive") << runner_->GetLastError();
    }

    void LaunchPose(const std::string& skill) {
        Configure(skill, kPosePipeline);
        pose_pub_ = peer_->create_publisher<PoseStamped>("/test/pose", 10);
        cmd_sub_ = peer_->create_subscription<Twist>("/test/cmd", 100, [this](const Twist& msg) {
            last_command_ = msg.linear.x;
            ++commands_;
        });
        ASSERT_TRUE(WaitFor([&]() { return cmd_sub_->get_publisher_count() > 0; }));
        ASSERT_EQ(runner_->activate().label(), "active") << runner_->GetLastError();
        spinner_ = std::make_unique<Spinner>(std::vector{runner_->get_node_base_interface(),
                                                         peer_->get_node_base_interface()});
        ASSERT_TRUE(WaitFor([&]() { return pose_pub_->get_subscription_count() > 0; }));
    }

    void PublishPose(double x, rclcpp::Duration age) {
        PoseStamped msg;
        msg.header.stamp = peer_->now() - age;
        msg.pose.position.x = x;
        pose_pub_->publish(msg);
    }

    std::shared_ptr<ros::SkillRunnerNode> runner_;
    rclcpp::Node::SharedPtr peer_;
    rclcpp::Publisher<PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
    std::unique_ptr<Spinner> spinner_;
    std::atomic<double> last_command_{0.0};
    std::atomic<int> commands_{0};
};

TEST_F(SkillPreflightTest, MessagesWithAWrongTimestampAreDiscarded) {
    LaunchPose(PoseSkill(", max_age_ms: 400", "", "safety: {input_timeout_ms: 500}\n"));
    PublishPose(1.0, 0s);
    ASSERT_TRUE(WaitFor([&]() { return last_command_ == 1.0; }));

    PublishPose(2.0, 5s);  // Late
    PublishPose(3.0, -5s); // From the future
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(commands_, 1);

    // Late data does not count as input: the robot is stopped, and the reason is reported
    EXPECT_TRUE(WaitFor([&]() { PublishPose(2.0, 5s); std::this_thread::sleep_for(10ms);
                                return runner_->get_current_state().label() == "inactive"; }));
    EXPECT_NE(runner_->GetFault().find("discarded because of max_age_ms"), std::string::npos) << runner_->GetFault();
    EXPECT_TRUE(WaitFor([&]() { return last_command_ == 0.0; }));
}

TEST_F(SkillPreflightTest, CommandsComputedTooSlowlyAreDiscarded) {
    const std::string parameters = "parameters: {controller.DELAY_MS: 300}\n";
    LaunchPose(PoseSkill("", ", max_age_ms: 100", parameters));
    PublishPose(1.0, 0s);
    ASSERT_TRUE(WaitFor([&]() {
        return runner_->GetGraph().GetTelemetry().nodes.at("controller").execution_count == 1;
    }));
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(commands_, 0);
}

TEST_F(SkillPreflightTest, MaxAgeNeedsATimestamp) {
    auto skill = Bindings();
    const std::string from = "std_msgs/msg/Float64";
    skill.insert(skill.find(from) + from.size(), ", max_age_ms: 100");
    runner_ = MakeRunner(skill, kPipeline);
    EXPECT_EQ(runner_->configure().label(), "unconfigured");
    EXPECT_NE(runner_->GetLastError().find("max_age_ms"), std::string::npos) << runner_->GetLastError();
}

TEST_F(SkillPreflightTest, IncompatibleQosPreventsActivation) {
    Configure(Bindings()); // Asks for reliable delivery
    const auto best_effort = peer_->create_publisher<Float64>("/test/speed", rclcpp::QoS(10).best_effort());
    ASSERT_TRUE(WaitFor([&]() { return runner_->count_publishers("/test/speed") == 1; }));
    EXPECT_EQ(runner_->activate().label(), "inactive");
    EXPECT_NE(runner_->GetLastError().find("/test/speed"), std::string::npos) << runner_->GetLastError();
    EXPECT_NE(runner_->GetLastError().find("incompatible QoS"), std::string::npos) << runner_->GetLastError();

    // One usable publisher is enough
    const auto reliable = peer_->create_publisher<Float64>("/test/speed", 10);
    ASSERT_TRUE(WaitFor([&]() { return runner_->count_publishers("/test/speed") == 2; }));
    EXPECT_EQ(runner_->activate().label(), "active") << runner_->GetLastError();
}

TEST_F(SkillPreflightTest, WrongMessageTypePreventsActivation) {
    Configure(Bindings());
    // As another process would: one DDS participant cannot use two types for a topic
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    const auto robot_node = std::make_shared<rclcpp::Node>("robot", rclcpp::NodeOptions().context(context));
    const auto robot = robot_node->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/test/cmd", 10, [](const geometry_msgs::msg::TwistStamped&) {});
    ASSERT_TRUE(WaitFor([&]() { return runner_->count_subscribers("/test/cmd") == 1; }));
    EXPECT_EQ(runner_->activate().label(), "inactive");
    EXPECT_NE(runner_->GetLastError().find("TwistStamped"), std::string::npos) << runner_->GetLastError();
}

TEST_F(SkillPreflightTest, IncompatiblePublisherFoundLaterExplainsTheFault) {
    Configure(Bindings() + "safety: {input_timeout_ms: 100, startup_timeout_ms: 1000}\n");
    ASSERT_EQ(runner_->activate().label(), "active");
    spinner_ = std::make_unique<Spinner>(std::vector{runner_->get_node_base_interface()});
    const auto best_effort = peer_->create_publisher<Float64>("/test/speed", rclcpp::QoS(10).best_effort());
    EXPECT_TRUE(WaitFor([&]() { return runner_->get_current_state().label() == "inactive"; }));
    EXPECT_NE(runner_->GetFault().find("incompatible QoS"), std::string::npos) << runner_->GetFault();
}

TEST_F(SkillPreflightTest, RequiredTransformMustExist) {
    Configure(Bindings() + "required_transforms: [{from: camera, to: base_link}]\n"
                           "safety: {transform_timeout_ms: 2000}\n");
    tf2_ros::StaticTransformBroadcaster broadcaster(peer_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = "other_camera";
    tf.transform.rotation.w = 1.0;
    broadcaster.sendTransform(tf);
    EXPECT_EQ(runner_->activate().label(), "inactive");
    EXPECT_NE(runner_->GetLastError().find("'camera'"), std::string::npos) << runner_->GetLastError();

    // Published while the skill is waiting for it
    std::thread later([&]() {
        std::this_thread::sleep_for(200ms);
        tf.child_frame_id = "camera";
        broadcaster.sendTransform(tf);
    });
    EXPECT_EQ(runner_->activate().label(), "active") << runner_->GetLastError();
    later.join();
}
