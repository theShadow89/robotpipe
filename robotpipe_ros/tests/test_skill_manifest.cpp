#include "skill_test_utils.hpp"
#include "robotpipe/ros/skill_action_bridge.hpp"
#include <future>

using namespace skill_test;
using robotpipe::ros::SkillManifest;
using robotpipe::ros::SkillManifestLoader;

class SkillManifestTest : public SkillTest {
protected:
    // Error reported by configure(), or "" on success
    std::string Configure(const std::string& skill, const std::string& pipeline = kPipeline,
                          std::vector<rclcpp::Parameter> params = {}) {
        runner_ = MakeRunner(skill, pipeline, std::move(params));
        return runner_->configure().label() == "inactive" ? "" : runner_->GetLastError();
    }

    double Gain() {
        return runner_->GetGraph().GetNode("controller")->GetSidePackets().at("GAIN").Get<double>();
    }

    std::shared_ptr<robotpipe::ros::SkillRunnerNode> runner_;
};

TEST_F(SkillManifestTest, ParsesEverySection) {
    SkillManifest m;
    const auto status = SkillManifestLoader::LoadString(Bindings("safe_stop_value: zero, command_timeout_ms: 200") + R"(
version: "2.0"
libraries: [my_skill, ./lib/custom.so]
parameters: {controller.GAIN: 2, NAME: "7"}
safety: {input_timeout_ms: 500, sync_stall_timeout_ms: 800, diagnostics_rate_hz: 5}
action: {name: go, feedback_stream: err, timeout_ms: 1000}
)", m, "/skills/test");
    ASSERT_TRUE(status.ok()) << status.ToString();
    EXPECT_FALSE(m.is_legacy);
    EXPECT_EQ(m.skill_name, "TestSkill");
    EXPECT_EQ(m.version, "2.0");
    EXPECT_EQ(m.pipeline_path, "/skills/test/pipeline.yaml");
    EXPECT_EQ(m.libraries, (std::vector<std::string>{"libmy_skill.so", "/skills/test/lib/custom.so"}));
    EXPECT_EQ(m.parameters.at("controller.GAIN").Get<int>(), 2);
    EXPECT_EQ(m.parameters.at("NAME").Get<std::string>(), "7");
    ASSERT_EQ(m.sources.size(), 1u);
    EXPECT_TRUE(m.sources[0].required);
    ASSERT_EQ(m.sinks.size(), 1u);
    EXPECT_TRUE(m.sinks[0].safe_stop);
    EXPECT_EQ(m.sinks[0].command_timeout_ms, 200);
    EXPECT_EQ(m.safety.input_timeout_ms, 500);
    EXPECT_EQ(m.safety.startup_timeout_ms, 10000);
    EXPECT_EQ(m.safety.sync_stall_timeout_ms, 800);
    ASSERT_TRUE(m.action.has_value());
    EXPECT_EQ(m.action->feedback_stream, "err");
}

TEST_F(SkillManifestTest, RejectsInvalidManifests) {
    const std::vector<std::pair<std::string, std::string>> cases = {
        {Bindings() + "saftey: {input_timeout_ms: 5}\n", "saftey"},
        {Bindings() + "safety: {input_timeout_ms: -5}\n", "input_timeout_ms"},
        {Bindings() + "safety: {startup_timeout_ms: -5}\n", "startup_timeout_ms"},
        {Bindings("safe_stop_value: 3"), "safe_stop_value"},
        {Bindings("command_timeout_ms: 100"), "requires 'safe_stop_value'"},
        {Bindings("qos: reliable"), "qos"},
        {Bindings("max_age_ms: -1"), "max_age_ms"},
        {Bindings() + "required_transforms: [{from: camera}]\n", "'to'"},
        {"skill_name: X\nros_bindings: {}\n", "pipeline"},
        {"pipeline: p.yaml\nstreams: []\n", "belong"},
    };
    for (const auto& [yaml, expected] : cases) {
        SkillManifest m;
        const auto status = SkillManifestLoader::LoadString(yaml, m);
        EXPECT_FALSE(status.ok()) << yaml;
        EXPECT_NE(status.ToString().find(expected), std::string::npos) << status.ToString();
    }
}

TEST_F(SkillManifestTest, ResolvesInstalledSkill) {
    const auto index = dir_ / "share/ament_index/resource_index/robotpipe_skills";
    std::filesystem::create_directories(index);
    std::ofstream(index / "my_pkg") << "reach share/my_pkg/reach/skill.yaml\n";
    std::ofstream(index / "single_pkg") << "";
    const char* old = std::getenv("AMENT_PREFIX_PATH");
    const std::string saved = old ? old : "";
    ::setenv("AMENT_PREFIX_PATH", (dir_.string() + ":" + saved).c_str(), 1);

    std::string path;
    EXPECT_TRUE(SkillManifestLoader::Resolve("my_pkg/reach", path).ok());
    EXPECT_EQ(path, (dir_ / "share/my_pkg/reach/skill.yaml").string());
    EXPECT_FALSE(SkillManifestLoader::Resolve("my_pkg/other", path).ok());
    EXPECT_TRUE(SkillManifestLoader::Resolve("single_pkg/any", path).ok());
    EXPECT_EQ(path, (dir_ / "share/single_pkg/skill.yaml").string());
    EXPECT_FALSE(SkillManifestLoader::Resolve("missing_pkg/any", path).ok());

    ::setenv("AMENT_PREFIX_PATH", saved.c_str(), 1);
}

TEST_F(SkillManifestTest, ParametersReachTheCalculator) {
    const auto skill = Bindings() + "parameters: {controller.GAIN: 2}\n";
    ASSERT_EQ(Configure(skill), "");
    EXPECT_DOUBLE_EQ(Gain(), 2.0);

    ASSERT_EQ(Configure(skill, kPipeline, {rclcpp::Parameter("skill_parameters.controller.GAIN", 3.5)}), "");
    EXPECT_DOUBLE_EQ(Gain(), 3.5);

    // Changed at runtime, applied by the next configure()
    ASSERT_TRUE(runner_->set_parameter(rclcpp::Parameter("skill_parameters.controller.GAIN", 4)).successful);
    ASSERT_EQ(runner_->cleanup().label(), "unconfigured");
    ASSERT_EQ(runner_->configure().label(), "inactive") << runner_->GetLastError();
    EXPECT_DOUBLE_EQ(Gain(), 4.0);
}

TEST_F(SkillManifestTest, ConfigureFailsFastNamingTheProblem) {
    auto replace = [](std::string text, const std::string& from, const std::string& to) {
        return text.replace(text.find(from), from.size(), to);
    };
    EXPECT_NE(Configure(replace(Bindings(), "std_msgs/msg/Float64", "foo_msgs/msg/Bar")).find("foo_msgs/msg/Bar"),
              std::string::npos);
    EXPECT_NE(Configure(replace(Bindings(), "stream: cmd", "stream: nope")).find("'nope'"), std::string::npos);
    EXPECT_NE(Configure(replace(Bindings(), "std_msgs/msg/Float64", "sensor_msgs/msg/Imu")).find("Type mismatch"),
              std::string::npos);
    EXPECT_NE(Configure(Bindings() + "parameters: {controller.GIAN: 2}\n").find("controller.GIAN"),
              std::string::npos);
    EXPECT_NE(Configure(Bindings() + "parameters: {controller.GAIN: fast}\n").find("GAIN"), std::string::npos);
    EXPECT_NE(Configure(Bindings() + "libraries: [does_not_exist]\n").find("libdoes_not_exist.so"),
              std::string::npos);
    EXPECT_NE(Configure(Bindings() + "action: {feedback_stream: cmd}\n").find("action feedback"), std::string::npos);
}

TEST_F(SkillManifestTest, LegacySingleFileStillWorks) {
    ASSERT_EQ(Configure(std::string("skill_name: Old\n") + kPipeline), "");
    EXPECT_TRUE(runner_->GetManifest().is_legacy);
    EXPECT_EQ(runner_->GetGraph().NodeCount(), 1u);
}

// Two consecutive goals: each uses its own parameters and the second one finds the skill
// restarted with defaults restored.
TEST_F(SkillManifestTest, EachGoalUsesItsOwnParameters) {
    runner_ = MakeRunner(Bindings() + "parameters: {controller.GAIN: 2}\n", kPipeline);
    robotpipe::ros::ActionBridgeOptions options;
    options.action_name = "test_goal_parameters";
    options.feedback_stream_name = "cmd";
    options.feedback_rate_hz = 100.0;
    options.timeout = 3000ms;
    robotpipe::ros::SkillActionBridge bridge(runner_.get(), options);
    std::atomic<double> observed{0.0};
    bridge.SetTerminationEvaluator([&](const auto& packet, double, bool& success, std::string& message) {
        if (packet.IsEmpty()) return false;
        observed = packet.template Get<geometry_msgs::msg::Twist>().linear.x;
        success = true;
        message = "done";
        return true;
    });

    using robotpipe::ros::ExecuteSkill;
    auto client_node = std::make_shared<rclcpp::Node>("test_goal_client");
    auto client = rclcpp_action::create_client<ExecuteSkill>(client_node, options.action_name);
    auto pub = client_node->create_publisher<std_msgs::msg::Float64>("/test/speed", 10);
    auto timer = client_node->create_wall_timer(10ms, [&]() {
        std_msgs::msg::Float64 msg;
        msg.data = 1.0;
        pub->publish(msg);
    });
    Spinner spinner({runner_->get_node_base_interface(), client_node->get_node_base_interface()});
    ASSERT_TRUE(client->wait_for_action_server(3s));

    auto run = [&](std::vector<std::string> keys, std::vector<std::string> values) {
        ExecuteSkill::Goal goal;
        goal.side_packet_keys = std::move(keys);
        goal.side_packet_values = std::move(values);
        auto handle_future = client->async_send_goal(goal);
        EXPECT_EQ(handle_future.wait_for(3s), std::future_status::ready);
        auto handle = handle_future.get();
        if (!handle) return std::string("rejected");
        auto result_future = client->async_get_result(handle);
        EXPECT_EQ(result_future.wait_for(5s), std::future_status::ready);
        return result_future.get().result->message;
    };

    EXPECT_NE(run({"controller/GAIN"}, {"5"}).find("done (skill_execution_id: "), std::string::npos);
    EXPECT_DOUBLE_EQ(observed, 5.0);
    EXPECT_NE(run({"controller.GAIN"}, {"7.5"}).find("done"), std::string::npos);
    EXPECT_DOUBLE_EQ(observed, 7.5);
    EXPECT_NE(run({}, {}).find("done"), std::string::npos);
    EXPECT_DOUBLE_EQ(observed, 2.0);
    EXPECT_NE(run({"controller/GIAN"}, {"1"}).find("controller.GIAN"), std::string::npos);
    EXPECT_EQ(run({"controller/GAIN"}, {}), "rejected");
}
