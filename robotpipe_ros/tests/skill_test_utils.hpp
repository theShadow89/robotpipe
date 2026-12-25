#pragma once

#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/ros/skill_runner_node.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>

namespace skill_test {

using namespace robotpipe;
using namespace std::chrono_literals;

// CMD.linear.x = SPEED * GAIN for each SPEED; the optional REF only adds a sync input
class SpeedCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* c) override {
        if (auto s = c->AddInput<std_msgs::msg::Float64>("SPEED"); !s.ok()) return s;
        if (auto s = c->AddInput<std_msgs::msg::Float64>("REF", true); !s.ok()) return s;
        if (auto s = c->AddOutput<geometry_msgs::msg::Twist>("CMD"); !s.ok()) return s;
        return c->AddSidePacket<double>("GAIN", true);
    }
    core::Status Open(core::CalculatorContext* ctx) override {
        gain_ = ctx->HasSidePacket("GAIN") ? ctx->SidePacket("GAIN").Get<double>() : 1.0;
        return core::Status::Ok();
    }
    core::Status Process(core::CalculatorContext* ctx) override {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = gain_ * ctx->Input("SPEED").Get<std_msgs::msg::Float64>().data;
        return ctx->Output("CMD", core::Packet::MakeCopy(cmd, ctx->InputTimestamp()));
    }

private:
    double gain_{1.0};
};
ROBOTPIPE_REGISTER_CALCULATOR("TestSpeedCalculator", SpeedCalculator);

inline const char* kPipeline = R"(
streams:
  - {name: speed}
  - {name: ref}
  - {name: cmd}
nodes:
  - id: controller
    calculator: TestSpeedCalculator
    inputs: {SPEED: speed}
    outputs: {CMD: cmd}
)";

// SPEED and REF must match in time
inline const char* kSyncPipeline = R"(
streams:
  - {name: speed}
  - {name: ref}
  - {name: cmd}
nodes:
  - id: controller
    calculator: TestSpeedCalculator
    inputs: {SPEED: speed, REF: ref}
    outputs: {CMD: cmd}
    sync_policy: ExactTimeSync
)";

inline std::string Bindings(const std::string& sink_extra = "safe_stop_value: zero") {
    return R"(
skill_name: TestSkill
pipeline: pipeline.yaml
ros_bindings:
  sources:
    - {stream: speed, topic: /test/speed, msg_type: std_msgs/msg/Float64}
  sinks:
    - {stream: cmd, topic: /test/cmd, msg_type: geometry_msgs/msg/Twist, )" + sink_extra + "}\n";
}

class SkillTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        dir_ = std::filesystem::temp_directory_path() /
               ("robotpipe_skill_test_" + std::to_string(::getpid()));
        std::filesystem::create_directories(dir_);
    }
    void TearDown() override { std::filesystem::remove_all(dir_); }

    std::string Write(const std::string& name, const std::string& content) const {
        std::ofstream(dir_ / name) << content;
        return (dir_ / name).string();
    }

    std::shared_ptr<ros::SkillRunnerNode> MakeRunner(const std::string& skill, const std::string& pipeline,
                                                     std::vector<rclcpp::Parameter> params = {}) const {
        Write("pipeline.yaml", pipeline);
        params.emplace_back("skill_yaml_path", Write("skill.yaml", skill));
        return std::make_shared<ros::SkillRunnerNode>("test_runner",
                                                      rclcpp::NodeOptions().parameter_overrides(params));
    }

    std::filesystem::path dir_;
};

// Spins a set of nodes until destruction
class Spinner {
public:
    explicit Spinner(std::vector<rclcpp::node_interfaces::NodeBaseInterface::SharedPtr> nodes) {
        for (auto& node : nodes) executor_.add_node(node);
        thread_ = std::thread([this]() { executor_.spin(); });
    }
    ~Spinner() {
        executor_.cancel();
        thread_.join();
    }

private:
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread thread_;
};

template <typename Predicate>
bool WaitFor(Predicate predicate, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate()) {
        if (std::chrono::steady_clock::now() > deadline) return false;
        std::this_thread::sleep_for(5ms);
    }
    return true;
}

} // namespace skill_test
