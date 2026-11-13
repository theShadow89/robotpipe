#include <gtest/gtest.h>
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/skills/register_skills.hpp"
#include <geometry_msgs/msg/twist.hpp>

using namespace robotpipe::core;
using namespace robotpipe::graph;

TEST(VisualServoingSkillTest, EndToEndPipelineConvergence) {
    // Explicitly ensure builtin skills are registered in the registry
    robotpipe::skills::RegisterBuiltinSkills();

    // 1. Load skill topology from YAML
    std::string config_path = "/workspaces/robotpipe/robotpipe_skills/config/visual_servoing_skill.yaml";
    Graph graph;
    auto status = YamlParser::ParseFile(config_path, graph);
    ASSERT_TRUE(status.ok()) << status.message();

    EXPECT_EQ(graph.StreamCount(), 5);
    EXPECT_EQ(graph.NodeCount(), 3);

    // 2. Open and launch asynchronous workers
    ASSERT_TRUE(graph.Start(2).ok());
    EXPECT_TRUE(graph.IsRunning());

    // 3. Stream 30 consecutive camera frames concurrently
    constexpr int num_frames = 30;
    std::thread producer([&]() {
        for (int frame = 1; frame <= num_frames; ++frame) {
            Timestamp ts = Timestamp::FromMilliseconds(frame * 33);
            graph.PushInput("camera_frames", Packet::Make<int>(ts, frame));
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    // 4. Verify outputs are computed and control loop converges
    double initial_vx = 0.0;
    double final_vx = 0.0;
    double initial_error = 0.0;
    double final_error = 0.0;

    for (int frame = 1; frame <= num_frames; ++frame) {
        Packet twist_pkt;
        ASSERT_TRUE(graph.PopOutput("robot_cmd_vel", twist_pkt, std::chrono::seconds(2)))
            << "Failed to pop cmd_vel for frame " << frame;

        const auto& twist = twist_pkt.Get<geometry_msgs::msg::Twist>();

        Packet error_pkt;
        ASSERT_TRUE(graph.PopOutput("telemetry_error", error_pkt, std::chrono::seconds(2)))
            << "Failed to pop error for frame " << frame;

        double dist_error = error_pkt.Get<double>();

        if (frame == 1) {
            initial_vx = twist.linear.x;
            initial_error = dist_error;
        } else if (frame == num_frames) {
            final_vx = twist.linear.x;
            final_error = dist_error;
        }

        // Verify timestamp propagation through the 3-node dataflow pipeline
        EXPECT_EQ(twist_pkt.GetTimestamp(), Timestamp::FromMilliseconds(frame * 33));
    }

    producer.join();

    // Object starts far and moves closer, so velocity and error must be valid
    EXPECT_GT(initial_vx, 0.0);
    EXPECT_GT(initial_error, 0.0);
    EXPECT_LE(final_vx, initial_vx);
    EXPECT_LE(final_error, initial_error);

    // Stop graph cleanly
    graph.Stop();
    EXPECT_FALSE(graph.IsRunning());
}
