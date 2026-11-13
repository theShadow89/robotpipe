#include <gtest/gtest.h>
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/skills/register_skills.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <chrono>
#include <vector>
#include <numeric>
#include <cmath>
#include <iostream>

using namespace robotpipe::core;
using namespace robotpipe::graph;

TEST(BenchmarkTest, PipelineLatencyAndJitter) {
    robotpipe::skills::RegisterBuiltinSkills();

    std::string config_path = "/workspaces/robotpipe/robotpipe_skills/config/visual_servoing_skill.yaml";
    Graph graph;
    ASSERT_TRUE(YamlParser::ParseFile(config_path, graph).ok());

    ASSERT_TRUE(graph.Start(2).ok());

    constexpr int kIterations = 500;
    std::vector<double> latencies_us;
    latencies_us.reserve(kIterations);

    // Warm-up run (10 packets)
    for (int i = 0; i < 10; ++i) {
        graph.PushInput("camera_frames", Packet::Make<int>(Timestamp::FromMilliseconds(i), i));
        Packet dummy_twist, dummy_err;
        graph.PopOutput("robot_cmd_vel", dummy_twist, std::chrono::seconds(1));
        graph.PopOutput("telemetry_error", dummy_err, std::chrono::seconds(1));
    }

    // Benchmark loop
    auto start_total = std::chrono::steady_clock::now();

    for (int i = 0; i < kIterations; ++i) {
        auto t_start = std::chrono::steady_clock::now();

        Timestamp ts = Timestamp::FromMilliseconds(i * 10);
        graph.PushInput("camera_frames", Packet::Make<int>(ts, i));

        Packet twist_pkt;
        Packet error_pkt;
        bool got_twist = graph.PopOutput("robot_cmd_vel", twist_pkt, std::chrono::seconds(1));
        bool got_err = graph.PopOutput("telemetry_error", error_pkt, std::chrono::seconds(1));

        auto t_end = std::chrono::steady_clock::now();

        ASSERT_TRUE(got_twist && got_err);

        double latency_us = std::chrono::duration<double, std::micro>(t_end - t_start).count();
        latencies_us.push_back(latency_us);
    }

    auto end_total = std::chrono::steady_clock::now();
    double total_time_sec = std::chrono::duration<double>(end_total - start_total).count();

    graph.Stop();

    // Statistical calculations
    double sum = std::accumulate(latencies_us.begin(), latencies_us.end(), 0.0);
    double mean_us = sum / kIterations;

    double sq_sum = 0.0;
    double min_us = latencies_us[0];
    double max_us = latencies_us[0];

    for (double lat : latencies_us) {
        sq_sum += (lat - mean_us) * (lat - mean_us);
        if (lat < min_us) min_us = lat;
        if (lat > max_us) max_us = lat;
    }

    double jitter_stddev_us = std::sqrt(sq_sum / kIterations);
    double throughput_hz = kIterations / total_time_sec;

    std::cout << "\n=======================================================\n"
              << "       ROBOTPIPE DATAFLOW BENCHMARK REPORT             \n"
              << "=======================================================\n"
              << "  Total Samples:        " << kIterations << " frames\n"
              << "  Throughput:           " << throughput_hz << " Hz\n"
              << "  Mean End-to-End Lat:  " << mean_us << " us (" << mean_us / 1000.0 << " ms)\n"
              << "  Min Latency:          " << min_us << " us\n"
              << "  Max Latency:          " << max_us << " us\n"
              << "  Jitter (StdDev):      " << jitter_stddev_us << " us\n"
              << "=======================================================\n\n";

    // Strict performance assertions:
    // In-process multi-stage dataflow mean latency should be well under 1 millisecond (1000 us)
    EXPECT_LT(mean_us, 1000.0) << "Mean latency should be sub-millisecond in-process!";
    EXPECT_GT(throughput_hz, 1000.0) << "Throughput should exceed 1000 Hz!";
}
