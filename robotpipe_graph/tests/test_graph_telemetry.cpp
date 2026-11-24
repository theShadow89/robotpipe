#include <gtest/gtest.h>
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_exporter.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include <thread>
#include <chrono>

using namespace robotpipe::core;
using namespace robotpipe::graph;

namespace {

class DummyWorkCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<int>("OUT");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<int>("OFFSET", true);
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        offset_ = 0;
        if (ctx->HasSidePacket("OFFSET")) {
            offset_ = ctx->SidePacket("OFFSET").Get<int>();
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        // Simulate a small, measurable computational workload (approx 100 us)
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        int val = ctx->Input("IN").Get<int>();
        return ctx->Output("OUT", Packet::MakeCopy(val + offset_, ctx->InputTimestamp()));
    }

private:
    int offset_{0};
};

} // namespace

TEST(GraphTelemetryTest, NodeAndStreamTelemetryTracking) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("input_stream", 5, OverflowPolicy::kDropOldest).ok());
    ASSERT_TRUE(graph.AddStream("output_stream", 5, OverflowPolicy::kDropOldest).ok());

    auto node = std::make_unique<GraphNode>(
        "worker_node", std::make_unique<DummyWorkCalculator>(), std::make_unique<PassThroughHandler>(), "DummyWorkCalculator");
    node->ConnectInput("IN", "input_stream");
    node->ConnectOutput("OUT", "output_stream");
    node->SetSidePacket("OFFSET", Packet::MakeCopy(10, Timestamp::Unset()));

    ASSERT_TRUE(graph.AddNode(std::move(node)).ok());
    ASSERT_TRUE(graph.Open().ok());

    // Before execution
    auto initial_telemetry = graph.GetTelemetry();
    EXPECT_TRUE(initial_telemetry.is_open);
    EXPECT_FALSE(initial_telemetry.is_running);
    EXPECT_EQ(initial_telemetry.total_node_executions, 0u);
    ASSERT_TRUE(initial_telemetry.nodes.contains("worker_node"));
    EXPECT_EQ(initial_telemetry.nodes["worker_node"].execution_count, 0u);

    // Step 1: Push input at t=1000ns
    Timestamp t1 = Timestamp::FromNanoseconds(1000);
    ASSERT_TRUE(graph.PushInput("input_stream", Packet::MakeCopy(5, t1)).ok());
    EXPECT_TRUE(graph.Step());

    auto t_after_step1 = graph.GetTelemetry();
    EXPECT_EQ(t_after_step1.total_node_executions, 1u);
    const auto& node_t = t_after_step1.nodes["worker_node"];
    EXPECT_EQ(node_t.execution_count, 1u);
    EXPECT_EQ(node_t.calculator_type, "DummyWorkCalculator");
    EXPECT_EQ(node_t.last_input_timestamp, t1);
    EXPECT_GT(node_t.last_execution_time_ns, 0u);
    EXPECT_EQ(node_t.min_execution_time_ns, node_t.max_execution_time_ns);
    EXPECT_GT(node_t.MeanExecutionTimeUs(), 0.0);

    // Check output stream
    Packet out;
    EXPECT_TRUE(graph.PopOutput("output_stream", out, std::chrono::milliseconds(50)));
    EXPECT_EQ(out.Get<int>(), 15);

    // Step 2: Push input at t=2000ns
    Timestamp t2 = Timestamp::FromNanoseconds(2000);
    ASSERT_TRUE(graph.PushInput("input_stream", Packet::MakeCopy(20, t2)).ok());
    EXPECT_TRUE(graph.Step());

    auto t_after_step2 = graph.GetTelemetry();
    EXPECT_EQ(t_after_step2.total_node_executions, 2u);
    EXPECT_EQ(t_after_step2.nodes["worker_node"].execution_count, 2u);
    EXPECT_EQ(t_after_step2.nodes["worker_node"].last_input_timestamp, t2);

    // Test ResetTelemetry
    graph.ResetTelemetry();
    auto t_reset = graph.GetTelemetry();
    EXPECT_EQ(t_reset.total_node_executions, 0u);
    EXPECT_EQ(t_reset.nodes["worker_node"].execution_count, 0u);
    EXPECT_EQ(t_reset.nodes["worker_node"].total_execution_time_ns, 0u);
}

TEST(GraphTelemetryTest, StreamDropTelemetry) {
    Graph graph;
    // Capacity = 2, policy = DropOldest
    ASSERT_TRUE(graph.AddStream("buffer_stream", 2, OverflowPolicy::kDropOldest).ok());

    // Push 4 packets -> 2 should be dropped
    ASSERT_TRUE(graph.PushInput("buffer_stream", Packet::MakeCopy(1, Timestamp::FromNanoseconds(1))).ok());
    ASSERT_TRUE(graph.PushInput("buffer_stream", Packet::MakeCopy(2, Timestamp::FromNanoseconds(2))).ok());
    ASSERT_TRUE(graph.PushInput("buffer_stream", Packet::MakeCopy(3, Timestamp::FromNanoseconds(3))).ok());
    ASSERT_TRUE(graph.PushInput("buffer_stream", Packet::MakeCopy(4, Timestamp::FromNanoseconds(4))).ok());

    auto telemetry = graph.GetTelemetry();
    ASSERT_TRUE(telemetry.streams.contains("buffer_stream"));
    const auto& st = telemetry.streams["buffer_stream"];
    EXPECT_EQ(st.current_size, 2u);
    EXPECT_EQ(st.max_capacity, 2u);
    EXPECT_EQ(st.dropped_count, 2u);
    EXPECT_EQ(st.PolicyString(), "DropOldest");
}

TEST(GraphTelemetryTest, ExportToDot) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("cam_stream", 10, OverflowPolicy::kDropOldest).ok());
    ASSERT_TRUE(graph.AddStream("cmd_stream", 5, OverflowPolicy::kBlock).ok());

    auto node = std::make_unique<GraphNode>(
        "servoing", std::make_unique<DummyWorkCalculator>(), std::make_unique<PassThroughHandler>(), "VisualServoingCalculator");
    node->ConnectInput("IN", "cam_stream");
    node->ConnectOutput("OUT", "cmd_stream");
    node->SetSidePacket("OFFSET", Packet::MakeCopy(42, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(node)).ok());

    // 1. Basic DOT export
    GraphExportOptions opts;
    opts.graph_name = "SkillPipeline";
    opts.include_telemetry = false;
    opts.include_side_packets = true;

    std::string dot = graph.ToDot(opts);
    EXPECT_NE(dot.find("digraph SkillPipeline {"), std::string::npos);
    EXPECT_NE(dot.find("\"node_servoing\""), std::string::npos);
    EXPECT_NE(dot.find("VisualServoingCalculator"), std::string::npos);
    EXPECT_NE(dot.find("\"stream_cam_stream\""), std::string::npos);
    EXPECT_NE(dot.find("\"stream_cmd_stream\""), std::string::npos);
    EXPECT_NE(dot.find("\"stream_cam_stream\" -> \"node_servoing\" [label=\"IN\"];"), std::string::npos);
    EXPECT_NE(dot.find("\"node_servoing\" -> \"stream_cmd_stream\" [label=\"OUT\"];"), std::string::npos);

    // 2. DOT export with telemetry
    ASSERT_TRUE(graph.Open().ok());
    ASSERT_TRUE(graph.PushInput("cam_stream", Packet::MakeCopy(1, Timestamp::FromNanoseconds(100))).ok());
    EXPECT_TRUE(graph.Step());

    opts.include_telemetry = true;
    std::string dot_with_telemetry = graph.ToDot(opts);
    EXPECT_NE(dot_with_telemetry.find("1 runs"), std::string::npos);
    EXPECT_NE(dot_with_telemetry.find("us"), std::string::npos);
}

TEST(GraphTelemetryTest, ExportToMermaid) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("raw_img", 10, OverflowPolicy::kDropOldest).ok());
    ASSERT_TRUE(graph.AddStream("filtered_img", 10, OverflowPolicy::kDropOldest).ok());

    auto node = std::make_unique<GraphNode>(
        "filter_node", std::make_unique<DummyWorkCalculator>(), std::make_unique<PassThroughHandler>(), "FilterCalculator");
    node->ConnectInput("IN", "raw_img");
    node->ConnectOutput("OUT", "filtered_img");
    ASSERT_TRUE(graph.AddNode(std::move(node)).ok());

    // 1. Basic Mermaid export
    GraphExportOptions opts;
    opts.rankdir = "LR";
    opts.include_telemetry = false;

    std::string mermaid = graph.ToMermaid(opts);
    EXPECT_NE(mermaid.find("flowchart LR"), std::string::npos);
    EXPECT_NE(mermaid.find("subgraph Nodes"), std::string::npos);
    EXPECT_NE(mermaid.find("subgraph Streams"), std::string::npos);
    EXPECT_NE(mermaid.find("node_filter_node[\"filter_node<br/><i>(FilterCalculator)</i>\"]"), std::string::npos);
    EXPECT_NE(mermaid.find("stream_raw_img -->|\"IN\"| node_filter_node"), std::string::npos);
    EXPECT_NE(mermaid.find("node_filter_node -->|\"OUT\"| stream_filtered_img"), std::string::npos);

    // 2. Mermaid export with telemetry
    ASSERT_TRUE(graph.Open().ok());
    ASSERT_TRUE(graph.PushInput("raw_img", Packet::MakeCopy(10, Timestamp::FromNanoseconds(500))).ok());
    EXPECT_TRUE(graph.Step());

    opts.include_telemetry = true;
    std::string mermaid_with_telemetry = graph.ToMermaid(opts);
    EXPECT_NE(mermaid_with_telemetry.find("1 runs"), std::string::npos);
    EXPECT_NE(mermaid_with_telemetry.find("µs"), std::string::npos);
}
