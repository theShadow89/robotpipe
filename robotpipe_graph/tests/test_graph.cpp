#include <gtest/gtest.h>
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/core/pass_through_handler.hpp"

using namespace robotpipe::core;
using namespace robotpipe::graph;

// --- Test Calculators ---

class ScaleCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<int>("OUT");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<int>("SCALE", true);
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        if (ctx->HasSidePacket("SCALE")) {
            scale_ = ctx->SidePacket("SCALE").Get<int>();
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        int val = ctx->Input("IN").Get<int>();
        return ctx->Output("OUT", Packet::Make<int>(ctx->InputTimestamp(), val * scale_));
    }

private:
    int scale_{2};
};

class OffsetCalculator : public Calculator {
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
        if (ctx->HasSidePacket("OFFSET")) {
            offset_ = ctx->SidePacket("OFFSET").Get<int>();
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        int val = ctx->Input("IN").Get<int>();
        return ctx->Output("OUT", Packet::Make<int>(ctx->InputTimestamp(), val + offset_));
    }

private:
    int offset_{10};
};

ROBOTPIPE_REGISTER_CALCULATOR("ScaleCalculator", ScaleCalculator);
ROBOTPIPE_REGISTER_CALCULATOR("OffsetCalculator", OffsetCalculator);

// --- Unit Tests ---

TEST(CalculatorRegistryTest, RegistrationAndCreation) {
    auto& reg = CalculatorRegistry::Instance();
    EXPECT_TRUE(reg.Has("ScaleCalculator"));
    EXPECT_TRUE(reg.Has("OffsetCalculator"));
    EXPECT_FALSE(reg.Has("UnknownCalculator"));

    auto calc = reg.Create("ScaleCalculator");
    ASSERT_NE(calc, nullptr);

    CalculatorContract contract;
    EXPECT_TRUE(calc->InitContract(&contract).ok());
    EXPECT_TRUE(contract.HasInput("IN"));
    EXPECT_TRUE(contract.HasOutput("OUT"));
}

TEST(GraphValidatorTest, CycleDetection) {
    // Valid DAG: A -> B -> C
    std::vector<std::string> nodes = {"A", "B", "C"};
    std::unordered_map<std::string, std::vector<std::string>> valid_adj = {
        {"A", {"B"}},
        {"B", {"C"}}
    };
    EXPECT_TRUE(GraphValidator::CheckCycles(nodes, valid_adj).ok());

    // Cyclic Graph: A -> B -> C -> A
    std::unordered_map<std::string, std::vector<std::string>> cyclic_adj = {
        {"A", {"B"}},
        {"B", {"C"}},
        {"C", {"A"}}
    };
    EXPECT_FALSE(GraphValidator::CheckCycles(nodes, cyclic_adj).ok());
}

TEST(GraphTest, SynchronousPipelineExecution) {
    Graph graph;

    // Streams: raw_in -> inter_stream -> processed_out
    ASSERT_TRUE(graph.AddStream("raw_in").ok());
    ASSERT_TRUE(graph.AddStream("inter_stream").ok());
    ASSERT_TRUE(graph.AddStream("processed_out").ok());

    // Node 1: Scale (x * 3)
    auto node1 = std::make_unique<GraphNode>("node_scale",
                                             CalculatorRegistry::Instance().Create("ScaleCalculator"),
                                             std::make_unique<PassThroughHandler>());
    node1->ConnectInput("IN", "raw_in");
    node1->ConnectOutput("OUT", "inter_stream");
    node1->SetSidePacket("SCALE", Packet::Make<int>(Timestamp::Min(), 3));
    ASSERT_TRUE(graph.AddNode(std::move(node1)).ok());

    // Node 2: Offset (x + 100)
    auto node2 = std::make_unique<GraphNode>("node_offset",
                                             CalculatorRegistry::Instance().Create("OffsetCalculator"),
                                             std::make_unique<PassThroughHandler>());
    node2->ConnectInput("IN", "inter_stream");
    node2->ConnectOutput("OUT", "processed_out");
    node2->SetSidePacket("OFFSET", Packet::Make<int>(Timestamp::Min(), 100));
    ASSERT_TRUE(graph.AddNode(std::move(node2)).ok());

    ASSERT_TRUE(graph.Open().ok());

    // Push input: value = 10 at t = 100ms
    Timestamp t1 = Timestamp::FromMilliseconds(100);
    ASSERT_TRUE(graph.PushInput("raw_in", Packet::Make<int>(t1, 10)).ok());

    // Step 1: node1 processes (10 * 3 = 30) -> pushes to inter_stream
    EXPECT_TRUE(graph.Step());

    // Step 2: node2 processes (30 + 100 = 130) -> pushes to processed_out
    EXPECT_TRUE(graph.Step());

    // Pop final output
    Packet out_pkt;
    ASSERT_TRUE(graph.PopOutput("processed_out", out_pkt, std::chrono::milliseconds(50)));
    EXPECT_EQ(out_pkt.GetTimestamp(), t1);
    EXPECT_EQ(out_pkt.Get<int>(), 130);
}

TEST(GraphTest, AsynchronousMultiThreadedPipeline) {
    Graph graph;

    ASSERT_TRUE(graph.AddStream("input_stream", 50).ok());
    ASSERT_TRUE(graph.AddStream("inter_stream", 50).ok());
    ASSERT_TRUE(graph.AddStream("output_stream", 50).ok());

    auto node1 = std::make_unique<GraphNode>("scaler",
                                             CalculatorRegistry::Instance().Create("ScaleCalculator"),
                                             std::make_unique<PassThroughHandler>());
    node1->ConnectInput("IN", "input_stream");
    node1->ConnectOutput("OUT", "inter_stream");
    node1->SetSidePacket("SCALE", Packet::Make<int>(Timestamp::Min(), 2));
    ASSERT_TRUE(graph.AddNode(std::move(node1)).ok());

    auto node2 = std::make_unique<GraphNode>("offsetter",
                                             CalculatorRegistry::Instance().Create("OffsetCalculator"),
                                             std::make_unique<PassThroughHandler>());
    node2->ConnectInput("IN", "inter_stream");
    node2->ConnectOutput("OUT", "output_stream");
    node2->SetSidePacket("OFFSET", Packet::Make<int>(Timestamp::Min(), 5));
    ASSERT_TRUE(graph.AddNode(std::move(node2)).ok());

    // Start 2 asynchronous background worker threads
    ASSERT_TRUE(graph.Start(2).ok());
    EXPECT_TRUE(graph.IsRunning());

    // Push 5 packets asynchronously: value i at timestamp i * 10 ms
    for (int i = 1; i <= 5; ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(i * 10);
        ASSERT_TRUE(graph.PushInput("input_stream", Packet::Make<int>(ts, i)).ok());
    }

    // Expect: (i * 2) + 5
    // i=1 -> 7, i=2 -> 9, i=3 -> 11, i=4 -> 13, i=5 -> 15
    for (int i = 1; i <= 5; ++i) {
        Packet out;
        ASSERT_TRUE(graph.PopOutput("output_stream", out, std::chrono::seconds(1)));
        EXPECT_EQ(out.GetTimestamp(), Timestamp::FromMilliseconds(i * 10));
        EXPECT_EQ(out.Get<int>(), (i * 2) + 5);
    }

    graph.Stop();
    EXPECT_FALSE(graph.IsRunning());
}
