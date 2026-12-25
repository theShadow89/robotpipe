#include <gtest/gtest.h>
#include "robotpipe/core/latest_only_handler.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>

using namespace robotpipe::core;
using namespace robotpipe::graph;
using namespace std::chrono_literals;

namespace {

Packet P(int v) { return Packet::MakeCopy(v, Timestamp::FromNanoseconds(1000 + v)); }

// OUT = IN * GAIN. Throws on negative input.
class GainCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        if (auto s = contract->AddInput<int>("IN"); !s.ok()) return s;
        if (auto s = contract->AddOutput<double>("OUT"); !s.ok()) return s;
        return contract->AddSidePacket<double>("GAIN", true);
    }
    Status Open(CalculatorContext* ctx) override {
        gain_ = ctx->HasSidePacket("GAIN") ? ctx->SidePacket("GAIN").Get<double>() : 1.0;
        return Status::Ok();
    }
    Status Process(CalculatorContext* ctx) override {
        const int concurrent = ++running_;
        int seen = max_concurrent.load();
        while (concurrent > seen && !max_concurrent.compare_exchange_weak(seen, concurrent)) {}
        const int v = ctx->Input("IN").Get<int>();
        if (slow) std::this_thread::sleep_for(v % 2 ? 200us : 20us);
        --running_;
        if (v < 0) throw std::runtime_error("negative input");
        return ctx->Output("OUT", Packet::MakeCopy(v * gain_, ctx->InputTimestamp()));
    }

    static inline std::atomic<int> max_concurrent{0};
    static inline bool slow{false};

private:
    double gain_{1.0};
    std::atomic<int> running_{0};
};

void AddGain(Graph& g, const std::string& id, const std::string& in, const std::string& out) {
    auto node = std::make_unique<GraphNode>(id, std::make_unique<GainCalculator>());
    node->ConnectInput("IN", in);
    node->ConnectOutput("OUT", out);
    ASSERT_TRUE(g.AddNode(std::move(node)).ok());
}

double RunOnce(Graph& g, int v) {
    EXPECT_TRUE(g.Start(2).ok());
    EXPECT_TRUE(g.PushInput("a", P(v)).ok());
    Packet out;
    const bool received = g.PopOutput("b", out, 1000ms);
    g.Stop();
    EXPECT_TRUE(received);
    return received ? out.Get<double>() : -1.0;
}

} // namespace

TEST(GraphRuntimeTest, RestartsAfterStop) {
    Graph g;
    ASSERT_TRUE(g.AddStream("a").ok());
    ASSERT_TRUE(g.AddStream("b").ok());
    AddGain(g, "n", "a", "b");
    EXPECT_DOUBLE_EQ(RunOnce(g, 1), 1.0);
    EXPECT_DOUBLE_EQ(RunOnce(g, 2), 2.0);
}

TEST(GraphRuntimeTest, SubgraphRestartsAndUsesPerRunSidePackets) {
    auto inner = std::make_shared<Graph>();
    ASSERT_TRUE(inner->AddStream("in").ok());
    ASSERT_TRUE(inner->AddStream("out").ok());
    AddGain(*inner, "gain", "in", "out");

    Graph g;
    ASSERT_TRUE(g.AddStream("a").ok());
    ASSERT_TRUE(g.AddStream("b").ok());
    auto node = std::make_unique<GraphNode>("sub", std::make_unique<SubgraphCalculator>(
        inner, std::unordered_map<std::string, std::string>{{"IN", "in"}},
        std::unordered_map<std::string, std::string>{{"OUT", "out"}}));
    node->ConnectInput("IN", "a");
    node->ConnectOutput("OUT", "b");
    ASSERT_TRUE(g.AddNode(std::move(node)).ok());

    EXPECT_DOUBLE_EQ(RunOnce(g, 3), 3.0);
    ASSERT_TRUE(g.SetSidePacketOverride("sub", "gain.GAIN", Packet::MakeCopy(10.0, Timestamp::Min())).ok());
    EXPECT_DOUBLE_EQ(RunOnce(g, 3), 30.0);
    g.ClearSidePacketOverrides();
    EXPECT_DOUBLE_EQ(RunOnce(g, 3), 3.0);
}

TEST(GraphRuntimeTest, EveryConsumerReceivesEveryPacket) {
    Graph g;
    for (const auto* s : {"a", "b", "c"}) ASSERT_TRUE(g.AddStream(s).ok());
    AddGain(g, "n1", "a", "b");
    AddGain(g, "n2", "a", "c");
    ASSERT_TRUE(g.Open().ok());
    for (int i = 0; i < 10; ++i) ASSERT_TRUE(g.PushInput("a", P(i)).ok());
    while (g.Step()) {}
    EXPECT_EQ(g.GetStream("b")->Size(), 10u);
    EXPECT_EQ(g.GetStream("c")->Size(), 10u);
}

TEST(GraphRuntimeTest, NodeNeverRunsConcurrentlyAndKeepsOrder) {
    GainCalculator::max_concurrent = 0;
    GainCalculator::slow = true;
    Graph g;
    ASSERT_TRUE(g.AddStream("a", 500).ok());
    ASSERT_TRUE(g.AddStream("b", 500).ok());
    AddGain(g, "n", "a", "b");
    ASSERT_TRUE(g.Open().ok());
    for (int i = 0; i < 300; ++i) ASSERT_TRUE(g.PushInput("a", P(i)).ok());
    ASSERT_TRUE(g.Start(4).ok());
    Packet out;
    for (int i = 0; i < 300; ++i) {
        ASSERT_TRUE(g.PopOutput("b", out, 1000ms));
        ASSERT_DOUBLE_EQ(out.Get<double>(), i);
    }
    g.Stop();
    GainCalculator::slow = false;
    EXPECT_EQ(GainCalculator::max_concurrent.load(), 1);
}

TEST(GraphRuntimeTest, ExceptionIsRecordedAndProcessingContinues) {
    Graph g;
    ASSERT_TRUE(g.AddStream("a").ok());
    ASSERT_TRUE(g.AddStream("b").ok());
    AddGain(g, "n", "a", "b");
    ASSERT_TRUE(g.Start(2).ok());
    ASSERT_TRUE(g.PushInput("a", P(-1)).ok());
    ASSERT_TRUE(g.PushInput("a", P(7)).ok());
    Packet out;
    ASSERT_TRUE(g.PopOutput("b", out, 1000ms));
    EXPECT_DOUBLE_EQ(out.Get<double>(), 7.0);
    const auto telemetry = g.GetTelemetry().nodes.at("n");
    g.Stop();
    EXPECT_EQ(telemetry.error_count, 1u);
    EXPECT_NE(telemetry.last_error.find("negative input"), std::string::npos);
}

TEST(GraphRuntimeTest, IntegerSidePacketIsAcceptedForDouble) {
    Graph g;
    ASSERT_TRUE(g.AddStream("a").ok());
    ASSERT_TRUE(g.AddStream("b").ok());
    AddGain(g, "n", "a", "b");
    ASSERT_TRUE(g.SetSidePacket("n", "GAIN", Packet::MakeCopy<int64_t>(2, Timestamp::Min())).ok());
    EXPECT_DOUBLE_EQ(RunOnce(g, 4), 8.0);
}

TEST(GraphRuntimeTest, LatestOnlyHoldsAuxiliaryValue) {
    LatestOnlyHandler handler("TRIGGER");
    auto trigger = std::make_shared<PacketQueue>();
    auto aux = std::make_shared<PacketQueue>();
    handler.AddStream("TRIGGER", trigger);
    handler.AddStream("AUX", aux);
    ASSERT_TRUE(aux->Push(P(0)).ok());
    for (int i = 1; i <= 3; ++i) {
        ASSERT_TRUE(trigger->Push(P(i)).ok());
        ASSERT_TRUE(handler.IsReady());
        SimpleCalculatorContext ctx;
        ASSERT_TRUE(handler.FillInputSet(&ctx).ok());
        ASSERT_TRUE(ctx.HasInput("AUX"));
        EXPECT_EQ(ctx.Input("AUX").Get<int>(), 0);
    }
}
