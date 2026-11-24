#include <gtest/gtest.h>
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_recorder.hpp"
#include "robotpipe/graph/packet_codec.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/exact_time_sync_handler.hpp"
#include <cstdio>
#include <cstring>
#include <vector>

using namespace robotpipe::core;
using namespace robotpipe::graph;

namespace {

class GainCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<double>("IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<double>("OUT");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<double>("GAIN", false);
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        gain_ = ctx->SidePacket("GAIN").Get<double>();
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        double val = ctx->Input("IN").Get<double>();
        return ctx->Output("OUT", Packet::MakeCopy(val * gain_, ctx->InputTimestamp()));
    }

private:
    double gain_{1.0};
};

class SumCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<double>("A");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddInput<double>("B");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddOutput<double>("SUM");
        if (!s3.ok()) return s3;
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        double a = ctx->Input("A").Get<double>();
        double b = ctx->Input("B").Get<double>();
        return ctx->Output("SUM", Packet::MakeCopy(a + b, ctx->InputTimestamp()));
    }
};

struct CustomVec2 {
    float x;
    float y;
    bool operator==(const CustomVec2& o) const { return x == o.x && y == o.y; }
};

void BuildPipeline(Graph& graph, double gain) {
    ASSERT_TRUE(graph.AddStream("stream_a").ok());
    ASSERT_TRUE(graph.AddStream("stream_b").ok());
    ASSERT_TRUE(graph.AddStream("scaled_a").ok());
    ASSERT_TRUE(graph.AddStream("out_sum").ok());

    auto gain_node = std::make_unique<GraphNode>(
        "gain_node", std::make_unique<GainCalculator>(), std::make_unique<PassThroughHandler>());
    gain_node->ConnectInput("IN", "stream_a");
    gain_node->ConnectOutput("OUT", "scaled_a");
    gain_node->SetSidePacket("GAIN", Packet::MakeCopy(gain, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(gain_node)).ok());

    auto sum_node = std::make_unique<GraphNode>(
        "sum_node", std::make_unique<SumCalculator>(), std::make_unique<ExactTimeSyncHandler>());
    sum_node->ConnectInput("A", "scaled_a");
    sum_node->ConnectInput("B", "stream_b");
    sum_node->ConnectOutput("SUM", "out_sum");
    ASSERT_TRUE(graph.AddNode(std::move(sum_node)).ok());
}

} // namespace

TEST(RecordReplayTest, PacketCodecBuiltinAndCustomTypes) {
    auto& codec = PacketCodec::Instance();

    // Built-in double
    Packet p_dbl = Packet::MakeCopy(3.14159265358979, Timestamp::FromNanoseconds(12345));
    std::string tag;
    std::vector<uint8_t> bytes;
    ASSERT_TRUE(codec.Serialize(p_dbl, tag, bytes).ok());
    EXPECT_EQ(tag, "f64");

    Packet p_dbl_out;
    ASSERT_TRUE(codec.Deserialize(tag, bytes, p_dbl.GetTimestamp(), p_dbl_out).ok());
    EXPECT_EQ(p_dbl_out.GetTimestamp(), p_dbl.GetTimestamp());
    EXPECT_EQ(p_dbl_out.Get<double>(), p_dbl.Get<double>());

    // Built-in string
    Packet p_str = Packet::MakeCopy(std::string("robotpipe_exact"), Timestamp::FromNanoseconds(999));
    ASSERT_TRUE(codec.Serialize(p_str, tag, bytes).ok());
    EXPECT_EQ(tag, "str");

    Packet p_str_out;
    ASSERT_TRUE(codec.Deserialize(tag, bytes, p_str.GetTimestamp(), p_str_out).ok());
    EXPECT_EQ(p_str_out.Get<std::string>(), "robotpipe_exact");

    // Custom struct registration
    codec.Register<CustomVec2>(
        "custom_vec2",
        [](const Packet& pkt, std::vector<uint8_t>& out) {
            const auto& v = pkt.Get<CustomVec2>();
            out.resize(sizeof(CustomVec2));
            std::memcpy(out.data(), &v, sizeof(CustomVec2));
            return Status::Ok();
        },
        [](const std::vector<uint8_t>& in, Timestamp ts, Packet& out_pkt) {
            if (in.size() != sizeof(CustomVec2)) return Status::InvalidArgument("Bad size");
            CustomVec2 v{};
            std::memcpy(&v, in.data(), sizeof(CustomVec2));
            out_pkt = Packet::MakeCopy(v, ts);
            return Status::Ok();
        });

    Packet p_vec = Packet::MakeCopy(CustomVec2{1.5f, -2.5f}, Timestamp::FromNanoseconds(777));
    ASSERT_TRUE(codec.Serialize(p_vec, tag, bytes).ok());
    EXPECT_EQ(tag, "custom_vec2");

    Packet p_vec_out;
    ASSERT_TRUE(codec.Deserialize(tag, bytes, p_vec.GetTimestamp(), p_vec_out).ok());
    EXPECT_EQ(p_vec_out.Get<CustomVec2>(), (CustomVec2{1.5f, -2.5f}));
}

TEST(RecordReplayTest, BitExactFileRecordAndDeterministicReplay) {
    const std::string rec_file = "/tmp/robotpipe_test_recording.rprec";
    std::remove(rec_file.c_str());

    // 1. Live Execution with Recording enabled
    Graph live_graph;
    BuildPipeline(live_graph, 2.5);
    auto recorder = std::make_shared<GraphRecorder>();
    ASSERT_TRUE(recorder->Start(rec_file).ok());
    live_graph.AttachRecorder(recorder);
    ASSERT_TRUE(live_graph.Open().ok());

    std::vector<std::pair<Timestamp, double>> live_outputs;
    for (int i = 1; i <= 5; ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(i * 10);
        ASSERT_TRUE(live_graph.PushInput("stream_a", Packet::MakeCopy(static_cast<double>(i), ts)).ok());
        ASSERT_TRUE(live_graph.PushInput("stream_b", Packet::MakeCopy(static_cast<double>(i * 10), ts)).ok());

        while (live_graph.Step()) {}

        Packet out_pkt;
        ASSERT_TRUE(live_graph.PopOutput("out_sum", out_pkt, std::chrono::milliseconds(50)));
        live_outputs.emplace_back(out_pkt.GetTimestamp(), out_pkt.Get<double>());
    }
    recorder->Stop();
    EXPECT_EQ(recorder->RecordedCount(), 10u);
    live_graph.Stop();

    // 2. Offline Replay into a fresh Graph instance
    Graph replay_graph;
    BuildPipeline(replay_graph, 2.5);
    ASSERT_TRUE(replay_graph.Open().ok());

    GraphReplayer replayer;
    ASSERT_TRUE(replayer.LoadFromFile(rec_file).ok());
    EXPECT_EQ(replayer.RecordCount(), 10u);

    ASSERT_TRUE(replayer.ReplayAllSync(replay_graph).ok());
    EXPECT_FALSE(replayer.HasNext());

    // 3. Verify bit-exact output equality
    for (size_t i = 0; i < live_outputs.size(); ++i) {
        Packet replay_pkt;
        ASSERT_TRUE(replay_graph.PopOutput("out_sum", replay_pkt, std::chrono::milliseconds(50)));
        EXPECT_EQ(replay_pkt.GetTimestamp(), live_outputs[i].first);
        EXPECT_DOUBLE_EQ(replay_pkt.Get<double>(), live_outputs[i].second);
    }

    replay_graph.Stop();
    std::remove(rec_file.c_str());
}

TEST(RecordReplayTest, InMemoryRecordSortAndStepReplay) {
    GraphRecorder recorder;
    recorder.StartInMemory();

    // Record out-of-order timestamps
    ASSERT_TRUE(recorder.Record("in", Packet::MakeCopy(30, Timestamp::FromNanoseconds(300))).ok());
    ASSERT_TRUE(recorder.Record("in", Packet::MakeCopy(10, Timestamp::FromNanoseconds(100))).ok());
    ASSERT_TRUE(recorder.Record("in", Packet::MakeCopy(20, Timestamp::FromNanoseconds(200))).ok());
    recorder.Stop();
    EXPECT_EQ(recorder.RecordedCount(), 3u);

    GraphReplayer replayer;
    replayer.LoadFromMemory(recorder.GetInMemoryRecords());
    replayer.SortByTimestamp();

    const auto& recs = replayer.GetRecords();
    ASSERT_EQ(recs.size(), 3u);
    EXPECT_EQ(recs[0].packet.Get<int>(), 10);
    EXPECT_EQ(recs[1].packet.Get<int>(), 20);
    EXPECT_EQ(recs[2].packet.Get<int>(), 30);
}
