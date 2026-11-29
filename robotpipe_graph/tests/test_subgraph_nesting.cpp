#include <gtest/gtest.h>

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"
#include "robotpipe/graph/yaml_parser.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

using namespace robotpipe::core;
using namespace robotpipe::graph;

namespace {

class AffineIntCalc : public Calculator {
public:
    AffineIntCalc(int default_mul = 1, int default_add = 0)
        : mul_(default_mul), add_(default_add) {}

    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddOutput<int>("OUT");
        if (!s2.ok()) return s2;
        auto s3 = contract->AddSidePacket<int>("MUL", true);
        if (!s3.ok()) return s3;
        auto s4 = contract->AddSidePacket<int>("ADD", true);
        if (!s4.ok()) return s4;
        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        if (ctx->HasSidePacket("MUL")) mul_ = ctx->SidePacket("MUL").Get<int>();
        if (ctx->HasSidePacket("ADD")) add_ = ctx->SidePacket("ADD").Get<int>();
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        int val = ctx->Input("IN").Get<int>();
        int out = val * mul_ + add_;
        return ctx->Output("OUT", Packet::Make<int>(ctx->InputTimestamp(), out));
    }

private:
    int mul_;
    int add_;
};

void RegisterTestAffineCalc() {
    static const bool reg = []() {
        CalculatorRegistry::Instance().Register("AffineIntCalc", []() {
            return std::make_unique<AffineIntCalc>();
        });
        return true;
    }();
    (void)reg;
}

} // namespace

TEST(SubgraphNestingTest, ProgrammaticSubgraphComposition) {
    // Child subgraph: in_s -> [mul_by_2] -> mid_s -> [add_10] -> out_s
    auto child = std::make_shared<Graph>();
    ASSERT_TRUE(child->AddStream("in_s").ok());
    ASSERT_TRUE(child->AddStream("mid_s").ok());
    ASSERT_TRUE(child->AddStream("out_s").ok());

    auto mul_node = std::make_unique<GraphNode>("mul2", std::make_unique<AffineIntCalc>(2, 0), nullptr, "AffineIntCalc");
    mul_node->ConnectInput("IN", "in_s");
    mul_node->ConnectOutput("OUT", "mid_s");

    auto add_node = std::make_unique<GraphNode>("add10", std::make_unique<AffineIntCalc>(1, 10), nullptr, "AffineIntCalc");
    add_node->ConnectInput("IN", "mid_s");
    add_node->ConnectOutput("OUT", "out_s");

    ASSERT_TRUE(child->AddNode(std::move(mul_node)).ok());
    ASSERT_TRUE(child->AddNode(std::move(add_node)).ok());

    // Parent graph: raw -> [add_1] -> stage1 -> [subgraph(mul2->add10)] -> final_out
    Graph parent;
    ASSERT_TRUE(parent.AddStream("raw").ok());
    ASSERT_TRUE(parent.AddStream("stage1").ok());
    ASSERT_TRUE(parent.AddStream("final_out").ok());

    auto pre_node = std::make_unique<GraphNode>("add1", std::make_unique<AffineIntCalc>(1, 1), nullptr, "AffineIntCalc");
    pre_node->ConnectInput("IN", "raw");
    pre_node->ConnectOutput("OUT", "stage1");

    auto sub_calc = std::make_unique<SubgraphCalculator>(
        child,
        std::unordered_map<std::string, std::string>{{"SUB_IN", "in_s"}},
        std::unordered_map<std::string, std::string>{{"SUB_OUT", "out_s"}},
        "AffinePipeline");

    auto sub_node = std::make_unique<GraphNode>("sub_block", std::move(sub_calc), nullptr, "Subgraph(AffinePipeline)");
    sub_node->ConnectInput("SUB_IN", "stage1");
    sub_node->ConnectOutput("SUB_OUT", "final_out");

    ASSERT_TRUE(parent.AddNode(std::move(pre_node)).ok());
    ASSERT_TRUE(parent.AddNode(std::move(sub_node)).ok());

    ASSERT_TRUE(parent.Open().ok());

    const Timestamp ts = Timestamp::FromMilliseconds(42);
    ASSERT_TRUE(parent.PushInput("raw", Packet::Make<int>(ts, 5)).ok());

    while (parent.Step()) {}

    Packet out_pkt;
    ASSERT_TRUE(parent.PopOutput("final_out", out_pkt, std::chrono::milliseconds(100)));
    // ((5 + 1) * 2) + 10 = 22
    EXPECT_EQ(out_pkt.Get<int>(), 22);
    EXPECT_EQ(out_pkt.GetTimestamp(), ts);

    // Inner subgraph telemetry should also reflect execution
    auto child_tel = child->GetTelemetry();
    EXPECT_EQ(child_tel.nodes.at("mul2").execution_count, 1u);
    EXPECT_EQ(child_tel.nodes.at("add10").execution_count, 1u);

    parent.Stop();
}

TEST(SubgraphNestingTest, MultiLevelNestedSubgraphsAndVisualExport) {
    // Inner: x -> x * 3
    auto inner = std::make_shared<Graph>();
    ASSERT_TRUE(inner->AddStream("in").ok());
    ASSERT_TRUE(inner->AddStream("out").ok());
    auto inner_node = std::make_unique<GraphNode>("mul3", std::make_unique<AffineIntCalc>(3, 0), nullptr, "AffineIntCalc");
    inner_node->ConnectInput("IN", "in");
    inner_node->ConnectOutput("OUT", "out");
    ASSERT_TRUE(inner->AddNode(std::move(inner_node)).ok());

    // Middle: wraps inner, then + 4
    auto middle = std::make_shared<Graph>();
    ASSERT_TRUE(middle->AddStream("m_in").ok());
    ASSERT_TRUE(middle->AddStream("m_mid").ok());
    ASSERT_TRUE(middle->AddStream("m_out").ok());

    auto inner_sub = std::make_unique<SubgraphCalculator>(
        inner,
        std::unordered_map<std::string, std::string>{{"X", "in"}},
        std::unordered_map<std::string, std::string>{{"Y", "out"}},
        "InnerMul3");
    auto mid_sub_node = std::make_unique<GraphNode>("inner_stage", std::move(inner_sub), nullptr, "Subgraph(InnerMul3)");
    mid_sub_node->ConnectInput("X", "m_in");
    mid_sub_node->ConnectOutput("Y", "m_mid");

    auto plus4 = std::make_unique<GraphNode>("plus4", std::make_unique<AffineIntCalc>(1, 4), nullptr, "AffineIntCalc");
    plus4->ConnectInput("IN", "m_mid");
    plus4->ConnectOutput("OUT", "m_out");

    ASSERT_TRUE(middle->AddNode(std::move(mid_sub_node)).ok());
    ASSERT_TRUE(middle->AddNode(std::move(plus4)).ok());

    // Outer: wraps middle
    Graph outer;
    ASSERT_TRUE(outer.AddStream("o_in").ok());
    ASSERT_TRUE(outer.AddStream("o_out").ok());

    auto middle_sub = std::make_unique<SubgraphCalculator>(
        middle,
        std::unordered_map<std::string, std::string>{{"IN", "m_in"}},
        std::unordered_map<std::string, std::string>{{"OUT", "m_out"}},
        "MiddleBlock");
    auto outer_node = std::make_unique<GraphNode>("middle_stage", std::move(middle_sub), nullptr, "Subgraph(MiddleBlock)");
    outer_node->ConnectInput("IN", "o_in");
    outer_node->ConnectOutput("OUT", "o_out");
    ASSERT_TRUE(outer.AddNode(std::move(outer_node)).ok());

    // Check DOT & Mermaid visual export renders subgraph styling
    std::string dot = outer.ToDot();
    EXPECT_NE(dot.find("peripheries=2"), std::string::npos);
    EXPECT_NE(dot.find("Subgraph(MiddleBlock)"), std::string::npos);

    std::string mermaid = outer.ToMermaid();
    EXPECT_NE(mermaid.find("[[\""), std::string::npos);

    ASSERT_TRUE(outer.Open().ok());
    ASSERT_TRUE(outer.PushInput("o_in", Packet::Make<int>(Timestamp::FromMilliseconds(1), 7)).ok());
    while (outer.Step()) {}

    Packet out_pkt;
    ASSERT_TRUE(outer.PopOutput("o_out", out_pkt, std::chrono::milliseconds(100)));
    // (7 * 3) + 4 = 25
    EXPECT_EQ(out_pkt.Get<int>(), 25);
    outer.Stop();
}

TEST(SubgraphNestingTest, YamlInlineSubgraphComposition) {
    RegisterTestAffineCalc();

    const std::string yaml = R"(
skill_name: "HierarchicalAffineSkill"
version: "1.0.0"

subgraphs:
  double_and_shift:
    inputs:
      X: "sub_in"
    outputs:
      Y: "sub_out"
    streams:
      - name: "sub_in"
      - name: "sub_mid"
      - name: "sub_out"
    nodes:
      - id: "scaler"
        calculator: "AffineIntCalc"
        inputs:
          IN: "sub_in"
        outputs:
          OUT: "sub_mid"
        side_packets:
          MUL: 2
          ADD: 0
      - id: "shifter"
        calculator: "AffineIntCalc"
        inputs:
          IN: "sub_mid"
        outputs:
          OUT: "sub_out"
        side_packets:
          MUL: 1
          ADD: 5

streams:
  - name: "input_val"
  - name: "mid_val"
  - name: "output_val"

nodes:
  - id: "pre_offset"
    calculator: "AffineIntCalc"
    inputs:
      IN: "input_val"
    outputs:
      OUT: "mid_val"
    side_packets:
      MUL: 1
      ADD: 3
  - id: "sub_stage"
    subgraph: "double_and_shift"
    inputs:
      X: "mid_val"
    outputs:
      Y: "output_val"
    side_packets:
      shifter.ADD: 100
)";

    Graph graph;
    ASSERT_TRUE(YamlParser::ParseString(yaml, graph).ok());
    ASSERT_TRUE(graph.Open().ok());

    ASSERT_TRUE(graph.PushInput("input_val", Packet::Make<int>(Timestamp::FromMilliseconds(10), 4)).ok());
    while (graph.Step()) {}

    Packet out_pkt;
    ASSERT_TRUE(graph.PopOutput("output_val", out_pkt, std::chrono::milliseconds(100)));
    // ((4 + 3) * 2) + 100 = 114 (overridden via shifter.ADD: 100)
    EXPECT_EQ(out_pkt.Get<int>(), 114);
    graph.Stop();
}

TEST(SubgraphNestingTest, YamlExternalSubgraphFileAndCycleDetection) {
    RegisterTestAffineCalc();

    const std::filesystem::path tmp_dir = std::filesystem::temp_directory_path() / "robotpipe_subgraph_test";
    std::filesystem::create_directories(tmp_dir);

    const std::filesystem::path child_path = tmp_dir / "child_sub.yaml";
    const std::filesystem::path parent_path = tmp_dir / "parent_graph.yaml";
    const std::filesystem::path cycle_path = tmp_dir / "cycle_sub.yaml";

    {
        std::ofstream f(child_path);
        f << R"(
skill_name: "ChildSubgraph"
inputs:
  IN_X: "s_in"
outputs:
  OUT_Y: "s_out"
streams:
  - name: "s_in"
  - name: "s_out"
nodes:
  - id: "op"
    calculator: "AffineIntCalc"
    inputs: { IN: "s_in" }
    outputs: { OUT: "s_out" }
    side_packets: { MUL: 10, ADD: 1 }
)";
    }

    {
        std::ofstream f(parent_path);
        f << R"(
skill_name: "ParentGraph"
streams:
  - name: "p_in"
  - name: "p_out"
nodes:
  - id: "child_node"
    subgraph_file: "child_sub.yaml"
    inputs: { IN_X: "p_in" }
    outputs: { OUT_Y: "p_out" }
)";
    }

    {
        std::ofstream f(cycle_path);
        f << R"(
skill_name: "SelfCycle"
streams:
  - name: "a"
  - name: "b"
nodes:
  - id: "self"
    subgraph_file: "cycle_sub.yaml"
    inputs: { X: "a" }
    outputs: { Y: "b" }
)";
    }

    Graph g;
    ASSERT_TRUE(YamlParser::ParseFile(parent_path.string(), g).ok());
    ASSERT_TRUE(g.Open().ok());
    ASSERT_TRUE(g.PushInput("p_in", Packet::Make<int>(Timestamp::FromMilliseconds(5), 3)).ok());
    while (g.Step()) {}

    Packet out_pkt;
    ASSERT_TRUE(g.PopOutput("p_out", out_pkt, std::chrono::milliseconds(100)));
    EXPECT_EQ(out_pkt.Get<int>(), 31);
    g.Stop();

    // Self-referencing cycle must fail cleanly
    Graph cycle_g;
    auto cycle_status = YamlParser::ParseFile(cycle_path.string(), cycle_g);
    EXPECT_FALSE(cycle_status.ok());

    std::filesystem::remove_all(tmp_dir);
}
