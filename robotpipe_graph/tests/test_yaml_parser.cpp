#include <gtest/gtest.h>
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/graph/calculator_registry.hpp"

using namespace robotpipe::core;
using namespace robotpipe::graph;

TEST(YamlParserTest, ParseDeclarativeSkillPipeline) {
    const std::string yaml_config = R"(
skill_name: "TestScalingSkill"
version: "1.0"

streams:
  - name: "sensor_in"
    capacity: 20
    policy: "DropOldest"
  - name: "inter_bus"
    capacity: 20
    policy: "DropOldest"
  - name: "actuator_out"
    capacity: 20
    policy: "Block"

nodes:
  - id: "stage1_scaler"
    calculator: "ScaleCalculator"
    inputs:
      IN: "sensor_in"
    outputs:
      OUT: "inter_bus"
    side_packets:
      SCALE: 4
    sync_policy: "PassThrough"

  - id: "stage2_offsetter"
    calculator: "OffsetCalculator"
    inputs:
      IN: "inter_bus"
    outputs:
      OUT: "actuator_out"
    side_packets:
      OFFSET: 50
    sync_policy: "PassThrough"
)";

    Graph graph;
    auto status = YamlParser::ParseString(yaml_config, graph);
    ASSERT_TRUE(status.ok()) << status.message();

    EXPECT_EQ(graph.StreamCount(), 3);
    EXPECT_EQ(graph.NodeCount(), 2);

    ASSERT_TRUE(graph.Open().ok());

    // Push value = 5 at t = 10ms
    Timestamp t1 = Timestamp::FromMilliseconds(10);
    ASSERT_TRUE(graph.PushInput("sensor_in", Packet::Make<int>(t1, 5)).ok());

    // Level 1: Stage 1 scaler: 5 * 4 = 20 -> pushed to inter_bus
    EXPECT_TRUE(graph.Step());

    // Level 2: Stage 2 offsetter: 20 + 50 = 70 -> pushed to actuator_out
    EXPECT_TRUE(graph.Step());

    Packet out;
    ASSERT_TRUE(graph.PopOutput("actuator_out", out, std::chrono::milliseconds(50)));
    EXPECT_EQ(out.GetTimestamp(), t1);
    EXPECT_EQ(out.Get<int>(), 70);
}

TEST(YamlParserTest, UnknownPoliciesAreRejected) {
    const std::vector<std::pair<std::string, std::string>> cases = {
        {"streams: [{name: s, policy: DropOldset}]\n", "DropOldset"},
        {"streams: [{name: s}]\nsubgraphs: {inner: {streams: [{name: x, policy: drop}]}}\n"
         "nodes: [{id: n, subgraph: inner}]\n", "'x'"},
        {"nodes: [{id: fusion, subgraph: inner, sync_policy: AproximateTimeSync}]\nsubgraphs: {inner: {}}\n",
         "'fusion'"},
    };
    for (const auto& [yaml, expected] : cases) {
        Graph graph;
        const auto status = YamlParser::ParseString(yaml, graph);
        EXPECT_FALSE(status.ok()) << yaml;
        EXPECT_NE(status.ToString().find(expected), std::string::npos) << status.ToString();
    }
    for (const std::string policy : {"DropOldest", "DropNewest", "Block"}) {
        Graph graph;
        EXPECT_TRUE(YamlParser::ParseString("streams: [{name: s, policy: " + policy + "}]\n", graph).ok());
    }
    for (const std::string policy : {"PassThrough", "ExactTimeSync", "ApproximateTimeSync", "LatestOnly"}) {
        Graph graph;
        EXPECT_TRUE(YamlParser::ParseString("subgraphs: {inner: {}}\nnodes: [{id: n, subgraph: inner, sync_policy: " +
                                            policy + "}]\n", graph).ok());
    }
}
