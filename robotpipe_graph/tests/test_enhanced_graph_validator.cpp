#include <gtest/gtest.h>
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/core/pass_through_handler.hpp"

using namespace robotpipe::core;
using namespace robotpipe::graph;

namespace {

// Test Calculator: produces int, expects int side packet
class IntProducerCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddOutput<int>("OUT");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddSidePacket<int>("MANDATORY_SIDE", false); // mandatory
        if (!s2.ok()) return s2;
        return Status::Ok();
    }

    Status Open(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
    Status Process(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
};

// Test Calculator: consumes string
class StringConsumerCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<std::string>("IN", false); // mandatory
        if (!s1.ok()) return s1;
        return Status::Ok();
    }

    Status Open(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
    Status Process(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
};

// Test Calculator: consumes int
class IntConsumerCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("IN", false); // mandatory
        if (!s1.ok()) return s1;
        return Status::Ok();
    }

    Status Open(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
    Status Process(CalculatorContext* /*ctx*/) override { return Status::Ok(); }
};

} // namespace

TEST(EnhancedGraphValidatorTest, DetectsStreamTypeMismatch) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("data_stream").ok());

    auto producer = std::make_unique<GraphNode>(
        "producer", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    producer->ConnectOutput("OUT", "data_stream");
    producer->SetSidePacket("MANDATORY_SIDE", Packet::MakeCopy(123, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(producer)).ok());

    auto consumer = std::make_unique<GraphNode>(
        "consumer", std::make_unique<StringConsumerCalculator>(), std::make_unique<PassThroughHandler>());
    consumer->ConnectInput("IN", "data_stream");
    ASSERT_TRUE(graph.AddNode(std::move(consumer)).ok());

    // Type mismatch: producer outputs int, consumer expects std::string
    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
    EXPECT_NE(status.ToString().find("Type mismatch on stream 'data_stream'"), std::string::npos);

    // graph.Open() must also reject execution
    auto open_status = graph.Open();
    EXPECT_FALSE(open_status.ok());
}

TEST(EnhancedGraphValidatorTest, DetectsMissingMandatoryInput) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("unused_stream").ok());

    auto consumer = std::make_unique<GraphNode>(
        "consumer", std::make_unique<IntConsumerCalculator>(), std::make_unique<PassThroughHandler>());
    // IntConsumer requires mandatory input 'IN', but we do not connect it!
    ASSERT_TRUE(graph.AddNode(std::move(consumer)).ok());

    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
    EXPECT_NE(status.ToString().find("missing mandatory input connection for tag: IN"), std::string::npos);
}

TEST(EnhancedGraphValidatorTest, DetectsUndeclaredInputPortTag) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("stream_1").ok());

    auto consumer = std::make_unique<GraphNode>(
        "consumer", std::make_unique<IntConsumerCalculator>(), std::make_unique<PassThroughHandler>());
    // Connecting undeclared tag 'BOGUS_PORT'
    consumer->ConnectInput("IN", "stream_1");
    consumer->ConnectInput("BOGUS_PORT", "stream_1");
    ASSERT_TRUE(graph.AddNode(std::move(consumer)).ok());

    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
    EXPECT_NE(status.ToString().find("not declared in calculator contract"), std::string::npos);
}

TEST(EnhancedGraphValidatorTest, DetectsMissingMandatorySidePacket) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("out_stream").ok());

    auto producer = std::make_unique<GraphNode>(
        "producer", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    producer->ConnectOutput("OUT", "out_stream");
    // Missing 'MANDATORY_SIDE' side-packet
    ASSERT_TRUE(graph.AddNode(std::move(producer)).ok());

    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
    EXPECT_NE(status.ToString().find("missing mandatory side-packet: MANDATORY_SIDE"), std::string::npos);
}

TEST(EnhancedGraphValidatorTest, DetectsSidePacketTypeMismatch) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("out_stream").ok());

    auto producer = std::make_unique<GraphNode>(
        "producer", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    producer->ConnectOutput("OUT", "out_stream");
    // Provide string instead of required int
    producer->SetSidePacket("MANDATORY_SIDE", Packet::MakeCopy(std::string("not_an_int"), Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(producer)).ok());

    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kInvalidArgument);
    EXPECT_NE(status.ToString().find("Side-packet type mismatch"), std::string::npos);
}

TEST(EnhancedGraphValidatorTest, DetectsMultipleProducersCollision) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("shared_stream").ok());

    auto prod1 = std::make_unique<GraphNode>(
        "prod1", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    prod1->ConnectOutput("OUT", "shared_stream");
    prod1->SetSidePacket("MANDATORY_SIDE", Packet::MakeCopy(1, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(prod1)).ok());

    auto prod2 = std::make_unique<GraphNode>(
        "prod2", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    prod2->ConnectOutput("OUT", "shared_stream");
    prod2->SetSidePacket("MANDATORY_SIDE", Packet::MakeCopy(2, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(prod2)).ok());

    // Multiple producers on same stream without allow_multiple_producers flag must fail
    auto status = GraphValidator::Validate(graph);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kAlreadyExists);
    EXPECT_NE(status.ToString().find("Multiple producers detected for stream 'shared_stream'"), std::string::npos);
}

TEST(EnhancedGraphValidatorTest, ValidTypedGraphPassesPreflight) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("int_stream").ok());

    auto prod = std::make_unique<GraphNode>(
        "prod", std::make_unique<IntProducerCalculator>(), std::make_unique<PassThroughHandler>());
    prod->ConnectOutput("OUT", "int_stream");
    prod->SetSidePacket("MANDATORY_SIDE", Packet::MakeCopy(42, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(prod)).ok());

    auto cons = std::make_unique<GraphNode>(
        "cons", std::make_unique<IntConsumerCalculator>(), std::make_unique<PassThroughHandler>());
    cons->ConnectInput("IN", "int_stream");
    ASSERT_TRUE(graph.AddNode(std::move(cons)).ok());

    auto status = GraphValidator::Validate(graph);
    EXPECT_TRUE(status.ok()) << status.ToString();

    // graph.Open() executes preflight validation and opens successfully
    EXPECT_TRUE(graph.Open().ok());
}
