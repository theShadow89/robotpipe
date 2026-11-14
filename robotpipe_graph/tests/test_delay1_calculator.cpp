#include <gtest/gtest.h>
#include "robotpipe/core/delay1_calculator.hpp"
#include "robotpipe/core/calculator_context.hpp"
#include "robotpipe/core/latest_only_handler.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/graph/calculator_registry.hpp"

using namespace robotpipe::core;
using namespace robotpipe::graph;

// --- Test Adder Node for Closed-Loop Feedback Integration ---
class DiscreteIntegratorCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("U_IN");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddInput<int>("X_PREV", true);
        if (!s2.ok()) return s2;
        auto s3 = contract->AddOutput<int>("Y_OUT");
        if (!s3.ok()) return s3;
        auto s4 = contract->AddOutput<int>("FEEDBACK_OUT");
        if (!s4.ok()) return s4;
        return Status::Ok();
    }

    Status Open(CalculatorContext* /*ctx*/) override {
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        int u = ctx->Input("U_IN").Get<int>();
        int x_prev = 0;
        if (ctx->HasInput("X_PREV")) {
            x_prev = ctx->Input("X_PREV").Get<int>();
        }
        int y = u + x_prev;
        auto s = ctx->Output("Y_OUT", Packet::MakeCopy(y, ctx->InputTimestamp()));
        if (!s.ok()) return s;
        return ctx->Output("FEEDBACK_OUT", Packet::MakeCopy(y, ctx->InputTimestamp()));
    }
};

TEST(Delay1CalculatorTest, UnitDelayDirectCycle) {
    Delay1Calculator delay_calc;
    CalculatorContract contract;
    ASSERT_TRUE(delay_calc.InitContract(&contract).ok());

    SimpleCalculatorContext ctx;
    ctx.SetSidePacket("INITIAL_VALUE", Packet::MakeCopy(42, Timestamp::Unset()));
    ASSERT_TRUE(delay_calc.Open(&ctx).ok());

    // Cycle 0 (t = 100ns): input = 10, should emit initial value 42
    ctx.ClearCycle();
    ctx.SetInputTimestamp(Timestamp::FromNanoseconds(100));
    ctx.SetInput("INPUT", Packet::MakeCopy(10, Timestamp::FromNanoseconds(100)));
    ASSERT_TRUE(delay_calc.Process(&ctx).ok());

    ASSERT_EQ(ctx.GetEmittedOutputs().size(), 1u);
    ASSERT_EQ(ctx.GetEmittedOutputs().at("OUTPUT").size(), 1u);
    auto p0 = ctx.GetEmittedOutputs().at("OUTPUT")[0];
    EXPECT_EQ(p0.Get<int>(), 42);
    EXPECT_EQ(p0.GetTimestamp().nanoseconds(), 100);

    // Cycle 1 (t = 200ns): input = 20, should emit previous input 10
    ctx.ClearCycle();
    ctx.SetInputTimestamp(Timestamp::FromNanoseconds(200));
    ctx.SetInput("INPUT", Packet::MakeCopy(20, Timestamp::FromNanoseconds(200)));
    ASSERT_TRUE(delay_calc.Process(&ctx).ok());

    auto p1 = ctx.GetEmittedOutputs().at("OUTPUT")[0];
    EXPECT_EQ(p1.Get<int>(), 10);
    EXPECT_EQ(p1.GetTimestamp().nanoseconds(), 200);

    // Cycle 2 (t = 300ns): input = 30, should emit previous input 20
    ctx.ClearCycle();
    ctx.SetInputTimestamp(Timestamp::FromNanoseconds(300));
    ctx.SetInput("INPUT", Packet::MakeCopy(30, Timestamp::FromNanoseconds(300)));
    ASSERT_TRUE(delay_calc.Process(&ctx).ok());

    auto p2 = ctx.GetEmittedOutputs().at("OUTPUT")[0];
    EXPECT_EQ(p2.Get<int>(), 20);
    EXPECT_EQ(p2.GetTimestamp().nanoseconds(), 300);

    ASSERT_TRUE(delay_calc.Close(&ctx).ok());
}

TEST(GraphValidatorTest, DetectsUnlawfulCyclesWithoutDelay) {
    std::vector<std::string> nodes = {"A", "B"};
    std::unordered_map<std::string, std::vector<std::string>> adj = {
        {"A", {"B"}},
        {"B", {"A"}}
    };

    // Cycle without delay operator must fail
    auto status = GraphValidator::CheckCycles(nodes, adj);
    EXPECT_FALSE(status.ok());
    EXPECT_EQ(status.code(), StatusCode::kFailedPrecondition);
}

TEST(GraphValidatorTest, AllowsCycleWithExplicitDelayNode) {
    std::vector<std::string> nodes = {"A", "B", "Delay"};
    std::unordered_map<std::string, std::vector<std::string>> adj = {
        {"A", {"B"}},
        {"B", {"Delay"}},
        {"Delay", {"A"}}
    };
    std::unordered_set<std::string> delay_nodes = {"Delay"};

    // Cycle decoupled by Delay1Calculator must succeed
    auto status = GraphValidator::CheckCycles(nodes, adj, delay_nodes);
    EXPECT_TRUE(status.ok());
}

TEST(GraphValidatorTest, FullGraphValidationWithFeedbackLoop) {
    Graph graph;
    ASSERT_TRUE(graph.AddStream("u_stream").ok());
    ASSERT_TRUE(graph.AddStream("feedback_stream").ok());
    ASSERT_TRUE(graph.AddStream("x_prev_stream").ok());
    ASSERT_TRUE(graph.AddStream("y_out_stream").ok());

    // Integrator node: y[k] = u[k] + x_prev[k-1]
    auto integrator = std::make_unique<DiscreteIntegratorCalculator>();
    auto integrator_handler = std::make_unique<LatestOnlyHandler>("U_IN");
    auto node1 = std::make_unique<GraphNode>("integrator", std::move(integrator), std::move(integrator_handler));
    node1->ConnectInput("U_IN", "u_stream");
    node1->ConnectInput("X_PREV", "x_prev_stream");
    node1->ConnectOutput("FEEDBACK_OUT", "feedback_stream");
    node1->ConnectOutput("Y_OUT", "y_out_stream");
    ASSERT_TRUE(graph.AddNode(std::move(node1)).ok());

    // Delay node (Z^-1): input from feedback_stream, outputs to x_prev_stream
    auto delay_calc = std::make_unique<Delay1Calculator>();
    auto delay_handler = std::make_unique<PassThroughHandler>();
    auto node2 = std::make_unique<GraphNode>("delay_z", std::move(delay_calc), std::move(delay_handler));
    node2->ConnectInput("INPUT", "feedback_stream");
    node2->ConnectOutput("OUTPUT", "x_prev_stream");
    node2->SetSidePacket("INITIAL_VALUE", Packet::MakeCopy(0, Timestamp::Unset()));
    node2->SetSidePacket("PRIME_ON_OPEN", Packet::MakeCopy(true, Timestamp::Unset()));
    ASSERT_TRUE(graph.AddNode(std::move(node2)).ok());

    // Validate graph structure through GraphValidator
    auto val_status = GraphValidator::Validate(graph);
    EXPECT_TRUE(val_status.ok()) << val_status.ToString();

    // Open and execute closed-loop discrete integration
    ASSERT_TRUE(graph.Open().ok());

    // Step 0: u = 5. x_prev = 0 (seed). y = 5 + 0 = 5.
    ASSERT_TRUE(graph.PushInput("u_stream", Packet::MakeCopy(5, Timestamp::FromNanoseconds(100))).ok());
    EXPECT_TRUE(graph.Step()); // runs integrator (emits 5 on feedback_stream & y_out_stream)
    EXPECT_TRUE(graph.Step()); // runs delay_z (consumes feedback 5, emits next x_prev)

    Packet out0;
    ASSERT_TRUE(graph.PopOutput("y_out_stream", out0, std::chrono::milliseconds(10)));
    EXPECT_EQ(out0.Get<int>(), 5);

    // Step 1: u = 10. x_prev was stored as 5. y = 10 + 5 = 15.
    ASSERT_TRUE(graph.PushInput("u_stream", Packet::MakeCopy(10, Timestamp::FromNanoseconds(200))).ok());
    EXPECT_TRUE(graph.Step()); // integrator emits 15
    EXPECT_TRUE(graph.Step()); // delay_z consumes feedback 15

    Packet out1;
    ASSERT_TRUE(graph.PopOutput("y_out_stream", out1, std::chrono::milliseconds(10)));
    EXPECT_EQ(out1.Get<int>(), 15);

    // Step 2: u = 20. x_prev was stored as 15. y = 20 + 15 = 35.
    ASSERT_TRUE(graph.PushInput("u_stream", Packet::MakeCopy(20, Timestamp::FromNanoseconds(300))).ok());
    EXPECT_TRUE(graph.Step()); // integrator emits 35
    EXPECT_TRUE(graph.Step()); // delay_z consumes feedback 35

    Packet out2;
    ASSERT_TRUE(graph.PopOutput("y_out_stream", out2, std::chrono::milliseconds(10)));
    EXPECT_EQ(out2.Get<int>(), 35);
}
