#include <gtest/gtest.h>
#include "robotpipe/core/calculator.hpp"

using namespace robotpipe::core;

class MultiplierCalculator : public Calculator {
public:
    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddInput<int>("INPUT");
        if (!s1.ok()) return s1;

        auto s2 = contract->AddOutput<int>("OUTPUT");
        if (!s2.ok()) return s2;

        auto s3 = contract->AddSidePacket<int>("FACTOR");
        if (!s3.ok()) return s3;

        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        if (!ctx->HasSidePacket("FACTOR")) {
            return Status::InvalidArgument("Missing required side packet 'FACTOR'");
        }
        factor_ = ctx->SidePacket("FACTOR").Get<int>();
        opened_ = true;
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        if (!ctx->HasInput("INPUT")) {
            return Status::InvalidArgument("Missing 'INPUT' packet");
        }
        int val = ctx->Input("INPUT").Get<int>();
        int result = val * factor_;

        return ctx->Output("OUTPUT", Packet::Make<int>(ctx->InputTimestamp(), result));
    }

    Status Close(CalculatorContext* /*ctx*/) override {
        closed_ = true;
        return Status::Ok();
    }

    bool is_opened() const { return opened_; }
    bool is_closed() const { return closed_; }

private:
    int factor_{1};
    bool opened_{false};
    bool closed_{false};
};

TEST(CalculatorTest, ContractValidation) {
    CalculatorContract contract;
    EXPECT_TRUE(contract.AddInput<double>("IMAGE").ok());
    EXPECT_TRUE(contract.AddOutput<int>("DETECTIONS").ok());
    EXPECT_TRUE(contract.AddSidePacket<std::string>("MODEL_PATH").ok());

    // Duplicate additions should return AlreadyExists
    EXPECT_EQ(contract.AddInput<double>("IMAGE").code(), StatusCode::kAlreadyExists);
    EXPECT_EQ(contract.AddOutput<int>("DETECTIONS").code(), StatusCode::kAlreadyExists);
    EXPECT_EQ(contract.AddSidePacket<std::string>("MODEL_PATH").code(), StatusCode::kAlreadyExists);

    EXPECT_TRUE(contract.HasInput("IMAGE"));
    EXPECT_FALSE(contract.HasInput("NON_EXISTENT"));
}

TEST(CalculatorTest, MockExecutionLifecycle) {
    MultiplierCalculator calc;
    CalculatorContract contract;
    ASSERT_TRUE(calc.InitContract(&contract).ok());

    SimpleCalculatorContext ctx;
    ctx.SetSidePacket("FACTOR", Packet::Make<int>(Timestamp::Min(), 5));

    // 1. Open
    ASSERT_TRUE(calc.Open(&ctx).ok());
    EXPECT_TRUE(calc.is_opened());

    // 2. Process at t = 100ms
    Timestamp t1 = Timestamp::FromMilliseconds(100);
    ctx.SetInputTimestamp(t1);
    ctx.SetInput("INPUT", Packet::Make<int>(t1, 10));

    ASSERT_TRUE(calc.Process(&ctx).ok());

    const auto& outputs = ctx.GetEmittedOutputs();
    ASSERT_TRUE(outputs.contains("OUTPUT"));
    ASSERT_EQ(outputs.at("OUTPUT").size(), 1);

    const Packet& out_packet = outputs.at("OUTPUT")[0];
    EXPECT_EQ(out_packet.GetTimestamp(), t1);
    EXPECT_EQ(out_packet.Get<int>(), 50); // 10 * 5 = 50

    // 3. Close
    ASSERT_TRUE(calc.Close(&ctx).ok());
    EXPECT_TRUE(calc.is_closed());
}
