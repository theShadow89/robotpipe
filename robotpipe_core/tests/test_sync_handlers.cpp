#include <gtest/gtest.h>
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/exact_time_sync_handler.hpp"
#include "robotpipe/core/approximate_time_sync_handler.hpp"
#include "robotpipe/core/latest_only_handler.hpp"

using namespace robotpipe::core;

TEST(SyncHandlersTest, PassThroughHandler) {
    auto q = std::make_shared<PacketQueue>(10);
    PassThroughHandler handler;
    handler.AddStream("IMAGE", q);

    EXPECT_FALSE(handler.IsReady());

    Timestamp t1 = Timestamp::FromMilliseconds(50);
    q->Push(Packet::Make<int>(t1, 42));

    EXPECT_TRUE(handler.IsReady());

    SimpleCalculatorContext ctx;
    EXPECT_TRUE(handler.FillInputSet(&ctx).ok());

    EXPECT_EQ(ctx.InputTimestamp(), t1);
    EXPECT_TRUE(ctx.HasInput("IMAGE"));
    EXPECT_EQ(ctx.Input("IMAGE").Get<int>(), 42);

    EXPECT_FALSE(handler.IsReady());
}

TEST(SyncHandlersTest, ExactTimeSyncHandler) {
    auto q_rgb = std::make_shared<PacketQueue>(10);
    auto q_depth = std::make_shared<PacketQueue>(10);

    ExactTimeSyncHandler handler;
    handler.AddStream("RGB", q_rgb);
    handler.AddStream("DEPTH", q_depth);

    EXPECT_FALSE(handler.IsReady());

    // RGB: has packet at 10ms and 20ms
    q_rgb->Push(Packet::Make<std::string>(Timestamp::FromMilliseconds(10), "rgb_10"));
    q_rgb->Push(Packet::Make<std::string>(Timestamp::FromMilliseconds(20), "rgb_20"));

    // DEPTH: starts at 20ms (missed 10ms)
    q_depth->Push(Packet::Make<std::string>(Timestamp::FromMilliseconds(20), "depth_20"));

    // Since depth head is 20ms, rgb_10 (10ms) will be automatically dropped because 10 < 20
    EXPECT_TRUE(handler.IsReady());

    SimpleCalculatorContext ctx;
    EXPECT_TRUE(handler.FillInputSet(&ctx).ok());

    EXPECT_EQ(ctx.InputTimestamp(), Timestamp::FromMilliseconds(20));
    EXPECT_EQ(ctx.Input("RGB").Get<std::string>(), "rgb_20");
    EXPECT_EQ(ctx.Input("DEPTH").Get<std::string>(), "depth_20");

    EXPECT_FALSE(handler.IsReady());
}

TEST(SyncHandlersTest, ApproximateTimeSyncHandler) {
    auto q_cam = std::make_shared<PacketQueue>(10);
    auto q_imu = std::make_shared<PacketQueue>(20);

    // 5ms slop tolerance
    ApproximateTimeSyncHandler handler = ApproximateTimeSyncHandler::FromMilliseconds(5);
    handler.AddStream("CAM", q_cam);
    handler.AddStream("IMU", q_imu);

    // Camera at 33ms
    q_cam->Push(Packet::Make<std::string>(Timestamp::FromMilliseconds(33), "frame_33"));

    // IMU at 10ms, 20ms, 30ms, 40ms
    q_imu->Push(Packet::Make<int>(Timestamp::FromMilliseconds(10), 10));
    q_imu->Push(Packet::Make<int>(Timestamp::FromMilliseconds(20), 20));
    q_imu->Push(Packet::Make<int>(Timestamp::FromMilliseconds(30), 30));
    q_imu->Push(Packet::Make<int>(Timestamp::FromMilliseconds(40), 40));

    // The handler should drop IMU 10ms and 20ms, and pair Camera@33ms with IMU@30ms (diff = 3ms <= 5ms)
    EXPECT_TRUE(handler.IsReady());

    SimpleCalculatorContext ctx;
    EXPECT_TRUE(handler.FillInputSet(&ctx).ok());

    EXPECT_EQ(ctx.Input("CAM").Get<std::string>(), "frame_33");
    EXPECT_EQ(ctx.Input("IMU").Get<int>(), 30);
    // Timestamp assigned to the context is the maximum timestamp in the bundle (33ms)
    EXPECT_EQ(ctx.InputTimestamp(), Timestamp::FromMilliseconds(33));

    // IMU@40ms should still be waiting in the queue
    EXPECT_EQ(q_imu->Size(), 1);
    Packet imu_remaining;
    EXPECT_TRUE(q_imu->Peek(imu_remaining));
    EXPECT_EQ(imu_remaining.Get<int>(), 40);
}

TEST(SyncHandlersTest, LatestOnlyHandler) {
    auto q_cam = std::make_shared<PacketQueue>(10);
    auto q_joint = std::make_shared<PacketQueue>(10);

    LatestOnlyHandler handler("CAM");
    handler.AddStream("CAM", q_cam);
    handler.AddStream("JOINT", q_joint);

    // High frequency joint updates: 80ms, 90ms, 95ms, 105ms
    q_joint->Push(Packet::Make<double>(Timestamp::FromMilliseconds(80), 0.8));
    q_joint->Push(Packet::Make<double>(Timestamp::FromMilliseconds(90), 0.9));
    q_joint->Push(Packet::Make<double>(Timestamp::FromMilliseconds(95), 0.95));
    q_joint->Push(Packet::Make<double>(Timestamp::FromMilliseconds(105), 1.05));

    // Camera arrives at 100ms
    q_cam->Push(Packet::Make<std::string>(Timestamp::FromMilliseconds(100), "cam_100"));

    EXPECT_TRUE(handler.IsReady());

    SimpleCalculatorContext ctx;
    EXPECT_TRUE(handler.FillInputSet(&ctx).ok());

    EXPECT_EQ(ctx.InputTimestamp(), Timestamp::FromMilliseconds(100));
    EXPECT_EQ(ctx.Input("CAM").Get<std::string>(), "cam_100");
    // Should have sampled Joint@95ms (most recent with ts <= 100ms)
    EXPECT_TRUE(ctx.HasInput("JOINT"));
    EXPECT_DOUBLE_EQ(ctx.Input("JOINT").Get<double>(), 0.95);

    // Joint@105ms should remain available for the next frame
    EXPECT_EQ(q_joint->Size(), 1);
    Packet remaining;
    EXPECT_TRUE(q_joint->Peek(remaining));
    EXPECT_DOUBLE_EQ(remaining.Get<double>(), 1.05);
}
