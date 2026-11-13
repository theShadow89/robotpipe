#include <gtest/gtest.h>
#include "robotpipe/core/packet.hpp"

using namespace robotpipe::core;

struct RobotPose {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
    bool operator==(const RobotPose&) const = default;
};

TEST(PacketTest, EmptyPacket) {
    Packet empty;
    EXPECT_TRUE(empty.IsEmpty());
    EXPECT_TRUE(empty.GetTimestamp().IsUnset());
    EXPECT_THROW({ (void)empty.Get<int>(); }, std::runtime_error);

    Packet empty_with_ts = Packet::MakeEmpty(Timestamp::FromMilliseconds(42));
    EXPECT_TRUE(empty_with_ts.IsEmpty());
    EXPECT_EQ(empty_with_ts.GetTimestamp().milliseconds(), 42);
}

TEST(PacketTest, ValuePacket) {
    Timestamp ts = Timestamp::FromMilliseconds(100);
    Packet p = Packet::Make<int>(ts, 12345);

    EXPECT_FALSE(p.IsEmpty());
    EXPECT_EQ(p.GetTimestamp(), ts);
    EXPECT_TRUE(p.ValidateType<int>());
    EXPECT_FALSE(p.ValidateType<double>());
    EXPECT_FALSE(p.ValidateType<std::string>());

    EXPECT_EQ(p.Get<int>(), 12345);
    EXPECT_THROW({ (void)p.Get<double>(); }, std::runtime_error);
}

TEST(PacketTest, CustomStructZeroCopyShared) {
    Timestamp ts = Timestamp::FromMilliseconds(200);
    auto shared_pose = std::make_shared<const RobotPose>(RobotPose{1.5, 2.5, 0.785});

    Packet p1 = Packet::MakeShared(shared_pose, ts);
    Packet p2 = p1; // Copy packet envelope

    EXPECT_TRUE(p1.ValidateType<RobotPose>());
    EXPECT_TRUE(p2.ValidateType<RobotPose>());

    // Verify both point to the identical underlying memory (Zero-Copy)
    EXPECT_EQ(p1.GetShared<RobotPose>().get(), p2.GetShared<RobotPose>().get());
    EXPECT_EQ(p1.Get<RobotPose>().x, 1.5);
    EXPECT_EQ(p1.Get<RobotPose>().y, 2.5);
    EXPECT_EQ(p1.Get<RobotPose>().theta, 0.785);
}

TEST(PacketTest, StringRepresentation) {
    Timestamp ts = Timestamp::FromMilliseconds(50);
    Packet p = Packet::Make<std::string>(ts, "HelloRobot");

    std::string str = p.ToString();
    EXPECT_NE(str.find("Packet"), std::string::npos);
    EXPECT_NE(str.find("50000000 ns"), std::string::npos);
}
