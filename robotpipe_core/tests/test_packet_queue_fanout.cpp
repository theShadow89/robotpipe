#include <gtest/gtest.h>
#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/packet_queue.hpp"

using namespace robotpipe::core;

static Packet P(int v) { return Packet::MakeCopy(v, Timestamp::FromNanoseconds(1000 + v)); }

TEST(PacketQueueFanOutTest, SubscriberReceivesEveryPacket) {
    PacketQueue q(10);
    auto sub = q.AddSubscriber();
    q.Push(P(1));
    q.Push(P(2));
    q.Push(P(3));
    EXPECT_EQ(q.Size(), 3u);
    EXPECT_EQ(sub->Size(), 3u);

    Packet packet;
    EXPECT_TRUE(q.TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 1);
    EXPECT_TRUE(q.TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 2);
    EXPECT_TRUE(q.TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 3);

    EXPECT_TRUE(sub->TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 1);
    EXPECT_TRUE(sub->TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 2);
    EXPECT_TRUE(sub->TryPop(packet));
    EXPECT_EQ(packet.Get<int>(), 3);
}

TEST(PacketQueueFanOutTest, BacklogIsCopiedOnlyOnRequest) {
    PacketQueue q(10);
    q.Push(P(1));
    auto without = q.AddSubscriber(false);
    auto with = q.AddSubscriber(true);
    EXPECT_EQ(without->Size(), 0u);
    EXPECT_EQ(with->Size(), 1u);
}

TEST(PacketQueueFanOutTest, CloseReachesSubscribers) {
    PacketQueue q(10);
    auto sub = q.AddSubscriber();
    q.Close();
    EXPECT_TRUE(sub->IsClosed());
    EXPECT_FALSE(q.Push(P(1)).ok());
}

TEST(PacketQueueFanOutTest, ReopenDiscardsOldPacketsAndAcceptsNewOnes) {
    PacketQueue q(10);
    auto sub = q.AddSubscriber();
    q.Push(P(1));
    q.Close();
    q.Reopen();
    EXPECT_TRUE(q.Empty());
    EXPECT_TRUE(sub->Empty());
    EXPECT_FALSE(q.IsClosed());
    EXPECT_FALSE(sub->IsClosed());
    EXPECT_TRUE(q.Push(P(2)).ok());
    EXPECT_EQ(q.Size(), 1u);
    EXPECT_EQ(sub->Size(), 1u);
}

TEST(PacketQueueFanOutTest, PushCountIncludesDroppedPackets) {
    PacketQueue q(1, OverflowPolicy::kDropNewest);
    q.Push(P(1));
    q.Push(P(2));
    q.Push(P(3));
    EXPECT_EQ(q.PushCount(), 3u);
    EXPECT_EQ(q.Size(), 1u);
    EXPECT_EQ(q.DroppedCount(), 2u);
}
