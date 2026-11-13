#include <gtest/gtest.h>
#include "robotpipe/core/packet_queue.hpp"
#include <thread>
#include <chrono>

using namespace robotpipe::core;

TEST(PacketQueueTest, BasicPushPop) {
    PacketQueue queue(10, OverflowPolicy::kDropOldest);
    EXPECT_TRUE(queue.Empty());
    EXPECT_EQ(queue.Size(), 0);

    Timestamp t1 = Timestamp::FromMilliseconds(10);
    Timestamp t2 = Timestamp::FromMilliseconds(20);

    EXPECT_TRUE(queue.Push(Packet::Make<int>(t1, 100)).ok());
    EXPECT_TRUE(queue.Push(Packet::Make<int>(t2, 200)).ok());

    EXPECT_EQ(queue.Size(), 2);
    EXPECT_FALSE(queue.Empty());

    Packet peeked;
    EXPECT_TRUE(queue.Peek(peeked));
    EXPECT_EQ(peeked.Get<int>(), 100);
    EXPECT_EQ(peeked.GetTimestamp(), t1);

    Packet popped;
    EXPECT_TRUE(queue.Pop(popped));
    EXPECT_EQ(popped.Get<int>(), 100);

    EXPECT_TRUE(queue.Pop(popped));
    EXPECT_EQ(popped.Get<int>(), 200);

    EXPECT_TRUE(queue.Empty());
}

TEST(PacketQueueTest, DropOldestPolicy) {
    PacketQueue queue(3, OverflowPolicy::kDropOldest);

    for (int i = 1; i <= 5; ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(i * 10);
        EXPECT_TRUE(queue.Push(Packet::Make<int>(ts, i)).ok());
    }

    EXPECT_EQ(queue.Size(), 3);
    EXPECT_EQ(queue.DroppedCount(), 2);

    // Remaining items should be 3, 4, 5
    Packet p;
    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 3);

    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 4);

    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 5);

    EXPECT_TRUE(queue.Empty());
}

TEST(PacketQueueTest, DropNewestPolicy) {
    PacketQueue queue(3, OverflowPolicy::kDropNewest);

    for (int i = 1; i <= 5; ++i) {
        Timestamp ts = Timestamp::FromMilliseconds(i * 10);
        EXPECT_TRUE(queue.Push(Packet::Make<int>(ts, i)).ok());
    }

    EXPECT_EQ(queue.Size(), 3);
    EXPECT_EQ(queue.DroppedCount(), 2);

    // Remaining items should be 1, 2, 3
    Packet p;
    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 1);

    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 2);

    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 3);

    EXPECT_TRUE(queue.Empty());
}

TEST(PacketQueueTest, BlockingPolicy) {
    PacketQueue queue(2, OverflowPolicy::kBlock);

    EXPECT_TRUE(queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(10), 1)).ok());
    EXPECT_TRUE(queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(20), 2)).ok());

    std::atomic<bool> pushed_third{false};
    std::thread producer([&]() {
        // This push will block until an item is popped
        auto status = queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(30), 3));
        if (status.ok()) {
            pushed_third = true;
        }
    });

    // Give thread a moment to block
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_FALSE(pushed_third);

    // Pop one item, which should unblock the producer
    Packet p;
    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 1);

    producer.join();
    EXPECT_TRUE(pushed_third);
    EXPECT_EQ(queue.Size(), 2);
}

TEST(PacketQueueTest, DropBeforeTimestamp) {
    PacketQueue queue(10, OverflowPolicy::kDropOldest);

    queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(10), 10));
    queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(20), 20));
    queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(30), 30));
    queue.Push(Packet::Make<int>(Timestamp::FromMilliseconds(40), 40));

    // Drop all packets with ts < 30ms
    size_t dropped = queue.DropBefore(Timestamp::FromMilliseconds(30));
    EXPECT_EQ(dropped, 2);
    EXPECT_EQ(queue.Size(), 2);

    Packet p;
    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 30);
    EXPECT_TRUE(queue.Pop(p));
    EXPECT_EQ(p.Get<int>(), 40);
}
