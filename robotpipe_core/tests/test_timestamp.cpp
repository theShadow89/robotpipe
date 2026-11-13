#include <gtest/gtest.h>
#include "robotpipe/core/timestamp.hpp"

using namespace robotpipe::core;

TEST(TimestampTest, SentinelValues) {
    Timestamp unset = Timestamp::Unset();
    Timestamp min = Timestamp::Min();
    Timestamp max = Timestamp::Max();
    Timestamp completed = Timestamp::Completed();

    EXPECT_TRUE(unset.IsUnset());
    EXPECT_TRUE(unset.IsSpecial());
    EXPECT_FALSE(unset.IsRangeValue());

    EXPECT_TRUE(min.IsMin());
    EXPECT_TRUE(min.IsSpecial());

    EXPECT_TRUE(max.IsMax());
    EXPECT_TRUE(max.IsSpecial());

    EXPECT_TRUE(completed.IsCompleted());
    EXPECT_TRUE(completed.IsSpecial());

    // Ordering of sentinels
    EXPECT_LT(unset, min);
    EXPECT_LT(min, max);
    EXPECT_LT(max, completed);
}

TEST(TimestampTest, FactoryAndConversions) {
    Timestamp t_ns = Timestamp::FromNanoseconds(1'500'000'000LL);
    EXPECT_EQ(t_ns.nanoseconds(), 1'500'000'000LL);
    EXPECT_EQ(t_ns.microseconds(), 1'500'000LL);
    EXPECT_EQ(t_ns.milliseconds(), 1'500LL);
    EXPECT_DOUBLE_EQ(t_ns.seconds(), 1.5);

    Timestamp t_sec_nsec = Timestamp::FromSecAndNsec(1, 500'000'000);
    EXPECT_EQ(t_ns, t_sec_nsec);

    Timestamp t_us = Timestamp::FromMicroseconds(100);
    EXPECT_EQ(t_us.nanoseconds(), 100'000LL);

    Timestamp t_ms = Timestamp::FromMilliseconds(250);
    EXPECT_EQ(t_ms.nanoseconds(), 250'000'000LL);
}

TEST(TimestampTest, ArithmeticAndComparison) {
    Timestamp t1 = Timestamp::FromMilliseconds(100);
    Timestamp t2 = Timestamp::FromMilliseconds(150);

    EXPECT_LT(t1, t2);
    EXPECT_LE(t1, t2);
    EXPECT_GT(t2, t1);
    EXPECT_GE(t2, t1);
    EXPECT_NE(t1, t2);

    int64_t diff = t2 - t1;
    EXPECT_EQ(diff, 50'000'000LL); // 50ms in ns

    Timestamp t3 = t1 + 50'000'000LL;
    EXPECT_EQ(t3, t2);

    Timestamp t4 = t2 - 50'000'000LL;
    EXPECT_EQ(t4, t1);
}

TEST(TimestampTest, RangeValues) {
    Timestamp valid = Timestamp::FromMilliseconds(10);
    EXPECT_TRUE(valid.IsRangeValue());
    EXPECT_FALSE(valid.IsSpecial());

    EXPECT_FALSE(Timestamp::Unset().IsRangeValue());
    EXPECT_FALSE(Timestamp::Min().IsRangeValue());
    EXPECT_FALSE(Timestamp::Max().IsRangeValue());
    EXPECT_FALSE(Timestamp::Completed().IsRangeValue());
}
