import pytest
import robotpipe as rp

def test_timestamp_default_and_sentinels():
    t_default = rp.Timestamp()
    assert t_default == rp.Timestamp.Unset()
    assert t_default.IsSpecial()

    t_unset = rp.Timestamp.Unset()
    t_min = rp.Timestamp.Min()
    t_max = rp.Timestamp.Max()
    t_completed = rp.Timestamp.Completed()

    assert t_unset.IsSpecial()
    assert t_min.IsSpecial()
    assert t_max.IsSpecial()
    assert t_completed.IsSpecial()

    assert t_unset != t_min
    assert t_min != t_max

def test_timestamp_nanoseconds_and_seconds():
    t = rp.Timestamp(1_500_000_000)
    assert not t.IsSpecial()
    assert t.Nanoseconds() == 1_500_000_000
    assert pytest.approx(t.Seconds(), 1e-6) == 1.5

    t2 = rp.Timestamp.FromSeconds(2.25)
    assert t2.Nanoseconds() == 2_250_000_000
    assert pytest.approx(t2.Seconds(), 1e-6) == 2.25

def test_timestamp_comparisons():
    t1 = rp.Timestamp(100)
    t2 = rp.Timestamp(200)
    t3 = rp.Timestamp(100)

    assert t1 < t2
    assert t1 <= t2
    assert t2 > t1
    assert t2 >= t1
    assert t1 == t3
    assert t1 != t2

def test_timestamp_arithmetic():
    t = rp.Timestamp(1_000)
    t_add = t + 500
    assert t_add.Nanoseconds() == 1_500

    t_sub = t_add - 200
    assert t_sub.Nanoseconds() == 1_300

    diff = t_sub - t
    assert diff == 300
