import pytest
import robotpipe as rp

def test_packet_empty():
    p = rp.Packet()
    assert p.IsEmpty()
    assert p.GetTimestamp() == rp.Timestamp.Unset()
    assert p.get() is None

    p_empty_ts = rp.Packet.MakeEmpty(rp.Timestamp(500))
    assert p_empty_ts.IsEmpty()
    assert p_empty_ts.GetTimestamp().Nanoseconds() == 500

def test_packet_int():
    ts = rp.Timestamp(1000)
    p = rp.Packet.MakeInt(42, ts)
    assert not p.IsEmpty()
    assert p.GetTimestamp() == ts
    assert p.ValidateTypeInt()
    assert not p.ValidateTypeFloat()
    assert not p.ValidateTypeString()
    assert p.as_int() == 42
    assert p.get() == 42
    assert p.type_name() == "int"

def test_packet_float():
    ts = rp.Timestamp(2000)
    p = rp.Packet.MakeFloat(3.1415, ts)
    assert not p.IsEmpty()
    assert p.ValidateTypeFloat()
    assert pytest.approx(p.as_float(), 1e-4) == 3.1415
    assert pytest.approx(p.get(), 1e-4) == 3.1415
    assert p.type_name() == "double"

def test_packet_string():
    ts = rp.Timestamp(3000)
    p = rp.Packet.MakeString("hello_robotpipe", ts)
    assert not p.IsEmpty()
    assert p.ValidateTypeString()
    assert p.as_string() == "hello_robotpipe"
    assert p.get() == "hello_robotpipe"
    assert p.type_name() == "string"

def test_packet_bool():
    ts = rp.Timestamp(4000)
    p = rp.Packet.MakeBool(True, ts)
    assert not p.IsEmpty()
    assert p.ValidateTypeBool()
    assert p.as_bool() is True
    assert p.get() is True
    assert p.type_name() == "bool"

def test_packet_generic_make():
    p_int = rp.Packet.create(99)
    assert p_int.get() == 99

    p_flt = rp.Packet.create(1.234)
    assert pytest.approx(p_flt.get(), 1e-3) == 1.234

    p_str = rp.Packet.create("test_stream")
    assert p_str.get() == "test_stream"

    p_bool = rp.Packet.create(False)
    assert p_bool.get() is False

def test_packet_at_timestamp():
    p = rp.Packet.create(100, rp.Timestamp(10))
    p2 = p.AtTimestamp(rp.Timestamp(20))
    assert p.GetTimestamp().Nanoseconds() == 10
    assert p2.GetTimestamp().Nanoseconds() == 20
    assert p2.as_int() == 100
