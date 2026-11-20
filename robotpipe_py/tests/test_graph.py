import pytest
import robotpipe as rp

def test_graph_construction_and_step():
    graph = rp.Graph()
    assert graph.AddStream("in_stream").ok()
    assert graph.AddStream("delayed_stream").ok()

    # Use Delay1Calculator from registry
    node = rp.GraphNode("delay_node", "Delay1Calculator", rp.PassThroughHandler())
    node.ConnectInput("INPUT", "in_stream")
    node.ConnectOutput("OUTPUT", "delayed_stream")
    node.SetSidePacket("INITIAL_VALUE", rp.Packet.MakeInt(99))
    node.SetSidePacket("PRIME_ON_OPEN", rp.Packet.MakeBool(False))

    assert graph.AddNode(node).ok()
    assert graph.NodeCount() == 1
    assert graph.StreamCount() == 2

    # Validate graph
    status = rp.GraphValidator.Validate(graph)
    assert status.ok()

    # Open graph
    assert graph.Open().ok()
    assert graph.IsOpen()

    # Push a packet at t=10ms (cycle 0)
    t1 = rp.Timestamp.FromMilliseconds(10)
    p1 = rp.Packet.MakeInt(42, t1)
    assert graph.PushInput("in_stream", p1).ok()

    # Step execution
    stepped = graph.Step()
    assert stepped is True

    # Pop output: cycle 0 emits INITIAL_VALUE (99)
    success, out_p = graph.PopOutput("delayed_stream", timeout_ms=50)
    assert success is True
    assert not out_p.IsEmpty()
    assert out_p.as_int() == 99
    assert out_p.GetTimestamp() == t1

    # Push second packet at t=20ms (cycle 1)
    t2 = rp.Timestamp.FromMilliseconds(20)
    p2 = rp.Packet.MakeInt(77, t2)
    assert graph.PushInput("in_stream", p2).ok()
    assert graph.Step() is True

    # Pop output: cycle 1 emits delayed value from cycle 0 (42)
    success2, out_p2 = graph.PopOutput("delayed_stream", timeout_ms=50)
    assert success2 is True
    assert out_p2.as_int() == 42
    assert out_p2.GetTimestamp() == t2

    graph.Stop()
    assert not graph.IsOpen()
