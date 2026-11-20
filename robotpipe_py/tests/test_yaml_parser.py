import pytest
import robotpipe as rp

def test_yaml_parser_pipeline():
    yaml_config = """
skill_name: "DelayPipeline"
version: "1.0"

streams:
  - name: "input_stream"
    capacity: 10
    policy: "DropOldest"
  - name: "output_stream"
    capacity: 10
    policy: "DropOldest"

nodes:
  - id: "delay_node"
    calculator: "Delay1Calculator"
    inputs:
      INPUT: "input_stream"
    outputs:
      OUTPUT: "output_stream"
    side_packets:
      INITIAL_VALUE: 99
      PRIME_ON_OPEN: false
    sync_policy: "PassThrough"
"""

    graph = rp.YamlParser.Parse(yaml_config)
    assert graph is not None
    assert graph.NodeCount() == 1
    assert graph.StreamCount() == 2

    assert graph.Open().ok()

    # Cycle 0 (input 100): emits INITIAL_VALUE = 99
    p = rp.Packet.MakeInt(100, rp.Timestamp(1_000_000))
    assert graph.PushInput("input_stream", p).ok()
    assert graph.Step() is True

    success, out_p = graph.PopOutput("output_stream", timeout_ms=50)
    assert success is True
    assert out_p.as_int() == 99

    # Cycle 1 (input 200): emits delayed value from cycle 0 = 100
    p2 = rp.Packet.MakeInt(200, rp.Timestamp(2_000_000))
    assert graph.PushInput("input_stream", p2).ok()
    assert graph.Step() is True

    success2, out_p2 = graph.PopOutput("output_stream", timeout_ms=50)
    assert success2 is True
    assert out_p2.as_int() == 100

    graph.Stop()
