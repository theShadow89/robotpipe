import pytest
import robotpipe as rp

class SquarerCalculator(rp.Calculator):
    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Open(self, ctx):
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_int()
        return ctx.Output("OUT", rp.Packet.MakeInt(val * val, ctx.InputTimestamp()))

    def Close(self, ctx):
        return rp.Status.Ok()

def test_telemetry_tracking_and_reset():
    graph = rp.Graph()
    assert graph.AddStream("in_stream", 5, rp.OverflowPolicy.DropOldest).ok()
    assert graph.AddStream("out_stream", 5, rp.OverflowPolicy.DropOldest).ok()

    node = rp.GraphNode("squarer", SquarerCalculator(), rp.PassThroughHandler(), "SquarerCalculator")
    node.ConnectInput("IN", "in_stream")
    node.ConnectOutput("OUT", "out_stream")

    assert graph.AddNode(node).ok()
    assert graph.Open().ok()

    # Initial telemetry
    t0 = graph.GetTelemetry()
    assert t0.is_open is True
    assert t0.total_node_executions == 0
    assert "squarer" in t0.nodes
    assert t0.nodes["squarer"].execution_count == 0

    # Step 1
    ts1 = rp.Timestamp(1000)
    assert graph.PushInput("in_stream", rp.Packet.MakeInt(4, ts1)).ok()
    assert graph.Step() is True

    t1 = graph.GetTelemetry()
    assert t1.total_node_executions == 1
    node_t = t1.nodes["squarer"]
    assert node_t.execution_count == 1
    assert node_t.calculator_type == "SquarerCalculator"
    assert node_t.last_input_timestamp.Nanoseconds() == 1000
    assert node_t.MeanExecutionTimeUs() >= 0.0

    # Pop output
    success, out_p = graph.PopOutput("out_stream", timeout_ms=50)
    assert success is True
    assert out_p.as_int() == 16

    # Reset telemetry
    graph.ResetTelemetry()
    t_reset = graph.GetTelemetry()
    assert t_reset.total_node_executions == 0
    assert t_reset.nodes["squarer"].execution_count == 0

    graph.Stop()

def test_graph_export_dot_and_mermaid():
    graph = rp.Graph()
    assert graph.AddStream("cam", 10, rp.OverflowPolicy.DropOldest).ok()
    assert graph.AddStream("act", 5, rp.OverflowPolicy.Block).ok()

    node = rp.GraphNode("worker", SquarerCalculator(), rp.PassThroughHandler(), "WorkerCalc")
    node.ConnectInput("IN", "cam")
    node.ConnectOutput("OUT", "act")
    assert graph.AddNode(node).ok()
    assert graph.Open().ok()

    # Step once
    assert graph.PushInput("cam", rp.Packet.MakeInt(3, rp.Timestamp(500))).ok()
    assert graph.Step() is True

    # Test DOT export
    opts = rp.GraphExportOptions()
    opts.graph_name = "TestGraph"
    opts.include_telemetry = True

    dot = graph.ToDot(opts)
    assert "digraph TestGraph" in dot
    assert "node_worker" in dot
    assert "stream_cam" in dot
    assert "stream_act" in dot
    assert 'label="IN"' in dot
    assert 'label="OUT"' in dot
    assert "1 runs" in dot

    # Test Mermaid export
    mermaid = graph.ToMermaid(opts)
    assert "flowchart LR" in mermaid
    assert "subgraph Nodes" in mermaid
    assert "subgraph Streams" in mermaid
    assert 'stream_cam -->|"IN"| node_worker' in mermaid
    assert 'node_worker -->|"OUT"| stream_act' in mermaid
    assert "1 runs" in mermaid

    # Test GraphExporter static methods directly
    dot_static = rp.GraphExporter.ToDot(graph, opts)
    assert dot_static == dot
    mermaid_static = rp.GraphExporter.ToMermaid(graph, opts)
    assert mermaid_static == mermaid

    graph.Stop()
