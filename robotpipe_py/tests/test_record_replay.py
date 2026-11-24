import os
import tempfile
import pytest
import robotpipe as rp

class DoublerCalculator(rp.Calculator):
    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_int()
        return ctx.Output("OUT", rp.Packet.MakeInt(val * 2, ctx.InputTimestamp()))

def _build_test_graph():
    graph = rp.Graph()
    assert graph.AddStream("in_stream").ok()
    assert graph.AddStream("out_stream").ok()
    node = rp.GraphNode("doubler", DoublerCalculator(), rp.PassThroughHandler(), "DoublerCalculator")
    node.ConnectInput("IN", "in_stream")
    node.ConnectOutput("OUT", "out_stream")
    assert graph.AddNode(node).ok()
    return graph

def test_python_record_and_replay_file():
    with tempfile.TemporaryDirectory() as tmpdir:
        rec_path = os.path.join(tmpdir, "test_session.rprec")

        # 1. Live recording
        live_graph = _build_test_graph()
        recorder = rp.GraphRecorder()
        assert recorder.Start(rec_path).ok()
        live_graph.AttachRecorder(recorder)
        assert live_graph.Open().ok()

        live_results = []
        for i in range(1, 5):
            ts = rp.Timestamp.FromMilliseconds(i * 10)
            assert live_graph.PushInput("in_stream", rp.Packet.MakeInt(i * 3, ts)).ok()
            assert live_graph.Step() is True
            ok, pkt = live_graph.PopOutput("out_stream", timeout_ms=50)
            assert ok is True
            live_results.append((pkt.GetTimestamp().Nanoseconds(), pkt.as_int()))

        recorder.Stop()
        assert recorder.RecordedCount() == 4
        live_graph.Stop()

        # 2. Offline deterministic replay
        replay_graph = _build_test_graph()
        assert replay_graph.Open().ok()

        replayer = rp.GraphReplayer()
        assert replayer.LoadFromFile(rec_path).ok()
        assert replayer.RecordCount() == 4
        assert replayer.ReplayAllSync(replay_graph).ok()
        assert not replayer.HasNext()

        for expected_ts, expected_val in live_results:
            ok, pkt = replay_graph.PopOutput("out_stream", timeout_ms=50)
            assert ok is True
            assert pkt.GetTimestamp().Nanoseconds() == expected_ts
            assert pkt.as_int() == expected_val

        replay_graph.Stop()
