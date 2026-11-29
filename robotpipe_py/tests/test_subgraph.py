import pytest
import robotpipe as rp


class ScaleCalc(rp.Calculator):
    def __init__(self, factor=1):
        super().__init__()
        self.factor = factor

    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_int()
        return ctx.Output("OUT", rp.Packet.MakeInt(val * self.factor, ctx.InputTimestamp()))


class AddCalc(rp.Calculator):
    def __init__(self, offset=0):
        super().__init__()
        self.offset = offset

    def InitContract(self, contract):
        contract.AddAnyInput("IN")
        contract.AddAnyOutput("OUT")
        return rp.Status.Ok()

    def Process(self, ctx):
        val = ctx.Input("IN").as_int()
        return ctx.Output("OUT", rp.Packet.MakeInt(val + self.offset, ctx.InputTimestamp()))


def test_python_subgraph_composition():
    sub = rp.Graph()
    sub.AddStream("s_in")
    sub.AddStream("s_mid")
    sub.AddStream("s_out")

    n1 = rp.GraphNode("mul3", ScaleCalc(3), rp.PassThroughHandler(), "ScaleCalc")
    n1.ConnectInput("IN", "s_in")
    n1.ConnectOutput("OUT", "s_mid")
    sub.AddNode(n1)

    n2 = rp.GraphNode("add7", AddCalc(7), rp.PassThroughHandler(), "AddCalc")
    n2.ConnectInput("IN", "s_mid")
    n2.ConnectOutput("OUT", "s_out")
    sub.AddNode(n2)

    parent = rp.Graph()
    parent.AddStream("p_in")
    parent.AddStream("p_out")

    s = parent.AddSubgraphNode(
        id="sub_block",
        subgraph=sub,
        input_map={"X": "s_in"},
        output_map={"Y": "s_out"},
        parent_inputs={"X": "p_in"},
        parent_outputs={"Y": "p_out"},
        subgraph_name="PySubgraph",
    )
    assert s.ok()
    assert parent.Open().ok()

    ts = rp.Timestamp.FromMilliseconds(10)
    parent.PushInput("p_in", rp.Packet.MakeInt(4, ts))
    while parent.Step():
        pass

    ok, pkt = parent.PopOutput("p_out", 100)
    assert ok
    # 4 * 3 + 7 = 19
    assert pkt.as_int() == 19
    assert pkt.GetTimestamp() == ts
    parent.Stop()
