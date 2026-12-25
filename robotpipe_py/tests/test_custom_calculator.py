import subprocess
import sys

import pytest
import robotpipe as rp

class MultiplierCalculator(rp.Calculator):
    def InitContract(self, contract):
        s1 = contract.AddAnyInput("IN")
        if not s1.ok():
            return s1
        s2 = contract.AddAnyOutput("OUT")
        if not s2.ok():
            return s2
        s3 = contract.AddAnySidePacket("FACTOR", optional=True)
        if not s3.ok():
            return s3
        return rp.Status.Ok()

    def Open(self, ctx):
        self.factor = 2
        if ctx.HasSidePacket("FACTOR"):
            self.factor = ctx.SidePacket("FACTOR").as_int()
        return rp.Status.Ok()

    def Process(self, ctx):
        in_p = ctx.Input("IN")
        val = in_p.as_int()
        out_val = val * self.factor
        out_p = rp.Packet.MakeInt(out_val, ctx.InputTimestamp())
        return ctx.Output("OUT", out_p)

    def Close(self, ctx):
        return rp.Status.Ok()

def test_python_subclassed_calculator():
    calc = MultiplierCalculator()
    graph = rp.Graph()
    assert graph.AddStream("raw_values").ok()
    assert graph.AddStream("scaled_values").ok()

    node = rp.GraphNode("mult_node", calc, rp.PassThroughHandler())
    node.ConnectInput("IN", "raw_values")
    node.ConnectOutput("OUT", "scaled_values")
    node.SetSidePacket("FACTOR", rp.Packet.MakeInt(5))

    assert graph.AddNode(node).ok()
    assert graph.Open().ok()

    # Push 7 at t=100
    p = rp.Packet.MakeInt(7, rp.Timestamp(100))
    assert graph.PushInput("raw_values", p).ok()

    # Step
    assert graph.Step() is True

    # Pop scaled output: 7 * 5 = 35
    success, out_p = graph.PopOutput("scaled_values", timeout_ms=50)
    assert success is True
    assert out_p.as_int() == 35
    assert out_p.GetTimestamp().Nanoseconds() == 100

    graph.Stop()

def test_registered_calculator_does_not_crash_at_exit():
    code = (
        "import robotpipe as rp\n"
        "rp.CalculatorRegistry.Instance().Register('ExitTest', lambda: None)\n"
    )
    assert subprocess.run([sys.executable, "-c", code]).returncode == 0
