"""
RobotPipe: MediaPipe-inspired C++20 dataflow framework for ROS 2 robot skills.
Python Bindings.
"""

from ._robotpipe import (
    Timestamp,
    StatusCode,
    Status,
    OverflowPolicy,
    Packet,
    InputStreamHandler,
    PassThroughHandler,
    ExactTimeSyncHandler,
    ApproximateTimeSyncHandler,
    LatestOnlyHandler,
    CalculatorContract,
    CalculatorContext,
    CalculatorRegistry,
    GraphNode,
    Graph,
    GraphValidator,
    YamlParser,
    NodeTelemetry,
    StreamTelemetry,
    GraphTelemetry,
    GraphExportOptions,
    GraphExporter,
    RecordedPacket,
    GraphRecorder,
    GraphReplayer,
)

__version__ = "0.1.0"

class Calculator:
    """Base class for Python-defined Calculators in RobotPipe."""
    def InitContract(self, contract: CalculatorContract) -> Status:
        return Status.Ok()

    def Open(self, ctx: CalculatorContext) -> Status:
        return Status.Ok()

    def Process(self, ctx: CalculatorContext) -> Status:
        raise NotImplementedError("Calculator.Process must be implemented")

    def Close(self, ctx: CalculatorContext) -> Status:
        return Status.Ok()

# Convenience aliases and helpers
Packet.create = staticmethod(Packet.Make)

__all__ = [
    "Timestamp",
    "StatusCode",
    "Status",
    "OverflowPolicy",
    "Packet",
    "InputStreamHandler",
    "PassThroughHandler",
    "ExactTimeSyncHandler",
    "ApproximateTimeSyncHandler",
    "LatestOnlyHandler",
    "CalculatorContract",
    "CalculatorContext",
    "Calculator",
    "CalculatorRegistry",
    "GraphNode",
    "Graph",
    "GraphValidator",
    "YamlParser",
    "NodeTelemetry",
    "StreamTelemetry",
    "GraphTelemetry",
    "GraphExportOptions",
    "GraphExporter",
    "RecordedPacket",
    "GraphRecorder",
    "GraphReplayer",
    "__version__",
]
