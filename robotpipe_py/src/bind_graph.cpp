#include "bindings.hpp"

#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/graph_node.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/graph/graph_telemetry.hpp"
#include "robotpipe/graph/graph_exporter.hpp"
#include "robotpipe/graph/graph_recorder.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"

#include <pybind11/stl.h>
#include <pybind11/functional.h>
#include <pybind11/chrono.h>

namespace py = pybind11;
using namespace robotpipe::core;
using namespace robotpipe::graph;

namespace robotpipe::python {

class PyGraphNode {
public:
    std::string id;
    py::object calc;
    std::shared_ptr<PyHandler> handler;
    std::string calculator_type;
    std::unordered_map<std::string, std::string> inputs;
    std::unordered_map<std::string, std::string> outputs;
    std::unordered_map<std::string, Packet> side_packets;

    PyGraphNode(std::string id_in,
                py::object calc_in,
                std::shared_ptr<PyHandler> handler_in = nullptr,
                std::string calc_type = "")
        : id(std::move(id_in)),
          calc(std::move(calc_in)),
          handler(std::move(handler_in)),
          calculator_type(std::move(calc_type)) {
        if (calculator_type.empty() && py::isinstance<py::str>(calc)) {
            calculator_type = calc.cast<std::string>();
        }
    }

    void ConnectInput(const std::string& tag, const std::string& stream) { inputs[tag] = stream; }
    void ConnectOutput(const std::string& tag, const std::string& stream) { outputs[tag] = stream; }
    void SetSidePacket(const std::string& tag, Packet p) { side_packets[tag] = std::move(p); }
    [[nodiscard]] const std::string& GetId() const noexcept { return id; }
    [[nodiscard]] const std::string& GetCalculatorType() const noexcept { return calculator_type; }
    void SetCalculatorType(std::string type) { calculator_type = std::move(type); }
    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetInputConnections() const noexcept { return inputs; }
    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetOutputConnections() const noexcept { return outputs; }
    [[nodiscard]] const std::unordered_map<std::string, Packet>& GetSidePackets() const noexcept { return side_packets; }

    [[nodiscard]] std::unique_ptr<GraphNode> Build() const {
        std::unique_ptr<Calculator> calculator;
        if (py::isinstance<py::str>(calc)) {
            std::string calc_name = calc.cast<std::string>();
            calculator = CalculatorRegistry::Instance().Create(calc_name);
            if (!calculator) {
                throw std::invalid_argument("Unknown calculator name: " + calc_name);
            }
        } else {
            calculator = std::make_unique<PyCalculatorAdapter>(calc);
        }

        std::unique_ptr<InputStreamHandler> in_handler;
        if (handler) {
            in_handler = handler->CreateHandler();
        } else {
            in_handler = std::make_unique<PassThroughHandler>();
        }

        auto node = std::make_unique<GraphNode>(id, std::move(calculator), std::move(in_handler), calculator_type);
        for (const auto& [tag, stream] : inputs) {
            node->ConnectInput(tag, stream);
        }
        for (const auto& [tag, stream] : outputs) {
            node->ConnectOutput(tag, stream);
        }
        for (const auto& [tag, pkt] : side_packets) {
            node->SetSidePacket(tag, pkt);
        }
        return node;
    }
};

void BindGraph(py::module_& m) {
    // ---------------------------------------------------------
    // Telemetry Structures
    // ---------------------------------------------------------
    py::class_<NodeTelemetry>(m, "NodeTelemetry")
        .def_readonly("node_id", &NodeTelemetry::node_id)
        .def_readonly("calculator_type", &NodeTelemetry::calculator_type)
        .def_readonly("execution_count", &NodeTelemetry::execution_count)
        .def_readonly("total_execution_time_ns", &NodeTelemetry::total_execution_time_ns)
        .def_readonly("last_execution_time_ns", &NodeTelemetry::last_execution_time_ns)
        .def_readonly("min_execution_time_ns", &NodeTelemetry::min_execution_time_ns)
        .def_readonly("max_execution_time_ns", &NodeTelemetry::max_execution_time_ns)
        .def_readonly("last_input_timestamp", &NodeTelemetry::last_input_timestamp)
        .def_readonly("error_count", &NodeTelemetry::error_count)
        .def_readonly("last_error", &NodeTelemetry::last_error)
        .def("MeanExecutionTimeUs", &NodeTelemetry::MeanExecutionTimeUs)
        .def("LastExecutionTimeUs", &NodeTelemetry::LastExecutionTimeUs)
        .def("MinExecutionTimeUs", &NodeTelemetry::MinExecutionTimeUs)
        .def("MaxExecutionTimeUs", &NodeTelemetry::MaxExecutionTimeUs)
        .def("__repr__", [](const NodeTelemetry& t) {
            return "<NodeTelemetry: " + t.node_id + " (" + t.calculator_type + ") " +
                   std::to_string(t.execution_count) + " runs, mean=" +
                   std::to_string(t.MeanExecutionTimeUs()) + " us>";
        });

    py::class_<StreamTelemetry>(m, "StreamTelemetry")
        .def_readonly("stream_name", &StreamTelemetry::stream_name)
        .def_readonly("current_size", &StreamTelemetry::current_size)
        .def_readonly("max_capacity", &StreamTelemetry::max_capacity)
        .def_readonly("dropped_count", &StreamTelemetry::dropped_count)
        .def_readonly("policy", &StreamTelemetry::policy)
        .def("PolicyString", &StreamTelemetry::PolicyString)
        .def("__repr__", [](const StreamTelemetry& s) {
            return "<StreamTelemetry: " + s.stream_name + " size=" +
                   std::to_string(s.current_size) + "/" + std::to_string(s.max_capacity) +
                   " dropped=" + std::to_string(s.dropped_count) + ">";
        });

    py::class_<GraphTelemetry>(m, "GraphTelemetry")
        .def_readonly("nodes", &GraphTelemetry::nodes)
        .def_readonly("streams", &GraphTelemetry::streams)
        .def_readonly("total_node_executions", &GraphTelemetry::total_node_executions)
        .def_readonly("is_open", &GraphTelemetry::is_open)
        .def_readonly("is_running", &GraphTelemetry::is_running)
        .def("__repr__", [](const GraphTelemetry& g) {
            return "<GraphTelemetry: " + std::to_string(g.nodes.size()) + " nodes, " +
                   std::to_string(g.streams.size()) + " streams, total_executions=" +
                   std::to_string(g.total_node_executions) + ">";
        });

    // ---------------------------------------------------------
    // GraphExportOptions & GraphExporter
    // ---------------------------------------------------------
    py::class_<GraphExportOptions>(m, "GraphExportOptions")
        .def(py::init<>())
        .def_readwrite("include_telemetry", &GraphExportOptions::include_telemetry)
        .def_readwrite("include_side_packets", &GraphExportOptions::include_side_packets)
        .def_readwrite("include_stream_details", &GraphExportOptions::include_stream_details)
        .def_readwrite("graph_name", &GraphExportOptions::graph_name)
        .def_readwrite("rankdir", &GraphExportOptions::rankdir);

    py::class_<GraphExporter>(m, "GraphExporter")
        .def_static("ToDot", &GraphExporter::ToDot, py::arg("graph"), py::arg("options") = GraphExportOptions{})
        .def_static("ToMermaid", &GraphExporter::ToMermaid, py::arg("graph"), py::arg("options") = GraphExportOptions{});

    // ---------------------------------------------------------
    // CalculatorRegistry (Singleton with private destructor)
    // ---------------------------------------------------------
    py::class_<CalculatorRegistry, std::unique_ptr<CalculatorRegistry, py::nodelete>>(m, "CalculatorRegistry")
        .def_static("Instance", &CalculatorRegistry::Instance, py::return_value_policy::reference)
        .def("Has", &CalculatorRegistry::Has, py::arg("name"))
        .def("GetRegisteredNames", &CalculatorRegistry::GetRegisteredNames)
        .def("Register", [](CalculatorRegistry& reg, const std::string& name, py::function factory) {
            // The registry outlives the interpreter: releasing the function there would crash
            const py::handle callable = factory.inc_ref();
            return reg.Register(name, [callable]() -> std::unique_ptr<Calculator> {
                py::gil_scoped_acquire acquire;
                auto obj = callable();
                return std::make_unique<PyCalculatorAdapter>(obj);
            });
        }, py::arg("name"), py::arg("factory"));

    // ---------------------------------------------------------
    // GraphNode
    // ---------------------------------------------------------
    py::class_<PyGraphNode>(m, "GraphNode")
        .def(py::init<std::string, py::object, std::shared_ptr<PyHandler>, std::string>(),
             py::arg("id"), py::arg("calculator"), py::arg("handler") = nullptr, py::arg("calculator_type") = "")
        .def("GetId", &PyGraphNode::GetId)
        .def("GetCalculatorType", &PyGraphNode::GetCalculatorType)
        .def("SetCalculatorType", &PyGraphNode::SetCalculatorType, py::arg("type"))
        .def("ConnectInput", &PyGraphNode::ConnectInput, py::arg("tag"), py::arg("stream_name"))
        .def("ConnectOutput", &PyGraphNode::ConnectOutput, py::arg("tag"), py::arg("stream_name"))
        .def("SetSidePacket", &PyGraphNode::SetSidePacket, py::arg("tag"), py::arg("packet"))
        .def("GetInputConnections", &PyGraphNode::GetInputConnections)
        .def("GetOutputConnections", &PyGraphNode::GetOutputConnections)
        .def("GetSidePackets", &PyGraphNode::GetSidePackets)
        .def("__repr__", [](const PyGraphNode& n) {
            return "<GraphNode: id='" + n.GetId() + "' type='" + n.GetCalculatorType() + "'>";
        });

    // ---------------------------------------------------------
    // Graph
    // ---------------------------------------------------------
    py::class_<Graph, std::shared_ptr<Graph>>(m, "Graph")
        .def(py::init<>())
        .def("AddStream", &Graph::AddStream,
             py::arg("stream_name"),
             py::arg("max_capacity") = 100,
             py::arg("policy") = OverflowPolicy::kDropOldest)
        .def("HasStream", [](const Graph& g, const std::string& name) {
            return g.GetStream(name) != nullptr;
        }, py::arg("stream_name"))
        .def("AddNode", [](Graph& g, const PyGraphNode& py_node) {
            return g.AddNode(py_node.Build());
        }, py::arg("node"))
        .def("AddSubgraphNode", [](Graph& g,
                                     const std::string& id,
                                     std::shared_ptr<Graph> subgraph,
                                     const std::unordered_map<std::string, std::string>& input_map,
                                     const std::unordered_map<std::string, std::string>& output_map,
                                     const std::unordered_map<std::string, std::string>& parent_inputs,
                                     const std::unordered_map<std::string, std::string>& parent_outputs,
                                     std::shared_ptr<PyHandler> handler,
                                     const std::string& subgraph_name) {
            auto calc = std::make_unique<SubgraphCalculator>(
                std::move(subgraph), input_map, output_map, subgraph_name);
            auto cpp_handler = handler ? handler->CreateHandler() : std::make_unique<PassThroughHandler>();
            auto node = std::make_unique<GraphNode>(
                id, std::move(calc), std::move(cpp_handler), "Subgraph(" + subgraph_name + ")");
            for (const auto& [tag, stream] : parent_inputs) {
                node->ConnectInput(tag, stream);
            }
            for (const auto& [tag, stream] : parent_outputs) {
                node->ConnectOutput(tag, stream);
            }
            return g.AddNode(std::move(node));
        },
        py::arg("id"),
        py::arg("subgraph"),
        py::arg("input_map"),
        py::arg("output_map"),
        py::arg("parent_inputs"),
        py::arg("parent_outputs"),
        py::arg("handler") = nullptr,
        py::arg("subgraph_name") = "subgraph")
        .def("SetSidePacket", &Graph::SetSidePacket,
             py::arg("node_id"), py::arg("tag"), py::arg("packet"))
        .def("SetGlobalSidePacket", &Graph::SetGlobalSidePacket,
             py::arg("tag"), py::arg("packet"))
        .def("PushInput", &Graph::PushInput,
             py::arg("stream_name"), py::arg("packet"))
        .def("PopOutput", [](Graph& g, const std::string& stream_name, int64_t timeout_ms) {
            Packet out_packet;
            std::chrono::milliseconds timeout = (timeout_ms < 0)
                ? std::chrono::milliseconds::max()
                : std::chrono::milliseconds(timeout_ms);
            bool ok = g.PopOutput(stream_name, out_packet, timeout);
            return py::make_tuple(ok, out_packet);
        }, py::arg("stream_name"), py::arg("timeout_ms") = 0)
        .def("Open", &Graph::Open)
        .def("Step", &Graph::Step)
        .def("Start", &Graph::Start, py::arg("num_workers") = 2)
        .def("Stop", &Graph::Stop)
        .def("IsOpen", &Graph::IsOpen)
        .def("IsRunning", &Graph::IsRunning)
        .def("NodeCount", &Graph::NodeCount)
        .def("StreamCount", &Graph::StreamCount)
        .def("GetTelemetry", &Graph::GetTelemetry)
        .def("ResetTelemetry", &Graph::ResetTelemetry)
        .def("ToDot", &Graph::ToDot, py::arg("options") = GraphExportOptions{})
        .def("ToMermaid", &Graph::ToMermaid, py::arg("options") = GraphExportOptions{})
        .def("AttachRecorder", &Graph::AttachRecorder,
             py::arg("recorder"),
             py::arg("tap_streams") = std::vector<std::string>{})
        .def("DetachRecorder", &Graph::DetachRecorder)
        .def("__repr__", [](const Graph& g) {
            return "<Graph: nodes=" + std::to_string(g.NodeCount()) +
                   ", streams=" + std::to_string(g.StreamCount()) +
                   ", open=" + (g.IsOpen() ? "True" : "False") +
                   ", running=" + (g.IsRunning() ? "True" : "False") + ">";
        });

    // ---------------------------------------------------------
    // GraphValidator
    // ---------------------------------------------------------
    py::class_<GraphValidator>(m, "GraphValidator")
        .def_static("Validate", [](const Graph& graph) {
            return GraphValidator::Validate(graph);
        }, py::arg("graph"));

    // ---------------------------------------------------------
    // YamlParser
    // ---------------------------------------------------------
    py::class_<YamlParser>(m, "YamlParser")
        .def_static("ParseString", &YamlParser::ParseString,
                    py::arg("yaml_content"), py::arg("out_graph"))
        .def_static("ParseFile", &YamlParser::ParseFile,
                    py::arg("filepath"), py::arg("out_graph"))
        .def_static("Parse", [](const std::string& yaml_content) {
            auto graph = std::make_shared<Graph>();
            auto status = YamlParser::ParseString(yaml_content, *graph);
            if (!status.ok()) {
                throw std::runtime_error("YamlParser failed: " + status.ToString());
            }
            return graph;
        }, py::arg("yaml_content"))
        .def_static("ParseFromFile", [](const std::string& filepath) {
            auto graph = std::make_shared<Graph>();
            auto status = YamlParser::ParseFile(filepath, *graph);
            if (!status.ok()) {
                throw std::runtime_error("YamlParser failed: " + status.ToString());
            }
            return graph;
        }, py::arg("filepath"));

    // ---------------------------------------------------------
    // Deterministic Record & Replay
    // ---------------------------------------------------------
    py::class_<RecordedPacket>(m, "RecordedPacket")
        .def_readonly("stream_name", &RecordedPacket::stream_name)
        .def_readonly("packet", &RecordedPacket::packet);

    py::class_<GraphRecorder, std::shared_ptr<GraphRecorder>>(m, "GraphRecorder")
        .def(py::init<>())
        .def("Start", &GraphRecorder::Start, py::arg("filepath"))
        .def("StartInMemory", &GraphRecorder::StartInMemory)
        .def("Stop", &GraphRecorder::Stop)
        .def("IsRecording", &GraphRecorder::IsRecording)
        .def("RecordedCount", &GraphRecorder::RecordedCount)
        .def("Record", &GraphRecorder::Record, py::arg("stream_name"), py::arg("packet"))
        .def("GetInMemoryRecords", &GraphRecorder::GetInMemoryRecords)
        .def("SaveInMemoryToFile", &GraphRecorder::SaveInMemoryToFile, py::arg("filepath"));

    py::class_<GraphReplayer>(m, "GraphReplayer")
        .def(py::init<>())
        .def("LoadFromFile", &GraphReplayer::LoadFromFile, py::arg("filepath"))
        .def("LoadFromMemory", &GraphReplayer::LoadFromMemory, py::arg("records"))
        .def("SortByTimestamp", &GraphReplayer::SortByTimestamp)
        .def("RecordCount", &GraphReplayer::RecordCount)
        .def("GetRecords", &GraphReplayer::GetRecords)
        .def("HasNext", &GraphReplayer::HasNext)
        .def("CurrentIndex", &GraphReplayer::CurrentIndex)
        .def("Reset", &GraphReplayer::Reset)
        .def("ReplayNext", &GraphReplayer::ReplayNext, py::arg("graph"), py::arg("step_graph") = true)
        .def("ReplayAllSync", &GraphReplayer::ReplayAllSync, py::arg("graph"))
        .def("ReplayRealtime", &GraphReplayer::ReplayRealtime, py::arg("graph"), py::arg("speed_multiplier") = 1.0);
}

} // namespace robotpipe::python
