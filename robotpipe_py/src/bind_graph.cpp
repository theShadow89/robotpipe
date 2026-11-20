#include "bindings.hpp"

#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/graph_node.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/graph_validator.hpp"
#include "robotpipe/graph/yaml_parser.hpp"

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
    std::unordered_map<std::string, std::string> inputs;
    std::unordered_map<std::string, std::string> outputs;
    std::unordered_map<std::string, Packet> side_packets;

    PyGraphNode(std::string id_in, py::object calc_in, std::shared_ptr<PyHandler> handler_in = nullptr)
        : id(std::move(id_in)), calc(std::move(calc_in)), handler(std::move(handler_in)) {}

    void ConnectInput(const std::string& tag, const std::string& stream) { inputs[tag] = stream; }
    void ConnectOutput(const std::string& tag, const std::string& stream) { outputs[tag] = stream; }
    void SetSidePacket(const std::string& tag, Packet p) { side_packets[tag] = std::move(p); }
    [[nodiscard]] const std::string& GetId() const noexcept { return id; }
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

        auto node = std::make_unique<GraphNode>(id, std::move(calculator), std::move(in_handler));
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
    // CalculatorRegistry (Singleton with private destructor)
    // ---------------------------------------------------------
    py::class_<CalculatorRegistry, std::unique_ptr<CalculatorRegistry, py::nodelete>>(m, "CalculatorRegistry")
        .def_static("Instance", &CalculatorRegistry::Instance, py::return_value_policy::reference)
        .def("Has", &CalculatorRegistry::Has, py::arg("name"))
        .def("GetRegisteredNames", &CalculatorRegistry::GetRegisteredNames)
        .def("Register", [](CalculatorRegistry& reg, const std::string& name, py::function factory) {
            return reg.Register(name, [factory]() -> std::unique_ptr<Calculator> {
                py::gil_scoped_acquire acquire;
                auto obj = factory();
                return std::make_unique<PyCalculatorAdapter>(obj);
            });
        }, py::arg("name"), py::arg("factory"));

    // ---------------------------------------------------------
    // GraphNode
    // ---------------------------------------------------------
    py::class_<PyGraphNode>(m, "GraphNode")
        .def(py::init<std::string, py::object, std::shared_ptr<PyHandler>>(),
             py::arg("id"), py::arg("calculator"), py::arg("handler") = nullptr)
        .def("GetId", &PyGraphNode::GetId)
        .def("ConnectInput", &PyGraphNode::ConnectInput, py::arg("tag"), py::arg("stream_name"))
        .def("ConnectOutput", &PyGraphNode::ConnectOutput, py::arg("tag"), py::arg("stream_name"))
        .def("SetSidePacket", &PyGraphNode::SetSidePacket, py::arg("tag"), py::arg("packet"))
        .def("GetInputConnections", &PyGraphNode::GetInputConnections)
        .def("GetOutputConnections", &PyGraphNode::GetOutputConnections)
        .def("GetSidePackets", &PyGraphNode::GetSidePackets)
        .def("__repr__", [](const PyGraphNode& n) {
            return "<GraphNode: id='" + n.GetId() + "'>";
        });

    // ---------------------------------------------------------
    // Graph
    // ---------------------------------------------------------
    py::class_<Graph>(m, "Graph")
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
            auto graph = std::make_unique<Graph>();
            auto status = YamlParser::ParseString(yaml_content, *graph);
            if (!status.ok()) {
                throw std::runtime_error("YamlParser failed: " + status.ToString());
            }
            return graph;
        }, py::arg("yaml_content"))
        .def_static("ParseFromFile", [](const std::string& filepath) {
            auto graph = std::make_unique<Graph>();
            auto status = YamlParser::ParseFile(filepath, *graph);
            if (!status.ok()) {
                throw std::runtime_error("YamlParser failed: " + status.ToString());
            }
            return graph;
        }, py::arg("filepath"));
}

} // namespace robotpipe::python
