#include "robotpipe/graph/graph_exporter.hpp"
#include "robotpipe/graph/graph.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"
#include <sstream>
#include <iomanip>
#include <algorithm>

namespace robotpipe::graph {

namespace {

std::string SanitizeId(const std::string& input) {
    std::string out;
    out.reserve(input.size());
    for (char c : input) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_') {
            out.push_back(c);
        } else {
            out.push_back('_');
        }
    }
    return out;
}

std::string EscapeLabel(const std::string& input) {
    std::string out;
    out.reserve(input.size());
    for (char c : input) {
        if (c == '"') {
            out += "\\\"";
        } else if (c == '\\') {
            out += "\\\\";
        } else {
            out.push_back(c);
        }
    }
    return out;
}

} // namespace

std::string GraphExporter::ToDot(const Graph& graph, const GraphExportOptions& options) {
    std::ostringstream oss;
    oss << "digraph " << options.graph_name << " {\n";
    oss << "    rankdir=" << options.rankdir << ";\n";
    oss << "    node [fontname=\"Helvetica\", fontsize=10];\n";
    oss << "    edge [fontname=\"Helvetica\", fontsize=9];\n\n";

    GraphTelemetry telemetry;
    if (options.include_telemetry) {
        telemetry = graph.GetTelemetry();
    }

    // Export Nodes
    oss << "    // Calculators / Graph Nodes\n";
    for (const auto& node : graph.GetNodes()) {
        const std::string& id = node->GetId();
        std::string calc_type = node->GetCalculatorType();
        if (calc_type.empty()) {
            calc_type = "Calculator";
        }

        std::ostringstream label;
        label << id << "\\n(" << calc_type << ")";

        if (options.include_side_packets && !node->GetSidePackets().empty()) {
            label << "\\nside:";
            for (const auto& [tag, _] : node->GetSidePackets()) {
                label << " " << tag;
            }
        }

        if (options.include_telemetry) {
            auto it = telemetry.nodes.find(id);
            if (it != telemetry.nodes.end() && it->second.execution_count > 0) {
                std::ostringstream num_stream;
                num_stream << std::fixed << std::setprecision(1) << it->second.MeanExecutionTimeUs();
                label << "\\n[" << it->second.execution_count << " runs, "
                      << num_stream.str() << " us]";
            }
        }

        bool is_subgraph = dynamic_cast<const SubgraphCalculator*>(node->GetCalculator()) != nullptr;
        oss << "    \"node_" << EscapeLabel(id) << "\" [shape=box, style=\"filled,rounded\", "
            << (is_subgraph ? "peripheries=2, fillcolor=\"#F5F3FF\", color=\"#7C3AED\""
                            : "fillcolor=\"#EEF2FF\", color=\"#4F46E5\"")
            << ", label=\"" << EscapeLabel(label.str()) << "\"];\n";
    }
    oss << "\n";

    // Export Streams
    oss << "    // Streams\n";
    for (const auto& [stream_name, queue] : graph.GetStreams()) {
        std::ostringstream label;
        label << stream_name;

        if (options.include_stream_details && queue) {
            label << "\\n[cap: " << queue->MaxCapacity() << "]";
        }

        if (options.include_telemetry && queue) {
            auto it = telemetry.streams.find(stream_name);
            if (it != telemetry.streams.end()) {
                label << "\\n[" << it->second.current_size << "/" << it->second.max_capacity
                      << ", drop: " << it->second.dropped_count << "]";
            }
        }

        oss << "    \"stream_" << EscapeLabel(stream_name) << "\" [shape=ellipse, style=\"filled\", "
            << "fillcolor=\"#F0FDF4\", color=\"#16A34A\", label=\""
            << EscapeLabel(label.str()) << "\"];\n";
    }
    oss << "\n";

    // Export Connections (Edges)
    oss << "    // Dataflow Channels\n";
    for (const auto& node : graph.GetNodes()) {
        const std::string& node_id = node->GetId();

        // Inputs: Stream -> Node
        for (const auto& [tag, stream_name] : node->GetInputConnections()) {
            oss << "    \"stream_" << EscapeLabel(stream_name) << "\" -> \"node_"
                << EscapeLabel(node_id) << "\" [label=\"" << EscapeLabel(tag) << "\"];\n";
        }

        // Outputs: Node -> Stream
        for (const auto& [tag, stream_name] : node->GetOutputConnections()) {
            oss << "    \"node_" << EscapeLabel(node_id) << "\" -> \"stream_"
                << EscapeLabel(stream_name) << "\" [label=\"" << EscapeLabel(tag) << "\"];\n";
        }
    }

    oss << "}\n";
    return oss.str();
}

std::string GraphExporter::ToMermaid(const Graph& graph, const GraphExportOptions& options) {
    std::ostringstream oss;
    oss << "flowchart " << options.rankdir << "\n";

    GraphTelemetry telemetry;
    if (options.include_telemetry) {
        telemetry = graph.GetTelemetry();
    }

    // Subgraph: Nodes
    oss << "    subgraph Nodes\n";
    for (const auto& node : graph.GetNodes()) {
        const std::string& id = node->GetId();
        std::string safe_id = "node_" + SanitizeId(id);
        std::string calc_type = node->GetCalculatorType();
        if (calc_type.empty()) {
            calc_type = "Calculator";
        }

        std::ostringstream label;
        label << id << "<br/><i>(" << calc_type << ")</i>";

        if (options.include_side_packets && !node->GetSidePackets().empty()) {
            label << "<br/><small>side:";
            for (const auto& [tag, _] : node->GetSidePackets()) {
                label << " " << tag;
            }
            label << "</small>";
        }

        if (options.include_telemetry) {
            auto it = telemetry.nodes.find(id);
            if (it != telemetry.nodes.end() && it->second.execution_count > 0) {
                std::ostringstream num_stream;
                num_stream << std::fixed << std::setprecision(1) << it->second.MeanExecutionTimeUs();
                label << "<br/><b>" << num_stream.str() << " µs</b> ("
                      << it->second.execution_count << " runs)";
            }
        }

        bool is_subgraph = dynamic_cast<const SubgraphCalculator*>(node->GetCalculator()) != nullptr;
        if (is_subgraph) {
            oss << "        " << safe_id << "[[\"" << label.str() << "\"]]\n";
        } else {
            oss << "        " << safe_id << "[\"" << label.str() << "\"]\n";
        }
    }
    oss << "    end\n\n";

    // Subgraph: Streams
    oss << "    subgraph Streams\n";
    for (const auto& [stream_name, queue] : graph.GetStreams()) {
        std::string safe_id = "stream_" + SanitizeId(stream_name);
        std::ostringstream label;
        label << stream_name;

        if (options.include_stream_details && queue) {
            label << "<br/><small>cap: " << queue->MaxCapacity() << "</small>";
        }

        if (options.include_telemetry && queue) {
            auto it = telemetry.streams.find(stream_name);
            if (it != telemetry.streams.end()) {
                label << "<br/><b>" << it->second.current_size << "/" << it->second.max_capacity
                      << "</b> (drop: " << it->second.dropped_count << ")";
            }
        }

        oss << "        " << safe_id << "([\"" << label.str() << "\"])\n";
    }
    oss << "    end\n\n";

    // Connections
    oss << "    %% Connections\n";
    for (const auto& node : graph.GetNodes()) {
        std::string safe_node = "node_" + SanitizeId(node->GetId());

        // Inputs: Stream -> Node
        for (const auto& [tag, stream_name] : node->GetInputConnections()) {
            std::string safe_stream = "stream_" + SanitizeId(stream_name);
            oss << "    " << safe_stream << " -->|\"" << tag << "\"| " << safe_node << "\n";
        }

        // Outputs: Node -> Stream
        for (const auto& [tag, stream_name] : node->GetOutputConnections()) {
            std::string safe_stream = "stream_" + SanitizeId(stream_name);
            oss << "    " << safe_node << " -->|\"" << tag << "\"| " << safe_stream << "\n";
        }
    }

    return oss.str();
}

} // namespace robotpipe::graph
