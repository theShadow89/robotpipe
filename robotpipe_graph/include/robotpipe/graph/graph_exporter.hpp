#pragma once

#include <string>

namespace robotpipe::graph {

class Graph;

struct GraphExportOptions {
    bool include_telemetry{false};
    bool include_side_packets{true};
    bool include_stream_details{true};
    std::string graph_name{"RobotPipeGraph"};
    std::string rankdir{"LR"};
};

class GraphExporter {
public:
    static std::string ToDot(const Graph& graph, const GraphExportOptions& options = {});
    static std::string ToMermaid(const Graph& graph, const GraphExportOptions& options = {});
};

} // namespace robotpipe::graph
