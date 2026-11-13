#pragma once

#include "robotpipe/graph/graph.hpp"
#include "robotpipe/core/status.hpp"
#include <string>

namespace robotpipe::graph {

class YamlParser {
public:
    static core::Status ParseString(const std::string& yaml_content, Graph& out_graph);
    static core::Status ParseFile(const std::string& filepath, Graph& out_graph);
};

} // namespace robotpipe::graph
