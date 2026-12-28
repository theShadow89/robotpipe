#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/exact_time_sync_handler.hpp"
#include "robotpipe/core/approximate_time_sync_handler.hpp"
#include "robotpipe/core/latest_only_handler.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace robotpipe::graph {

namespace {

// A misspelled policy must not silently become the default one
core::OverflowPolicy ParseOverflowPolicy(const std::string& str, const std::string& stream) {
    if (str == "DropOldest") return core::OverflowPolicy::kDropOldest;
    if (str == "DropNewest") return core::OverflowPolicy::kDropNewest;
    if (str == "Block") return core::OverflowPolicy::kBlock;
    throw std::invalid_argument("unknown policy '" + str + "' of stream '" + stream +
                                "' (expected DropOldest, DropNewest or Block)");
}

core::Packet ParseScalarPacket(const YAML::Node& val_node) {
    std::string str_val = val_node.as<std::string>();
    if (str_val == "true" || str_val == "false" ||
        str_val == "True" || str_val == "False") {
        bool val_b = (str_val == "true" || str_val == "True");
        return core::Packet::Make<bool>(core::Timestamp::Min(), val_b);
    }
    try {
        int val_int = val_node.as<int>();
        return core::Packet::Make<int>(core::Timestamp::Min(), val_int);
    } catch (...) {
        try {
            double val_dbl = val_node.as<double>();
            return core::Packet::Make<double>(core::Timestamp::Min(), val_dbl);
        } catch (...) {
            return core::Packet::Make<std::string>(core::Timestamp::Min(), str_val);
        }
    }
}

std::unique_ptr<core::InputStreamHandler> CreateHandler(const YAML::Node& node_yml) {
    std::string sync_policy = node_yml["sync_policy"] ? node_yml["sync_policy"].as<std::string>() : "PassThrough";
    if (sync_policy == "ExactTimeSync") {
        return std::make_unique<core::ExactTimeSyncHandler>();
    }
    if (sync_policy == "ApproximateTimeSync") {
        int64_t slop_ms = node_yml["slop_ms"] ? node_yml["slop_ms"].as<int64_t>() : 10;
        return std::make_unique<core::ApproximateTimeSyncHandler>(
            core::ApproximateTimeSyncHandler::FromMilliseconds(slop_ms));
    }
    if (sync_policy == "LatestOnly") {
        std::string trigger_tag = node_yml["trigger"] ? node_yml["trigger"].as<std::string>() : "";
        return std::make_unique<core::LatestOnlyHandler>(trigger_tag);
    }
    if (sync_policy == "PassThrough") {
        return std::make_unique<core::PassThroughHandler>();
    }
    throw std::invalid_argument("unknown sync_policy '" + sync_policy + "' of node '" +
                                node_yml["id"].as<std::string>() +
                                "' (expected PassThrough, ExactTimeSync, ApproximateTimeSync or LatestOnly)");
}

core::Status ParseYamlNode(
    const YAML::Node& root,
    Graph& out_graph,
    const std::filesystem::path& base_dir,
    const std::unordered_map<std::string, YAML::Node>& parent_subgraphs,
    std::vector<std::string>& include_stack) {

    // Collect inline subgraphs (inheriting parent scope + local overrides)
    std::unordered_map<std::string, YAML::Node> subgraphs = parent_subgraphs;
    if (root["subgraphs"]) {
        if (!root["subgraphs"].IsMap()) {
            return core::Status::InvalidArgument("'subgraphs' section must be a map");
        }
        for (const auto& it : root["subgraphs"]) {
            subgraphs[it.first.as<std::string>()] = it.second;
        }
    }

    // 1. Parse Streams
    if (root["streams"]) {
        for (const auto& stream_node : root["streams"]) {
            if (!stream_node["name"]) {
                return core::Status::InvalidArgument("Stream declaration missing 'name'");
            }
            std::string stream_name = stream_node["name"].as<std::string>();
            size_t capacity = stream_node["capacity"] ? stream_node["capacity"].as<size_t>() : 100;
            core::OverflowPolicy policy = stream_node["policy"] ?
                ParseOverflowPolicy(stream_node["policy"].as<std::string>(), stream_name) :
                core::OverflowPolicy::kDropOldest;

            auto s = out_graph.AddStream(stream_name, capacity, policy);
            if (!s.ok()) return s;
        }
    }

    // 2. Parse Nodes
    if (root["nodes"]) {
        for (const auto& node_yml : root["nodes"]) {
            if (!node_yml["id"]) {
                return core::Status::InvalidArgument("Node declaration requires 'id'");
            }
            const bool has_calc = static_cast<bool>(node_yml["calculator"]);
            const bool has_inline_sub = static_cast<bool>(node_yml["subgraph"]);
            const bool has_file_sub = static_cast<bool>(node_yml["subgraph_file"]);

            int kind_count = (has_calc ? 1 : 0) + (has_inline_sub ? 1 : 0) + (has_file_sub ? 1 : 0);
            if (kind_count != 1) {
                return core::Status::InvalidArgument(
                    "Node '" + node_yml["id"].as<std::string>() +
                    "' must specify exactly one of 'calculator', 'subgraph', or 'subgraph_file'");
            }

            std::string node_id = node_yml["id"].as<std::string>();
            std::unique_ptr<core::Calculator> calc;
            std::string calc_type_label;
            std::shared_ptr<Graph> built_subgraph;

            if (has_calc) {
                calc_type_label = node_yml["calculator"].as<std::string>();
                calc = CalculatorRegistry::Instance().Create(calc_type_label);
                if (!calc) {
                    return core::Status::NotFound("Calculator type not found in registry: " + calc_type_label);
                }
            } else {
                YAML::Node sub_yml;
                std::filesystem::path sub_base_dir = base_dir;
                std::string sub_key;

                if (has_inline_sub) {
                    sub_key = node_yml["subgraph"].as<std::string>();
                    auto sub_it = subgraphs.find(sub_key);
                    if (sub_it == subgraphs.end()) {
                        return core::Status::NotFound("Inline subgraph not found: " + sub_key);
                    }
                    sub_yml = sub_it->second;
                } else {
                    std::filesystem::path rel_path(node_yml["subgraph_file"].as<std::string>());
                    std::filesystem::path full_path = rel_path.is_absolute()
                        ? rel_path
                        : (base_dir.empty() ? rel_path : (base_dir / rel_path));
                    full_path = full_path.lexically_normal();
                    sub_key = full_path.string();
                    sub_base_dir = full_path.parent_path();

                    try {
                        sub_yml = YAML::LoadFile(full_path.string());
                    } catch (const std::exception& e) {
                        return core::Status::InvalidArgument(
                            "Failed to load subgraph_file '" + full_path.string() + "': " + e.what());
                    }
                }

                if (std::find(include_stack.begin(), include_stack.end(), sub_key) != include_stack.end()) {
                    return core::Status::InvalidArgument(
                        "Recursive subgraph cycle detected involving: " + sub_key);
                }

                include_stack.push_back(sub_key);
                built_subgraph = std::make_shared<Graph>();
                auto sub_status = ParseYamlNode(sub_yml, *built_subgraph, sub_base_dir, subgraphs, include_stack);
                include_stack.pop_back();
                if (!sub_status.ok()) {
                    return sub_status;
                }

                // Resolve input/output port mappings for the subgraph
                std::unordered_map<std::string, std::string> input_map;
                std::unordered_map<std::string, std::string> output_map;

                if (sub_yml["inputs"]) {
                    for (const auto& it : sub_yml["inputs"]) {
                        input_map[it.first.as<std::string>()] = it.second.as<std::string>();
                    }
                } else if (node_yml["inputs"]) {
                    for (const auto& it : node_yml["inputs"]) {
                        std::string port_tag = it.first.as<std::string>();
                        input_map[port_tag] = port_tag;
                    }
                }

                if (sub_yml["outputs"]) {
                    for (const auto& it : sub_yml["outputs"]) {
                        output_map[it.first.as<std::string>()] = it.second.as<std::string>();
                    }
                } else if (node_yml["outputs"]) {
                    for (const auto& it : node_yml["outputs"]) {
                        std::string port_tag = it.first.as<std::string>();
                        output_map[port_tag] = port_tag;
                    }
                }

                // Files up to v0.1 name a pipeline with 'skill_name'
                const YAML::Node name = sub_yml["name"] ? sub_yml["name"] : sub_yml["skill_name"];
                std::string display_name = has_inline_sub ? sub_key : (name ? name.as<std::string>() : node_id);
                calc_type_label = "Subgraph(" + display_name + ")";
                calc = std::make_unique<SubgraphCalculator>(
                    built_subgraph, std::move(input_map), std::move(output_map), display_name);
            }

            auto handler = CreateHandler(node_yml);
            auto node = std::make_unique<GraphNode>(node_id, std::move(calc), std::move(handler), calc_type_label);

            if (node_yml["inputs"]) {
                for (const auto& it : node_yml["inputs"]) {
                    node->ConnectInput(it.first.as<std::string>(), it.second.as<std::string>());
                }
            }

            if (node_yml["outputs"]) {
                for (const auto& it : node_yml["outputs"]) {
                    node->ConnectOutput(it.first.as<std::string>(), it.second.as<std::string>());
                }
            }

            if (node_yml["side_packets"]) {
                for (const auto& it : node_yml["side_packets"]) {
                    std::string tag = it.first.as<std::string>();
                    const auto& val_node = it.second;
                    if (val_node.IsScalar()) {
                        core::Packet pkt = ParseScalarPacket(val_node);
                        node->SetSidePacket(tag, pkt);
                        if (built_subgraph) {
                            auto dot_pos = tag.find('.');
                            if (dot_pos != std::string::npos) {
                                std::string target_node = tag.substr(0, dot_pos);
                                std::string target_tag = tag.substr(dot_pos + 1);
                                built_subgraph->SetSidePacket(target_node, target_tag, pkt);
                            } else {
                                built_subgraph->SetGlobalSidePacket(tag, pkt);
                            }
                        }
                    }
                }
            }

            auto s = out_graph.AddNode(std::move(node));
            if (!s.ok()) return s;
        }
    }

    return core::Status::Ok();
}

} // namespace

core::Status YamlParser::ParseFile(const std::string& filepath, Graph& out_graph) {
    try {
        std::filesystem::path full_path = std::filesystem::path(filepath).lexically_normal();
        YAML::Node root = YAML::LoadFile(full_path.string());
        std::unordered_map<std::string, YAML::Node> empty_subgraphs;
        std::vector<std::string> include_stack{full_path.string()};
        return ParseYamlNode(root, out_graph, full_path.parent_path(), empty_subgraphs, include_stack);
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument("Failed to load YAML file '" + filepath + "': " + e.what());
    }
}

core::Status YamlParser::ParseString(const std::string& yaml_content, Graph& out_graph) {
    try {
        YAML::Node root = YAML::Load(yaml_content);
        std::unordered_map<std::string, YAML::Node> empty_subgraphs;
        std::vector<std::string> include_stack;
        return ParseYamlNode(root, out_graph, std::filesystem::path(), empty_subgraphs, include_stack);
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument(std::string("YAML parsing error: ") + e.what());
    }
}

} // namespace robotpipe::graph
