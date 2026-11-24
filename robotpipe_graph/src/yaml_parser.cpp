#include "robotpipe/graph/yaml_parser.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/exact_time_sync_handler.hpp"
#include "robotpipe/core/approximate_time_sync_handler.hpp"
#include "robotpipe/core/latest_only_handler.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>

namespace robotpipe::graph {

namespace {
core::OverflowPolicy ParseOverflowPolicy(const std::string& str) {
    if (str == "DropNewest") return core::OverflowPolicy::kDropNewest;
    if (str == "Block") return core::OverflowPolicy::kBlock;
    return core::OverflowPolicy::kDropOldest; // Default
}
} // namespace

core::Status YamlParser::ParseFile(const std::string& filepath, Graph& out_graph) {
    try {
        YAML::Node root = YAML::LoadFile(filepath);
        std::stringstream ss;
        ss << root;
        return ParseString(ss.str(), out_graph);
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument("Failed to load YAML file '" + filepath + "': " + e.what());
    }
}

core::Status YamlParser::ParseString(const std::string& yaml_content, Graph& out_graph) {
    try {
        YAML::Node root = YAML::Load(yaml_content);

        // 1. Parse Streams
        if (root["streams"]) {
            for (const auto& stream_node : root["streams"]) {
                if (!stream_node["name"]) {
                    return core::Status::InvalidArgument("Stream declaration missing 'name'");
                }
                std::string stream_name = stream_node["name"].as<std::string>();
                size_t capacity = stream_node["capacity"] ? stream_node["capacity"].as<size_t>() : 100;
                core::OverflowPolicy policy = stream_node["policy"] ?
                    ParseOverflowPolicy(stream_node["policy"].as<std::string>()) :
                    core::OverflowPolicy::kDropOldest;

                auto s = out_graph.AddStream(stream_name, capacity, policy);
                if (!s.ok()) return s;
            }
        }

        // 2. Parse Nodes
        if (root["nodes"]) {
            for (const auto& node_yml : root["nodes"]) {
                if (!node_yml["id"] || !node_yml["calculator"]) {
                    return core::Status::InvalidArgument("Node declaration requires 'id' and 'calculator'");
                }

                std::string node_id = node_yml["id"].as<std::string>();
                std::string calc_name = node_yml["calculator"].as<std::string>();

                auto calc = CalculatorRegistry::Instance().Create(calc_name);
                if (!calc) {
                    return core::Status::NotFound("Calculator type not found in registry: " + calc_name);
                }

                // Determine synchronization handler
                std::unique_ptr<core::InputStreamHandler> handler;
                std::string sync_policy = node_yml["sync_policy"] ? node_yml["sync_policy"].as<std::string>() : "PassThrough";

                if (sync_policy == "ExactTimeSync") {
                    handler = std::make_unique<core::ExactTimeSyncHandler>();
                } else if (sync_policy == "ApproximateTimeSync") {
                    int64_t slop_ms = node_yml["slop_ms"] ? node_yml["slop_ms"].as<int64_t>() : 10;
                    handler = std::make_unique<core::ApproximateTimeSyncHandler>(
                        core::ApproximateTimeSyncHandler::FromMilliseconds(slop_ms));
                } else if (sync_policy == "LatestOnly") {
                    std::string trigger_tag = node_yml["trigger"] ? node_yml["trigger"].as<std::string>() : "";
                    handler = std::make_unique<core::LatestOnlyHandler>(trigger_tag);
                } else {
                    handler = std::make_unique<core::PassThroughHandler>();
                }

                auto node = std::make_unique<GraphNode>(node_id, std::move(calc), std::move(handler), calc_name);

                // Inputs
                if (node_yml["inputs"]) {
                    for (const auto& it : node_yml["inputs"]) {
                        node->ConnectInput(it.first.as<std::string>(), it.second.as<std::string>());
                    }
                }

                // Outputs
                if (node_yml["outputs"]) {
                    for (const auto& it : node_yml["outputs"]) {
                        node->ConnectOutput(it.first.as<std::string>(), it.second.as<std::string>());
                    }
                }

                // Side Packets (scalar types: int, double, string)
                if (node_yml["side_packets"]) {
                    for (const auto& it : node_yml["side_packets"]) {
                        std::string tag = it.first.as<std::string>();
                        const auto& val_node = it.second;

                        // Type inference from YAML node
                        if (val_node.IsScalar()) {
                            std::string str_val = val_node.as<std::string>();
                            if (str_val == "true" || str_val == "false" ||
                                str_val == "True" || str_val == "False") {
                                bool val_b = (str_val == "true" || str_val == "True");
                                node->SetSidePacket(tag, core::Packet::Make<bool>(core::Timestamp::Min(), val_b));
                            } else {
                                try {
                                    int val_int = val_node.as<int>();
                                    node->SetSidePacket(tag, core::Packet::Make<int>(core::Timestamp::Min(), val_int));
                                } catch (...) {
                                    try {
                                        double val_dbl = val_node.as<double>();
                                        node->SetSidePacket(tag, core::Packet::Make<double>(core::Timestamp::Min(), val_dbl));
                                    } catch (...) {
                                        node->SetSidePacket(tag, core::Packet::Make<std::string>(
                                            core::Timestamp::Min(), str_val));
                                    }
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
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument(std::string("YAML parsing error: ") + e.what());
    }
}

} // namespace robotpipe::graph
