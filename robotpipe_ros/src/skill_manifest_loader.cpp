#include "robotpipe/ros/skill_manifest.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <filesystem>
#include <initializer_list>
#include <sstream>
#include <stdexcept>

namespace robotpipe::ros {

namespace {

namespace fs = std::filesystem;

core::Packet ParseScalarParam(const YAML::Node& val_node) {
    const auto ts = core::Timestamp::Min();
    const std::string str_val = val_node.as<std::string>();
    if (val_node.Tag() == "!") { // Quoted: always a string
        return core::Packet::Make<std::string>(ts, str_val);
    }
    if (str_val == "true" || str_val == "false" || str_val == "True" || str_val == "False") {
        return core::Packet::Make<bool>(ts, str_val == "true" || str_val == "True");
    }
    if (int i = 0; YAML::convert<int>::decode(val_node, i)) {
        return core::Packet::Make<int>(ts, i);
    }
    if (double d = 0.0; YAML::convert<double>::decode(val_node, d)) {
        return core::Packet::Make<double>(ts, d);
    }
    return core::Packet::Make<std::string>(ts, str_val);
}

// A misspelled key must not silently disable a safety setting
void CheckKeys(const YAML::Node& map, const std::string& where, std::initializer_list<const char*> allowed) {
    if (!map.IsMap()) {
        throw std::invalid_argument("'" + where + "' must be a map");
    }
    for (const auto& it : map) {
        const auto key = it.first.as<std::string>();
        if (std::none_of(allowed.begin(), allowed.end(), [&](const char* k) { return key == k; })) {
            throw std::invalid_argument("unknown key '" + key + "' in '" + where + "'");
        }
    }
}

std::string Required(const YAML::Node& map, const std::string& where, const char* key) {
    if (!map[key]) {
        throw std::invalid_argument("'" + where + "' entry requires '" + key + "'");
    }
    return map[key].as<std::string>();
}

template <typename T>
void Optional(const YAML::Node& map, const char* key, T& out) {
    if (map[key]) out = map[key].as<T>();
}

template <typename T>
void NonNegative(const YAML::Node& map, const std::string& where, const char* key, T& out) {
    Optional(map, key, out);
    if (!(out >= T{0})) {
        throw std::invalid_argument("'" + where + "." + key + "' must not be negative");
    }
}

void ParseQos(const YAML::Node& map, const std::string& where, std::string& out) {
    Optional(map, "qos", out);
    if (out != "default" && out != "sensor_data") {
        throw std::invalid_argument("unknown qos '" + out + "' in '" + where +
                                    "' (expected 'default' or 'sensor_data')");
    }
}

std::string ResolveRelative(const std::string& path, const std::string& base_dir) {
    constexpr const char* kScheme = "package://";
    if (path.rfind(kScheme, 0) == 0) {
        const auto rest = path.substr(std::string(kScheme).size());
        const auto slash = rest.find('/');
        if (slash == std::string::npos) {
            throw std::invalid_argument("expected package://<package>/<path>, got '" + path + "'");
        }
        const fs::path share = ament_index_cpp::get_package_share_directory(rest.substr(0, slash));
        return (share / rest.substr(slash + 1)).lexically_normal().string();
    }
    // An absolute path replaces base_dir
    return (fs::path(base_dir) / path).lexically_normal().string();
}

SkillManifest ParseManifest(const YAML::Node& root, const std::string& base_dir) {
    if (!root.IsMap()) {
        throw std::invalid_argument("expected a map at top level");
    }

    SkillManifest m;
    Optional(root, "skill_name", m.skill_name);
    Optional(root, "version", m.version);

    // v0.1 single file: a pipeline used directly as a skill
    const bool has_graph = root["streams"] || root["nodes"];
    if (has_graph && !root["pipeline"] && !root["ros_bindings"]) {
        m.is_legacy = true;
        return m;
    }
    if (has_graph) {
        throw std::invalid_argument("'streams' and 'nodes' belong in the file referenced by 'pipeline'");
    }

    CheckKeys(root, "skill.yaml", {"skill_name", "version", "pipeline", "libraries", "parameters",
                                   "ros_bindings", "required_transforms", "safety", "action"});
    m.pipeline_path = ResolveRelative(Required(root, "skill.yaml", "pipeline"), base_dir);

    for (const auto& lib : root["libraries"]) {
        const auto name = lib.as<std::string>();
        m.libraries.push_back(name.find('/') == std::string::npos ? "lib" + name + ".so"
                                                                  : ResolveRelative(name, base_dir));
    }

    for (const auto& it : root["parameters"]) {
        const auto key = it.first.as<std::string>();
        if (!it.second.IsScalar()) {
            throw std::invalid_argument("parameter '" + key + "' must be a scalar");
        }
        m.parameters[key] = ParseScalarParam(it.second);
    }

    if (const auto bindings = root["ros_bindings"]) {
        CheckKeys(bindings, "ros_bindings", {"sources", "sinks"});
        for (const auto& src : bindings["sources"]) {
            const std::string where = "ros_bindings.sources";
            CheckKeys(src, where, {"stream", "topic", "msg_type", "qos", "required", "max_age_ms"});
            RosSourceBinding b;
            b.stream = Required(src, where, "stream");
            b.topic = Required(src, where, "topic");
            b.msg_type = Required(src, where, "msg_type");
            ParseQos(src, where, b.qos);
            Optional(src, "required", b.required);
            NonNegative(src, where, "max_age_ms", b.max_age_ms);
            m.sources.push_back(std::move(b));
        }
        for (const auto& sink : bindings["sinks"]) {
            const std::string where = "ros_bindings.sinks";
            CheckKeys(sink, where, {"stream", "topic", "msg_type", "qos", "safe_stop_value", "command_timeout_ms",
                                    "max_age_ms"});
            RosSinkBinding b;
            b.stream = Required(sink, where, "stream");
            b.topic = Required(sink, where, "topic");
            b.msg_type = Required(sink, where, "msg_type");
            ParseQos(sink, where, b.qos);
            if (sink["safe_stop_value"]) {
                if (sink["safe_stop_value"].as<std::string>() != "zero") {
                    throw std::invalid_argument("'safe_stop_value' of topic '" + b.topic + "' must be 'zero'");
                }
                b.safe_stop = true;
            }
            NonNegative(sink, where, "command_timeout_ms", b.command_timeout_ms);
            NonNegative(sink, where, "max_age_ms", b.max_age_ms);
            if (b.command_timeout_ms > 0 && !b.safe_stop) {
                throw std::invalid_argument("'command_timeout_ms' of topic '" + b.topic +
                                            "' requires 'safe_stop_value'");
            }
            m.sinks.push_back(std::move(b));
        }
    }

    for (const auto& it : root["required_transforms"]) {
        const std::string where = "required_transforms";
        CheckKeys(it, where, {"from", "to"});
        m.required_transforms.push_back({Required(it, where, "from"), Required(it, where, "to")});
    }

    if (const auto s = root["safety"]) {
        CheckKeys(s, "safety", {"input_timeout_ms", "startup_timeout_ms", "sync_stall_timeout_ms",
                                "transform_timeout_ms", "diagnostics_rate_hz"});
        NonNegative(s, "safety", "input_timeout_ms", m.safety.input_timeout_ms);
        NonNegative(s, "safety", "startup_timeout_ms", m.safety.startup_timeout_ms);
        NonNegative(s, "safety", "sync_stall_timeout_ms", m.safety.sync_stall_timeout_ms);
        NonNegative(s, "safety", "transform_timeout_ms", m.safety.transform_timeout_ms);
        NonNegative(s, "safety", "diagnostics_rate_hz", m.safety.diagnostics_rate_hz);
    }

    if (const auto a = root["action"]) {
        CheckKeys(a, "action", {"name", "feedback_stream", "feedback_rate_hz", "convergence_threshold",
                                "required_convergence_cycles", "timeout_ms"});
        ActionBinding b;
        Optional(a, "name", b.name);
        b.feedback_stream = Required(a, "action", "feedback_stream");
        NonNegative(a, "action", "feedback_rate_hz", b.feedback_rate_hz);
        NonNegative(a, "action", "convergence_threshold", b.convergence_threshold);
        NonNegative(a, "action", "required_convergence_cycles", b.required_convergence_cycles);
        NonNegative(a, "action", "timeout_ms", b.timeout_ms);
        m.action = std::move(b);
    }
    return m;
}

} // namespace

core::Status SkillManifestLoader::Resolve(const std::string& reference, std::string& out_path) {
    std::error_code ec;
    if (fs::is_regular_file(reference, ec)) {
        out_path = reference;
        return core::Status::Ok();
    }

    const auto slash = reference.find('/');
    if (slash != std::string::npos && slash > 0 && reference.find('/', slash + 1) == std::string::npos) {
        const auto package = reference.substr(0, slash);
        const auto skill = reference.substr(slash + 1);
        std::string content;
        std::string prefix;
        if (ament_index_cpp::get_resource("robotpipe_skills", package, content, &prefix)) {
            std::istringstream lines(content);
            std::string name;
            std::string path;
            bool any = false;
            while (lines >> name >> path) {
                any = true;
                if (name == skill) {
                    out_path = (fs::path(prefix) / path).string();
                    return core::Status::Ok();
                }
            }
            if (!any) {
                out_path = (fs::path(prefix) / "share" / package / "skill.yaml").string();
                return core::Status::Ok();
            }
            return core::Status::NotFound("Package '" + package + "' does not provide a skill named '" + skill + "'");
        }
    }
    return core::Status::NotFound("Skill '" + reference +
                                  "' is neither a file nor an installed <package>/<skill>");
}

core::Status SkillManifestLoader::LoadFile(const std::string& filepath, SkillManifest& out_manifest) {
    try {
        const auto full_path = fs::path(filepath).lexically_normal();
        out_manifest = ParseManifest(YAML::LoadFile(full_path.string()), full_path.parent_path().string());
        return core::Status::Ok();
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument("Failed to load skill YAML '" + filepath + "': " + e.what());
    }
}

core::Status SkillManifestLoader::LoadString(const std::string& yaml_content,
                                             SkillManifest& out_manifest,
                                             const std::string& base_dir) {
    try {
        out_manifest = ParseManifest(YAML::Load(yaml_content), base_dir);
        return core::Status::Ok();
    } catch (const std::exception& e) {
        return core::Status::InvalidArgument(std::string("Skill manifest parsing error: ") + e.what());
    }
}

} // namespace robotpipe::ros
