#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/status.hpp"
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace robotpipe::ros {

struct RosSourceBinding {
    std::string stream;
    std::string topic;
    std::string msg_type;
    std::string qos{"default"}; // "default" or "sensor_data"
    bool required{true};        // Subject to safety.input_timeout_ms
    int64_t max_age_ms{0};      // Discard messages stamped longer ago than this; 0 = disabled
};

struct RosSinkBinding {
    std::string stream;
    std::string topic;
    std::string msg_type;
    std::string qos{"default"};
    bool safe_stop{false};         // "safe_stop_value: zero": publish it on deactivation/fault
    int64_t command_timeout_ms{0}; // Safe stop when no new command arrives; 0 = disabled
    int64_t max_age_ms{0};         // Discard results computed from inputs older than this; 0 = disabled
};

struct SafetyConfig {
    int64_t input_timeout_ms{0};      // 0 = disabled
    int64_t startup_timeout_ms{10000}; // Replaces it until the first input arrives; 0 = wait forever
    int64_t sync_stall_timeout_ms{0}; // 0 = disabled
    int64_t transform_timeout_ms{10000}; // How long activation waits for required_transforms
    double diagnostics_rate_hz{2.0};
};

// The skill only starts if TF can transform from source_frame to target_frame
struct RequiredTransform {
    std::string source_frame;
    std::string target_frame;
};

// Exposes the skill through the ExecuteSkill action
struct ActionBinding {
    std::string name{"execute_skill"};
    std::string feedback_stream; // Stream of double, reported as metric_value
    double feedback_rate_hz{20.0};
    double convergence_threshold{0.01};
    int required_convergence_cycles{5};
    int64_t timeout_ms{10000};
};

struct SkillManifest {
    std::string skill_name;
    std::string version{"1.0.0"};
    std::string pipeline_path; // Resolved path to pipeline.yaml (empty for legacy single-file)
    bool is_legacy{false};

    // Shared libraries registering custom Calculators or ROS types when loaded. A bare
    // name "foo" is searched as libfoo.so; anything with a '/' is relative to skill.yaml.
    std::vector<std::string> libraries;

    // Key: "<node_id>.<TAG>", "<subgraph_node>.<inner_node>.<TAG>" or, for all nodes, "<TAG>"
    std::unordered_map<std::string, core::Packet> parameters;
    std::vector<RosSourceBinding> sources;
    std::vector<RosSinkBinding> sinks;
    std::vector<RequiredTransform> required_transforms;
    SafetyConfig safety;
    std::optional<ActionBinding> action;
};

class SkillManifestLoader {
public:
    // reference: path of a YAML file, or "<package>/<skill>" for an installed skill.
    //
    // A package publishes its skills in the ament index with a "robotpipe_skills" resource
    // named after the package. Each line is "<skill> <path of skill.yaml relative to the
    // install prefix>"; an empty resource stands for share/<package>/skill.yaml.
    static core::Status Resolve(const std::string& reference, std::string& out_path);

    static core::Status LoadFile(const std::string& filepath, SkillManifest& out_manifest);
    static core::Status LoadString(const std::string& yaml_content,
                                   SkillManifest& out_manifest,
                                   const std::string& base_dir = "");
};

} // namespace robotpipe::ros
