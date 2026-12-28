#include "robotpipe/ros/skill_runner_node.hpp"
#include "robotpipe/graph/subgraph_calculator.hpp"
#include "robotpipe/ros/ros_bridge_registry.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <tf2/buffer_core.h>
#include <tf2_ros/transform_listener.h>
#include <dlfcn.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <random>
#include <thread>
#include <typeinfo>
#include <utility>

namespace robotpipe::ros {

namespace {

std::string GenerateUuid() {
    std::random_device rd;
    std::array<unsigned, 4> w{rd(), rd(), rd(), rd()};
    w[1] = (w[1] & 0xffff0fffu) | 0x00004000u; // Version 4
    w[2] = (w[2] & 0x3fffffffu) | 0x80000000u; // RFC 4122 variant
    std::array<char, 37> out{};
    std::snprintf(out.data(), out.size(), "%08x-%04x-%04x-%04x-%04x%08x",
                  w[0], w[1] >> 16, w[1] & 0xffffu, w[2] >> 16, w[2] & 0xffffu, w[3]);
    return out.data();
}

rclcpp::QoS ToQos(const std::string& name) {
    return name == "sensor_data" ? rclcpp::QoS(rclcpp::SensorDataQoS()) : rclcpp::QoS(10);
}

// Not rclcpp::qos_check_compatible(): it takes the infinite deadline and liveliness of a
// discovered peer for requirements that a default publisher does not meet
std::string QosConflict(const rclcpp::QoS& publisher, const rclcpp::QoS& subscriber) {
    if (publisher.reliability() == rclcpp::ReliabilityPolicy::BestEffort &&
        subscriber.reliability() == rclcpp::ReliabilityPolicy::Reliable) {
        return "the publisher is best effort, the subscriber requires reliable delivery";
    }
    if (publisher.durability() == rclcpp::DurabilityPolicy::Volatile &&
        subscriber.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
        return "the publisher is volatile, the subscriber requires transient local";
    }
    return "";
}

// "<node>.<TAG>" addresses one node, "<TAG>" all of them
SidePacketOverride MakeOverride(const std::string& key, core::Packet packet) {
    const auto dot = key.find('.');
    if (dot == std::string::npos) return {"", key, std::move(packet)};
    return {key.substr(0, dot), key.substr(dot + 1), std::move(packet)};
}

struct Endpoint {
    std::string node;
    const std::type_info* type{nullptr};
};

// Typed ports writing (outputs) or reading (!outputs) a stream, descending into subgraphs,
// whose own ports are untyped. Contracts must be initialized.
void CollectEndpoints(const graph::Graph& graph, const std::string& stream, bool outputs,
                      const std::string& prefix, std::vector<Endpoint>& out) {
    for (const auto& node : graph.GetNodes()) {
        const auto& connections = outputs ? node->GetOutputConnections() : node->GetInputConnections();
        const auto* sub = dynamic_cast<const graph::SubgraphCalculator*>(node->GetCalculator());
        for (const auto& [tag, name] : connections) {
            if (name != stream) continue;
            if (sub && sub->GetSubgraph()) {
                const auto& ports = outputs ? sub->GetOutputMap() : sub->GetInputMap();
                if (auto it = ports.find(tag); it != ports.end()) {
                    CollectEndpoints(*sub->GetSubgraph(), it->second, outputs, prefix + node->GetId() + ".", out);
                }
                continue;
            }
            const auto& specs = outputs ? node->GetContract().GetOutputs() : node->GetContract().GetInputs();
            if (auto it = specs.find(tag); it != specs.end() && it->second.type_info) {
                out.push_back({prefix + node->GetId(), it->second.type_info});
            }
        }
    }
}

core::Status CheckStreamType(const graph::Graph& graph, const std::string& stream, bool outputs,
                             const std::type_info* expected, const std::string& boundary) {
    if (!expected) return core::Status::Ok();
    std::vector<Endpoint> endpoints;
    CollectEndpoints(graph, stream, outputs, "", endpoints);
    for (const auto& endpoint : endpoints) {
        if (*endpoint.type != *expected) {
            return core::Status::InvalidArgument(
                "Type mismatch on stream '" + stream + "': " + boundary + " uses " + expected->name() +
                ", but node '" + endpoint.node + (outputs ? "' outputs " : "' expects ") + endpoint.type->name());
        }
    }
    return core::Status::Ok();
}

bool DeclaresSidePacket(const graph::Graph& graph, const std::string& node_id, const std::string& tag) {
    return std::any_of(graph.GetNodes().begin(), graph.GetNodes().end(), [&](const auto& node) {
        if (!node_id.empty() && node->GetId() != node_id) return false;
        if (const auto* sub = dynamic_cast<const graph::SubgraphCalculator*>(node->GetCalculator());
            sub && sub->GetSubgraph()) {
            const auto inner = MakeOverride(tag, {});
            return DeclaresSidePacket(*sub->GetSubgraph(), inner.node_id, inner.tag);
        }
        return node->GetContract().HasSidePacket(tag);
    });
}

} // namespace

SkillRunnerNode::SkillRunnerNode(const std::string& node_name, const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode(node_name, options) {
    this->declare_parameter<std::string>("skill_yaml_path", "");
    this->declare_parameter<int>("num_worker_threads", 2);
    this->declare_parameter<double>("sink_spin_rate_hz", 100.0);
}

SkillRunnerNode::~SkillRunnerNode() {
    StopOutputs();
    watchdog_.reset();
    graph_.Stop();
}

CallbackReturn SkillRunnerNode::on_configure(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Configuring SkillRunnerNode...");

    num_workers_ = static_cast<int>(this->get_parameter("num_worker_threads").as_int());
    sink_rate_hz_ = this->get_parameter("sink_spin_rate_hz").as_double();

    // 1. Load the skill and its parameters
    auto status = LoadSkill();
    if (status.ok()) status = ApplySidePacketOverrides();

    // 2. Instantiate boundary adapters
    if (status.ok()) status = CreateManifestBridges();
    if (status.ok()) {
        for (const auto& creator : source_creators_) {
            creator();
        }
        for (const auto& creator : sink_creators_) {
            creator();
        }

        // 3. Validate and open graph (wires streams and initializes calculators)
        status = graph_.Open();
    }

    // 4. Check what GraphValidator cannot see
    if (status.ok()) status = CheckBoundaryTypes();
    if (status.ok()) status = CheckSidePacketTargets();

    if (!status.ok()) {
        ReleaseGraph();
        return Fail("Cannot configure skill: " + status.ToString());
    }
    CreateWatchdog();
    if (!manifest_.required_transforms.empty()) {
        // With its own thread, so that activation can wait for it
        tf_buffer_ = std::make_unique<tf2::BufferCore>();
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    }

    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode configured successfully. (%zu nodes, %zu streams)",
                graph_.NodeCount(), graph_.StreamCount());
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::Fail(const std::string& message) {
    RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
    std::lock_guard<std::mutex> lock(info_mutex_);
    last_error_ = message;
    return CallbackReturn::FAILURE;
}

core::Status SkillRunnerNode::LoadSkill() {
    const std::string reference = this->get_parameter("skill_yaml_path").as_string();
    manifest_ = SkillManifest{};
    manifest_side_packets_.clear();
    graph_from_yaml_ = HasInlineYaml() || !reference.empty();
    if (!graph_from_yaml_) {
        return core::Status::Ok(); // Graph built programmatically
    }

    std::string path;
    auto status = HasInlineYaml() ? SkillManifestLoader::LoadString(inline_yaml_, manifest_)
                                  : SkillManifestLoader::Resolve(reference, path);
    if (status.ok() && !HasInlineYaml()) status = SkillManifestLoader::LoadFile(path, manifest_);
    if (!status.ok()) return status;

    if (manifest_.is_legacy) {
        RCLCPP_WARN(this->get_logger(),
                    "Single-file skill YAML is deprecated: split it into skill.yaml and pipeline.yaml.");
        return HasInlineYaml() ? graph::YamlParser::ParseString(inline_yaml_, graph_)
                               : graph::YamlParser::ParseFile(path, graph_);
    }

    // Libraries are never unloaded: the registries keep pointers to their code
    for (const auto& library : manifest_.libraries) {
        if (!dlopen(library.c_str(), RTLD_NOW | RTLD_GLOBAL)) {
            const char* error = dlerror();
            return core::Status::NotFound("Cannot load library '" + library + "': " + (error ? error : "unknown error"));
        }
    }

    status = graph::YamlParser::ParseFile(manifest_.pipeline_path, graph_);
    return status.ok() ? LoadManifestParameters() : status;
}

core::Status SkillRunnerNode::LoadManifestParameters() {
    // Values set by the user survive a re-configuration, but not a change of skill
    if (declared_for_ != manifest_.pipeline_path) {
        for (const auto& name : declared_parameters_) {
            this->undeclare_parameter(name);
        }
        declared_parameters_.clear();
        declared_for_ = manifest_.pipeline_path;
    }

    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true; // "1" is a valid value for a double

    for (const auto& [key, packet] : manifest_.parameters) {
        const auto name = "skill_parameters." + key;
        if (!this->has_parameter(name)) {
            rclcpp::ParameterValue value;
            if (packet.ValidateType<bool>()) value = rclcpp::ParameterValue(packet.Get<bool>());
            else if (packet.ValidateType<int>()) value = rclcpp::ParameterValue(packet.Get<int>());
            else if (packet.ValidateType<double>()) value = rclcpp::ParameterValue(packet.Get<double>());
            else value = rclcpp::ParameterValue(packet.Get<std::string>());
            this->declare_parameter(name, value, descriptor);
            declared_parameters_.push_back(name);
        }

        const auto parameter = this->get_parameter(name);
        const auto ts = core::Timestamp::Min();
        core::Packet actual;
        switch (parameter.get_type()) {
            case rclcpp::ParameterType::PARAMETER_BOOL: actual = core::Packet::Make<bool>(ts, parameter.as_bool()); break;
            case rclcpp::ParameterType::PARAMETER_INTEGER: actual = core::Packet::Make<int64_t>(ts, parameter.as_int()); break;
            case rclcpp::ParameterType::PARAMETER_DOUBLE: actual = core::Packet::Make<double>(ts, parameter.as_double()); break;
            case rclcpp::ParameterType::PARAMETER_STRING: actual = core::Packet::Make<std::string>(ts, parameter.as_string()); break;
            default:
                return core::Status::InvalidArgument("Parameter '" + name + "' must be a bool, number or string");
        }
        manifest_side_packets_.push_back(MakeOverride(key, std::move(actual)));
    }

    // Node-specific values win over global ones
    std::stable_partition(manifest_side_packets_.begin(), manifest_side_packets_.end(),
                          [](const auto& item) { return item.node_id.empty(); });
    return core::Status::Ok();
}

core::Status SkillRunnerNode::CreateManifestBridges() {
    const auto& registry = RosBridgeRegistry::Instance();

    for (const auto& binding : manifest_.sources) {
        auto queue = graph_.GetStream(binding.stream);
        if (!queue) {
            return core::Status::NotFound("Source topic '" + binding.topic + "' is bound to missing stream '" +
                                          binding.stream + "'");
        }
        auto source = registry.CreateSource(binding.msg_type, this, binding.topic, binding.stream, queue,
                                            ToQos(binding.qos));
        if (!source) {
            return core::Status::NotFound("Source topic '" + binding.topic + "' has unsupported msg_type '" +
                                          binding.msg_type + "'");
        }
        if (binding.max_age_ms > 0 && !source->SetMaxAge(std::chrono::milliseconds(binding.max_age_ms))) {
            return core::Status::InvalidArgument("Source topic '" + binding.topic + "': max_age_ms needs a message "
                                                 "with a header, '" + binding.msg_type + "' has none");
        }
        source_adapters_.push_back(std::move(source));
    }

    for (const auto& binding : manifest_.sinks) {
        auto queue = graph_.GetReader(binding.stream, "sink:" + binding.topic);
        if (!queue) {
            return core::Status::NotFound("Sink topic '" + binding.topic + "' is bound to missing stream '" +
                                          binding.stream + "'");
        }
        auto sink = registry.CreateSink(binding.msg_type, this, binding.topic, binding.stream, queue,
                                        ToQos(binding.qos));
        if (!sink) {
            return core::Status::NotFound("Sink topic '" + binding.topic + "' has unsupported msg_type '" +
                                          binding.msg_type + "'");
        }
        if (binding.max_age_ms > 0 && !sink->SetMaxAge(std::chrono::milliseconds(binding.max_age_ms))) {
            return core::Status::InvalidArgument("Sink topic '" + binding.topic + "' does not support max_age_ms");
        }
        if (binding.safe_stop) {
            if (!sink->SupportsSafeStop()) {
                return core::Status::InvalidArgument("Sink topic '" + binding.topic + "': type '" + binding.msg_type +
                                                     "' has no safe stop value");
            }
            SinkSafety safety;
            safety.sink = sink.get();
            safety.command_timeout = std::chrono::milliseconds(binding.command_timeout_ms);
            safe_sinks_.push_back(safety);
        } else if (sink->SupportsSafeStop()) {
            RCLCPP_WARN(this->get_logger(), "Sink topic '%s' has no safe_stop_value: its last command "
                        "stays in effect when the skill stops.", binding.topic.c_str());
        }
        sink_adapters_.push_back(std::move(sink));
    }
    return core::Status::Ok();
}

core::Status SkillRunnerNode::CheckBoundaryTypes() const {
    for (const auto& source : source_adapters_) {
        auto status = CheckStreamType(graph_, source->GetStreamName(), false, source->MessageType(),
                                      "source topic '" + source->GetTopic() + "'");
        if (!status.ok()) return status;
    }
    for (const auto& sink : sink_adapters_) {
        auto status = CheckStreamType(graph_, sink->GetStreamName(), true, sink->MessageType(),
                                      "sink topic '" + sink->GetTopic() + "'");
        if (!status.ok()) return status;
    }
    if (manifest_.action) {
        const auto& stream = manifest_.action->feedback_stream;
        if (!graph_.GetStream(stream)) {
            return core::Status::NotFound("action.feedback_stream '" + stream + "' does not exist");
        }
        return CheckStreamType(graph_, stream, true, &typeid(double), "action feedback");
    }
    return core::Status::Ok();
}

// A misspelled parameter must not be silently ignored
core::Status SkillRunnerNode::CheckSidePacketTargets() const {
    for (const auto* items : {&manifest_side_packets_, &side_packet_overrides_}) {
        for (const auto& item : *items) {
            if (!DeclaresSidePacket(graph_, item.node_id, item.tag)) {
                return core::Status::NotFound(
                    "No calculator accepts parameter '" +
                    (item.node_id.empty() ? item.tag : item.node_id + "." + item.tag) + "'");
            }
        }
    }
    return core::Status::Ok();
}

core::Status SkillRunnerNode::WaitForTransforms() const {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(manifest_.safety.transform_timeout_ms);
    for (const auto& item : manifest_.required_transforms) {
        std::string error;
        while (!tf_buffer_->canTransform(item.target_frame, item.source_frame, tf2::TimePointZero, &error)) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return core::Status::NotFound("Required transform from '" + item.source_frame + "' to '" +
                                              item.target_frame + "' is not available: " + error);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            error.clear();
        }
    }
    return core::Status::Ok();
}

template <typename Binding>
std::string SkillRunnerNode::FindTopicProblem(const Binding& binding, bool is_source) {
    const auto topic = this->get_node_topics_interface()->resolve_topic_name(binding.topic);
    const auto peers = is_source ? this->get_publishers_info_by_topic(topic)
                                 : this->get_subscriptions_info_by_topic(topic);
    const auto qos = ToQos(binding.qos);
    std::string problem;
    for (const auto& peer : peers) {
        const std::string who = std::string(is_source ? "publisher" : "subscriber") + " '" + peer.node_name() + "'";
        if (peer.topic_type() != binding.msg_type) {
            problem = who + " uses type " + peer.topic_type() + " instead of " + binding.msg_type;
            continue;
        }
        const auto reason = is_source ? QosConflict(peer.qos_profile(), qos) : QosConflict(qos, peer.qos_profile());
        if (reason.empty()) return "";
        problem = who + " has an incompatible QoS: " + reason;
    }
    return problem.empty() ? "" : "Topic '" + topic + "': " + problem;
}

std::vector<std::string> SkillRunnerNode::FindTopicProblems(bool include_optional) {
    std::vector<std::string> problems;
    auto add = [&problems](std::string problem) {
        if (!problem.empty()) problems.push_back(std::move(problem));
    };
    for (const auto& source : manifest_.sources) {
        if (source.required || include_optional) add(FindTopicProblem(source, true));
    }
    for (const auto& sink : manifest_.sinks) add(FindTopicProblem(sink, false));
    return problems;
}

// Peers discovered after the activation
void SkillRunnerNode::ReportTopicProblems() {
    auto problems = FindTopicProblems(true);
    for (const auto& problem : problems) {
        if (std::find(reported_topic_problems_.begin(), reported_topic_problems_.end(), problem) ==
            reported_topic_problems_.end()) {
            RCLCPP_ERROR(this->get_logger(), "%s", problem.c_str());
        }
    }
    reported_topic_problems_ = std::move(problems);
}

void SkillRunnerNode::CreateWatchdog() {
    if (!graph_from_yaml_ || manifest_.is_legacy) return;

    SafetyWatchdog::Options options;
    options.skill_name = manifest_.skill_name;
    options.safety = manifest_.safety;
    for (const auto& source : manifest_.sources) {
        (source.required ? options.required_streams : options.optional_streams).push_back(source.stream);
    }

    // React within a fraction of the shortest timeout
    auto shortest = std::chrono::milliseconds(250);
    auto consider = [&shortest](int64_t ms) {
        if (ms > 0) shortest = std::min(shortest, std::chrono::milliseconds(ms));
    };
    consider(manifest_.safety.input_timeout_ms);
    if (manifest_.safety.input_timeout_ms > 0) consider(manifest_.safety.startup_timeout_ms);
    consider(manifest_.safety.sync_stall_timeout_ms);
    for (const auto& sink : manifest_.sinks) consider(sink.command_timeout_ms);
    options.check_period = std::max(shortest / 5, std::chrono::milliseconds(5));

    watchdog_ = std::make_unique<SafetyWatchdog>(
        *this, graph_, std::move(options),
        SafetyWatchdog::Callbacks{[this](const std::string& reason) { HandleFault(reason); },
                                  [this]() { CheckCommandTimeouts(); }});
}

CallbackReturn SkillRunnerNode::on_activate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Activating SkillRunnerNode...");

    // 0. Refuse to move a robot that is not set up as the skill expects
    reported_topic_problems_.clear();
    if (const auto problems = FindTopicProblems(false); !problems.empty()) {
        return Fail(problems.front());
    }
    if (const auto status = WaitForTransforms(); !status.ok()) {
        return Fail(status.ToString());
    }

    // 1. Calculators read side packets when opened: reopen the graph if they changed
    if (overrides_dirty_) {
        graph_.Stop();
        auto override_status = ApplySidePacketOverrides();
        if (override_status.ok()) override_status = CheckSidePacketTargets();
        if (!override_status.ok()) {
            return Fail("Invalid skill parameter: " + override_status.ToString());
        }
    }

    // 2. Start graph asynchronous execution scheduler (reopens it after a deactivation)
    auto status = graph_.Start(static_cast<size_t>(num_workers_));
    if (!status.ok()) {
        return Fail("Failed to start graph: " + status.ToString());
    }

    std::string execution_id;
    {
        std::lock_guard<std::mutex> lock(info_mutex_);
        fault_.clear();
        if (!execution_id_preset_) execution_id_ = GenerateUuid();
        execution_id = execution_id_;
    }

    // 3. Activate boundary adapters, now that the streams accept packets
    for (auto& sink : sink_adapters_) {
        sink->Activate();
    }
    {
        std::lock_guard<std::mutex> lock(output_mutex_);
        for (auto& item : safe_sinks_) {
            item.published = item.sink->PublishedCount();
            item.moving = false;
        }
        outputs_enabled_ = true;
    }
    for (auto& source : source_adapters_) {
        source->Activate();
    }
    if (watchdog_) {
        watchdog_->Start(execution_id);
        // The watchdog thread stops the outputs itself; the lifecycle follows from the executor
        fault_timer_ = this->create_wall_timer(std::chrono::milliseconds(20), [this]() {
            if (!GetFault().empty() &&
                this->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
                this->deactivate();
            }
        });
    }

    // 4. Start timers for flushing output sinks and reporting node failures
    error_report_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
        ReportNodeErrors();
        ReportTopicProblems();
    });
    auto period_ns = static_cast<int64_t>(1e9 / sink_rate_hz_);
    sink_timer_ = this->create_wall_timer(
        std::chrono::nanoseconds(period_ns),
        [this]() { SpinSinks(); });

    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode activated. (skill_execution_id: %s)",
                execution_id.c_str());
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_deactivate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Deactivating SkillRunnerNode...");

    // 1. Bring actuators to rest before anything that may block, then cancel timers
    StopOutputs();
    if (watchdog_) {
        watchdog_->Stop();
    }
    if (fault_timer_) {
        fault_timer_->cancel();
        fault_timer_.reset();
    }
    if (sink_timer_) {
        sink_timer_->cancel();
        sink_timer_.reset();
    }
    if (error_report_timer_) {
        error_report_timer_->cancel();
        error_report_timer_.reset();
    }
    ReportNodeErrors();

    // 2. Deactivate adapters (pauses incoming sensor topics)
    for (auto& source : source_adapters_) {
        source->Deactivate();
    }
    for (auto& sink : sink_adapters_) {
        sink->Deactivate();
    }

    // 3. Stop graph execution
    graph_.Stop();

    {
        std::lock_guard<std::mutex> lock(info_mutex_);
        execution_id_preset_ = false;
    }
    RCLCPP_INFO(this->get_logger(), "SkillRunnerNode deactivated. (skill_execution_id: %s)",
                GetExecutionId().c_str());
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Cleaning up SkillRunnerNode...");
    ReleaseGraph();
    return CallbackReturn::SUCCESS;
}

CallbackReturn SkillRunnerNode::on_shutdown(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(this->get_logger(), "Shutting down SkillRunnerNode...");
    StopOutputs(); // Reached directly from the active state
    watchdog_.reset();
    fault_timer_.reset();
    sink_timer_.reset();
    error_report_timer_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    graph_.Stop();
    safe_sinks_.clear();
    source_adapters_.clear();
    sink_adapters_.clear();
    return CallbackReturn::SUCCESS;
}

void SkillRunnerNode::SetSidePacketOverrides(std::vector<SidePacketOverride> overrides) {
    if (overrides.empty() && side_packet_overrides_.empty()) return;
    side_packet_overrides_ = std::move(overrides);
    overrides_dirty_ = true;
}

core::Status SkillRunnerNode::ApplySidePacketOverrides() {
    graph_.ClearSidePacketOverrides();
    for (const auto* items : {&manifest_side_packets_, &side_packet_overrides_}) { // Last one wins
        for (const auto& item : *items) {
            if (item.node_id.empty()) {
                graph_.SetGlobalSidePacketOverride(item.tag, item.packet);
                continue;
            }
            auto status = graph_.SetSidePacketOverride(item.node_id, item.tag, item.packet);
            if (!status.ok()) return status;
        }
    }
    overrides_dirty_ = false;
    return core::Status::Ok();
}

// Return to the unconfigured condition. A graph loaded from YAML is discarded because
// on_configure() parses it again; one built programmatically by the user is kept.
void SkillRunnerNode::ReleaseGraph() {
    watchdog_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    graph_.Stop();
    safe_sinks_.clear();
    source_adapters_.clear();
    sink_adapters_.clear();
    reported_errors_.clear();
    if (graph_from_yaml_) {
        graph_.Clear();
    }
}

void SkillRunnerNode::ReportNodeErrors() {
    for (const auto& [id, node] : graph_.GetTelemetry().nodes) {
        auto& reported = reported_errors_[id];
        if (node.error_count > reported) {
            RCLCPP_ERROR(this->get_logger(), "Node '%s' failed %lu time(s), last error: %s", id.c_str(),
                         static_cast<unsigned long>(node.error_count - reported), node.last_error.c_str());
        }
        reported = node.error_count;
    }
}

void SkillRunnerNode::StopOutputs() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!outputs_enabled_) return;
    outputs_enabled_ = false;
    for (auto& item : safe_sinks_) {
        item.sink->PublishSafeStop();
    }
}

void SkillRunnerNode::HandleFault(const std::string& cause) {
    StopOutputs();

    // Say why an input seems silent
    std::string reason = cause;
    for (const auto& source : source_adapters_) {
        if (const auto count = source->DiscardedCount(); count > 0) {
            reason += "; " + std::to_string(count) + " messages of '" + source->GetTopic() +
                      "' discarded because of max_age_ms";
        }
    }
    for (const auto& problem : FindTopicProblems(true)) {
        reason += "; " + problem;
    }
    {
        std::lock_guard<std::mutex> lock(info_mutex_);
        fault_ = reason;
    }
    RCLCPP_ERROR(this->get_logger(), "Safe stop: %s (skill_execution_id: %s)", reason.c_str(),
                 GetExecutionId().c_str());
}

void SkillRunnerNode::CheckCommandTimeouts() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!outputs_enabled_) return;
    const auto now = std::chrono::steady_clock::now();
    for (auto& item : safe_sinks_) {
        if (item.command_timeout.count() == 0) continue;
        if (const auto published = item.sink->PublishedCount(); published != item.published) {
            item.published = published;
            item.last_command = now;
            item.moving = true;
        } else if (item.moving && now - item.last_command > item.command_timeout) {
            item.sink->PublishSafeStop();
            item.moving = false;
            RCLCPP_WARN(this->get_logger(), "No command for topic '%s' in %ld ms: safe stop until the next one.",
                        item.sink->GetTopic().c_str(), static_cast<long>(item.command_timeout.count()));
        }
    }
}

void SkillRunnerNode::SetExecutionId(std::string execution_id) {
    std::lock_guard<std::mutex> lock(info_mutex_);
    execution_id_ = std::move(execution_id);
    execution_id_preset_ = true;
}

std::string SkillRunnerNode::GetExecutionId() const {
    std::lock_guard<std::mutex> lock(info_mutex_);
    return execution_id_;
}

std::string SkillRunnerNode::GetFault() const {
    std::lock_guard<std::mutex> lock(info_mutex_);
    return fault_;
}

std::string SkillRunnerNode::GetLastError() const {
    std::lock_guard<std::mutex> lock(info_mutex_);
    return last_error_;
}

void SkillRunnerNode::SpinSinks() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!outputs_enabled_) return;
    for (auto& sink : sink_adapters_) {
        sink->SpinOnce();
    }
}

} // namespace robotpipe::ros
