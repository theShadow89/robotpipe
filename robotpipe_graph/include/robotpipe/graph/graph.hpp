#pragma once

#include "robotpipe/graph/graph_node.hpp"
#include "robotpipe/graph/graph_exporter.hpp"
#include "robotpipe/graph/graph_recorder.hpp"
#include "robotpipe/core/packet_queue.hpp"
#include <string>
#include <memory>
#include <unordered_map>
#include <vector>
#include <thread>
#include <atomic>
#include <chrono>
#include <unordered_set>

namespace robotpipe::graph {

class Graph {
public:
    Graph() : is_running_(false), is_open_(false) {}

    ~Graph() {
        Stop();
    }

    core::Status AddStream(const std::string& name,
                           size_t capacity = 100,
                           core::OverflowPolicy policy = core::OverflowPolicy::kDropOldest) {
        if (streams_.contains(name)) {
            return core::Status::AlreadyExists("Stream already exists: " + name);
        }
        streams_[name] = std::make_shared<core::PacketQueue>(capacity, policy);
        return core::Status::Ok();
    }

    std::shared_ptr<core::PacketQueue> GetStream(const std::string& name) const {
        auto it = streams_.find(name);
        if (it != streams_.end()) {
            return it->second;
        }
        return nullptr;
    }

    core::Status AddNode(std::unique_ptr<GraphNode> node) {
        if (!node) {
            return core::Status::InvalidArgument("Null GraphNode provided.");
        }
        if (node_indices_.contains(node->GetId())) {
            return core::Status::AlreadyExists("Node with ID already exists: " + node->GetId());
        }
        node_indices_[node->GetId()] = nodes_.size();
        nodes_.push_back(std::move(node));
        return core::Status::Ok();
    }

    GraphNode* GetNode(const std::string& id) {
        auto it = node_indices_.find(id);
        if (it != node_indices_.end()) {
            return nodes_[it->second].get();
        }
        return nullptr;
    }

    core::Status SetSidePacket(const std::string& node_id, const std::string& tag, core::Packet packet) {
        auto* node = GetNode(node_id);
        if (!node) {
            return core::Status::NotFound("Node not found: " + node_id);
        }
        node->SetSidePacket(tag, std::move(packet));
        return core::Status::Ok();
    }

    void SetGlobalSidePacket(const std::string& tag, core::Packet packet) {
        for (auto& node : nodes_) {
            node->SetSidePacket(tag, packet);
        }
    }

    void AttachRecorder(std::shared_ptr<GraphRecorder> recorder,
                        const std::vector<std::string>& tap_streams = {}) {
        DetachRecorder();
        recorder_ = std::move(recorder);
        if (!recorder_ || tap_streams.empty()) {
            return;
        }
        for (const auto& stream_name : tap_streams) {
            auto stream = GetStream(stream_name);
            if (!stream) continue;
            tapped_streams_.insert(stream_name);
            auto rec = recorder_;
            stream->SetOnPushCallback([rec, stream_name](const core::Packet& pkt) {
                if (rec && rec->IsRecording()) {
                    rec->Record(stream_name, pkt);
                }
            });
        }
    }

    void DetachRecorder() {
        for (const auto& stream_name : tapped_streams_) {
            if (auto stream = GetStream(stream_name)) {
                stream->SetOnPushCallback(nullptr);
            }
        }
        tapped_streams_.clear();
        recorder_.reset();
    }

    [[nodiscard]] std::shared_ptr<GraphRecorder> GetRecorder() const noexcept {
        return recorder_;
    }

    core::Status PushInput(const std::string& stream_name, core::Packet packet) {
        auto stream = GetStream(stream_name);
        if (!stream) {
            return core::Status::NotFound("Input stream not found: " + stream_name);
        }
        if (recorder_ && recorder_->IsRecording() && !tapped_streams_.contains(stream_name)) {
            auto rec_status = recorder_->Record(stream_name, packet);
            if (!rec_status.ok()) {
                return rec_status;
            }
        }
        return stream->Push(std::move(packet));
    }

    bool PopOutput(const std::string& stream_name,
                   core::Packet& out_packet,
                   std::chrono::milliseconds timeout = std::chrono::milliseconds::max()) {
        auto stream = GetStream(stream_name);
        if (!stream) {
            return false;
        }
        return stream->Pop(out_packet, timeout);
    }

    core::Status Open();

    // Single synchronous step across all nodes that are currently ready (snapshot-based)
    bool Step() {
        if (!is_open_) return false;
        std::vector<GraphNode*> ready_nodes;
        ready_nodes.reserve(nodes_.size());
        for (auto& node : nodes_) {
            if (node->IsReady()) {
                ready_nodes.push_back(node.get());
            }
        }

        bool any_executed = false;
        for (auto* node : ready_nodes) {
            auto status = node->Step(streams_);
            if (status.ok()) {
                any_executed = true;
            }
        }
        return any_executed;
    }

    // Launch background asynchronous workers
    core::Status Start(size_t num_workers = 2) {
        if (is_running_) {
            return core::Status::Ok();
        }
        if (!is_open_) {
            auto status = Open();
            if (!status.ok()) return status;
        }

        is_running_ = true;
        for (size_t i = 0; i < num_workers; ++i) {
            workers_.emplace_back(&Graph::WorkerLoop, this);
        }
        return core::Status::Ok();
    }

    void Stop() {
        if (!is_running_ && !is_open_) {
            return;
        }
        is_running_ = false;

        // Close all stream queues to unblock waiting workers
        for (auto& [_, queue] : streams_) {
            if (queue) queue->Close();
        }

        for (auto& t : workers_) {
            if (t.joinable()) {
                t.join();
            }
        }
        workers_.clear();

        if (is_open_) {
            for (auto& node : nodes_) {
                node->Close();
            }
            is_open_ = false;
        }
    }

    [[nodiscard]] bool IsRunning() const noexcept { return is_running_; }
    [[nodiscard]] bool IsOpen() const noexcept { return is_open_; }
    [[nodiscard]] size_t NodeCount() const noexcept { return nodes_.size(); }
    [[nodiscard]] size_t StreamCount() const noexcept { return streams_.size(); }

    [[nodiscard]] const std::vector<std::unique_ptr<GraphNode>>& GetNodes() const noexcept {
        return nodes_;
    }

    [[nodiscard]] const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& GetStreams() const noexcept {
        return streams_;
    }

    [[nodiscard]] GraphTelemetry GetTelemetry() const {
        GraphTelemetry gt;
        gt.is_open = is_open_;
        gt.is_running = is_running_;

        for (const auto& node : nodes_) {
            auto t = node->GetTelemetry();
            gt.total_node_executions += t.execution_count;
            gt.nodes[t.node_id] = t;
        }

        for (const auto& [name, queue] : streams_) {
            StreamTelemetry st;
            st.stream_name = name;
            if (queue) {
                st.current_size = queue->Size();
                st.max_capacity = queue->MaxCapacity();
                st.dropped_count = queue->DroppedCount();
                st.policy = queue->Policy();
            }
            gt.streams[name] = st;
        }

        return gt;
    }

    void ResetTelemetry() {
        for (auto& node : nodes_) {
            node->ResetTelemetry();
        }
    }

    [[nodiscard]] std::string ToDot(const GraphExportOptions& options = {}) const;
    [[nodiscard]] std::string ToMermaid(const GraphExportOptions& options = {}) const;

private:
    void WorkerLoop() {
        while (is_running_) {
            bool executed_any = false;
            for (auto& node : nodes_) {
                if (!is_running_) break;
                if (node->IsReady()) {
                    auto status = node->Step(streams_);
                    if (status.ok()) {
                        executed_any = true;
                    }
                }
            }

            if (!executed_any && is_running_) {
                // Yield briefly to prevent busy-spinning when waiting for incoming sensor frames
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        }
    }

    bool is_running_;
    bool is_open_;
    std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>> streams_;
    std::unordered_map<std::string, size_t> node_indices_;
    std::vector<std::unique_ptr<GraphNode>> nodes_;
    std::vector<std::thread> workers_;
    std::shared_ptr<GraphRecorder> recorder_;
    std::unordered_set<std::string> tapped_streams_;
};

} // namespace robotpipe::graph

#include "robotpipe/graph/graph_validator.hpp"

namespace robotpipe::graph {

inline core::Status Graph::Open() {
    if (is_open_) {
        return core::Status::Ok();
    }

    // 1. Static pre-flight validation (type consistency, dangling ports, cycle safety)
    auto val_status = GraphValidator::Validate(*this);
    if (!val_status.ok()) {
        return val_status;
    }

    // 2. Wire streams to each node's input handler
    for (auto& node : nodes_) {
        auto handler = node->GetInputStreamHandler();
        if (!handler) {
            return core::Status::FailedPrecondition("Node " + node->GetId() + " has no input handler.");
        }

        for (const auto& [tag, stream_name] : node->GetInputConnections()) {
            auto stream_queue = GetStream(stream_name);
            if (!stream_queue) {
                return core::Status::NotFound("Stream '" + stream_name +
                                              "' connected to node '" + node->GetId() + "' not found.");
            }
            handler->AddStream(tag, stream_queue);
        }

        auto status = node->InitContract();
        if (!status.ok()) return status;

        status = node->Open(streams_);
        if (!status.ok()) return status;
    }

    is_open_ = true;
    return core::Status::Ok();
}

} // namespace robotpipe::graph

namespace robotpipe::graph {

inline std::string Graph::ToDot(const GraphExportOptions& options) const {
    return GraphExporter::ToDot(*this, options);
}

inline std::string Graph::ToMermaid(const GraphExportOptions& options) const {
    return GraphExporter::ToMermaid(*this, options);
}

} // namespace robotpipe::graph
