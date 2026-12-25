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
#include <algorithm>
#include <mutex>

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

    /**
     * @brief Queue private to one reader of a stream, identified by reader_id.
     *
     * Every reader receives all packets. The first one uses the stream's own queue, the
     * following ones get an independent copy. Repeated calls return the same queue.
     * GetStream() and PopOutput() access the stream's own queue instead: do not pop from
     * them on a stream that also has readers, or those packets are taken from the first.
     */
    std::shared_ptr<core::PacketQueue> GetReader(const std::string& stream_name,
                                                 const std::string& reader_id) {
        auto stream = GetStream(stream_name);
        if (!stream) return nullptr;

        std::lock_guard<std::mutex> lock(readers_mutex_);
        auto& readers = readers_[stream_name];
        if (auto it = readers.find(reader_id); it != readers.end()) {
            return it->second;
        }
        auto queue = readers.empty() ? stream : stream->AddSubscriber(/*copy_backlog=*/!is_open_);
        readers[reader_id] = queue;
        return queue;
    }

    // Stop and remove all nodes, streams and readers.
    void Clear() {
        Stop();
        DetachRecorder();
        nodes_.clear();
        node_indices_.clear();
        streams_.clear();
        std::lock_guard<std::mutex> lock(readers_mutex_);
        readers_.clear();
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

    // Per-run side packets, applied at the next Open() and undone by
    // ClearSidePacketOverrides(). For a subgraph node, tag may be "<inner_node>.<TAG>".
    core::Status SetSidePacketOverride(const std::string& node_id, const std::string& tag, core::Packet packet);
    void SetGlobalSidePacketOverride(const std::string& tag, core::Packet packet);
    void ClearSidePacketOverrides();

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
        core::Status first_error;
        return StepWithStatus(first_error);
    }

    // Like Step(), also reporting the first calculator failure. Returns true if any node
    // consumed an input set, whether or not it succeeded.
    bool StepWithStatus(core::Status& first_error) {
        first_error = core::Status::Ok();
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
            bool attempted = false;
            auto status = node->TryStep(streams_, attempted);
            any_executed = any_executed || attempted;
            if (attempted && !status.ok() && first_error.ok()) {
                first_error = status;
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
                for (const auto& reader : queue->GetSubscribers()) {
                    st.current_size = std::max(st.current_size, reader->Size());
                    st.dropped_count += reader->DroppedCount();
                }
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
                // Failures are recorded in the node telemetry
                bool attempted = false;
                (void)node->TryStep(streams_, attempted);
                executed_any = executed_any || attempted;
            }

            if (!executed_any && is_running_) {
                // Yield briefly to prevent busy-spinning when waiting for incoming sensor frames
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        }
    }

    std::atomic<bool> is_running_;
    std::atomic<bool> is_open_;
    std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>> streams_;
    std::unordered_map<std::string, size_t> node_indices_;
    std::vector<std::unique_ptr<GraphNode>> nodes_;
    std::vector<std::thread> workers_;
    std::shared_ptr<GraphRecorder> recorder_;
    std::unordered_set<std::string> tapped_streams_;
    std::mutex readers_mutex_;
    std::unordered_map<std::string, std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>> readers_;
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

    // 2. Make queues closed by a previous Stop() usable again
    for (auto& [_, queue] : streams_) {
        if (queue) queue->Reopen();
    }

    // On failure, release what was already opened and discard seed packets
    size_t opened = 0;
    auto fail = [&](core::Status status) {
        for (size_t i = 0; i < opened; ++i) {
            nodes_[i]->Close();
        }
        for (auto& [_, queue] : streams_) {
            if (queue) queue->Close();
        }
        return status;
    };

    // 3. Wire every input to its own reader queue. All wiring precedes any Open(), so
    // seed packets emitted there reach every consumer.
    for (auto& node : nodes_) {
        auto handler = node->GetInputStreamHandler();
        if (!handler) {
            return fail(core::Status::FailedPrecondition("Node " + node->GetId() + " has no input handler."));
        }
        handler->ClearStreams();

        for (const auto& [tag, stream_name] : node->GetInputConnections()) {
            auto stream_queue = GetReader(stream_name, "node:" + node->GetId() + "/" + tag);
            if (!stream_queue) {
                return fail(core::Status::NotFound("Stream '" + stream_name +
                                                   "' connected to node '" + node->GetId() + "' not found."));
            }
            handler->AddStream(tag, stream_queue);
        }

    }

    // 4. Open calculators
    for (auto& node : nodes_) {
        auto status = node->Open(streams_);
        if (!status.ok()) return fail(status);
        ++opened;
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
