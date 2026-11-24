#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/status.hpp"
#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace robotpipe::graph {

class Graph;

struct RecordedPacket {
    std::string stream_name;
    core::Packet packet;
};

class GraphRecorder {
public:
    GraphRecorder() = default;
    ~GraphRecorder();

    GraphRecorder(const GraphRecorder&) = delete;
    GraphRecorder& operator=(const GraphRecorder&) = delete;

    // Start recording directly to a binary .rprec file
    core::Status Start(const std::string& filepath);

    // Start recording in memory (no disk I/O until SaveInMemoryToFile is called)
    void StartInMemory();

    // Stop recording and flush file if open
    void Stop();

    [[nodiscard]] bool IsRecording() const noexcept { return is_recording_; }
    [[nodiscard]] size_t RecordedCount() const;

    // Record a boundary packet (thread-safe)
    core::Status Record(const std::string& stream_name, const core::Packet& packet);

    [[nodiscard]] std::vector<RecordedPacket> GetInMemoryRecords() const;
    core::Status SaveInMemoryToFile(const std::string& filepath) const;

private:
    core::Status WriteRecordToStream(std::ostream& os, const std::string& stream_name, const core::Packet& packet) const;

    mutable std::mutex mutex_;
    std::atomic<bool> is_recording_{false};
    bool to_file_{false};
    std::ofstream file_;
    size_t count_{0};
    std::vector<RecordedPacket> memory_records_;
};

class GraphReplayer {
public:
    GraphReplayer() = default;

    core::Status LoadFromFile(const std::string& filepath);
    void LoadFromMemory(std::vector<RecordedPacket> records);

    // Stable-sort recorded packets chronologically by timestamp
    void SortByTimestamp();

    [[nodiscard]] size_t RecordCount() const noexcept { return records_.size(); }
    [[nodiscard]] const std::vector<RecordedPacket>& GetRecords() const noexcept { return records_; }
    [[nodiscard]] bool HasNext() const noexcept { return cursor_ < records_.size(); }
    [[nodiscard]] size_t CurrentIndex() const noexcept { return cursor_; }

    void Reset() noexcept { cursor_ = 0; }

    // Push next recorded packet into graph; optionally drain ready nodes synchronously
    core::Status ReplayNext(Graph& graph, bool step_graph = true);

    // Deterministic synchronous replay of all remaining packets (zero jitter, bit-exact)
    core::Status ReplayAllSync(Graph& graph);

    // Paced replay respecting inter-packet timestamp deltas (for async graphs)
    core::Status ReplayRealtime(Graph& graph, double speed_multiplier = 1.0);

private:
    std::vector<RecordedPacket> records_;
    size_t cursor_{0};
};

} // namespace robotpipe::graph
