#include "robotpipe/graph/graph_recorder.hpp"
#include "robotpipe/graph/packet_codec.hpp"
#include "robotpipe/graph/graph.hpp"
#include <algorithm>
#include <cstring>
#include <thread>

namespace robotpipe::graph {

namespace {

constexpr char kMagicHeader[8] = {'R', 'P', 'R', 'E', 'C', '0', '1', '\0'};
constexpr uint32_t kFormatVersion = 1;

void WriteUint32(std::ostream& os, uint32_t val) {
    os.write(reinterpret_cast<const char*>(&val), sizeof(val));
}

void WriteInt64(std::ostream& os, int64_t val) {
    os.write(reinterpret_cast<const char*>(&val), sizeof(val));
}

bool ReadUint32(std::istream& is, uint32_t& val) {
    return static_cast<bool>(is.read(reinterpret_cast<char*>(&val), sizeof(val)));
}

bool ReadInt64(std::istream& is, int64_t& val) {
    return static_cast<bool>(is.read(reinterpret_cast<char*>(&val), sizeof(val)));
}

} // namespace

GraphRecorder::~GraphRecorder() {
    Stop();
}

core::Status GraphRecorder::Start(const std::string& filepath) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (is_recording_) {
        return core::Status::FailedPrecondition("GraphRecorder is already recording.");
    }

    file_.open(filepath, std::ios::binary | std::ios::trunc);
    if (!file_.is_open()) {
        return core::Status::Internal("Failed to open recording file: " + filepath);
    }

    file_.write(kMagicHeader, sizeof(kMagicHeader));
    WriteUint32(file_, kFormatVersion);
    if (!file_.good()) {
        file_.close();
        return core::Status::Internal("Failed to write header to recording file: " + filepath);
    }

    to_file_ = true;
    count_ = 0;
    memory_records_.clear();
    is_recording_ = true;
    return core::Status::Ok();
}

void GraphRecorder::StartInMemory() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (file_.is_open()) {
        file_.close();
    }
    to_file_ = false;
    count_ = 0;
    memory_records_.clear();
    is_recording_ = true;
}

void GraphRecorder::Stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    is_recording_ = false;
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
}

size_t GraphRecorder::RecordedCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
}

core::Status GraphRecorder::WriteRecordToStream(std::ostream& os,
                                                const std::string& stream_name,
                                                const core::Packet& packet) const {
    std::string type_tag;
    std::vector<uint8_t> payload;
    auto status = PacketCodec::Instance().Serialize(packet, type_tag, payload);
    if (!status.ok()) {
        return status;
    }

    WriteInt64(os, packet.GetTimestamp().nanoseconds());

    const auto stream_len = static_cast<uint32_t>(stream_name.size());
    WriteUint32(os, stream_len);
    os.write(stream_name.data(), static_cast<std::streamsize>(stream_len));

    const auto tag_len = static_cast<uint32_t>(type_tag.size());
    WriteUint32(os, tag_len);
    os.write(type_tag.data(), static_cast<std::streamsize>(tag_len));

    const auto payload_len = static_cast<uint32_t>(payload.size());
    WriteUint32(os, payload_len);
    if (payload_len > 0) {
        os.write(reinterpret_cast<const char*>(payload.data()), static_cast<std::streamsize>(payload_len));
    }

    if (!os.good()) {
        return core::Status::Internal("I/O error writing recorded packet.");
    }
    return core::Status::Ok();
}

core::Status GraphRecorder::Record(const std::string& stream_name, const core::Packet& packet) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!is_recording_) {
        return core::Status::FailedPrecondition("GraphRecorder is not currently recording.");
    }

    if (to_file_) {
        auto status = WriteRecordToStream(file_, stream_name, packet);
        if (!status.ok()) return status;
    } else {
        memory_records_.push_back(RecordedPacket{stream_name, packet});
    }

    ++count_;
    return core::Status::Ok();
}

std::vector<RecordedPacket> GraphRecorder::GetInMemoryRecords() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return memory_records_;
}

core::Status GraphRecorder::SaveInMemoryToFile(const std::string& filepath) const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ofstream ofs(filepath, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) {
        return core::Status::Internal("Failed to open file for saving records: " + filepath);
    }

    ofs.write(kMagicHeader, sizeof(kMagicHeader));
    WriteUint32(ofs, kFormatVersion);

    for (const auto& rec : memory_records_) {
        auto status = WriteRecordToStream(ofs, rec.stream_name, rec.packet);
        if (!status.ok()) {
            return status;
        }
    }

    ofs.flush();
    return ofs.good() ? core::Status::Ok() : core::Status::Internal("Error flushing recording file.");
}

// =========================================================================
// GraphReplayer
// =========================================================================

core::Status GraphReplayer::LoadFromFile(const std::string& filepath) {
    std::ifstream ifs(filepath, std::ios::binary);
    if (!ifs.is_open()) {
        return core::Status::NotFound("Failed to open recording file: " + filepath);
    }

    char magic[8]{};
    if (!ifs.read(magic, sizeof(magic)) || std::memcmp(magic, kMagicHeader, sizeof(kMagicHeader)) != 0) {
        return core::Status::InvalidArgument("Invalid recording file header.");
    }

    uint32_t version = 0;
    if (!ReadUint32(ifs, version) || version != kFormatVersion) {
        return core::Status::InvalidArgument("Unsupported recording file version.");
    }

    std::vector<RecordedPacket> loaded;
    while (ifs.peek() != std::ifstream::traits_type::eof()) {
        int64_t ts_ns = 0;
        if (!ReadInt64(ifs, ts_ns)) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated timestamp in recording file.");
        }

        uint32_t stream_len = 0;
        if (!ReadUint32(ifs, stream_len)) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated stream name length in recording file.");
        }
        std::string stream_name(stream_len, '\0');
        if (stream_len > 0 && !ifs.read(stream_name.data(), static_cast<std::streamsize>(stream_len))) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated stream name in recording file.");
        }

        uint32_t tag_len = 0;
        if (!ReadUint32(ifs, tag_len)) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated type tag length in recording file.");
        }
        std::string type_tag(tag_len, '\0');
        if (tag_len > 0 && !ifs.read(type_tag.data(), static_cast<std::streamsize>(tag_len))) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated type tag in recording file.");
        }

        uint32_t payload_len = 0;
        if (!ReadUint32(ifs, payload_len)) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated payload length in recording file.");
        }
        std::vector<uint8_t> payload(payload_len);
        if (payload_len > 0 && !ifs.read(reinterpret_cast<char*>(payload.data()), static_cast<std::streamsize>(payload_len))) {
            return core::Status(core::StatusCode::kDataLoss, "Truncated payload bytes in recording file.");
        }

        core::Packet pkt;
        auto status = PacketCodec::Instance().Deserialize(
            type_tag, payload, core::Timestamp::FromNanoseconds(ts_ns), pkt);
        if (!status.ok()) {
            return status;
        }

        loaded.push_back(RecordedPacket{std::move(stream_name), std::move(pkt)});
    }

    records_ = std::move(loaded);
    cursor_ = 0;
    return core::Status::Ok();
}

void GraphReplayer::LoadFromMemory(std::vector<RecordedPacket> records) {
    records_ = std::move(records);
    cursor_ = 0;
}

void GraphReplayer::SortByTimestamp() {
    std::stable_sort(records_.begin(), records_.end(),
        [](const RecordedPacket& a, const RecordedPacket& b) {
            return a.packet.GetTimestamp() < b.packet.GetTimestamp();
        });
}

core::Status GraphReplayer::ReplayNext(Graph& graph, bool step_graph) {
    if (!HasNext()) {
        return core::Status::OutOfRange("No more recorded packets to replay.");
    }
    if (!graph.IsOpen()) {
        return core::Status::FailedPrecondition("Graph must be open before replaying packets.");
    }

    const auto& rec = records_[cursor_++];
    auto status = graph.PushInput(rec.stream_name, rec.packet);
    if (!status.ok()) {
        return status;
    }

    if (step_graph) {
        while (graph.Step()) {
            // Drain all ready downstream nodes deterministically
        }
    }
    return core::Status::Ok();
}

core::Status GraphReplayer::ReplayAllSync(Graph& graph) {
    if (!graph.IsOpen()) {
        return core::Status::FailedPrecondition("Graph must be open before replaying packets.");
    }

    while (HasNext()) {
        auto status = ReplayNext(graph, true);
        if (!status.ok()) {
            return status;
        }
    }
    return core::Status::Ok();
}

core::Status GraphReplayer::ReplayRealtime(Graph& graph, double speed_multiplier) {
    if (!graph.IsOpen()) {
        return core::Status::FailedPrecondition("Graph must be open before replaying packets.");
    }
    if (speed_multiplier <= 0.0) {
        return core::Status::InvalidArgument("speed_multiplier must be strictly positive.");
    }

    core::Timestamp prev_ts = core::Timestamp::Unset();
    while (HasNext()) {
        const auto& rec = records_[cursor_];
        const auto curr_ts = rec.packet.GetTimestamp();

        if (!prev_ts.IsSpecial() && !curr_ts.IsSpecial() && curr_ts > prev_ts) {
            const int64_t delta_ns = curr_ts - prev_ts;
            const auto sleep_ns = static_cast<int64_t>(static_cast<double>(delta_ns) / speed_multiplier);
            if (sleep_ns > 0) {
                std::this_thread::sleep_for(std::chrono::nanoseconds(sleep_ns));
            }
        }
        prev_ts = curr_ts;

        auto status = graph.PushInput(rec.stream_name, rec.packet);
        ++cursor_;
        if (!status.ok()) {
            return status;
        }
    }
    return core::Status::Ok();
}

} // namespace robotpipe::graph
