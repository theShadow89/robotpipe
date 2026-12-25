#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/packet_queue.hpp"
#include "robotpipe/core/calculator_context.hpp"
#include "robotpipe/core/status.hpp"
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace robotpipe::core {

class InputStreamHandler {
public:
    virtual ~InputStreamHandler() = default;

    virtual void AddStream(const std::string& tag, std::shared_ptr<PacketQueue> queue) {
        queues_[tag] = std::move(queue);
        stream_tags_.push_back(tag);
    }

    // Detach all streams and drop any state retained from a previous run.
    virtual void ClearStreams() {
        queues_.clear();
        stream_tags_.clear();
    }

    [[nodiscard]] virtual bool IsReady() = 0;

    virtual Status FillInputSet(SimpleCalculatorContext* ctx) = 0;

    [[nodiscard]] const std::vector<std::string>& GetStreamTags() const noexcept {
        return stream_tags_;
    }

    [[nodiscard]] std::shared_ptr<PacketQueue> GetQueue(const std::string& tag) const {
        auto it = queues_.find(tag);
        if (it != queues_.end()) {
            return it->second;
        }
        return nullptr;
    }

protected:
    std::unordered_map<std::string, std::shared_ptr<PacketQueue>> queues_;
    std::vector<std::string> stream_tags_;
};

} // namespace robotpipe::core
