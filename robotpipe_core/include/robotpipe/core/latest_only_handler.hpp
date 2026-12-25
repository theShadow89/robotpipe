#pragma once

#include "robotpipe/core/input_stream_handler.hpp"

namespace robotpipe::core {

class LatestOnlyHandler : public InputStreamHandler {
public:
    explicit LatestOnlyHandler(std::string trigger_tag, bool require_all_auxiliary = false)
        : trigger_tag_(std::move(trigger_tag)), require_all_auxiliary_(require_all_auxiliary) {}

    void ClearStreams() override {
        InputStreamHandler::ClearStreams();
        latest_.clear();
    }

    void SetTriggerTag(const std::string& tag) {
        trigger_tag_ = tag;
    }

    [[nodiscard]] const std::string& GetTriggerTag() const noexcept {
        return trigger_tag_;
    }

    [[nodiscard]] bool IsReady() override {
        if (trigger_tag_.empty()) {
            return false;
        }

        auto trig_queue = GetQueue(trigger_tag_);
        if (!trig_queue || trig_queue->Empty()) {
            return false;
        }

        if (require_all_auxiliary_) {
            for (const auto& tag : stream_tags_) {
                if (tag == trigger_tag_ || latest_.contains(tag)) continue;
                auto q = GetQueue(tag);
                if (!q || q->Empty()) {
                    return false;
                }
            }
        }

        return true;
    }

    Status FillInputSet(SimpleCalculatorContext* ctx) override {
        if (!IsReady()) {
            return Status::Unavailable("LatestOnlyHandler is not ready.");
        }

        auto trig_queue = GetQueue(trigger_tag_);
        Packet trigger_packet;
        if (!trig_queue->Pop(trigger_packet)) {
            return Status::Internal("Failed to pop trigger packet: " + trigger_tag_);
        }

        Timestamp trigger_ts = trigger_packet.GetTimestamp();
        ctx->SetInputTimestamp(trigger_ts);
        ctx->SetInput(trigger_tag_, std::move(trigger_packet));

        // For each auxiliary stream, find the latest packet with ts <= trigger_ts
        for (const auto& tag : stream_tags_) {
            if (tag == trigger_tag_) continue;
            auto q = GetQueue(tag);
            if (!q) continue;

            Packet candidate;

            // Advance through queue while packets are older than or equal to trigger_ts
            while (q->Peek(candidate)) {
                if (candidate.GetTimestamp() <= trigger_ts) {
                    q->TryPop(latest_[tag]);
                } else {
                    // candidate timestamp > trigger_ts: do not pop, future cycles will use it
                    break;
                }
            }

            // Supply the most recent packet <= trigger_ts, holding it across triggers
            // until a newer one arrives
            if (auto it = latest_.find(tag); it != latest_.end() && !it->second.IsEmpty()) {
                ctx->SetInput(tag, it->second);
            } else if (q->Peek(candidate)) {
                // If all available packets in the queue are slightly newer than trigger_ts,
                // fallback to peeking the closest future packet without popping it
                ctx->SetInput(tag, candidate);
            }
        }

        return Status::Ok();
    }

private:
    std::string trigger_tag_;
    bool require_all_auxiliary_;
    std::unordered_map<std::string, Packet> latest_;
};

} // namespace robotpipe::core
