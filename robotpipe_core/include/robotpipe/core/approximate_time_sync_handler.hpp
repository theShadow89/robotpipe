#pragma once

#include "robotpipe/core/input_stream_handler.hpp"
#include <algorithm>

namespace robotpipe::core {

class ApproximateTimeSyncHandler : public InputStreamHandler {
public:
    explicit ApproximateTimeSyncHandler(int64_t slop_ns)
        : slop_ns_(slop_ns) {}

    static ApproximateTimeSyncHandler FromMilliseconds(int64_t ms) {
        return ApproximateTimeSyncHandler(ms * 1'000'000LL);
    }

    [[nodiscard]] int64_t GetSlopNs() const noexcept { return slop_ns_; }

    [[nodiscard]] bool IsReady() override {
        if (stream_tags_.empty()) {
            return false;
        }

        while (true) {
            // 1. If any required stream is empty, we must wait
            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                if (!q || q->Empty()) {
                    return false;
                }
            }

            // 2. Inspect head packets across all streams
            Timestamp min_ts = Timestamp::Max();
            Timestamp max_ts = Timestamp::Min();

            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                Packet head;
                if (!q->Peek(head)) {
                    return false;
                }
                Timestamp ts = head.GetTimestamp();
                if (ts < min_ts) min_ts = ts;
                if (ts > max_ts) max_ts = ts;
            }

            int64_t span = max_ts - min_ts;

            // 3. If the span is within tolerance, we have a synchronized bundle!
            if (span <= slop_ns_) {
                return true;
            }

            // 4. Drop stale packets that are older than (max_ts - slop_ns)
            Timestamp cutoff = max_ts - slop_ns_;
            bool any_dropped = false;
            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                if (q && q->DropBefore(cutoff) > 0) {
                    any_dropped = true;
                }
            }

            if (!any_dropped) {
                // If nothing could be dropped by cutoff, drop the absolute oldest packet
                for (const auto& tag : stream_tags_) {
                    auto q = GetQueue(tag);
                    Packet head;
                    if (q && q->Peek(head) && head.GetTimestamp() == min_ts) {
                        Packet discard;
                        q->Pop(discard);
                        any_dropped = true;
                        break;
                    }
                }
            }

            if (!any_dropped) {
                return false;
            }
        }
    }

    Status FillInputSet(SimpleCalculatorContext* ctx) override {
        if (!IsReady()) {
            return Status::Unavailable("ApproximateTimeSyncHandler is not ready.");
        }

        Timestamp latest_ts = Timestamp::Min();
        for (const auto& tag : stream_tags_) {
            auto q = GetQueue(tag);
            Packet p;
            if (!q->Pop(p)) {
                return Status::Internal("Failed to pop packet from queue: " + tag);
            }

            if (p.GetTimestamp() > latest_ts) {
                latest_ts = p.GetTimestamp();
            }

            ctx->SetInput(tag, std::move(p));
        }

        ctx->SetInputTimestamp(latest_ts);
        return Status::Ok();
    }

private:
    int64_t slop_ns_;
};

} // namespace robotpipe::core
