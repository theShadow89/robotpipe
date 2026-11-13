#pragma once

#include "robotpipe/core/input_stream_handler.hpp"
#include <algorithm>

namespace robotpipe::core {

class ExactTimeSyncHandler : public InputStreamHandler {
public:
    [[nodiscard]] bool IsReady() override {
        if (stream_tags_.empty()) {
            return false;
        }

        while (true) {
            // 1. If any queue is empty, we cannot guarantee exact synchronization
            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                if (!q || q->Empty()) {
                    return false;
                }
            }

            // 2. Peek all heads and find the maximum timestamp
            Timestamp max_ts = Timestamp::Min();
            bool all_equal = true;
            Timestamp first_ts = Timestamp::Unset();

            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                Packet head;
                if (!q->Peek(head)) {
                    return false;
                }

                Timestamp head_ts = head.GetTimestamp();
                if (first_ts.IsUnset()) {
                    first_ts = head_ts;
                } else if (head_ts != first_ts) {
                    all_equal = false;
                }

                if (head_ts > max_ts) {
                    max_ts = head_ts;
                }
            }

            // 3. If all timestamps are identical, we are ready!
            if (all_equal) {
                return true;
            }

            // 4. Drop packets older than max_ts since they can never match future packets
            bool any_dropped = false;
            for (const auto& tag : stream_tags_) {
                auto q = GetQueue(tag);
                if (q && q->DropBefore(max_ts) > 0) {
                    any_dropped = true;
                }
            }

            if (!any_dropped) {
                // If nothing was dropped, loop again or return false
                return false;
            }
        }
    }

    Status FillInputSet(SimpleCalculatorContext* ctx) override {
        if (!IsReady()) {
            return Status::Unavailable("ExactTimeSyncHandler is not ready.");
        }

        Timestamp sync_ts = Timestamp::Unset();
        for (const auto& tag : stream_tags_) {
            auto q = GetQueue(tag);
            Packet p;
            if (!q->Pop(p)) {
                return Status::Internal("Failed to pop packet from queue: " + tag);
            }

            if (sync_ts.IsUnset()) {
                sync_ts = p.GetTimestamp();
            }

            ctx->SetInput(tag, std::move(p));
        }

        ctx->SetInputTimestamp(sync_ts);
        return Status::Ok();
    }
};

} // namespace robotpipe::core
