#pragma once

#include "robotpipe/core/input_stream_handler.hpp"

namespace robotpipe::core {

class PassThroughHandler : public InputStreamHandler {
public:
    explicit PassThroughHandler(std::string trigger_tag = "")
        : primary_tag_(std::move(trigger_tag)) {}

    void AddStream(const std::string& tag, std::shared_ptr<PacketQueue> queue) override {
        if (primary_tag_.empty()) {
            primary_tag_ = tag;
        }
        InputStreamHandler::AddStream(tag, std::move(queue));
    }

    [[nodiscard]] bool IsReady() override {
        if (primary_tag_.empty()) {
            return false;
        }
        auto queue = GetQueue(primary_tag_);
        return queue && !queue->Empty();
    }

    Status FillInputSet(SimpleCalculatorContext* ctx) override {
        if (!IsReady()) {
            return Status::Unavailable("PassThroughHandler is not ready.");
        }

        auto primary_queue = GetQueue(primary_tag_);
        Packet primary_packet;
        if (!primary_queue->Pop(primary_packet)) {
            return Status::Unavailable("Failed to pop packet from primary stream: " + primary_tag_);
        }

        ctx->SetInputTimestamp(primary_packet.GetTimestamp());
        ctx->SetInput(primary_tag_, std::move(primary_packet));

        // Pop available packets from other streams if any
        for (const auto& tag : stream_tags_) {
            if (tag == primary_tag_) continue;
            auto q = GetQueue(tag);
            Packet p;
            if (q && q->TryPop(p)) {
                ctx->SetInput(tag, std::move(p));
            }
        }

        return Status::Ok();
    }

private:
    std::string primary_tag_;
};

} // namespace robotpipe::core
