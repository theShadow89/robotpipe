#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/status.hpp"
#include <deque>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace robotpipe::core {

enum class OverflowPolicy {
    kDropOldest, // Evict oldest packet to make room (standard for video/vision)
    kDropNewest, // Reject new packet when full
    kBlock       // Wait until room is available (standard for control/telemetry)
};

class PacketQueue {
public:
    explicit PacketQueue(size_t max_capacity = 100,
                         OverflowPolicy policy = OverflowPolicy::kDropOldest)
        : max_capacity_(max_capacity), policy_(policy), closed_(false), dropped_count_(0) {}

    ~PacketQueue() {
        Close();
    }

    // Push with configured overflow policy. The packet is also delivered to every
    // subscriber queue, so each reader of a stream sees all packets.
    Status Push(Packet packet) {
        std::vector<std::shared_ptr<PacketQueue>> subscribers;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            subscribers = subscribers_;
        }
        if (subscribers.empty()) {
            return PushLocal(std::move(packet));
        }
        auto status = PushLocal(packet);
        for (const auto& subscriber : subscribers) {
            auto sub_status = subscriber->Push(packet);
            if (status.ok()) status = sub_status;
        }
        return status;
    }

    // Create an independent queue (same capacity and policy) receiving a copy of every
    // future packet. With copy_backlog, packets already waiting here are copied too.
    std::shared_ptr<PacketQueue> AddSubscriber(bool copy_backlog = false) {
        auto subscriber = std::make_shared<PacketQueue>(max_capacity_, policy_);
        std::lock_guard<std::mutex> lock(mutex_);
        if (copy_backlog) {
            subscriber->queue_ = queue_;
        }
        subscriber->closed_ = closed_;
        subscribers_.push_back(subscriber);
        return subscriber;
    }

    [[nodiscard]] std::vector<std::shared_ptr<PacketQueue>> GetSubscribers() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return subscribers_;
    }

    // Make a closed queue usable again, discarding packets left over from the previous
    // run. No-op when the queue is not closed.
    void Reopen() {
        std::vector<std::shared_ptr<PacketQueue>> subscribers;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) {
                queue_.clear();
                closed_ = false;
            }
            subscribers = subscribers_;
        }
        for (const auto& subscriber : subscribers) {
            subscriber->Reopen();
        }
    }

private:
    Status PushLocal(Packet packet) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (closed_) {
            return Status::FailedPrecondition("Cannot push to a closed PacketQueue.");
        }
        ++push_count_;

        if (max_capacity_ > 0 && queue_.size() >= max_capacity_) {
            switch (policy_) {
                case OverflowPolicy::kDropOldest:
                    queue_.pop_front();
                    ++dropped_count_;
                    break;
                case OverflowPolicy::kDropNewest:
                    ++dropped_count_;
                    return Status::Ok(); // Dropped as per policy
                case OverflowPolicy::kBlock:
                    cv_not_full_.wait(lock, [this]() {
                        return closed_ || queue_.size() < max_capacity_;
                    });
                    if (closed_) {
                        return Status::FailedPrecondition("PacketQueue was closed while waiting to push.");
                    }
                    break;
            }
        }

        OnPushCallback cb_copy;
        Packet pkt_copy;
        {
            std::lock_guard<std::mutex> cb_lock(cb_mutex_);
            if (on_push_) {
                cb_copy = on_push_;
                pkt_copy = packet;
            }
        }

        queue_.push_back(std::move(packet));
        lock.unlock();
        cv_not_empty_.notify_one();
        if (cb_copy) {
            cb_copy(pkt_copy);
        }
        return Status::Ok();
    }

public:
    using OnPushCallback = std::function<void(const Packet&)>;

    void SetOnPushCallback(OnPushCallback cb) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        on_push_ = std::move(cb);
    }

    // Non-blocking pop
    bool TryPop(Packet& out_packet) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        out_packet = std::move(queue_.front());
        queue_.pop_front();
        cv_not_full_.notify_one();
        return true;
    }

    // Blocking pop with optional timeout
    bool Pop(Packet& out_packet, std::chrono::milliseconds timeout = std::chrono::milliseconds::max()) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (timeout == std::chrono::milliseconds::max()) {
            cv_not_empty_.wait(lock, [this]() {
                return closed_ || !queue_.empty();
            });
        } else {
            cv_not_empty_.wait_for(lock, timeout, [this]() {
                return closed_ || !queue_.empty();
            });
        }

        if (queue_.empty()) {
            return false;
        }

        out_packet = std::move(queue_.front());
        queue_.pop_front();
        lock.unlock();
        cv_not_full_.notify_one();
        return true;
    }

    // Peek the front packet without removing
    bool Peek(Packet& out_packet) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        out_packet = queue_.front();
        return true;
    }

    // Peek at index
    bool PeekAt(size_t index, Packet& out_packet) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (index >= queue_.size()) {
            return false;
        }
        out_packet = queue_[index];
        return true;
    }

    // Drop all packets with timestamp < min_ts
    size_t DropBefore(Timestamp min_ts) {
        std::lock_guard<std::mutex> lock(mutex_);
        size_t dropped = 0;
        while (!queue_.empty() && queue_.front().GetTimestamp() < min_ts) {
            queue_.pop_front();
            ++dropped;
        }
        dropped_count_ += dropped;
        if (dropped > 0) {
            cv_not_full_.notify_all();
        }
        return dropped;
    }

    void Close() {
        std::vector<std::shared_ptr<PacketQueue>> subscribers;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
            subscribers = subscribers_;
        }
        cv_not_empty_.notify_all();
        cv_not_full_.notify_all();
        for (const auto& subscriber : subscribers) {
            subscriber->Close();
        }
    }

    void Clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.clear();
        cv_not_full_.notify_all();
    }

    [[nodiscard]] size_t Size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    [[nodiscard]] bool Empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

    // Packets offered to this queue since creation, including those dropped by the policy
    [[nodiscard]] uint64_t PushCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return push_count_;
    }

    [[nodiscard]] size_t DroppedCount() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_count_;
    }

    [[nodiscard]] size_t MaxCapacity() const {
        return max_capacity_;
    }

    [[nodiscard]] OverflowPolicy Policy() const {
        return policy_;
    }

    [[nodiscard]] bool IsClosed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closed_;
    }

private:
    const size_t max_capacity_;
    const OverflowPolicy policy_;
    bool closed_;
    size_t dropped_count_;
    uint64_t push_count_{0};

    std::deque<Packet> queue_;
    std::vector<std::shared_ptr<PacketQueue>> subscribers_;
    mutable std::mutex mutex_;
    std::condition_variable cv_not_empty_;
    std::condition_variable cv_not_full_;

    mutable std::mutex cb_mutex_;
    OnPushCallback on_push_;
};

} // namespace robotpipe::core
