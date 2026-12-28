#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/packet_queue.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/ros/timestamp_bridge.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <chrono>
#include <concepts>
#include <cstdlib>
#include <memory>
#include <string>
#include <atomic>
#include <cstdint>
#include <optional>
#include <typeinfo>

namespace robotpipe::ros {

// C++20 Concept to detect ROS 2 messages with standard header
template <typename T>
concept HasHeader = requires(const T& t) {
    { t.header.stamp } -> std::convertible_to<builtin_interfaces::msg::Time>;
};

// Rejects data stamped too long ago, or in the future: then the clocks disagree and its age
// is unknown. Uses the node clock, so simulated time works.
class AgeLimit {
public:
    explicit AgeLimit(rclcpp_lifecycle::LifecycleNode* node) : node_(node) {}

    void Set(std::chrono::milliseconds max_age) { max_age_ = max_age; }
    void ResetCount() noexcept { discarded_ = 0; }
    [[nodiscard]] bool IsSet() const noexcept { return max_age_.count() > 0; }

    [[nodiscard]] bool Accept(const core::Timestamp& stamp, const std::string& topic) {
        if (!IsSet() || stamp.IsSpecial()) return true;
        const auto age_ms = (node_->now().nanoseconds() - stamp.nanoseconds()) / 1'000'000;
        if (std::abs(age_ms) <= max_age_.count()) return true;
        ++discarded_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), log_clock_, 2000,
                             "Discarding data of topic '%s': its timestamp is %ld ms %s (max_age_ms: %ld)%s",
                             topic.c_str(), static_cast<long>(std::abs(age_ms)),
                             age_ms > 0 ? "old" : "in the future", static_cast<long>(max_age_.count()),
                             age_ms > 0 ? "" : ". Are the clocks synchronized?");
        return false;
    }

    [[nodiscard]] uint64_t Discarded() const noexcept { return discarded_; }

private:
    rclcpp_lifecycle::LifecycleNode* node_;
    std::chrono::milliseconds max_age_{0};
    std::atomic<uint64_t> discarded_{0};
    rclcpp::Clock log_clock_{RCL_STEADY_TIME};
};

// Base interface for ingress boundary adapters
class SourceAdapterInterface {
public:
    virtual ~SourceAdapterInterface() = default;
    virtual void Activate() = 0;
    virtual void Deactivate() = 0;
    [[nodiscard]] virtual const std::string& GetTopic() const noexcept = 0;
    [[nodiscard]] virtual const std::string& GetStreamName() const noexcept = 0;

    // C++ type of the packets pushed to the stream, or nullptr to skip the type check
    [[nodiscard]] virtual const std::type_info* MessageType() const noexcept { return nullptr; }

    // Discard messages older than max_age. False if messages carry no timestamp.
    [[nodiscard]] virtual bool SetMaxAge(std::chrono::milliseconds /*max_age*/) { return false; }
    [[nodiscard]] virtual uint64_t DiscardedCount() const noexcept { return 0; } // Since Activate()
};

// Templated ROS 2 Subscriber -> Graph Input Stream Adapter
template <typename MsgT>
class RosSourceAdapter : public SourceAdapterInterface {
public:
    RosSourceAdapter(rclcpp_lifecycle::LifecycleNode* node,
                     std::string topic,
                     std::string stream_name,
                     std::shared_ptr<core::PacketQueue> target_queue,
                     rclcpp::QoS qos = rclcpp::QoS(10))
        : node_(node),
          topic_(std::move(topic)),
          stream_name_(std::move(stream_name)),
          queue_(std::move(target_queue)),
          qos_(qos),
          age_limit_(node),
          is_active_(false) {}

    void Activate() override {
        if (is_active_) return;
        age_limit_.ResetCount();
        sub_ = node_->create_subscription<MsgT>(
            topic_,
            qos_,
            [this](std::shared_ptr<const MsgT> msg) {
                if (!is_active_) return;

                core::Timestamp ts;
                if constexpr (HasHeader<MsgT>) {
                    ts = FromRosTimeMsg(msg->header.stamp);
                    // Fallback to node clock if message stamp was unset
                    if (ts.nanoseconds() == 0) {
                        ts = FromRosTime(node_->now());
                        if (age_limit_.IsSet()) {
                            RCLCPP_WARN_ONCE(node_->get_logger(), "Topic '%s' has no timestamps: "
                                             "max_age_ms cannot be checked.", topic_.c_str());
                        }
                    } else if (!age_limit_.Accept(ts, topic_)) {
                        return;
                    }
                } else {
                    ts = FromRosTime(node_->now());
                }

                // Zero-copy wrapping of the ROS message pointer
                auto packet = core::Packet::MakeShared<MsgT>(msg, ts);
                queue_->Push(std::move(packet));
            });
        is_active_ = true;
    }

    void Deactivate() override {
        is_active_ = false;
        sub_.reset();
    }

    [[nodiscard]] const std::string& GetTopic() const noexcept override { return topic_; }
    [[nodiscard]] const std::string& GetStreamName() const noexcept override { return stream_name_; }
    [[nodiscard]] const std::type_info* MessageType() const noexcept override { return &typeid(MsgT); }

    [[nodiscard]] bool SetMaxAge(std::chrono::milliseconds max_age) override {
        age_limit_.Set(max_age);
        return HasHeader<MsgT>;
    }
    [[nodiscard]] uint64_t DiscardedCount() const noexcept override { return age_limit_.Discarded(); }

private:
    rclcpp_lifecycle::LifecycleNode* node_;
    std::string topic_;
    std::string stream_name_;
    std::shared_ptr<core::PacketQueue> queue_;
    rclcpp::QoS qos_;
    AgeLimit age_limit_;
    std::atomic<bool> is_active_;
    typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
};

// Base interface for egress boundary adapters
class SinkAdapterInterface {
public:
    virtual ~SinkAdapterInterface() = default;
    virtual void Activate() = 0;
    virtual void Deactivate() = 0;
    virtual void SpinOnce() = 0;
    [[nodiscard]] virtual const std::string& GetTopic() const noexcept = 0;
    [[nodiscard]] virtual const std::string& GetStreamName() const noexcept = 0;

    // C++ type expected from the stream, or nullptr to skip the type check
    [[nodiscard]] virtual const std::type_info* MessageType() const noexcept { return nullptr; }

    // Safe stop: publish the message that brings the actuator to rest
    [[nodiscard]] virtual bool SupportsSafeStop() const noexcept { return false; }
    virtual void PublishSafeStop() {}

    // Do not publish packets whose timestamp, that of the input they come from, is older
    // than max_age. False if not supported.
    [[nodiscard]] virtual bool SetMaxAge(std::chrono::milliseconds /*max_age*/) { return false; }
    [[nodiscard]] virtual uint64_t DiscardedCount() const noexcept { return 0; } // Since Activate()

    // Messages published from the stream so far, safe stops excluded
    [[nodiscard]] virtual uint64_t PublishedCount() const noexcept { return 0; }
};

// Templated Graph Output Stream -> ROS 2 Publisher Adapter
template <typename MsgT>
class RosSinkAdapter : public SinkAdapterInterface {
public:
    RosSinkAdapter(rclcpp_lifecycle::LifecycleNode* node,
                   std::string topic,
                   std::string stream_name,
                   std::shared_ptr<core::PacketQueue> source_queue,
                   rclcpp::QoS qos = rclcpp::QoS(10),
                   std::optional<MsgT> safe_stop_message = std::nullopt)
        : node_(node),
          topic_(std::move(topic)),
          stream_name_(std::move(stream_name)),
          queue_(std::move(source_queue)),
          qos_(qos),
          safe_stop_message_(std::move(safe_stop_message)),
          age_limit_(node),
          is_active_(false) {
        pub_ = node_->create_publisher<MsgT>(topic_, qos_);
    }

    void Activate() override {
        if (is_active_) return;
        age_limit_.ResetCount();
        if (pub_) {
            pub_->on_activate();
        }
        is_active_ = true;
    }

    void Deactivate() override {
        if (!is_active_) return;
        is_active_ = false;
        if (pub_) {
            pub_->on_deactivate();
        }
    }

    void SpinOnce() override {
        if (!is_active_ || !queue_) return;

        core::Packet packet;
        // Pop all currently available packets without blocking
        while (queue_->TryPop(packet)) {
            if (packet.ValidateType<MsgT>() && age_limit_.Accept(packet.GetTimestamp(), topic_)) {
                const auto& msg = packet.Get<MsgT>();
                pub_->publish(msg);
                ++published_count_;
            }
        }
    }

    [[nodiscard]] bool SupportsSafeStop() const noexcept override { return safe_stop_message_.has_value(); }

    void PublishSafeStop() override {
        if (is_active_ && safe_stop_message_) {
            pub_->publish(*safe_stop_message_);
        }
    }

    [[nodiscard]] bool SetMaxAge(std::chrono::milliseconds max_age) override {
        age_limit_.Set(max_age);
        return true;
    }
    [[nodiscard]] uint64_t DiscardedCount() const noexcept override { return age_limit_.Discarded(); }

    [[nodiscard]] uint64_t PublishedCount() const noexcept override { return published_count_; }
    [[nodiscard]] const std::type_info* MessageType() const noexcept override { return &typeid(MsgT); }

    [[nodiscard]] const std::string& GetTopic() const noexcept override { return topic_; }
    [[nodiscard]] const std::string& GetStreamName() const noexcept override { return stream_name_; }

private:
    rclcpp_lifecycle::LifecycleNode* node_;
    std::string topic_;
    std::string stream_name_;
    std::shared_ptr<core::PacketQueue> queue_;
    rclcpp::QoS qos_;
    std::optional<MsgT> safe_stop_message_;
    AgeLimit age_limit_;
    std::atomic<bool> is_active_;
    std::atomic<uint64_t> published_count_{0};
    typename rclcpp_lifecycle::LifecyclePublisher<MsgT>::SharedPtr pub_;
};

} // namespace robotpipe::ros
