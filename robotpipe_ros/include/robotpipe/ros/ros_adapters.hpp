#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/packet_queue.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/ros/timestamp_bridge.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <concepts>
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
          is_active_(false) {}

    void Activate() override {
        if (is_active_) return;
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

private:
    rclcpp_lifecycle::LifecycleNode* node_;
    std::string topic_;
    std::string stream_name_;
    std::shared_ptr<core::PacketQueue> queue_;
    rclcpp::QoS qos_;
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
          is_active_(false) {
        pub_ = node_->create_publisher<MsgT>(topic_, qos_);
    }

    void Activate() override {
        if (is_active_) return;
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
            if (packet.ValidateType<MsgT>()) {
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
    std::atomic<bool> is_active_;
    std::atomic<uint64_t> published_count_{0};
    typename rclcpp_lifecycle::LifecyclePublisher<MsgT>::SharedPtr pub_;
};

} // namespace robotpipe::ros
