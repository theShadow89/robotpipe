#pragma once

#include "robotpipe/core/packet_queue.hpp"
#include "robotpipe/ros/ros_adapters.hpp"
#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace robotpipe::ros {

using SourceAdapterFactory = std::function<std::unique_ptr<SourceAdapterInterface>(
    rclcpp_lifecycle::LifecycleNode* node,
    const std::string& topic,
    const std::string& stream_name,
    std::shared_ptr<core::PacketQueue> target_queue,
    const rclcpp::QoS& qos)>;

using SinkAdapterFactory = std::function<std::unique_ptr<SinkAdapterInterface>(
    rclcpp_lifecycle::LifecycleNode* node,
    const std::string& topic,
    const std::string& stream_name,
    std::shared_ptr<core::PacketQueue> source_queue,
    const rclcpp::QoS& qos)>;

/**
 * @brief Registry mapping canonical ROS 2 message type strings
 *        (e.g. "sensor_msgs/msg/Image") to typed Source/Sink adapter factories.
 */
class RosBridgeRegistry {
public:
    static RosBridgeRegistry& Instance();

    RosBridgeRegistry(const RosBridgeRegistry&) = delete;
    RosBridgeRegistry& operator=(const RosBridgeRegistry&) = delete;

    void RegisterSource(const std::string& msg_type, SourceAdapterFactory factory);
    void RegisterSink(const std::string& msg_type, SinkAdapterFactory factory);

    // safe_stop_message: what to publish to bring an actuator to rest. Leave it empty for
    // types without such a value (e.g. a zero PoseStamped means "go to the origin").
    template <typename MsgT>
    void RegisterStandardType(const std::string& msg_type,
                              std::optional<MsgT> safe_stop_message = std::nullopt) {
        RegisterSource(
            msg_type,
            [](rclcpp_lifecycle::LifecycleNode* node,
               const std::string& topic,
               const std::string& stream_name,
               std::shared_ptr<core::PacketQueue> target_queue,
               const rclcpp::QoS& qos) -> std::unique_ptr<SourceAdapterInterface> {
                return std::make_unique<RosSourceAdapter<MsgT>>(
                    node, topic, stream_name, std::move(target_queue), qos);
            });

        RegisterSink(
            msg_type,
            [safe_stop_message](rclcpp_lifecycle::LifecycleNode* node,
               const std::string& topic,
               const std::string& stream_name,
               std::shared_ptr<core::PacketQueue> source_queue,
               const rclcpp::QoS& qos) -> std::unique_ptr<SinkAdapterInterface> {
                return std::make_unique<RosSinkAdapter<MsgT>>(
                    node, topic, stream_name, std::move(source_queue), qos, safe_stop_message);
            });
    }

    [[nodiscard]] bool HasSource(const std::string& msg_type) const;
    [[nodiscard]] bool HasSink(const std::string& msg_type) const;

    [[nodiscard]] std::unique_ptr<SourceAdapterInterface> CreateSource(
        const std::string& msg_type,
        rclcpp_lifecycle::LifecycleNode* node,
        const std::string& topic,
        const std::string& stream_name,
        std::shared_ptr<core::PacketQueue> target_queue,
        const rclcpp::QoS& qos) const;

    [[nodiscard]] std::unique_ptr<SinkAdapterInterface> CreateSink(
        const std::string& msg_type,
        rclcpp_lifecycle::LifecycleNode* node,
        const std::string& topic,
        const std::string& stream_name,
        std::shared_ptr<core::PacketQueue> source_queue,
        const rclcpp::QoS& qos) const;

    void RegisterBuiltinTypes();

private:
    RosBridgeRegistry();
    ~RosBridgeRegistry() = default;

    mutable std::mutex mutex_;
    std::unordered_map<std::string, SourceAdapterFactory> source_factories_;
    std::unordered_map<std::string, SinkAdapterFactory> sink_factories_;
};

} // namespace robotpipe::ros
