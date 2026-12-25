#include "robotpipe/ros/ros_bridge_registry.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

namespace robotpipe::ros {

RosBridgeRegistry& RosBridgeRegistry::Instance() {
    static RosBridgeRegistry instance;
    return instance;
}

RosBridgeRegistry::RosBridgeRegistry() {
    RegisterBuiltinTypes();
}

void RosBridgeRegistry::RegisterBuiltinTypes() {
    RegisterStandardType<sensor_msgs::msg::Image>("sensor_msgs/msg/Image");
    RegisterStandardType<sensor_msgs::msg::Imu>("sensor_msgs/msg/Imu");
    RegisterStandardType<geometry_msgs::msg::PoseStamped>("geometry_msgs/msg/PoseStamped");
    RegisterStandardType<geometry_msgs::msg::Twist>("geometry_msgs/msg/Twist", geometry_msgs::msg::Twist{});
    RegisterStandardType<std_msgs::msg::Float64>("std_msgs/msg/Float64", std_msgs::msg::Float64{});
    RegisterStandardType<std_msgs::msg::String>("std_msgs/msg/String");
}

void RosBridgeRegistry::RegisterSource(const std::string& msg_type, SourceAdapterFactory factory) {
    std::lock_guard<std::mutex> lock(mutex_);
    source_factories_[msg_type] = std::move(factory);
}

void RosBridgeRegistry::RegisterSink(const std::string& msg_type, SinkAdapterFactory factory) {
    std::lock_guard<std::mutex> lock(mutex_);
    sink_factories_[msg_type] = std::move(factory);
}

bool RosBridgeRegistry::HasSource(const std::string& msg_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_factories_.contains(msg_type);
}

bool RosBridgeRegistry::HasSink(const std::string& msg_type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sink_factories_.contains(msg_type);
}

std::unique_ptr<SourceAdapterInterface> RosBridgeRegistry::CreateSource(
    const std::string& msg_type,
    rclcpp_lifecycle::LifecycleNode* node,
    const std::string& topic,
    const std::string& stream_name,
    std::shared_ptr<core::PacketQueue> target_queue,
    const rclcpp::QoS& qos) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = source_factories_.find(msg_type);
    if (it == source_factories_.end()) {
        return nullptr;
    }
    return it->second(node, topic, stream_name, std::move(target_queue), qos);
}

std::unique_ptr<SinkAdapterInterface> RosBridgeRegistry::CreateSink(
    const std::string& msg_type,
    rclcpp_lifecycle::LifecycleNode* node,
    const std::string& topic,
    const std::string& stream_name,
    std::shared_ptr<core::PacketQueue> source_queue,
    const rclcpp::QoS& qos) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = sink_factories_.find(msg_type);
    if (it == sink_factories_.end()) {
        return nullptr;
    }
    return it->second(node, topic, stream_name, std::move(source_queue), qos);
}

} // namespace robotpipe::ros
