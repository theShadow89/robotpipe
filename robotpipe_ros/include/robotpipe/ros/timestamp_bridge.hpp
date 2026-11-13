#pragma once

#include "robotpipe/core/timestamp.hpp"
#include <rclcpp/time.hpp>
#include <builtin_interfaces/msg/time.hpp>

namespace robotpipe::ros {

inline core::Timestamp FromRosTime(const rclcpp::Time& ros_time) noexcept {
    return core::Timestamp::FromNanoseconds(ros_time.nanoseconds());
}

inline core::Timestamp FromRosTimeMsg(const builtin_interfaces::msg::Time& msg) noexcept {
    return core::Timestamp::FromSecAndNsec(msg.sec, msg.nanosec);
}

inline builtin_interfaces::msg::Time ToRosTimeMsg(const core::Timestamp& ts) noexcept {
    builtin_interfaces::msg::Time msg;
    if (ts.IsSpecial()) {
        msg.sec = 0;
        msg.nanosec = 0;
    } else {
        int64_t ns = ts.nanoseconds();
        msg.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
        msg.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
    }
    return msg;
}

inline rclcpp::Time ToRosTime(const core::Timestamp& ts) noexcept {
    if (ts.IsSpecial()) {
        return rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
    return rclcpp::Time(ts.nanoseconds(), RCL_ROS_TIME);
}

} // namespace robotpipe::ros
