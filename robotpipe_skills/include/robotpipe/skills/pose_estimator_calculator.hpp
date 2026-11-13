#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/bounding_box.hpp"
#include "robotpipe/ros/timestamp_bridge.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace robotpipe::skills {

class PoseEstimatorCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override {
        auto s1 = contract->AddInput<BoundingBox>("BOXES");
        if (!s1.ok()) return s1;

        auto s2 = contract->AddOutput<geometry_msgs::msg::PoseStamped>("TARGET_POSE");
        if (!s2.ok()) return s2;

        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        const auto& box = ctx->Input("BOXES").Get<BoundingBox>();

        // Pinhole camera intrinsic parameters (e.g. 640x480)
        constexpr double fx = 525.0;
        constexpr double fy = 525.0;
        constexpr double cx = 320.0;
        constexpr double cy = 240.0;
        constexpr double real_object_width = 0.15; // 15 cm

        // Depth Z estimation: Z = (fx * real_width) / box.width
        double z = (fx * real_object_width) / std::max(1.0, box.width);
        double x = ((box.x - cx) * z) / fx;
        double y = ((box.y - cy) * z) / fy;

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = ros::ToRosTimeMsg(ctx->InputTimestamp());
        pose.header.frame_id = "camera_optical_frame";
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.position.z = z;
        pose.pose.orientation.w = 1.0;

        return ctx->Output("TARGET_POSE", core::Packet::MakeCopy(pose, ctx->InputTimestamp()));
    }
};

} // namespace robotpipe::skills
