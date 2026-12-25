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

        auto s3 = contract->AddSidePacket<double>("FX", true);
        if (!s3.ok()) return s3;
        auto s4 = contract->AddSidePacket<double>("FY", true);
        if (!s4.ok()) return s4;
        auto s5 = contract->AddSidePacket<double>("CX", true);
        if (!s5.ok()) return s5;
        auto s6 = contract->AddSidePacket<double>("CY", true);
        if (!s6.ok()) return s6;
        auto s7 = contract->AddSidePacket<double>("REAL_OBJECT_WIDTH", true);
        if (!s7.ok()) return s7;
        auto s8 = contract->AddSidePacket<std::string>("FRAME_ID", true);
        if (!s8.ok()) return s8;

        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        *this = PoseEstimatorCalculator(); // Drop parameters of a previous run
        if (ctx->HasSidePacket("FX")) fx_ = ctx->SidePacket("FX").Get<double>();
        if (ctx->HasSidePacket("FY")) fy_ = ctx->SidePacket("FY").Get<double>();
        if (ctx->HasSidePacket("CX")) cx_ = ctx->SidePacket("CX").Get<double>();
        if (ctx->HasSidePacket("CY")) cy_ = ctx->SidePacket("CY").Get<double>();
        if (ctx->HasSidePacket("REAL_OBJECT_WIDTH")) {
            real_object_width_ = ctx->SidePacket("REAL_OBJECT_WIDTH").Get<double>();
        }
        if (ctx->HasSidePacket("FRAME_ID")) {
            frame_id_ = ctx->SidePacket("FRAME_ID").Get<std::string>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        const auto& box = ctx->Input("BOXES").Get<BoundingBox>();

        // Depth Z estimation: Z = (fx * real_width) / box.width
        double z = (fx_ * real_object_width_) / std::max(1.0, box.width);
        double x = ((box.x - cx_) * z) / fx_;
        double y = ((box.y - cy_) * z) / fy_;

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = ros::ToRosTimeMsg(ctx->InputTimestamp());
        pose.header.frame_id = frame_id_;
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.position.z = z;
        pose.pose.orientation.w = 1.0;

        return ctx->Output("TARGET_POSE", core::Packet::MakeCopy(pose, ctx->InputTimestamp()));
    }

private:
    double fx_{525.0};
    double fy_{525.0};
    double cx_{320.0};
    double cy_{240.0};
    double real_object_width_{0.15}; // 15 cm
    std::string frame_id_{"camera_optical_frame"};
};

} // namespace robotpipe::skills
