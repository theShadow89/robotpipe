#pragma once

#include "robotpipe/core/calculator.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <algorithm>
#include <cmath>

namespace robotpipe::skills {

class VisualServoingCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override {
        auto s1 = contract->AddInput<geometry_msgs::msg::PoseStamped>("TARGET_POSE");
        if (!s1.ok()) return s1;

        auto s2 = contract->AddOutput<geometry_msgs::msg::Twist>("CMD_VEL");
        if (!s2.ok()) return s2;

        auto s3 = contract->AddOutput<double>("ERROR_DIST");
        if (!s3.ok()) return s3;

        auto s4 = contract->AddSidePacket<double>("DESIRED_DISTANCE", true);
        if (!s4.ok()) return s4;
        auto s5 = contract->AddSidePacket<double>("KP_LINEAR", true);
        if (!s5.ok()) return s5;
        auto s6 = contract->AddSidePacket<double>("KP_ANGULAR", true);
        if (!s6.ok()) return s6;

        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        *this = VisualServoingCalculator(); // Drop parameters of a previous run
        if (ctx->HasSidePacket("DESIRED_DISTANCE")) {
            desired_distance_ = ctx->SidePacket("DESIRED_DISTANCE").Get<double>();
        }
        if (ctx->HasSidePacket("KP_LINEAR")) {
            kp_linear_ = ctx->SidePacket("KP_LINEAR").Get<double>();
        }
        if (ctx->HasSidePacket("KP_ANGULAR")) {
            kp_angular_ = ctx->SidePacket("KP_ANGULAR").Get<double>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        const auto& target_pose = ctx->Input("TARGET_POSE").Get<geometry_msgs::msg::PoseStamped>();

        double x = target_pose.pose.position.x;
        double z = target_pose.pose.position.z;

        // Distance error along the camera Z axis
        double dist_error = z - desired_distance_;

        // Lateral / bearing error along camera X axis
        double lateral_error = x;

        // Proportional Visual Servoing Control Law
        geometry_msgs::msg::Twist cmd_vel;
        double v_x = kp_linear_ * dist_error;
        double omega_z = -kp_angular_ * lateral_error;

        // Apply safety velocity limits
        cmd_vel.linear.x = std::clamp(v_x, -max_linear_speed_, max_linear_speed_);
        cmd_vel.angular.z = std::clamp(omega_z, -max_angular_speed_, max_angular_speed_);

        auto s1 = ctx->Output("CMD_VEL", core::Packet::MakeCopy(cmd_vel, ctx->InputTimestamp()));
        if (!s1.ok()) return s1;

        return ctx->Output("ERROR_DIST", core::Packet::MakeCopy(dist_error, ctx->InputTimestamp()));
    }

private:
    double desired_distance_{0.5}; // Desired stopping distance in meters
    double kp_linear_{1.0};
    double kp_angular_{1.5};
    double max_linear_speed_{0.3};  // m/s
    double max_angular_speed_{0.5}; // rad/s
};

} // namespace robotpipe::skills
