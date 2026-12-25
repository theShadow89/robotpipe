#pragma once

#include "robotpipe/core/calculator.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <array>
#include <cmath>

namespace robotpipe::skills {

/**
 * @brief Fuses camera-frame 3D target poses with IMU orientation using
 *        ApproximateTimeSync to produce gravity/horizon-stabilized poses.
 *
 * Inputs:
 *   - TARGET_POSE (geometry_msgs::msg::PoseStamped): Target pose in camera optical frame
 *   - IMU (sensor_msgs::msg::Imu): Inertial orientation quaternion
 *
 * Outputs:
 *   - STABILIZED_POSE (geometry_msgs::msg::PoseStamped): Orientation-compensated pose
 *   - TILT_ANGLE_RAD (double): Total IMU tilt angle from identity (radians)
 */
class VisualInertialFusionCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override {
        auto s1 = contract->AddInput<geometry_msgs::msg::PoseStamped>("TARGET_POSE");
        if (!s1.ok()) return s1;
        auto s2 = contract->AddInput<sensor_msgs::msg::Imu>("IMU");
        if (!s2.ok()) return s2;

        auto s3 = contract->AddOutput<geometry_msgs::msg::PoseStamped>("STABILIZED_POSE");
        if (!s3.ok()) return s3;
        auto s4 = contract->AddOutput<double>("TILT_ANGLE_RAD");
        if (!s4.ok()) return s4;

        auto s5 = contract->AddSidePacket<std::string>("WORLD_FRAME_ID", true);
        if (!s5.ok()) return s5;

        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        *this = VisualInertialFusionCalculator(); // Drop parameters of a previous run
        if (ctx->HasSidePacket("WORLD_FRAME_ID")) {
            world_frame_id_ = ctx->SidePacket("WORLD_FRAME_ID").Get<std::string>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        const auto& cam_pose = ctx->Input("TARGET_POSE").Get<geometry_msgs::msg::PoseStamped>();
        const auto& imu = ctx->Input("IMU").Get<sensor_msgs::msg::Imu>();

        double qx = imu.orientation.x;
        double qy = imu.orientation.y;
        double qz = imu.orientation.z;
        double qw = imu.orientation.w;
        double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (norm < 1e-6) {
            qx = 0.0; qy = 0.0; qz = 0.0; qw = 1.0;
        } else {
            qx /= norm; qy /= norm; qz /= norm; qw /= norm;
        }

        // Rotate vector p = (px, py, pz) by unit quaternion q = (qw, qx, qy, qz)
        const double px = cam_pose.pose.position.x;
        const double py = cam_pose.pose.position.y;
        const double pz = cam_pose.pose.position.z;

        const double tx = 2.0 * (qy * pz - qz * py);
        const double ty = 2.0 * (qz * px - qx * pz);
        const double tz = 2.0 * (qx * py - qy * px);

        geometry_msgs::msg::PoseStamped stabilized = cam_pose;
        stabilized.header.frame_id = world_frame_id_;
        stabilized.pose.position.x = px + qw * tx + (qy * tz - qz * ty);
        stabilized.pose.position.y = py + qw * ty + (qz * tx - qx * tz);
        stabilized.pose.position.z = pz + qw * tz + (qx * ty - qy * tx);
        stabilized.pose.orientation = imu.orientation;

        // Total rotation angle: 2 * acos(|qw|)
        double tilt_rad = 2.0 * std::acos(std::min(1.0, std::abs(qw)));

        auto s1 = ctx->Output("STABILIZED_POSE", core::Packet::MakeCopy(stabilized, ctx->InputTimestamp()));
        if (!s1.ok()) return s1;

        return ctx->Output("TILT_ANGLE_RAD", core::Packet::MakeCopy(tilt_rad, ctx->InputTimestamp()));
    }

private:
    std::string world_frame_id_{"world_stabilized"};
};

} // namespace robotpipe::skills
