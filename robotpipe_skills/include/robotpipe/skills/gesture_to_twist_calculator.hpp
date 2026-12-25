#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/hand_gesture.hpp"
#include <geometry_msgs/msg/twist.hpp>

namespace robotpipe::skills {

/**
 * @brief Maps a classified HandGesture into a safe robot velocity command (Twist).
 *
 * Gesture mapping:
 *   - OPEN_PALM   -> Move forward (+linear.x)
 *   - FIST        -> Full stop (0, 0)
 *   - POINT_LEFT  -> Turn left (+angular.z)
 *   - POINT_RIGHT -> Turn right (-angular.z)
 *   - VICTORY     -> Reverse slowly (-0.5 * linear.x)
 *   - NONE        -> Stop (0, 0)
 */
class GestureToTwistCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override {
        auto s1 = contract->AddInput<HandGesture>("GESTURE");
        if (!s1.ok()) return s1;

        auto s2 = contract->AddOutput<geometry_msgs::msg::Twist>("CMD_VEL");
        if (!s2.ok()) return s2;

        auto s3 = contract->AddSidePacket<double>("LINEAR_SPEED", true);
        if (!s3.ok()) return s3;
        auto s4 = contract->AddSidePacket<double>("ANGULAR_SPEED", true);
        if (!s4.ok()) return s4;
        auto s5 = contract->AddSidePacket<double>("MIN_CONFIDENCE", true);
        if (!s5.ok()) return s5;

        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        *this = GestureToTwistCalculator(); // Drop parameters of a previous run
        if (ctx->HasSidePacket("LINEAR_SPEED")) {
            linear_speed_ = ctx->SidePacket("LINEAR_SPEED").Get<double>();
        }
        if (ctx->HasSidePacket("ANGULAR_SPEED")) {
            angular_speed_ = ctx->SidePacket("ANGULAR_SPEED").Get<double>();
        }
        if (ctx->HasSidePacket("MIN_CONFIDENCE")) {
            min_confidence_ = ctx->SidePacket("MIN_CONFIDENCE").Get<double>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        const auto& gesture = ctx->Input("GESTURE").Get<HandGesture>();
        geometry_msgs::msg::Twist cmd;

        if (gesture.confidence >= min_confidence_) {
            switch (gesture.type) {
                case GestureType::kOpenPalm:
                    cmd.linear.x = linear_speed_;
                    break;
                case GestureType::kPointLeft:
                    cmd.angular.z = angular_speed_;
                    break;
                case GestureType::kPointRight:
                    cmd.angular.z = -angular_speed_;
                    break;
                case GestureType::kVictory:
                    cmd.linear.x = -0.5 * linear_speed_;
                    break;
                case GestureType::kFist:
                case GestureType::kNone:
                default:
                    break;
            }
        }

        return ctx->Output("CMD_VEL", core::Packet::MakeCopy(cmd, ctx->InputTimestamp()));
    }

private:
    double linear_speed_{0.3};
    double angular_speed_{0.8};
    double min_confidence_{0.5};
};

} // namespace robotpipe::skills
