#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/hand_gesture.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <string>

namespace robotpipe::skills {

/**
 * @brief Detects and classifies hand gestures from RGB/BGR camera images
 *        using OpenCV contour analysis, convex hull, and convexity defects.
 *
 * Inputs:
 *   - IMAGE (sensor_msgs::msg::Image)
 *
 * Outputs:
 *   - GESTURE (HandGesture)
 *
 * Optional SidePackets:
 *   - MIN_AREA (double): Minimum contour area in pixels (default: 1500.0)
 *   - SEGMENTATION_MODE (std::string): "skin" (default) or "dark" (for silhouettes on bright bg)
 */
class HandGestureDetectorCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override;
    core::Status Open(core::CalculatorContext* ctx) override;
    core::Status Process(core::CalculatorContext* ctx) override;

private:
    double min_area_{1500.0};
    std::string segmentation_mode_{"skin"};
};

} // namespace robotpipe::skills
