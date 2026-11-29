#include "robotpipe/skills/register_skills.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/skills/object_detector_calculator.hpp"
#include "robotpipe/skills/pose_estimator_calculator.hpp"
#include "robotpipe/skills/visual_servoing_calculator.hpp"
#include "robotpipe/skills/yolo_detector_calculator.hpp"
#include "robotpipe/skills/hand_gesture_detector_calculator.hpp"
#include "robotpipe/skills/gesture_to_twist_calculator.hpp"
#include "robotpipe/skills/visual_inertial_fusion_calculator.hpp"

namespace robotpipe::skills {

void RegisterBuiltinSkills() {
    static const bool registered = []() {
        graph::CalculatorRegistry::Instance().Register(
            "ObjectDetectorCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<ObjectDetectorCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "PoseEstimatorCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<PoseEstimatorCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "VisualServoingCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<VisualServoingCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "YoloDetectorCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<YoloDetectorCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "HandGestureDetectorCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<HandGestureDetectorCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "GestureToTwistCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<GestureToTwistCalculator>();
            });

        graph::CalculatorRegistry::Instance().Register(
            "VisualInertialFusionCalculator",
            []() -> std::unique_ptr<core::Calculator> {
                return std::make_unique<VisualInertialFusionCalculator>();
            });

        return true;
    }();
    (void)registered;
}

// Auto-register at static load time as well
namespace {
    const bool _auto_reg = []() {
        RegisterBuiltinSkills();
        return true;
    }();
}

} // namespace robotpipe::skills
