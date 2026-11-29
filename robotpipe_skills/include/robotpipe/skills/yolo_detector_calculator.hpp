#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/bounding_box.hpp"
#include <opencv2/dnn.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>

namespace robotpipe::skills {

/**
 * @brief Real image-based object detector supporting OpenCV DNN (ONNX YOLO)
 *        and deterministic HSV color-blob segmentation for simulation.
 *
 * Inputs:
 *   - IMAGE (sensor_msgs::msg::Image)
 *
 * Outputs:
 *   - BOXES (BoundingBox)
 *
 * Optional SidePackets:
 *   - BACKEND (std::string): "auto" (default), "onnx", or "color_blob"
 *   - MODEL_PATH (std::string): Path to ONNX YOLO model (required for "onnx")
 *   - TARGET_LABEL (std::string): Output label (default: "target")
 *   - TARGET_COLOR (std::string): "red" (default), "green", "blue", "yellow"
 *   - CONFIDENCE_THRESHOLD (double): Minimum detection confidence (default: 0.45)
 *   - NMS_THRESHOLD (double): Non-maximum suppression IoU threshold (default: 0.45)
 *   - INPUT_WIDTH (int): YOLO network input width (default: 640)
 *   - INPUT_HEIGHT (int): YOLO network input height (default: 640)
 *   - TARGET_CLASS_ID (int): Specific YOLO class ID to filter, or -1 for any (default: -1)
 */
class YoloDetectorCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override;
    core::Status Open(core::CalculatorContext* ctx) override;
    core::Status Process(core::CalculatorContext* ctx) override;

private:
    bool DetectOnnx(const cv::Mat& bgr_frame, BoundingBox& out_box);
    bool DetectColorBlob(const cv::Mat& bgr_frame, BoundingBox& out_box) const;

    std::string backend_{"auto"};
    std::string model_path_;
    std::string target_label_{"target"};
    std::string target_color_{"red"};
    double conf_threshold_{0.45};
    double nms_threshold_{0.45};
    int input_width_{640};
    int input_height_{640};
    int target_class_id_{-1};

    bool use_onnx_{false};
    cv::dnn::Net net_;
};

} // namespace robotpipe::skills
