#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/bounding_box.hpp"
#include <opencv2/dnn.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <vector>

namespace robotpipe::skills {

enum class YoloFormat {
    kAuto,   // From the shape of the output: YOLOv8 has more columns than rows
    kYoloV5, // [1, N, 5 + classes]: cx, cy, w, h, objectness, class scores
    kYoloV8, // [1, 4 + classes, N]: cx, cy, w, h, class scores (also YOLOv9 and YOLO11)
};

struct YoloCandidate {
    float cx{0.0f}, cy{0.0f}, w{0.0f}, h{0.0f}; // In network input pixels
    float confidence{0.0f};
    int class_id{0};
};

// Candidates of a YOLO output tensor with at least min_confidence, before non-maximum
// suppression. class_id -1 accepts every class.
std::vector<YoloCandidate> DecodeYoloOutput(const cv::Mat& output, YoloFormat format,
                                            float min_confidence, int class_id = -1);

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
 *   - MODEL_FORMAT (std::string): "auto" (default), "yolov5", or "yolov8" (also v9 and 11)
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
    YoloFormat model_format_{YoloFormat::kAuto};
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
