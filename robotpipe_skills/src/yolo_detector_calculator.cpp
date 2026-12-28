#include "robotpipe/skills/yolo_detector_calculator.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <vector>

namespace robotpipe::skills {

std::vector<YoloCandidate> DecodeYoloOutput(const cv::Mat& output, YoloFormat format,
                                            float min_confidence, int class_id) {
    // Drop the batch dimension
    cv::Mat det = output.dims == 3 ? output.reshape(1, output.size[1]) : output;
    if (format == YoloFormat::kAuto) {
        // There are far more candidates than attributes. A 5-column [N, 5] output has no room
        // for both objectness and a class score.
        format = det.rows < det.cols || det.cols == 5 ? YoloFormat::kYoloV8 : YoloFormat::kYoloV5;
        if (det.rows < det.cols) det = det.t();
    } else if (format == YoloFormat::kYoloV8) {
        det = det.t();
    }

    const int first_class = format == YoloFormat::kYoloV5 ? 5 : 4;
    std::vector<YoloCandidate> candidates;
    if (det.cols <= first_class) return candidates;

    for (int i = 0; i < det.rows; ++i) {
        const float* data = det.ptr<float>(i);
        const float* best = std::max_element(data + first_class, data + det.cols);
        YoloCandidate c{data[0], data[1], data[2], data[3], *best,
                        static_cast<int>(best - data) - first_class};
        if (format == YoloFormat::kYoloV5) c.confidence *= data[4];
        if (c.confidence >= min_confidence && (class_id < 0 || c.class_id == class_id)) {
            candidates.push_back(c);
        }
    }
    return candidates;
}

core::Status YoloDetectorCalculator::InitContract(core::CalculatorContract* contract) {
    auto s1 = contract->AddInput<sensor_msgs::msg::Image>("IMAGE");
    if (!s1.ok()) return s1;

    auto s2 = contract->AddOutput<BoundingBox>("BOXES");
    if (!s2.ok()) return s2;

    auto s3 = contract->AddSidePacket<std::string>("BACKEND", true);
    if (!s3.ok()) return s3;
    auto s4 = contract->AddSidePacket<std::string>("MODEL_PATH", true);
    if (!s4.ok()) return s4;
    auto s5 = contract->AddSidePacket<std::string>("TARGET_LABEL", true);
    if (!s5.ok()) return s5;
    auto s6 = contract->AddSidePacket<std::string>("TARGET_COLOR", true);
    if (!s6.ok()) return s6;
    auto s7 = contract->AddSidePacket<double>("CONFIDENCE_THRESHOLD", true);
    if (!s7.ok()) return s7;
    auto s8 = contract->AddSidePacket<double>("NMS_THRESHOLD", true);
    if (!s8.ok()) return s8;
    auto s9 = contract->AddSidePacket<int>("INPUT_WIDTH", true);
    if (!s9.ok()) return s9;
    auto s10 = contract->AddSidePacket<int>("INPUT_HEIGHT", true);
    if (!s10.ok()) return s10;
    auto s11 = contract->AddSidePacket<int>("TARGET_CLASS_ID", true);
    if (!s11.ok()) return s11;
    auto s12 = contract->AddSidePacket<std::string>("MODEL_FORMAT", true);
    if (!s12.ok()) return s12;

    return core::Status::Ok();
}

core::Status YoloDetectorCalculator::Open(core::CalculatorContext* ctx) {
    *this = YoloDetectorCalculator(); // Drop parameters of a previous run
    if (ctx->HasSidePacket("BACKEND")) {
        backend_ = ctx->SidePacket("BACKEND").Get<std::string>();
    }
    if (ctx->HasSidePacket("MODEL_PATH")) {
        model_path_ = ctx->SidePacket("MODEL_PATH").Get<std::string>();
    }
    if (ctx->HasSidePacket("MODEL_FORMAT")) {
        const auto& format = ctx->SidePacket("MODEL_FORMAT").Get<std::string>();
        if (format == "yolov5") {
            model_format_ = YoloFormat::kYoloV5;
        } else if (format == "yolov8") {
            model_format_ = YoloFormat::kYoloV8;
        } else if (format != "auto") {
            return core::Status::InvalidArgument("Unknown YoloDetectorCalculator MODEL_FORMAT: " + format +
                                                 " (expected auto, yolov5 or yolov8)");
        }
    }
    if (ctx->HasSidePacket("TARGET_LABEL")) {
        target_label_ = ctx->SidePacket("TARGET_LABEL").Get<std::string>();
    }
    if (ctx->HasSidePacket("TARGET_COLOR")) {
        target_color_ = ctx->SidePacket("TARGET_COLOR").Get<std::string>();
    }
    if (ctx->HasSidePacket("CONFIDENCE_THRESHOLD")) {
        conf_threshold_ = ctx->SidePacket("CONFIDENCE_THRESHOLD").Get<double>();
    }
    if (ctx->HasSidePacket("NMS_THRESHOLD")) {
        nms_threshold_ = ctx->SidePacket("NMS_THRESHOLD").Get<double>();
    }
    if (ctx->HasSidePacket("INPUT_WIDTH")) {
        input_width_ = ctx->SidePacket("INPUT_WIDTH").Get<int>();
    }
    if (ctx->HasSidePacket("INPUT_HEIGHT")) {
        input_height_ = ctx->SidePacket("INPUT_HEIGHT").Get<int>();
    }
    if (ctx->HasSidePacket("TARGET_CLASS_ID")) {
        target_class_id_ = ctx->SidePacket("TARGET_CLASS_ID").Get<int>();
    }

    if (backend_ == "onnx") {
        use_onnx_ = true;
    } else if (backend_ == "color_blob") {
        use_onnx_ = false;
    } else if (backend_ == "auto") {
        use_onnx_ = !model_path_.empty();
    } else {
        return core::Status::InvalidArgument("Unknown YoloDetectorCalculator BACKEND: " + backend_);
    }

    if (use_onnx_) {
        if (model_path_.empty()) {
            return core::Status::InvalidArgument("MODEL_PATH must be provided when BACKEND is 'onnx'");
        }
        if (!std::filesystem::exists(model_path_)) {
            return core::Status::NotFound("ONNX model file not found: " + model_path_);
        }
        try {
            net_ = cv::dnn::readNetFromONNX(model_path_);
            net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
            net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        } catch (const cv::Exception& e) {
            return core::Status::Internal(std::string("Failed to load ONNX model: ") + e.what());
        }
    }

    return core::Status::Ok();
}

core::Status YoloDetectorCalculator::Process(core::CalculatorContext* ctx) {
    const auto& img_msg = ctx->Input("IMAGE").Get<sensor_msgs::msg::Image>();
    if (img_msg.data.empty() || img_msg.width == 0 || img_msg.height == 0) {
        return core::Status::InvalidArgument("Received empty sensor_msgs::msg::Image");
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
        return core::Status::Internal(std::string("cv_bridge conversion failed: ") + e.what());
    }

    BoundingBox best_box;
    bool found = use_onnx_
        ? DetectOnnx(cv_ptr->image, best_box)
        : DetectColorBlob(cv_ptr->image, best_box);

    if (!found) {
        return core::Status::Ok();
    }

    return ctx->Output("BOXES", core::Packet::MakeCopy(best_box, ctx->InputTimestamp()));
}

bool YoloDetectorCalculator::DetectOnnx(const cv::Mat& bgr_frame, BoundingBox& out_box) {
    cv::Mat blob = cv::dnn::blobFromImage(
        bgr_frame, 1.0 / 255.0, cv::Size(input_width_, input_height_),
        cv::Scalar(), /*swapRB=*/true, /*crop=*/false);

    net_.setInput(blob);
    std::vector<cv::Mat> outputs;
    net_.forward(outputs, net_.getUnconnectedOutLayersNames());
    if (outputs.empty()) {
        return false;
    }

    const float x_factor = static_cast<float>(bgr_frame.cols) / static_cast<float>(input_width_);
    const float y_factor = static_cast<float>(bgr_frame.rows) / static_cast<float>(input_height_);

    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    for (const auto& c : DecodeYoloOutput(outputs[0], model_format_, static_cast<float>(conf_threshold_),
                                          target_class_id_)) {
        const float w = c.w * x_factor;
        const float h = c.h * y_factor;
        boxes.emplace_back(static_cast<int>(std::round(c.cx * x_factor - 0.5f * w)),
                           static_cast<int>(std::round(c.cy * y_factor - 0.5f * h)),
                           static_cast<int>(std::round(w)), static_cast<int>(std::round(h)));
        confidences.push_back(c.confidence);
    }

    if (boxes.empty()) {
        return false;
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences,
                      static_cast<float>(conf_threshold_),
                      static_cast<float>(nms_threshold_),
                      indices);
    if (indices.empty()) {
        return false;
    }

    size_t best_idx = static_cast<size_t>(indices[0]);
    for (int idx : indices) {
        size_t s_idx = static_cast<size_t>(idx);
        if (confidences[s_idx] > confidences[best_idx]) {
            best_idx = s_idx;
        }
    }

    const cv::Rect& r = boxes[best_idx];
    out_box.x = static_cast<double>(r.x) + static_cast<double>(r.width) * 0.5;
    out_box.y = static_cast<double>(r.y) + static_cast<double>(r.height) * 0.5;
    out_box.width = static_cast<double>(r.width);
    out_box.height = static_cast<double>(r.height);
    out_box.confidence = static_cast<double>(confidences[best_idx]);
    out_box.label = target_label_;
    return true;
}

bool YoloDetectorCalculator::DetectColorBlob(const cv::Mat& bgr_frame, BoundingBox& out_box) const {
    cv::Mat hsv;
    cv::cvtColor(bgr_frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask;
    if (target_color_ == "red") {
        cv::Mat mask1, mask2;
        cv::inRange(hsv, cv::Scalar(0, 100, 80), cv::Scalar(10, 255, 255), mask1);
        cv::inRange(hsv, cv::Scalar(170, 100, 80), cv::Scalar(180, 255, 255), mask2);
        cv::bitwise_or(mask1, mask2, mask);
    } else if (target_color_ == "green") {
        cv::inRange(hsv, cv::Scalar(35, 80, 60), cv::Scalar(85, 255, 255), mask);
    } else if (target_color_ == "blue") {
        cv::inRange(hsv, cv::Scalar(100, 100, 60), cv::Scalar(130, 255, 255), mask);
    } else if (target_color_ == "yellow") {
        cv::inRange(hsv, cv::Scalar(20, 100, 80), cv::Scalar(34, 255, 255), mask);
    } else {
        // Default fallback: red
        cv::Mat mask1, mask2;
        cv::inRange(hsv, cv::Scalar(0, 100, 80), cv::Scalar(10, 255, 255), mask1);
        cv::inRange(hsv, cv::Scalar(170, 100, 80), cv::Scalar(180, 255, 255), mask2);
        cv::bitwise_or(mask1, mask2, mask);
    }

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double max_area = 0.0;
    cv::Rect best_rect;
    for (const auto& contour : contours) {
        double area = cv::contourArea(contour);
        if (area >= 100.0 && area > max_area) {
            max_area = area;
            best_rect = cv::boundingRect(contour);
        }
    }

    if (max_area <= 0.0) {
        return false;
    }

    out_box.x = static_cast<double>(best_rect.x) + static_cast<double>(best_rect.width) * 0.5;
    out_box.y = static_cast<double>(best_rect.y) + static_cast<double>(best_rect.height) * 0.5;
    out_box.width = static_cast<double>(best_rect.width);
    out_box.height = static_cast<double>(best_rect.height);
    out_box.confidence = std::min(0.99, 0.70 + max_area / (bgr_frame.rows * bgr_frame.cols));
    out_box.label = target_label_;
    return true;
}

} // namespace robotpipe::skills
