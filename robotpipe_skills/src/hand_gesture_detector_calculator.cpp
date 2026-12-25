#include "robotpipe/skills/hand_gesture_detector_calculator.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace robotpipe::skills {

namespace {

double PointDistance(const cv::Point& a, const cv::Point& b) {
    double dx = static_cast<double>(a.x - b.x);
    double dy = static_cast<double>(a.y - b.y);
    return std::hypot(dx, dy);
}

double AngleDegrees(const cv::Point& a, const cv::Point& vertex, const cv::Point& b) {
    double ux = static_cast<double>(a.x - vertex.x);
    double uy = static_cast<double>(a.y - vertex.y);
    double vx = static_cast<double>(b.x - vertex.x);
    double vy = static_cast<double>(b.y - vertex.y);
    double denom = std::hypot(ux, uy) * std::hypot(vx, vy);
    if (denom < 1e-6) return 180.0;
    double cos_a = std::clamp((ux * vx + uy * vy) / denom, -1.0, 1.0);
    return std::acos(cos_a) * 180.0 / M_PI;
}

} // namespace

core::Status HandGestureDetectorCalculator::InitContract(core::CalculatorContract* contract) {
    auto s1 = contract->AddInput<sensor_msgs::msg::Image>("IMAGE");
    if (!s1.ok()) return s1;

    auto s2 = contract->AddOutput<HandGesture>("GESTURE");
    if (!s2.ok()) return s2;

    auto s3 = contract->AddSidePacket<double>("MIN_AREA", true);
    if (!s3.ok()) return s3;

    auto s4 = contract->AddSidePacket<std::string>("SEGMENTATION_MODE", true);
    if (!s4.ok()) return s4;

    return core::Status::Ok();
}

core::Status HandGestureDetectorCalculator::Open(core::CalculatorContext* ctx) {
    *this = HandGestureDetectorCalculator(); // Drop parameters of a previous run
    if (ctx->HasSidePacket("MIN_AREA")) {
        min_area_ = ctx->SidePacket("MIN_AREA").Get<double>();
    }
    if (ctx->HasSidePacket("SEGMENTATION_MODE")) {
        segmentation_mode_ = ctx->SidePacket("SEGMENTATION_MODE").Get<std::string>();
    }
    return core::Status::Ok();
}

core::Status HandGestureDetectorCalculator::Process(core::CalculatorContext* ctx) {
    const auto& img_msg = ctx->Input("IMAGE").Get<sensor_msgs::msg::Image>();
    if (img_msg.data.empty() || img_msg.width == 0 || img_msg.height == 0) {
        return core::Status::InvalidArgument("Received empty image in HandGestureDetectorCalculator");
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
        return core::Status::Internal(std::string("cv_bridge failed: ") + e.what());
    }

    cv::Mat mask;
    if (segmentation_mode_ == "dark") {
        cv::Mat gray;
        cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);
        cv::threshold(gray, mask, 120, 255, cv::THRESH_BINARY_INV);
    } else {
        // YCrCb + HSV skin-tone segmentation
        cv::Mat ycrcb;
        cv::cvtColor(cv_ptr->image, ycrcb, cv::COLOR_BGR2YCrCb);
        cv::inRange(ycrcb, cv::Scalar(0, 133, 77), cv::Scalar(255, 173, 127), mask);
    }

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    int best_idx = -1;
    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area >= min_area_ && area > best_area) {
            best_area = area;
            best_idx = static_cast<int>(i);
        }
    }

    HandGesture gesture;
    if (best_idx < 0) {
        gesture.type = GestureType::kNone;
        gesture.confidence = 0.0;
        return ctx->Output("GESTURE", core::Packet::MakeCopy(gesture, ctx->InputTimestamp()));
    }

    const auto& hand_contour = contours[static_cast<size_t>(best_idx)];
    cv::Moments m = cv::moments(hand_contour);
    double cx = (m.m00 > 1e-6) ? (m.m10 / m.m00) : 0.0;
    double cy = (m.m00 > 1e-6) ? (m.m01 / m.m00) : 0.0;
    cv::Rect bbox = cv::boundingRect(hand_contour);

    gesture.center_x = cx;
    gesture.center_y = cy;

    // Analyze convex hull & convexity defects to count inter-finger valleys
    std::vector<int> hull_indices;
    cv::convexHull(hand_contour, hull_indices, /*clockwise=*/false, /*returnPoints=*/false);

    int valley_count = 0;
    if (hull_indices.size() >= 3 && hand_contour.size() >= 5) {
        std::vector<cv::Vec4i> defects;
        cv::convexityDefects(hand_contour, hull_indices, defects);

        const double min_depth = std::max(12.0, static_cast<double>(bbox.height) * 0.15);
        for (const auto& d : defects) {
            const cv::Point& start = hand_contour[static_cast<size_t>(d[0])];
            const cv::Point& end = hand_contour[static_cast<size_t>(d[1])];
            const cv::Point& far = hand_contour[static_cast<size_t>(d[2])];
            double depth = static_cast<double>(d[3]) / 256.0;

            double angle = AngleDegrees(start, far, end);
            if (depth > min_depth && angle < 95.0 &&
                PointDistance(start, far) > min_depth &&
                PointDistance(end, far) > min_depth) {
                valley_count++;
            }
        }
    }

    // Check farthest contour point from centroid for single-finger pointing
    cv::Point farthest_pt(static_cast<int>(cx), static_cast<int>(cy));
    double max_dist = 0.0;
    for (const auto& pt : hand_contour) {
        double dist = std::hypot(static_cast<double>(pt.x) - cx, static_cast<double>(pt.y) - cy);
        if (dist > max_dist) {
            max_dist = dist;
            farthest_pt = pt;
        }
    }

    double aspect = static_cast<double>(bbox.width) / std::max(1.0, static_cast<double>(bbox.height));
    double solidity = best_area / std::max(1.0, static_cast<double>(bbox.width * bbox.height));

    if (valley_count >= 3) {
        gesture.type = GestureType::kOpenPalm;
        gesture.finger_count = valley_count + 1;
        gesture.confidence = 0.92;
    } else if (valley_count == 1) {
        gesture.type = GestureType::kVictory;
        gesture.finger_count = 2;
        gesture.confidence = 0.88;
    } else if (aspect > 1.25 && solidity < 0.72) {
        // Horizontally elongated silhouette with single extended finger
        gesture.finger_count = 1;
        gesture.confidence = 0.90;
        if (static_cast<double>(farthest_pt.x) < cx) {
            gesture.type = GestureType::kPointLeft;
        } else {
            gesture.type = GestureType::kPointRight;
        }
    } else {
        gesture.type = GestureType::kFist;
        gesture.finger_count = 0;
        gesture.confidence = 0.90;
    }

    return ctx->Output("GESTURE", core::Packet::MakeCopy(gesture, ctx->InputTimestamp()));
}

} // namespace robotpipe::skills
