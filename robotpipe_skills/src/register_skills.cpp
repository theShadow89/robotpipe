#include "robotpipe/skills/register_skills.hpp"
#include "robotpipe/graph/calculator_registry.hpp"
#include "robotpipe/graph/packet_codec.hpp"
#include "robotpipe/skills/object_detector_calculator.hpp"
#include "robotpipe/skills/pose_estimator_calculator.hpp"
#include "robotpipe/skills/visual_servoing_calculator.hpp"
#include "robotpipe/skills/yolo_detector_calculator.hpp"
#include "robotpipe/skills/hand_gesture_detector_calculator.hpp"
#include "robotpipe/skills/gesture_to_twist_calculator.hpp"
#include "robotpipe/skills/visual_inertial_fusion_calculator.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cstring>

namespace robotpipe::skills {

namespace {

template <typename MsgT>
void RegisterRosMsgCodec(const std::string& tag) {
    graph::PacketCodec::Instance().Register<MsgT>(
        tag,
        [](const core::Packet& pkt, std::vector<uint8_t>& out_bytes) {
            rclcpp::Serialization<MsgT> serializer;
            rclcpp::SerializedMessage ser_msg;
            serializer.serialize_message(&pkt.Get<MsgT>(), &ser_msg);
            const auto& rcl_buf = ser_msg.get_rcl_serialized_message();
            out_bytes.assign(rcl_buf.buffer, rcl_buf.buffer + rcl_buf.buffer_length);
            return core::Status::Ok();
        },
        [](const std::vector<uint8_t>& bytes, core::Timestamp ts, core::Packet& out_pkt) {
            rclcpp::Serialization<MsgT> serializer;
            rclcpp::SerializedMessage ser_msg(bytes.size());
            auto& rcl_buf = ser_msg.get_rcl_serialized_message();
            std::memcpy(rcl_buf.buffer, bytes.data(), bytes.size());
            rcl_buf.buffer_length = bytes.size();
            MsgT msg;
            serializer.deserialize_message(&ser_msg, &msg);
            out_pkt = core::Packet::MakeCopy<MsgT>(std::move(msg), ts);
            return core::Status::Ok();
        });
}

void RegisterSkillCodecs() {
    graph::PacketCodec::Instance().Register<HandGesture>(
        "hand_gesture",
        [](const core::Packet& pkt, std::vector<uint8_t>& out_bytes) {
            const auto& g = pkt.Get<HandGesture>();
            int32_t type_i = static_cast<int32_t>(g.type);
            int32_t fingers = static_cast<int32_t>(g.finger_count);
            out_bytes.resize(sizeof(int32_t) * 2 + sizeof(double) * 3);
            size_t off = 0;
            std::memcpy(out_bytes.data() + off, &type_i, sizeof(type_i)); off += sizeof(type_i);
            std::memcpy(out_bytes.data() + off, &g.confidence, sizeof(g.confidence)); off += sizeof(g.confidence);
            std::memcpy(out_bytes.data() + off, &g.center_x, sizeof(g.center_x)); off += sizeof(g.center_x);
            std::memcpy(out_bytes.data() + off, &g.center_y, sizeof(g.center_y)); off += sizeof(g.center_y);
            std::memcpy(out_bytes.data() + off, &fingers, sizeof(fingers));
            return core::Status::Ok();
        },
        [](const std::vector<uint8_t>& bytes, core::Timestamp ts, core::Packet& out_pkt) {
            if (bytes.size() != sizeof(int32_t) * 2 + sizeof(double) * 3) {
                return core::Status::InvalidArgument("Invalid HandGesture payload size");
            }
            HandGesture g;
            int32_t type_i = 0;
            int32_t fingers = 0;
            size_t off = 0;
            std::memcpy(&type_i, bytes.data() + off, sizeof(type_i)); off += sizeof(type_i);
            std::memcpy(&g.confidence, bytes.data() + off, sizeof(g.confidence)); off += sizeof(g.confidence);
            std::memcpy(&g.center_x, bytes.data() + off, sizeof(g.center_x)); off += sizeof(g.center_x);
            std::memcpy(&g.center_y, bytes.data() + off, sizeof(g.center_y)); off += sizeof(g.center_y);
            std::memcpy(&fingers, bytes.data() + off, sizeof(fingers));
            g.type = static_cast<GestureType>(type_i);
            g.finger_count = fingers;
            out_pkt = core::Packet::MakeCopy<HandGesture>(g, ts);
            return core::Status::Ok();
        });

    RegisterRosMsgCodec<sensor_msgs::msg::Image>("ros_image");
    RegisterRosMsgCodec<geometry_msgs::msg::Twist>("ros_twist");
}

} // namespace

void RegisterBuiltinSkills() {
    static const bool registered = []() {
        RegisterSkillCodecs();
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
