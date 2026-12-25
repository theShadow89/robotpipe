#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/skills/bounding_box.hpp"
#include <string>

namespace robotpipe::skills {

class ObjectDetectorCalculator : public core::Calculator {
public:
    core::Status InitContract(core::CalculatorContract* contract) override {
        // Accepts either a dummy ping (int) or an Image message
        auto s1 = contract->AddInput<int>("IMAGE");
        if (!s1.ok()) return s1;

        auto s2 = contract->AddOutput<BoundingBox>("BOXES");
        if (!s2.ok()) return s2;

        auto s3 = contract->AddSidePacket<std::string>("TARGET_LABEL", true);
        if (!s3.ok()) return s3;

        return core::Status::Ok();
    }

    core::Status Open(core::CalculatorContext* ctx) override {
        *this = ObjectDetectorCalculator(); // Drop parameters of a previous run
        if (ctx->HasSidePacket("TARGET_LABEL")) {
            target_label_ = ctx->SidePacket("TARGET_LABEL").Get<std::string>();
        }
        return core::Status::Ok();
    }

    core::Status Process(core::CalculatorContext* ctx) override {
        // Read input frame trigger
        int frame_seq = ctx->Input("IMAGE").Get<int>();

        // Mock perception: synthesize target object moving smoothly in field of view
        BoundingBox box;
        box.label = target_label_;
        box.confidence = 0.95;
        // Target starts slightly off-center: x = 340 (center is 320), y = 250 (center is 240)
        box.x = 340.0 - std::min(20.0, static_cast<double>(frame_seq) * 0.5);
        box.y = 250.0 - std::min(10.0, static_cast<double>(frame_seq) * 0.25);
        box.width = 60.0;
        box.height = 60.0;

        return ctx->Output("BOXES", core::Packet::MakeCopy(box, ctx->InputTimestamp()));
    }

private:
    std::string target_label_{"target"};
};

} // namespace robotpipe::skills
