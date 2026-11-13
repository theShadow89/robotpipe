#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/status.hpp"
#include <string>
#include <unordered_map>
#include <vector>

namespace robotpipe::core {

class CalculatorContext {
public:
    virtual ~CalculatorContext() = default;

    // --- Current Step Inputs ---
    [[nodiscard]] virtual bool HasInput(const std::string& tag) const = 0;
    [[nodiscard]] virtual const Packet& Input(const std::string& tag) const = 0;

    // --- Side Packets (Static configurations / Task Goals) ---
    [[nodiscard]] virtual bool HasSidePacket(const std::string& tag) const = 0;
    [[nodiscard]] virtual const Packet& SidePacket(const std::string& tag) const = 0;

    // --- Current Step Outputs ---
    virtual Status Output(const std::string& tag, Packet packet) = 0;

    // --- Temporal Coordinates ---
    [[nodiscard]] virtual Timestamp InputTimestamp() const = 0;
};

// Standard in-memory context implementation for scheduling
class SimpleCalculatorContext : public CalculatorContext {
public:
    explicit SimpleCalculatorContext(Timestamp ts = Timestamp::Unset())
        : timestamp_(ts) {}

    void SetInputTimestamp(Timestamp ts) noexcept { timestamp_ = ts; }

    void SetInput(const std::string& tag, Packet packet) {
        inputs_[tag] = std::move(packet);
    }

    void SetSidePacket(const std::string& tag, Packet packet) {
        side_packets_[tag] = std::move(packet);
    }

    [[nodiscard]] bool HasInput(const std::string& tag) const override {
        auto it = inputs_.find(tag);
        return it != inputs_.end() && !it->second.IsEmpty();
    }

    [[nodiscard]] const Packet& Input(const std::string& tag) const override {
        auto it = inputs_.find(tag);
        if (it == inputs_.end()) {
            static const Packet empty_packet;
            return empty_packet;
        }
        return it->second;
    }

    [[nodiscard]] bool HasSidePacket(const std::string& tag) const override {
        return side_packets_.contains(tag);
    }

    [[nodiscard]] const Packet& SidePacket(const std::string& tag) const override {
        auto it = side_packets_.find(tag);
        if (it == side_packets_.end()) {
            static const Packet empty_packet;
            return empty_packet;
        }
        return it->second;
    }

    Status Output(const std::string& tag, Packet packet) override {
        outputs_[tag].push_back(std::move(packet));
        return Status::Ok();
    }

    [[nodiscard]] Timestamp InputTimestamp() const override {
        return timestamp_;
    }

    [[nodiscard]] const std::unordered_map<std::string, std::vector<Packet>>& GetEmittedOutputs() const {
        return outputs_;
    }

    void ClearCycle() {
        inputs_.clear();
        outputs_.clear();
    }

private:
    Timestamp timestamp_;
    std::unordered_map<std::string, Packet> inputs_;
    std::unordered_map<std::string, Packet> side_packets_;
    std::unordered_map<std::string, std::vector<Packet>> outputs_;
};

} // namespace robotpipe::core
