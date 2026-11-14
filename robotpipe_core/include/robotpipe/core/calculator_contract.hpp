#pragma once

#include "robotpipe/core/status.hpp"
#include <string>
#include <unordered_map>
#include <typeinfo>
#include <typeindex>

namespace robotpipe::core {

struct StreamSpec {
    std::string tag;
    const std::type_info* type_info{nullptr};
    bool is_optional{false};
};

class CalculatorContract {
public:
    CalculatorContract() = default;

    template <typename T>
    Status AddInput(const std::string& tag, bool optional = false) {
        if (inputs_.contains(tag)) {
            return Status::AlreadyExists("Input stream tag already declared: " + tag);
        }
        inputs_[tag] = StreamSpec{
            .tag = tag,
            .type_info = &typeid(T),
            .is_optional = optional
        };
        return Status::Ok();
    }

    Status AddAnyInput(const std::string& tag, bool optional = false) {
        if (inputs_.contains(tag)) {
            return Status::AlreadyExists("Input stream tag already declared: " + tag);
        }
        inputs_[tag] = StreamSpec{
            .tag = tag,
            .type_info = nullptr,
            .is_optional = optional
        };
        return Status::Ok();
    }

    template <typename T>
    Status AddOutput(const std::string& tag) {
        if (outputs_.contains(tag)) {
            return Status::AlreadyExists("Output stream tag already declared: " + tag);
        }
        outputs_[tag] = StreamSpec{
            .tag = tag,
            .type_info = &typeid(T),
            .is_optional = false
        };
        return Status::Ok();
    }

    Status AddAnyOutput(const std::string& tag) {
        if (outputs_.contains(tag)) {
            return Status::AlreadyExists("Output stream tag already declared: " + tag);
        }
        outputs_[tag] = StreamSpec{
            .tag = tag,
            .type_info = nullptr,
            .is_optional = false
        };
        return Status::Ok();
    }

    template <typename T>
    Status AddSidePacket(const std::string& tag, bool optional = false) {
        if (side_packets_.contains(tag)) {
            return Status::AlreadyExists("Side packet tag already declared: " + tag);
        }
        side_packets_[tag] = StreamSpec{
            .tag = tag,
            .type_info = &typeid(T),
            .is_optional = optional
        };
        return Status::Ok();
    }

    Status AddAnySidePacket(const std::string& tag, bool optional = false) {
        if (side_packets_.contains(tag)) {
            return Status::AlreadyExists("Side packet tag already declared: " + tag);
        }
        side_packets_[tag] = StreamSpec{
            .tag = tag,
            .type_info = nullptr,
            .is_optional = optional
        };
        return Status::Ok();
    }

    [[nodiscard]] bool HasInput(const std::string& tag) const {
        return inputs_.contains(tag);
    }
    [[nodiscard]] bool HasOutput(const std::string& tag) const {
        return outputs_.contains(tag);
    }
    [[nodiscard]] bool HasSidePacket(const std::string& tag) const {
        return side_packets_.contains(tag);
    }

    [[nodiscard]] const std::unordered_map<std::string, StreamSpec>& GetInputs() const {
        return inputs_;
    }
    [[nodiscard]] const std::unordered_map<std::string, StreamSpec>& GetOutputs() const {
        return outputs_;
    }
    [[nodiscard]] const std::unordered_map<std::string, StreamSpec>& GetSidePackets() const {
        return side_packets_;
    }

private:
    std::unordered_map<std::string, StreamSpec> inputs_;
    std::unordered_map<std::string, StreamSpec> outputs_;
    std::unordered_map<std::string, StreamSpec> side_packets_;
};

} // namespace robotpipe::core
