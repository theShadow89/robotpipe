#pragma once

#include "robotpipe/core/calculator.hpp"
#include "robotpipe/core/input_stream_handler.hpp"
#include "robotpipe/core/pass_through_handler.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/graph/graph_telemetry.hpp"
#include <string>
#include <memory>
#include <unordered_map>
#include <chrono>
#include <mutex>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>

namespace robotpipe::graph {

class GraphNode {
public:
    GraphNode(std::string id,
              std::unique_ptr<core::Calculator> calculator,
              std::unique_ptr<core::InputStreamHandler> handler = nullptr,
              std::string calculator_type = "")
        : id_(std::move(id)),
          calculator_(std::move(calculator)),
          handler_(std::move(handler)),
          calculator_type_(std::move(calculator_type)) {
        if (!handler_) {
            handler_ = std::make_unique<core::PassThroughHandler>();
        }
        telemetry_.node_id = id_;
        telemetry_.calculator_type = calculator_type_;
    }

    [[nodiscard]] const std::string& GetId() const noexcept { return id_; }
    [[nodiscard]] const std::string& GetCalculatorType() const noexcept { return calculator_type_; }
    void SetCalculatorType(std::string type) {
        calculator_type_ = std::move(type);
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        telemetry_.calculator_type = calculator_type_;
    }

    [[nodiscard]] core::Calculator* GetCalculator() const noexcept { return calculator_.get(); }
    [[nodiscard]] core::InputStreamHandler* GetInputStreamHandler() const noexcept { return handler_.get(); }
    [[nodiscard]] const core::CalculatorContract& GetContract() const noexcept { return contract_; }

    void SetInputStreamHandler(std::unique_ptr<core::InputStreamHandler> handler) {
        handler_ = std::move(handler);
    }

    void ConnectInput(const std::string& tag, const std::string& stream_name) {
        input_connections_[tag] = stream_name;
    }

    void ConnectOutput(const std::string& tag, const std::string& stream_name) {
        output_connections_[tag] = stream_name;
    }

    void SetSidePacket(const std::string& tag, core::Packet packet) {
        if (base_side_packets_) {
            (*base_side_packets_)[tag] = packet;
        }
        side_packets_[tag] = std::move(packet);
    }

    // Temporarily replace a side packet; ClearSidePacketOverrides() restores the original.
    // Takes effect at the next Open().
    void SetSidePacketOverride(const std::string& tag, core::Packet packet) {
        if (!base_side_packets_) {
            base_side_packets_ = side_packets_;
        }
        side_packets_[tag] = std::move(packet);
    }

    void ClearSidePacketOverrides() {
        if (base_side_packets_) {
            side_packets_ = std::move(*base_side_packets_);
            base_side_packets_.reset();
        }
    }

    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetInputConnections() const {
        return input_connections_;
    }

    [[nodiscard]] const std::unordered_map<std::string, std::string>& GetOutputConnections() const {
        return output_connections_;
    }

    [[nodiscard]] const std::unordered_map<std::string, core::Packet>& GetSidePackets() const {
        return side_packets_;
    }

    core::Status InitContract() {
        if (!calculator_) {
            return core::Status::FailedPrecondition("No calculator assigned to node " + id_);
        }
        if (!is_contract_initialized_) {
            auto status = Guard("InitContract", [&] { return calculator_->InitContract(&contract_); });
            if (!status.ok()) return status;
            is_contract_initialized_ = true;
        }
        CoerceNumericSidePackets();
        return core::Status::Ok();
    }

    core::Status Open(const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& stream_queues = {}) {
        if (!calculator_) {
            return core::Status::FailedPrecondition("No calculator assigned to node " + id_);
        }
        core::SimpleCalculatorContext ctx;
        for (const auto& [tag, packet] : side_packets_) {
            ctx.SetSidePacket(tag, packet);
        }
        auto status = Guard("Open", [&] { return calculator_->Open(&ctx); });
        if (!status.ok()) return status;

        // Dispatch initial seed tokens emitted during Open()
        for (const auto& [tag, packets] : ctx.GetEmittedOutputs()) {
            auto conn_it = output_connections_.find(tag);
            if (conn_it == output_connections_.end()) {
                continue;
            }
            const std::string& stream_name = conn_it->second;
            auto queue_it = stream_queues.find(stream_name);
            if (queue_it != stream_queues.end() && queue_it->second) {
                for (const auto& pkt : packets) {
                    auto push_status = queue_it->second->Push(pkt);
                    if (!push_status.ok()) {
                        return push_status;
                    }
                }
            }
        }
        return core::Status::Ok();
    }

    core::Status Close() {
        if (!calculator_) {
            return core::Status::Ok();
        }
        core::SimpleCalculatorContext ctx;
        for (const auto& [tag, packet] : side_packets_) {
            ctx.SetSidePacket(tag, packet);
        }
        return Guard("Close", [&] { return calculator_->Close(&ctx); });
    }

    // False also while another thread is executing this node: sync handlers may drop
    // packets while checking, so they must never run concurrently.
    [[nodiscard]] bool IsReady() const {
        std::unique_lock<std::mutex> lock(step_mutex_, std::try_to_lock);
        return lock.owns_lock() && handler_ && handler_->IsReady();
    }

    [[nodiscard]] NodeTelemetry GetTelemetry() const {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        return telemetry_;
    }

    void ResetTelemetry() {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        telemetry_.execution_count = 0;
        telemetry_.total_execution_time_ns = 0;
        telemetry_.last_execution_time_ns = 0;
        telemetry_.min_execution_time_ns = 0;
        telemetry_.max_execution_time_ns = 0;
        telemetry_.last_input_timestamp = core::Timestamp::Unset();
        telemetry_.error_count = 0;
        telemetry_.last_error.clear();
    }

    core::Status Step(const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& stream_queues) {
        bool attempted = false;
        return TryStep(stream_queues, attempted);
    }

    // Like Step(), also reporting whether an input set was consumed. A node never runs on
    // two threads at once, which keeps its state safe and its outputs in input order.
    core::Status TryStep(const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& stream_queues,
                         bool& attempted) {
        attempted = false;
        std::unique_lock<std::mutex> step_lock(step_mutex_, std::try_to_lock);
        if (!step_lock.owns_lock() || !handler_ || !handler_->IsReady()) {
            return core::Status::Unavailable("Node " + id_ + " is not ready to process.");
        }

        core::SimpleCalculatorContext ctx;
        for (const auto& [tag, packet] : side_packets_) {
            ctx.SetSidePacket(tag, packet);
        }

        auto status = handler_->FillInputSet(&ctx);
        if (!status.ok()) {
            return status;
        }

        attempted = true;

        const auto start_time = std::chrono::steady_clock::now();

        // Execute cyclic processing
        status = Guard("Process", [&] { return calculator_->Process(&ctx); });

        const auto end_time = std::chrono::steady_clock::now();
        const auto duration_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time).count());

        if (!status.ok()) {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            ++telemetry_.error_count;
            telemetry_.last_error = status.ToString();
            return status;
        }

        // Record telemetry
        {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            ++telemetry_.execution_count;
            telemetry_.total_execution_time_ns += duration_ns;
            telemetry_.last_execution_time_ns = duration_ns;
            if (telemetry_.execution_count == 1 || duration_ns < telemetry_.min_execution_time_ns) {
                telemetry_.min_execution_time_ns = duration_ns;
            }
            if (duration_ns > telemetry_.max_execution_time_ns) {
                telemetry_.max_execution_time_ns = duration_ns;
            }
            telemetry_.last_input_timestamp = ctx.InputTimestamp();
        }

        // Dispatch produced outputs to downstream stream queues
        for (const auto& [tag, packets] : ctx.GetEmittedOutputs()) {
            auto conn_it = output_connections_.find(tag);
            if (conn_it == output_connections_.end()) {
                continue; // Output not wired to any stream
            }
            const std::string& stream_name = conn_it->second;
            auto queue_it = stream_queues.find(stream_name);
            if (queue_it != stream_queues.end() && queue_it->second) {
                for (const auto& pkt : packets) {
                    auto push_status = queue_it->second->Push(pkt);
                    if (!push_status.ok()) {
                        return push_status;
                    }
                }
            }
        }

        return core::Status::Ok();
    }

private:
    // Convert exceptions escaping user code into a Status, so that a faulty calculator
    // cannot terminate the process from a worker thread.
    template <typename Fn>
    core::Status Guard(const char* phase, Fn&& fn) const {
        try {
            return fn();
        } catch (const std::exception& e) {
            return core::Status::Internal("Node '" + id_ + "' threw in " + phase + "(): " + e.what());
        } catch (...) {
            return core::Status::Internal("Node '" + id_ + "' threw in " + phase + "(): unknown exception");
        }
    }

    // YAML and action goals cannot express the exact C++ type ("1" for a double): apply
    // lossless numeric conversions towards the type declared in the contract.
    void CoerceNumericSidePackets() {
        for (auto& [tag, packet] : side_packets_) {
            auto spec = contract_.GetSidePackets().find(tag);
            if (spec == contract_.GetSidePackets().end() || !spec->second.type_info) continue;

            int64_t value = 0;
            if (packet.ValidateType<int>()) {
                value = packet.Get<int>();
            } else if (packet.ValidateType<int64_t>()) {
                value = packet.Get<int64_t>();
            } else {
                continue;
            }

            constexpr int64_t kMaxExactDouble = int64_t{1} << 53;
            const auto& wanted = *spec->second.type_info;
            const auto ts = packet.GetTimestamp();
            if (wanted == typeid(double) && value >= -kMaxExactDouble && value <= kMaxExactDouble) {
                packet = core::Packet::MakeCopy<double>(static_cast<double>(value), ts);
            } else if (wanted == typeid(int64_t)) {
                packet = core::Packet::MakeCopy<int64_t>(value, ts);
            } else if (wanted == typeid(int) && value >= std::numeric_limits<int>::min() &&
                       value <= std::numeric_limits<int>::max()) {
                packet = core::Packet::MakeCopy<int>(static_cast<int>(value), ts);
            }
        }
    }

    std::string id_;
    std::unique_ptr<core::Calculator> calculator_;
    std::unique_ptr<core::InputStreamHandler> handler_;
    core::CalculatorContract contract_;

    std::unordered_map<std::string, std::string> input_connections_;
    std::unordered_map<std::string, std::string> output_connections_;
    std::unordered_map<std::string, core::Packet> side_packets_;
    std::optional<std::unordered_map<std::string, core::Packet>> base_side_packets_;
    bool is_contract_initialized_{false};
    mutable std::mutex step_mutex_;
    std::string calculator_type_;
    mutable std::mutex telemetry_mutex_;
    NodeTelemetry telemetry_;
};

} // namespace robotpipe::graph
