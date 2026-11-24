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
        side_packets_[tag] = std::move(packet);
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
        if (is_contract_initialized_) {
            return core::Status::Ok();
        }
        auto status = calculator_->InitContract(&contract_);
        if (status.ok()) {
            is_contract_initialized_ = true;
        }
        return status;
    }

    core::Status Open(const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& stream_queues = {}) {
        if (!calculator_) {
            return core::Status::FailedPrecondition("No calculator assigned to node " + id_);
        }
        core::SimpleCalculatorContext ctx;
        for (const auto& [tag, packet] : side_packets_) {
            ctx.SetSidePacket(tag, packet);
        }
        auto status = calculator_->Open(&ctx);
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
        return calculator_->Close(&ctx);
    }

    [[nodiscard]] bool IsReady() const {
        return handler_ && handler_->IsReady();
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
    }

    core::Status Step(const std::unordered_map<std::string, std::shared_ptr<core::PacketQueue>>& stream_queues) {
        if (!IsReady()) {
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

        const auto start_time = std::chrono::steady_clock::now();

        // Execute cyclic processing
        status = calculator_->Process(&ctx);

        const auto end_time = std::chrono::steady_clock::now();
        const auto duration_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time).count());

        if (!status.ok()) {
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
    std::string id_;
    std::unique_ptr<core::Calculator> calculator_;
    std::unique_ptr<core::InputStreamHandler> handler_;
    core::CalculatorContract contract_;

    std::unordered_map<std::string, std::string> input_connections_;
    std::unordered_map<std::string, std::string> output_connections_;
    std::unordered_map<std::string, core::Packet> side_packets_;
    bool is_contract_initialized_{false};
    std::string calculator_type_;
    mutable std::mutex telemetry_mutex_;
    NodeTelemetry telemetry_;
};

} // namespace robotpipe::graph
