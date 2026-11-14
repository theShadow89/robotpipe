#pragma once

#include "robotpipe/core/calculator.hpp"

namespace robotpipe::core {

/**
 * @brief Unit Delay Operator (Z^-1) for closed-loop dataflow execution.
 *
 * In continuous robotic control and state feedback, recurrence introduces a temporal
 * dependency between step k-1 and step k. The Delay1Calculator stores the packet
 * from cycle k-1 and emits it with the timestamp of cycle k.
 *
 * Modes:
 *  - Standard Delay (default): At each Process(k), emits stored packet from k-1,
 *    then stores incoming INPUT for cycle k+1.
 *  - Primed Feedback Loop (PRIME_ON_OPEN = true): Pre-loads the initial token into the
 *    output queue at Open(). Each cycle k forward-populates the feedback stream for cycle k+1.
 *
 * Input Tags:
 *  - "INPUT"   : Payload stream from downstream node (delayed by 1 cycle).
 *  - "TRIGGER" : (Optional) Clock or sensor stream pacing execution.
 * Output Tags:
 *  - "OUTPUT"  : Delayed payload.
 * SidePackets:
 *  - "INITIAL_VALUE" : Seed packet (default for cycle 0).
 *  - "PRIME_ON_OPEN" : Boolean (default false). When true, primes output channel at Open().
 */
class Delay1Calculator : public Calculator {
public:
    static constexpr const char* kInputTag = "INPUT";
    static constexpr const char* kTriggerTag = "TRIGGER";
    static constexpr const char* kOutputTag = "OUTPUT";
    static constexpr const char* kInitialValueTag = "INITIAL_VALUE";
    static constexpr const char* kPrimeOnOpenTag = "PRIME_ON_OPEN";

    Status InitContract(CalculatorContract* contract) override {
        auto s1 = contract->AddAnyInput(kInputTag, true);
        if (!s1.ok()) return s1;

        auto s2 = contract->AddAnyInput(kTriggerTag, true);
        if (!s2.ok()) return s2;

        auto s3 = contract->AddAnyOutput(kOutputTag);
        if (!s3.ok()) return s3;

        auto s4 = contract->AddAnySidePacket(kInitialValueTag, true);
        if (!s4.ok()) return s4;

        auto s5 = contract->AddSidePacket<bool>(kPrimeOnOpenTag, true);
        if (!s5.ok()) return s5;

        return Status::Ok();
    }

    Status Open(CalculatorContext* ctx) override {
        prime_on_open_ = false;
        if (ctx->HasSidePacket(kPrimeOnOpenTag)) {
            prime_on_open_ = ctx->SidePacket(kPrimeOnOpenTag).Get<bool>();
        }

        if (ctx->HasSidePacket(kInitialValueTag)) {
            stored_packet_ = ctx->SidePacket(kInitialValueTag);
            if (prime_on_open_ && !stored_packet_.IsEmpty()) {
                Timestamp seed_ts = stored_packet_.GetTimestamp().nanoseconds() != Timestamp::Unset().nanoseconds()
                    ? stored_packet_.GetTimestamp()
                    : Timestamp::FromNanoseconds(0);
                auto status = ctx->Output(kOutputTag, stored_packet_.AtTimestamp(seed_ts));
                if (!status.ok()) {
                    return status;
                }
            }
        } else {
            stored_packet_ = Packet();
        }
        return Status::Ok();
    }

    Status Process(CalculatorContext* ctx) override {
        Timestamp ts = ctx->InputTimestamp();

        if (prime_on_open_) {
            // In primed feedback mode, token 0 was primed at Open().
            // Each incoming payload y[k] is emitted as the token for k+1.
            if (ctx->HasInput(kInputTag)) {
                stored_packet_ = ctx->Input(kInputTag);
                return ctx->Output(kOutputTag, stored_packet_);
            }
            return Status::Ok();
        }

        // Standard unit delay mode: emit k-1 value, then store new k input
        if (!stored_packet_.IsEmpty()) {
            auto status = ctx->Output(kOutputTag, stored_packet_.AtTimestamp(ts));
            if (!status.ok()) {
                return status;
            }
        }

        if (ctx->HasInput(kInputTag)) {
            stored_packet_ = ctx->Input(kInputTag);
        }

        return Status::Ok();
    }

    Status Close(CalculatorContext* /*ctx*/) override {
        stored_packet_ = Packet();
        prime_on_open_ = false;
        return Status::Ok();
    }

    [[nodiscard]] const Packet& GetStoredPacket() const noexcept {
        return stored_packet_;
    }

    [[nodiscard]] bool IsPrimedOnOpen() const noexcept {
        return prime_on_open_;
    }

private:
    Packet stored_packet_;
    bool prime_on_open_{false};
};

} // namespace robotpipe::core
