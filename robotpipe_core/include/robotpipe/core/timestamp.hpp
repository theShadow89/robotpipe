#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <ostream>
#include <chrono>

namespace robotpipe::core {

class Timestamp {
public:
    // Special sentinel values
    static constexpr int64_t kUnsetVal = std::numeric_limits<int64_t>::min();
    static constexpr int64_t kMinVal = std::numeric_limits<int64_t>::min() + 1;
    static constexpr int64_t kMaxVal = std::numeric_limits<int64_t>::max() - 1;
    static constexpr int64_t kCompletedVal = std::numeric_limits<int64_t>::max();

    constexpr Timestamp() noexcept : ns_(kUnsetVal) {}
    constexpr explicit Timestamp(int64_t ns) noexcept : ns_(ns) {}

    // Factory methods
    static constexpr Timestamp Unset() noexcept { return Timestamp(kUnsetVal); }
    static constexpr Timestamp Min() noexcept { return Timestamp(kMinVal); }
    static constexpr Timestamp Max() noexcept { return Timestamp(kMaxVal); }
    static constexpr Timestamp Completed() noexcept { return Timestamp(kCompletedVal); }

    static constexpr Timestamp FromNanoseconds(int64_t ns) noexcept {
        return Timestamp(ns);
    }
    static constexpr Timestamp FromMicroseconds(int64_t us) noexcept {
        return Timestamp(us * 1'000LL);
    }
    static constexpr Timestamp FromMilliseconds(int64_t ms) noexcept {
        return Timestamp(ms * 1'000'000LL);
    }
    static Timestamp FromSeconds(double sec) noexcept {
        return Timestamp(static_cast<int64_t>(sec * 1e9));
    }
    static constexpr Timestamp FromSecAndNsec(int32_t sec, uint32_t nsec) noexcept {
        return Timestamp(static_cast<int64_t>(sec) * 1'000'000'000LL + static_cast<int64_t>(nsec));
    }

    template <typename Rep, typename Period>
    static constexpr Timestamp FromChrono(const std::chrono::duration<Rep, Period>& d) noexcept {
        auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();
        return Timestamp(ns);
    }

    // Inspection
    [[nodiscard]] constexpr int64_t nanoseconds() const noexcept { return ns_; }
    [[nodiscard]] constexpr int64_t microseconds() const noexcept { return ns_ / 1'000LL; }
    [[nodiscard]] constexpr int64_t milliseconds() const noexcept { return ns_ / 1'000'000LL; }
    [[nodiscard]] double seconds() const noexcept { return static_cast<double>(ns_) * 1e-9; }

    [[nodiscard]] constexpr bool IsSpecial() const noexcept {
        return ns_ == kUnsetVal || ns_ == kMinVal || ns_ == kMaxVal || ns_ == kCompletedVal;
    }
    [[nodiscard]] constexpr bool IsRangeValue() const noexcept {
        return ns_ > kMinVal && ns_ < kMaxVal;
    }
    [[nodiscard]] constexpr bool IsUnset() const noexcept { return ns_ == kUnsetVal; }
    [[nodiscard]] constexpr bool IsMin() const noexcept { return ns_ == kMinVal; }
    [[nodiscard]] constexpr bool IsMax() const noexcept { return ns_ == kMaxVal; }
    [[nodiscard]] constexpr bool IsCompleted() const noexcept { return ns_ == kCompletedVal; }

    // Comparisons
    constexpr auto operator<=>(const Timestamp&) const noexcept = default;

    // Arithmetic (offset by nanoseconds)
    constexpr Timestamp operator+(int64_t ns_offset) const noexcept {
        if (IsSpecial()) return *this;
        return Timestamp(ns_ + ns_offset);
    }
    constexpr Timestamp operator-(int64_t ns_offset) const noexcept {
        if (IsSpecial()) return *this;
        return Timestamp(ns_ - ns_offset);
    }
    constexpr int64_t operator-(const Timestamp& other) const noexcept {
        return ns_ - other.ns_;
    }

    [[nodiscard]] std::string ToString() const;

private:
    int64_t ns_;
};

inline std::ostream& operator<<(std::ostream& os, const Timestamp& ts) {
    return os << ts.ToString();
}

} // namespace robotpipe::core
