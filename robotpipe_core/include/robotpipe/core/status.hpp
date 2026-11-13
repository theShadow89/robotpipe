#pragma once

#include <string>
#include <string_view>
#include <ostream>

namespace robotpipe::core {

enum class StatusCode {
    kOk = 0,
    kCancelled = 1,
    kUnknown = 2,
    kInvalidArgument = 3,
    kDeadlineExceeded = 4,
    kNotFound = 5,
    kAlreadyExists = 6,
    kPermissionDenied = 7,
    kResourceExhausted = 8,
    kFailedPrecondition = 9,
    kAborted = 10,
    kOutOfRange = 11,
    kUnimplemented = 12,
    kInternal = 13,
    kUnavailable = 14,
    kDataLoss = 15
};

std::string_view StatusCodeToString(StatusCode code);

class Status {
public:
    Status() noexcept : code_(StatusCode::kOk), message_("") {}
    Status(StatusCode code, std::string_view message)
        : code_(code), message_(message) {}

    static Status Ok() noexcept { return Status(); }
    static Status InvalidArgument(std::string_view msg) {
        return Status(StatusCode::kInvalidArgument, msg);
    }
    static Status NotFound(std::string_view msg) {
        return Status(StatusCode::kNotFound, msg);
    }
    static Status AlreadyExists(std::string_view msg) {
        return Status(StatusCode::kAlreadyExists, msg);
    }
    static Status FailedPrecondition(std::string_view msg) {
        return Status(StatusCode::kFailedPrecondition, msg);
    }
    static Status Internal(std::string_view msg) {
        return Status(StatusCode::kInternal, msg);
    }
    static Status OutOfRange(std::string_view msg) {
        return Status(StatusCode::kOutOfRange, msg);
    }
    static Status Unavailable(std::string_view msg) {
        return Status(StatusCode::kUnavailable, msg);
    }

    [[nodiscard]] bool ok() const noexcept { return code_ == StatusCode::kOk; }
    [[nodiscard]] StatusCode code() const noexcept { return code_; }
    [[nodiscard]] const std::string& message() const noexcept { return message_; }

    [[nodiscard]] std::string ToString() const;

    bool operator==(const Status& other) const noexcept {
        return code_ == other.code_ && message_ == other.message_;
    }

    bool operator!=(const Status& other) const noexcept {
        return !(*this == other);
    }

private:
    StatusCode code_;
    std::string message_;
};

inline std::ostream& operator<<(std::ostream& os, const Status& status) {
    return os << status.ToString();
}

} // namespace robotpipe::core
