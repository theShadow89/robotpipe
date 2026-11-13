#include "robotpipe/core/status.hpp"

namespace robotpipe::core {

std::string_view StatusCodeToString(StatusCode code) {
    switch (code) {
        case StatusCode::kOk: return "OK";
        case StatusCode::kCancelled: return "CANCELLED";
        case StatusCode::kUnknown: return "UNKNOWN";
        case StatusCode::kInvalidArgument: return "INVALID_ARGUMENT";
        case StatusCode::kDeadlineExceeded: return "DEADLINE_EXCEEDED";
        case StatusCode::kNotFound: return "NOT_FOUND";
        case StatusCode::kAlreadyExists: return "ALREADY_EXISTS";
        case StatusCode::kPermissionDenied: return "PERMISSION_DENIED";
        case StatusCode::kResourceExhausted: return "RESOURCE_EXHAUSTED";
        case StatusCode::kFailedPrecondition: return "FAILED_PRECONDITION";
        case StatusCode::kAborted: return "ABORTED";
        case StatusCode::kOutOfRange: return "OUT_OF_RANGE";
        case StatusCode::kUnimplemented: return "UNIMPLEMENTED";
        case StatusCode::kInternal: return "INTERNAL";
        case StatusCode::kUnavailable: return "UNAVAILABLE";
        case StatusCode::kDataLoss: return "DATA_LOSS";
        default: return "UNKNOWN_STATUS_CODE";
    }
}

std::string Status::ToString() const {
    if (ok()) {
        return "OK";
    }
    std::string res(StatusCodeToString(code_));
    if (!message_.empty()) {
        res += ": ";
        res += message_;
    }
    return res;
}

} // namespace robotpipe::core
