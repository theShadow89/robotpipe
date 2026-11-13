#include "robotpipe/core/timestamp.hpp"
#include <iomanip>
#include <sstream>

namespace robotpipe::core {

std::string Timestamp::ToString() const {
    if (IsUnset()) return "Timestamp::Unset";
    if (IsMin()) return "Timestamp::Min";
    if (IsMax()) return "Timestamp::Max";
    if (IsCompleted()) return "Timestamp::Completed";

    std::ostringstream oss;
    oss << ns_ << " ns (" << std::fixed << std::setprecision(6) << seconds() << " s)";
    return oss.str();
}

} // namespace robotpipe::core
