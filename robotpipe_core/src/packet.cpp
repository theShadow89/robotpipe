#include "robotpipe/core/packet.hpp"
#include <sstream>
#include <cxxabi.h>

namespace robotpipe::core {

namespace {
std::string Demangle(const char* name) {
    int status = -1;
    char* demangled = abi::__cxa_demangle(name, nullptr, nullptr, &status);
    if (status == 0 && demangled != nullptr) {
        std::string result(demangled);
        free(demangled);
        return result;
    }
    return name ? name : "unknown";
}
} // namespace

std::string Packet::ToString() const {
    std::ostringstream oss;
    oss << "Packet(ts=" << timestamp_.ToString();
    if (IsEmpty()) {
        oss << ", empty)";
    } else {
        oss << ", type=" << Demangle(type_info_ ? type_info_->name() : "nullptr") << ")";
    }
    return oss.str();
}

} // namespace robotpipe::core
