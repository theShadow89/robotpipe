#pragma once

#include "robotpipe/core/timestamp.hpp"
#include <memory>
#include <typeinfo>
#include <typeindex>
#include <stdexcept>
#include <string>
#include <ostream>

namespace robotpipe::core {

class Packet {
public:
    // Default constructor: creates an empty packet with Unset timestamp
    Packet() noexcept
        : data_(nullptr), type_info_(nullptr), timestamp_(Timestamp::Unset()) {}

    // Empty packet with specific timestamp
    static Packet MakeEmpty(Timestamp ts) noexcept {
        Packet p;
        p.timestamp_ = ts;
        return p;
    }

    // Factory by in-place value construction
    template <typename T, typename... Args>
    static Packet Make(Timestamp ts, Args&&... args) {
        Packet p;
        p.data_ = std::make_shared<const T>(std::forward<Args>(args)...);
        p.type_info_ = &typeid(T);
        p.timestamp_ = ts;
        return p;
    }

    // Factory by copying an existing object
    template <typename T>
    static Packet MakeCopy(const T& value, Timestamp ts) {
        Packet p;
        p.data_ = std::make_shared<const T>(value);
        p.type_info_ = &typeid(T);
        p.timestamp_ = ts;
        return p;
    }

    // Factory from an existing shared pointer (Zero-Copy sharing)
    template <typename T>
    static Packet MakeShared(std::shared_ptr<const T> ptr, Timestamp ts) {
        Packet p;
        p.data_ = std::static_pointer_cast<const void>(ptr);
        p.type_info_ = ptr ? &typeid(T) : nullptr;
        p.timestamp_ = ts;
        return p;
    }

    // Inspection
    [[nodiscard]] bool IsEmpty() const noexcept {
        return data_ == nullptr;
    }

    [[nodiscard]] Timestamp GetTimestamp() const noexcept {
        return timestamp_;
    }

    // Creates a new Packet referencing the exact same immutable payload with an updated timestamp (zero-copy)
    [[nodiscard]] Packet AtTimestamp(Timestamp new_ts) const noexcept {
        Packet p;
        p.data_ = data_;
        p.type_info_ = type_info_;
        p.timestamp_ = new_ts;
        return p;
    }

    // Type checking
    template <typename T>
    [[nodiscard]] bool ValidateType() const noexcept {
        if (IsEmpty() || type_info_ == nullptr) return false;
        return *type_info_ == typeid(T);
    }

    [[nodiscard]] const std::type_info* RawTypeInfo() const noexcept {
        return type_info_;
    }

    // Payload retrieval
    template <typename T>
    [[nodiscard]] const T& Get() const {
        if (IsEmpty()) {
            throw std::runtime_error("Cannot call Packet::Get() on an empty packet.");
        }
        if (!ValidateType<T>()) {
            throw std::runtime_error(std::string("Packet type mismatch: requested ") +
                                     typeid(T).name() + " but packet holds " +
                                     (type_info_ ? type_info_->name() : "unknown"));
        }
        return *std::static_pointer_cast<const T>(data_);
    }

    template <typename T>
    [[nodiscard]] std::shared_ptr<const T> GetShared() const {
        if (IsEmpty()) {
            return nullptr;
        }
        if (!ValidateType<T>()) {
            throw std::runtime_error(std::string("Packet type mismatch in GetShared(): requested ") +
                                     typeid(T).name() + " but packet holds " +
                                     (type_info_ ? type_info_->name() : "unknown"));
        }
        return std::static_pointer_cast<const T>(data_);
    }

    [[nodiscard]] std::string ToString() const;

private:
    std::shared_ptr<const void> data_;
    const std::type_info* type_info_;
    Timestamp timestamp_;
};

inline std::ostream& operator<<(std::ostream& os, const Packet& packet) {
    return os << packet.ToString();
}

} // namespace robotpipe::core
