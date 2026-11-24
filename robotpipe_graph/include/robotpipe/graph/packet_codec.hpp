#pragma once

#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/status.hpp"
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <vector>

namespace robotpipe::graph {

class PacketCodec {
public:
    using SerializeFn = std::function<core::Status(const core::Packet&, std::vector<uint8_t>&)>;
    using DeserializeFn = std::function<core::Status(const std::vector<uint8_t>&, core::Timestamp, core::Packet&)>;

    static PacketCodec& Instance();

    template <typename T>
    bool Register(const std::string& type_tag, SerializeFn serialize_fn, DeserializeFn deserialize_fn) {
        return RegisterType(std::type_index(typeid(T)), type_tag, std::move(serialize_fn), std::move(deserialize_fn));
    }

    bool RegisterType(std::type_index type_idx,
                      const std::string& type_tag,
                      SerializeFn serialize_fn,
                      DeserializeFn deserialize_fn);

    [[nodiscard]] bool CanSerialize(const core::Packet& packet) const;
    [[nodiscard]] bool HasTag(const std::string& type_tag) const;

    core::Status Serialize(const core::Packet& packet,
                           std::string& out_type_tag,
                           std::vector<uint8_t>& out_bytes) const;

    core::Status Deserialize(const std::string& type_tag,
                             const std::vector<uint8_t>& bytes,
                             core::Timestamp ts,
                             core::Packet& out_packet) const;

private:
    PacketCodec();
    ~PacketCodec() = default;
    PacketCodec(const PacketCodec&) = delete;
    PacketCodec& operator=(const PacketCodec&) = delete;

    void RegisterBuiltinTypes();

    struct Entry {
        std::string type_tag;
        SerializeFn serialize;
        DeserializeFn deserialize;
    };

    mutable std::mutex mutex_;
    std::unordered_map<std::type_index, Entry> by_type_;
    std::unordered_map<std::string, DeserializeFn> by_tag_;
};

} // namespace robotpipe::graph
