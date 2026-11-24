#include "robotpipe/graph/packet_codec.hpp"
#include <cstring>

namespace robotpipe::graph {

namespace {

template <typename T>
core::Status SerializeTrivial(const core::Packet& packet, std::vector<uint8_t>& out_bytes) {
    const T& val = packet.Get<T>();
    out_bytes.resize(sizeof(T));
    std::memcpy(out_bytes.data(), &val, sizeof(T));
    return core::Status::Ok();
}

template <typename T>
core::Status DeserializeTrivial(const std::vector<uint8_t>& bytes, core::Timestamp ts, core::Packet& out_packet) {
    if (bytes.size() != sizeof(T)) {
        return core::Status::InvalidArgument("Payload size mismatch during deserialization.");
    }
    T val{};
    std::memcpy(&val, bytes.data(), sizeof(T));
    out_packet = core::Packet::MakeCopy<T>(val, ts);
    return core::Status::Ok();
}

} // namespace

PacketCodec& PacketCodec::Instance() {
    static PacketCodec instance;
    return instance;
}

PacketCodec::PacketCodec() {
    RegisterBuiltinTypes();
}

void PacketCodec::RegisterBuiltinTypes() {
    Register<int>("i32", &SerializeTrivial<int>, &DeserializeTrivial<int>);
    Register<int64_t>("i64", &SerializeTrivial<int64_t>, &DeserializeTrivial<int64_t>);
    Register<double>("f64", &SerializeTrivial<double>, &DeserializeTrivial<double>);
    Register<float>("f32", &SerializeTrivial<float>, &DeserializeTrivial<float>);
    Register<bool>("bool", &SerializeTrivial<bool>, &DeserializeTrivial<bool>);

    Register<std::string>(
        "str",
        [](const core::Packet& packet, std::vector<uint8_t>& out_bytes) {
            const auto& s = packet.Get<std::string>();
            out_bytes.assign(s.begin(), s.end());
            return core::Status::Ok();
        },
        [](const std::vector<uint8_t>& bytes, core::Timestamp ts, core::Packet& out_packet) {
            std::string s(bytes.begin(), bytes.end());
            out_packet = core::Packet::MakeCopy<std::string>(std::move(s), ts);
            return core::Status::Ok();
        });

    Register<std::vector<uint8_t>>(
        "bytes",
        [](const core::Packet& packet, std::vector<uint8_t>& out_bytes) {
            out_bytes = packet.Get<std::vector<uint8_t>>();
            return core::Status::Ok();
        },
        [](const std::vector<uint8_t>& bytes, core::Timestamp ts, core::Packet& out_packet) {
            out_packet = core::Packet::MakeCopy<std::vector<uint8_t>>(bytes, ts);
            return core::Status::Ok();
        });
}

bool PacketCodec::RegisterType(std::type_index type_idx,
                               const std::string& type_tag,
                               SerializeFn serialize_fn,
                               DeserializeFn deserialize_fn) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (by_type_.contains(type_idx) || by_tag_.contains(type_tag)) {
        return false;
    }
    by_type_[type_idx] = Entry{type_tag, std::move(serialize_fn), deserialize_fn};
    by_tag_[type_tag] = std::move(deserialize_fn);
    return true;
}

bool PacketCodec::CanSerialize(const core::Packet& packet) const {
    if (packet.IsEmpty()) {
        return true;
    }
    const auto* ti = packet.RawTypeInfo();
    if (!ti) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return by_type_.contains(std::type_index(*ti));
}

bool PacketCodec::HasTag(const std::string& type_tag) const {
    if (type_tag == "empty") {
        return true;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return by_tag_.contains(type_tag);
}

core::Status PacketCodec::Serialize(const core::Packet& packet,
                                    std::string& out_type_tag,
                                    std::vector<uint8_t>& out_bytes) const {
    if (packet.IsEmpty()) {
        out_type_tag = "empty";
        out_bytes.clear();
        return core::Status::Ok();
    }

    const auto* ti = packet.RawTypeInfo();
    if (!ti) {
        return core::Status::InvalidArgument("Packet has no type_info.");
    }

    SerializeFn fn;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = by_type_.find(std::type_index(*ti));
        if (it == by_type_.end()) {
            return core::Status::NotFound(std::string("No codec registered for type: ") + ti->name());
        }
        out_type_tag = it->second.type_tag;
        fn = it->second.serialize;
    }

    return fn(packet, out_bytes);
}

core::Status PacketCodec::Deserialize(const std::string& type_tag,
                                      const std::vector<uint8_t>& bytes,
                                      core::Timestamp ts,
                                      core::Packet& out_packet) const {
    if (type_tag == "empty") {
        out_packet = core::Packet::MakeEmpty(ts);
        return core::Status::Ok();
    }

    DeserializeFn fn;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = by_tag_.find(type_tag);
        if (it == by_tag_.end()) {
            return core::Status::NotFound("No codec registered for type tag: " + type_tag);
        }
        fn = it->second;
    }

    return fn(bytes, ts, out_packet);
}

} // namespace robotpipe::graph
