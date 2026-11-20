#include "bindings.hpp"

#include "robotpipe/core/timestamp.hpp"
#include "robotpipe/core/status.hpp"
#include "robotpipe/core/packet.hpp"
#include "robotpipe/core/packet_queue.hpp"

#include <pybind11/operators.h>
#include <pybind11/stl.h>
#include <pybind11/chrono.h>

namespace py = pybind11;
using namespace robotpipe::core;

namespace robotpipe::python {

void BindCore(py::module_& m) {
    // ---------------------------------------------------------
    // Timestamp
    // ---------------------------------------------------------
    py::class_<Timestamp>(m, "Timestamp")
        .def(py::init<>())
        .def(py::init<int64_t>(), py::arg("nanoseconds"))
        .def_static("FromNanoseconds", &Timestamp::FromNanoseconds, py::arg("nanoseconds"))
        .def_static("FromMicroseconds", &Timestamp::FromMicroseconds, py::arg("microseconds"))
        .def_static("FromMilliseconds", &Timestamp::FromMilliseconds, py::arg("milliseconds"))
        .def_static("FromSeconds", &Timestamp::FromSeconds, py::arg("seconds"))
        .def_static("Unset", &Timestamp::Unset)
        .def_static("Min", &Timestamp::Min)
        .def_static("Max", &Timestamp::Max)
        .def_static("Completed", &Timestamp::Completed)
        .def("nanoseconds", &Timestamp::nanoseconds)
        .def("Nanoseconds", &Timestamp::nanoseconds)
        .def("seconds", &Timestamp::seconds)
        .def("Seconds", &Timestamp::seconds)
        .def("microseconds", &Timestamp::microseconds)
        .def("milliseconds", &Timestamp::milliseconds)
        .def("IsSpecial", &Timestamp::IsSpecial)
        .def(py::self == py::self)
        .def(py::self != py::self)
        .def(py::self < py::self)
        .def(py::self <= py::self)
        .def(py::self > py::self)
        .def(py::self >= py::self)
        .def("__add__", [](const Timestamp& t, int64_t ns) { return t + ns; })
        .def("__sub__", [](const Timestamp& t, int64_t ns) { return t - ns; })
        .def("__sub__", [](const Timestamp& t1, const Timestamp& t2) { return t1 - t2; })
        .def("__repr__", [](const Timestamp& t) -> std::string {
            if (t == Timestamp::Unset()) return "<Timestamp: Unset>";
            if (t == Timestamp::Min()) return "<Timestamp: Min>";
            if (t == Timestamp::Max()) return "<Timestamp: Max>";
            if (t == Timestamp::Completed()) return "<Timestamp: Completed>";
            return "<Timestamp: " + std::to_string(t.nanoseconds()) + " ns (" +
                   std::to_string(t.seconds()) + " s)>";
        });

    // ---------------------------------------------------------
    // StatusCode & Status
    // ---------------------------------------------------------
    py::enum_<StatusCode>(m, "StatusCode")
        .value("Ok", StatusCode::kOk)
        .value("Cancelled", StatusCode::kCancelled)
        .value("Unknown", StatusCode::kUnknown)
        .value("InvalidArgument", StatusCode::kInvalidArgument)
        .value("DeadlineExceeded", StatusCode::kDeadlineExceeded)
        .value("NotFound", StatusCode::kNotFound)
        .value("AlreadyExists", StatusCode::kAlreadyExists)
        .value("PermissionDenied", StatusCode::kPermissionDenied)
        .value("ResourceExhausted", StatusCode::kResourceExhausted)
        .value("FailedPrecondition", StatusCode::kFailedPrecondition)
        .value("Aborted", StatusCode::kAborted)
        .value("OutOfRange", StatusCode::kOutOfRange)
        .value("Unimplemented", StatusCode::kUnimplemented)
        .value("Internal", StatusCode::kInternal)
        .value("Unavailable", StatusCode::kUnavailable)
        .value("DataLoss", StatusCode::kDataLoss)
        .export_values();

    py::class_<Status>(m, "Status")
        .def(py::init<>())
        .def(py::init<StatusCode, std::string>(), py::arg("code"), py::arg("message"))
        .def_static("Ok", &Status::Ok)
        .def_static("Cancelled", [](const std::string& message) {
            return Status(StatusCode::kCancelled, message);
        }, py::arg("message"))
        .def_static("InvalidArgument", &Status::InvalidArgument, py::arg("message"))
        .def_static("NotFound", &Status::NotFound, py::arg("message"))
        .def_static("AlreadyExists", &Status::AlreadyExists, py::arg("message"))
        .def_static("FailedPrecondition", &Status::FailedPrecondition, py::arg("message"))
        .def_static("OutOfRange", &Status::OutOfRange, py::arg("message"))
        .def_static("Unavailable", &Status::Unavailable, py::arg("message"))
        .def_static("Internal", &Status::Internal, py::arg("message"))
        .def("ok", &Status::ok)
        .def("code", &Status::code)
        .def("message", &Status::message)
        .def("ToString", &Status::ToString)
        .def("__bool__", [](const Status& s) { return s.ok(); })
        .def("__repr__", [](const Status& s) { return "<Status: " + s.ToString() + ">"; });

    // ---------------------------------------------------------
    // OverflowPolicy
    // ---------------------------------------------------------
    py::enum_<OverflowPolicy>(m, "OverflowPolicy")
        .value("DropOldest", OverflowPolicy::kDropOldest)
        .value("DropNewest", OverflowPolicy::kDropNewest)
        .value("Block", OverflowPolicy::kBlock)
        .export_values();

    // ---------------------------------------------------------
    // Packet
    // ---------------------------------------------------------
    py::class_<Packet>(m, "Packet")
        .def(py::init<>())
        .def_static("MakeEmpty", &Packet::MakeEmpty, py::arg("ts") = Timestamp::Unset())
        .def_static("MakeInt", [](int value, Timestamp ts) {
            return Packet::MakeCopy<int>(value, ts);
        }, py::arg("value"), py::arg("ts") = Timestamp::Unset())
        .def_static("MakeFloat", [](double value, Timestamp ts) {
            return Packet::MakeCopy<double>(value, ts);
        }, py::arg("value"), py::arg("ts") = Timestamp::Unset())
        .def_static("MakeString", [](const std::string& value, Timestamp ts) {
            return Packet::MakeCopy<std::string>(value, ts);
        }, py::arg("value"), py::arg("ts") = Timestamp::Unset())
        .def_static("MakeBool", [](bool value, Timestamp ts) {
            return Packet::MakeCopy<bool>(value, ts);
        }, py::arg("value"), py::arg("ts") = Timestamp::Unset())
        .def_static("Make", [](py::handle obj, Timestamp ts) -> Packet {
            if (obj.is_none()) {
                return Packet::MakeEmpty(ts);
            }
            if (py::isinstance<py::bool_>(obj)) {
                return Packet::MakeCopy<bool>(obj.cast<bool>(), ts);
            }
            if (py::isinstance<py::int_>(obj)) {
                return Packet::MakeCopy<int>(obj.cast<int>(), ts);
            }
            if (py::isinstance<py::float_>(obj)) {
                return Packet::MakeCopy<double>(obj.cast<double>(), ts);
            }
            if (py::isinstance<py::str>(obj)) {
                return Packet::MakeCopy<std::string>(obj.cast<std::string>(), ts);
            }
            throw std::invalid_argument("Unsupported type for Packet::Make in Python");
        }, py::arg("obj"), py::arg("ts") = Timestamp::Unset())
        .def("IsEmpty", &Packet::IsEmpty)
        .def("GetTimestamp", &Packet::GetTimestamp)
        .def("AtTimestamp", &Packet::AtTimestamp, py::arg("new_ts"))
        .def("ValidateTypeInt", &Packet::ValidateType<int>)
        .def("ValidateTypeFloat", &Packet::ValidateType<double>)
        .def("ValidateTypeString", &Packet::ValidateType<std::string>)
        .def("ValidateTypeBool", &Packet::ValidateType<bool>)
        .def("as_int", [](const Packet& p) { return p.Get<int>(); })
        .def("as_float", [](const Packet& p) { return p.Get<double>(); })
        .def("as_string", [](const Packet& p) { return p.Get<std::string>(); })
        .def("as_bool", [](const Packet& p) { return p.Get<bool>(); })
        .def("get", [](const Packet& p) -> py::object {
            if (p.IsEmpty()) return py::none();
            if (p.ValidateType<bool>()) return py::cast(p.Get<bool>());
            if (p.ValidateType<int>()) return py::cast(p.Get<int>());
            if (p.ValidateType<double>()) return py::cast(p.Get<double>());
            if (p.ValidateType<std::string>()) return py::cast(p.Get<std::string>());
            throw std::runtime_error("Unsupported packet payload type for python extraction");
        })
        .def("type_name", [](const Packet& p) {
            if (p.IsEmpty()) return std::string("Empty");
            if (p.ValidateType<bool>()) return std::string("bool");
            if (p.ValidateType<int>()) return std::string("int");
            if (p.ValidateType<double>()) return std::string("double");
            if (p.ValidateType<std::string>()) return std::string("string");
            return std::string(p.RawTypeInfo() ? p.RawTypeInfo()->name() : "unknown");
        })
        .def("__repr__", [](const Packet& p) {
            std::string s = "<Packet: timestamp=" + std::to_string(p.GetTimestamp().nanoseconds()) + " ns, ";
            if (p.IsEmpty()) {
                s += "empty>";
            } else if (p.ValidateType<bool>()) {
                s += "bool=" + std::string(p.Get<bool>() ? "True" : "False") + ">";
            } else if (p.ValidateType<int>()) {
                s += "int=" + std::to_string(p.Get<int>()) + ">";
            } else if (p.ValidateType<double>()) {
                s += "double=" + std::to_string(p.Get<double>()) + ">";
            } else if (p.ValidateType<std::string>()) {
                s += "string='" + p.Get<std::string>() + "'>";
            } else {
                s += "type=" + std::string(p.RawTypeInfo() ? p.RawTypeInfo()->name() : "unknown") + ">";
            }
            return s;
        });

    // ---------------------------------------------------------
    // InputStreamHandler Hierarchy
    // ---------------------------------------------------------
    py::class_<PyHandler, std::shared_ptr<PyHandler>>(m, "InputStreamHandler");

    py::class_<PyPassThroughHandler, PyHandler, std::shared_ptr<PyPassThroughHandler>>(m, "PassThroughHandler")
        .def(py::init<>());

    py::class_<PyExactTimeSyncHandler, PyHandler, std::shared_ptr<PyExactTimeSyncHandler>>(m, "ExactTimeSyncHandler")
        .def(py::init<>());

    py::class_<PyApproximateTimeSyncHandler, PyHandler, std::shared_ptr<PyApproximateTimeSyncHandler>>(m, "ApproximateTimeSyncHandler")
        .def(py::init<int64_t>(), py::arg("slop_ns"))
        .def_static("FromMilliseconds", [](int64_t ms) {
            return std::make_shared<PyApproximateTimeSyncHandler>(ms * 1'000'000LL);
        }, py::arg("ms"))
        .def("GetSlopNs", &PyApproximateTimeSyncHandler::GetSlopNs);

    py::class_<PyLatestOnlyHandler, PyHandler, std::shared_ptr<PyLatestOnlyHandler>>(m, "LatestOnlyHandler")
        .def(py::init<std::string, bool>(), py::arg("trigger_tag"), py::arg("require_all_auxiliary") = false)
        .def("GetTriggerTag", &PyLatestOnlyHandler::GetTriggerTag);

    // ---------------------------------------------------------
    // CalculatorContract
    // ---------------------------------------------------------
    py::class_<CalculatorContract>(m, "CalculatorContract")
        .def(py::init<>())
        .def("AddAnyInput", &CalculatorContract::AddAnyInput, py::arg("tag"), py::arg("optional") = false)
        .def("AddAnyOutput", &CalculatorContract::AddAnyOutput, py::arg("tag"))
        .def("AddAnySidePacket", &CalculatorContract::AddAnySidePacket, py::arg("tag"), py::arg("optional") = false)
        .def("AddInputInt", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddInput<int>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddInputFloat", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddInput<double>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddInputString", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddInput<std::string>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddInputBool", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddInput<bool>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddOutputInt", [](CalculatorContract& c, const std::string& tag) {
            return c.AddOutput<int>(tag);
        }, py::arg("tag"))
        .def("AddOutputFloat", [](CalculatorContract& c, const std::string& tag) {
            return c.AddOutput<double>(tag);
        }, py::arg("tag"))
        .def("AddOutputString", [](CalculatorContract& c, const std::string& tag) {
            return c.AddOutput<std::string>(tag);
        }, py::arg("tag"))
        .def("AddOutputBool", [](CalculatorContract& c, const std::string& tag) {
            return c.AddOutput<bool>(tag);
        }, py::arg("tag"))
        .def("AddSidePacketInt", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddSidePacket<int>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddSidePacketFloat", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddSidePacket<double>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddSidePacketString", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddSidePacket<std::string>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("AddSidePacketBool", [](CalculatorContract& c, const std::string& tag, bool opt) {
            return c.AddSidePacket<bool>(tag, opt);
        }, py::arg("tag"), py::arg("optional") = false)
        .def("HasInput", &CalculatorContract::HasInput, py::arg("tag"))
        .def("HasOutput", &CalculatorContract::HasOutput, py::arg("tag"))
        .def("HasSidePacket", &CalculatorContract::HasSidePacket, py::arg("tag"));

    // ---------------------------------------------------------
    // CalculatorContext
    // ---------------------------------------------------------
    py::class_<CalculatorContext>(m, "CalculatorContext")
        .def("HasInput", &CalculatorContext::HasInput, py::arg("tag"))
        .def("Input", &CalculatorContext::Input, py::arg("tag"), py::return_value_policy::reference)
        .def("HasSidePacket", &CalculatorContext::HasSidePacket, py::arg("tag"))
        .def("SidePacket", &CalculatorContext::SidePacket, py::arg("tag"), py::return_value_policy::reference)
        .def("Output", &CalculatorContext::Output, py::arg("tag"), py::arg("packet"))
        .def("InputTimestamp", &CalculatorContext::InputTimestamp);
}

} // namespace robotpipe::python
