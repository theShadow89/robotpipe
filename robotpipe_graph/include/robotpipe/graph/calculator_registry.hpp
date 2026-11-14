#pragma once

#include "robotpipe/core/calculator.hpp"
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <mutex>
#include <vector>

namespace robotpipe::graph {

class CalculatorRegistry {
public:
    using FactoryFunc = std::function<std::unique_ptr<core::Calculator>()>;

    static CalculatorRegistry& Instance() {
        static CalculatorRegistry instance;
        return instance;
    }

    bool Register(const std::string& name, FactoryFunc factory) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (factories_.contains(name)) {
            return false;
        }
        factories_[name] = std::move(factory);
        return true;
    }

    [[nodiscard]] bool Has(const std::string& name) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return factories_.contains(name);
    }

    [[nodiscard]] std::unique_ptr<core::Calculator> Create(const std::string& name) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = factories_.find(name);
        if (it != factories_.end()) {
            return it->second();
        }
        return nullptr;
    }

    [[nodiscard]] std::vector<std::string> GetRegisteredNames() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> names;
        names.reserve(factories_.size());
        for (const auto& [name, _] : factories_) {
            names.push_back(name);
        }
        return names;
    }

    void Clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        factories_.clear();
    }

private:
    CalculatorRegistry() = default;
    ~CalculatorRegistry() = default;
    CalculatorRegistry(const CalculatorRegistry&) = delete;
    CalculatorRegistry& operator=(const CalculatorRegistry&) = delete;

    mutable std::mutex mutex_;
    std::unordered_map<std::string, FactoryFunc> factories_;
};

void RegisterCoreCalculators();

#define ROBOTPIPE_REGISTER_CALCULATOR(name, CalculatorClass) \
    namespace { \
    const bool _registered_##CalculatorClass = \
        ::robotpipe::graph::CalculatorRegistry::Instance().Register( \
            name, []() -> std::unique_ptr<::robotpipe::core::Calculator> { \
                return std::make_unique<CalculatorClass>(); \
            }); \
    }

} // namespace robotpipe::graph
