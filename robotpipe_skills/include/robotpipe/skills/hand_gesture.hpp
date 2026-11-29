#pragma once

#include <string>

namespace robotpipe::skills {

enum class GestureType {
    kNone = 0,
    kFist,
    kOpenPalm,
    kPointLeft,
    kPointRight,
    kVictory
};

inline std::string GestureToString(GestureType type) {
    switch (type) {
        case GestureType::kFist: return "FIST";
        case GestureType::kOpenPalm: return "OPEN_PALM";
        case GestureType::kPointLeft: return "POINT_LEFT";
        case GestureType::kPointRight: return "POINT_RIGHT";
        case GestureType::kVictory: return "VICTORY";
        case GestureType::kNone:
        default: return "NONE";
    }
}

struct HandGesture {
    GestureType type{GestureType::kNone};
    double confidence{0.0};
    double center_x{0.0};
    double center_y{0.0};
    int finger_count{0};
};

} // namespace robotpipe::skills
