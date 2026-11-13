#pragma once

#include <string>

namespace robotpipe::skills {

struct BoundingBox {
    double x{0.0};          // Center X in pixels
    double y{0.0};          // Center Y in pixels
    double width{50.0};     // Width in pixels
    double height{50.0};    // Height in pixels
    double confidence{1.0};
    std::string label{"object"};
};

} // namespace robotpipe::skills
