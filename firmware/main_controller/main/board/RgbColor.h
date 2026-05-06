#pragma once

#include <cstdint>

struct RgbColor {
    uint8_t red {0};
    uint8_t green {0};
    uint8_t blue {0};
};

constexpr bool operator==(const RgbColor& lhs, const RgbColor& rhs) {
    return lhs.red == rhs.red && lhs.green == rhs.green && lhs.blue == rhs.blue;
}

constexpr bool operator!=(const RgbColor& lhs, const RgbColor& rhs) {
    return !(lhs == rhs);
}
