#pragma once
#include "../AircraftTuning.hpp"

namespace openfsx::aircraft::B737_800 {
inline constexpr AircraftTuning kTuning = {
    "B737_800", "737", "B737_800",
    0.92, 0.95, 0.90, 1.08,
    true,  // 2D MCDU (Ctrl+P)
    true   // Live transparent 3D CDU display quads
};
} // namespace openfsx::aircraft::B737_800
