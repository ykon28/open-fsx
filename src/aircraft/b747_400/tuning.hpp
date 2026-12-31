#pragma once
#include "../AircraftTuning.hpp"

namespace openfsx::aircraft::b747_400 {
inline constexpr AircraftTuning kTuning = {
    "b747_400", "B747", "B747_400",
    0.80, 0.78, 0.82, 2.15,
    true, false
};
} // namespace openfsx::aircraft::b747_400
