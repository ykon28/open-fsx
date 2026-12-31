#pragma once
#include "../AircraftTuning.hpp"

namespace openfsx::aircraft::Piper_J3Cub {
inline constexpr AircraftTuning kTuning = {
    "Piper_J3Cub", "J3Cub", "KAP140",
    1.04, 0.92, 1.08, 0.45,
    false, false
};
} // namespace openfsx::aircraft::Piper_J3Cub
