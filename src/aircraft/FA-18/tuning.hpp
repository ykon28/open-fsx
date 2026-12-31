#pragma once
#include "../AircraftTuning.hpp"

namespace openfsx::aircraft::FA_18 {
inline constexpr AircraftTuning kTuning = {
    "FA-18", "f15", "KAP140",
    1.25, 1.30, 1.10, 1.95,
    false, false
};
} // namespace openfsx::aircraft::FA_18
