#pragma once
#include "../AircraftTuning.hpp"

namespace openfsx::aircraft::Airbus_A321 {
inline constexpr AircraftTuning kTuning = {
    "Airbus_A321", "A320", "A321",
    0.88, 0.92, 0.88, 0.96,
    true, false
};
} // namespace openfsx::aircraft::Airbus_A321
