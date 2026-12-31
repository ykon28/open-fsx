// Central registry of per-aircraft tuning configs under src/aircraft/<FSX_Folder>/.
#pragma once

#include <cstring>

#include "AircraftTuning.hpp"
#include "Airbus_A321/tuning.hpp"
#include "B737_800/tuning.hpp"
#include "Bombardier_CRJ_700/tuning.hpp"
#include "C172/tuning.hpp"
#include "FA-18/tuning.hpp"
#include "Lear45/tuning.hpp"
#include "Piper_J3Cub/tuning.hpp"
#include "b747_400/tuning.hpp"
#include "beech_baron_58/tuning.hpp"

namespace openfsx::aircraft {

inline const AircraftTuning* const kAllAircraft[] = {
    &B737_800::kTuning,
    &C172::kTuning,
    &Airbus_A321::kTuning,
    &b747_400::kTuning,
    &Bombardier_CRJ_700::kTuning,
    &Lear45::kTuning,
    &FA_18::kTuning,
    &beech_baron_58::kTuning,
    &Piper_J3Cub::kTuning,
};

inline const AircraftTuning* findByJsbModel(const char* jsbModel) {
    if (!jsbModel) return nullptr;
    for (const AircraftTuning* t : kAllAircraft) {
        if (std::strcmp(t->jsbModel, jsbModel) == 0) return t;
    }
    return nullptr;
}

inline const AircraftTuning* findByFsxFolder(const char* folder) {
    if (!folder) return nullptr;
    for (const AircraftTuning* t : kAllAircraft) {
        if (_stricmp(t->fsxFolder, folder) == 0) return t;
    }
    return nullptr;
}

} // namespace openfsx::aircraft
