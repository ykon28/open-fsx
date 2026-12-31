// Common per-aircraft flight-model & autopilot tuning descriptor.
// Each aircraft folder under src/aircraft/<FSX_SimObjects_Folder>/ defines its
// own tuning.hpp matching H:\SteamLibrary\steamapps\common\FSX\SimObjects\Airplanes\.
#pragma once

namespace openfsx::aircraft {

struct AircraftTuning {
    const char* fsxFolder;              // Exact folder name in SimObjects/Airplanes
    const char* jsbModel;               // JSBSim base model name
    const char* apProfileName;          // e.g. "B737_800", "A321", "B747_400", "CRJ_700", "Lear45", "KAP140"
    double elevatorEffectiveness = 1.0;
    double aileronEffectiveness  = 1.0;
    double rudderEffectiveness   = 1.0;
    double fuelScale             = 1.0;
    bool   hasMcdu               = false;
    bool   hasCdu3dOverlay       = false;
};

} // namespace openfsx::aircraft
