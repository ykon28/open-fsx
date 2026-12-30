// Aircraft-specific autopilot / AFDS capability profiles extending the native
// 64-bit B737-800 AFDS architecture across the default FSX fleet.
#pragma once

#include <cstdint>

namespace openfsx::afds {

enum class AircraftAPType : uint8_t {
    B737_800 = 0, // Single-CMD autoland, A/T N1/SPD, 400 ft AGL floor, 25 deg bank
    A321,         // Managed/selected style, A/T, autoland, 100 ft AGL floor, 25 deg bank
    B747_400,     // Heavy jet, A/T, autoland, 200 ft AGL floor, 25 deg bank
    CRJ_700,      // Regional jet, no default A/T, no autoland, 200 ft AGL floor
    Lear45,       // Light bizjet, no default A/T, no autoland, 200 ft AGL floor
    KAP140        // Bendix/King KAP 140 GA AP (C172, Baron, Mooney, Beaver, Maule)
};

struct AutopilotProfile {
    AircraftAPType type               = AircraftAPType::B737_800;
    const char*    name               = "B737-800 AFDS";
    double         minCmdAgLFt        = 400.0;
    double         defaultBankLimitDeg = 25.0;
    double         defaultClimbVsFpm  = 2100.0;
    double         defaultDescVsFpm   = 2000.0;
    double         minIasKt           = 100.0;
    double         maxIasKt           = 340.0;
    double         maxAltFt           = 50000.0;
    double         maxVsFpm           = 6000.0;
    double         minVsFpm           = -7900.0;
    bool           hasAutothrottle    = true;
    bool           hasAutoland        = true;
    bool           hasMachMode        = true;
    bool           hasCws             = true;
    bool           hasFdSwitch        = true;
};

inline AutopilotProfile makeAutopilotProfile(AircraftAPType type) {
    AutopilotProfile p;
    p.type = type;
    switch (type) {
    case AircraftAPType::B737_800:
        p.name = "B737-800 AFDS";
        p.minCmdAgLFt = 400.0;
        p.defaultBankLimitDeg = 25.0;
        p.defaultClimbVsFpm = 2100.0;
        p.defaultDescVsFpm = 2000.0;
        p.minIasKt = 100.0; p.maxIasKt = 340.0;
        p.maxAltFt = 50000.0;
        p.hasAutothrottle = true;
        p.hasAutoland = true;
        p.hasMachMode = true;
        p.hasCws = true;
        p.hasFdSwitch = true;
        break;
    case AircraftAPType::A321:
        p.name = "A321 FMGC/FCU";
        p.minCmdAgLFt = 100.0;
        p.defaultBankLimitDeg = 25.0;
        p.defaultClimbVsFpm = 2200.0;
        p.defaultDescVsFpm = 2000.0;
        p.minIasKt = 100.0; p.maxIasKt = 350.0;
        p.maxAltFt = 49000.0;
        p.hasAutothrottle = true;
        p.hasAutoland = true;
        p.hasMachMode = true;
        p.hasCws = false;
        p.hasFdSwitch = true;
        break;
    case AircraftAPType::B747_400:
        p.name = "B747-400 AFDS";
        p.minCmdAgLFt = 200.0;
        p.defaultBankLimitDeg = 25.0;
        p.defaultClimbVsFpm = 2000.0;
        p.defaultDescVsFpm = 1800.0;
        p.minIasKt = 100.0; p.maxIasKt = 365.0;
        p.maxAltFt = 45000.0;
        p.hasAutothrottle = true;
        p.hasAutoland = true;
        p.hasMachMode = true;
        p.hasCws = true;
        p.hasFdSwitch = true;
        break;
    case AircraftAPType::CRJ_700:
        p.name = "CRJ-700 Collins FCS";
        p.minCmdAgLFt = 200.0;
        p.defaultBankLimitDeg = 25.0;
        p.defaultClimbVsFpm = 2000.0;
        p.defaultDescVsFpm = 1800.0;
        p.minIasKt = 100.0; p.maxIasKt = 335.0;
        p.maxAltFt = 41000.0;
        p.hasAutothrottle = false;
        p.hasAutoland = false;
        p.hasMachMode = true;
        p.hasCws = false;
        p.hasFdSwitch = true;
        break;
    case AircraftAPType::Lear45:
        p.name = "Lear45 Primus 1000";
        p.minCmdAgLFt = 200.0;
        p.defaultBankLimitDeg = 25.0;
        p.defaultClimbVsFpm = 2800.0;
        p.defaultDescVsFpm = 2200.0;
        p.minIasKt = 100.0; p.maxIasKt = 330.0;
        p.maxAltFt = 51000.0;
        p.hasAutothrottle = false;
        p.hasAutoland = false;
        p.hasMachMode = true;
        p.hasCws = false;
        p.hasFdSwitch = true;
        break;
    case AircraftAPType::KAP140:
        p.name = "Bendix/King KAP 140";
        p.minCmdAgLFt = 200.0;
        p.defaultBankLimitDeg = 20.0;
        p.defaultClimbVsFpm = 700.0;
        p.defaultDescVsFpm = 500.0;
        p.minIasKt = 55.0; p.maxIasKt = 200.0;
        p.maxAltFt = 25000.0;
        p.maxVsFpm = 2000.0;
        p.minVsFpm = -2000.0;
        p.hasAutothrottle = false;
        p.hasAutoland = false;
        p.hasMachMode = false;
        p.hasCws = false;
        p.hasFdSwitch = false; // KAP 140 operates directly on AP engage
        break;
    }
    return p;
}

} // namespace openfsx::afds
