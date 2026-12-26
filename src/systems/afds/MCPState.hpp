// Hardware/Input state & FMA telemetry contract strictly matching the
// default FSX Boeing 737-800 MCP (B737_800!autopilot / B737_800_interior.mdl).
#pragma once

#include <cstdint>

namespace openfsx::afds {

// ---------------------------------------------------------------------------
// FMA / FCC Mode Enums (includes optional non-MCP modes for future FMS/binds)
// ---------------------------------------------------------------------------
enum class ATMode : uint8_t {
    NONE = 0,
    N1,
    MCP_SPD,
    RETARD,
    ARM,
    THR_HLD
};

enum class RollMode : uint8_t {
    NONE = 0,
    HDG_SEL,
    VOR_LOC,
    LNAV,
    CWS_R,
    ROLLOUT
};

enum class PitchMode : uint8_t {
    NONE = 0,
    TOGA,
    MCP_SPD,
    VS,
    ALT_ACQ,
    ALT_HLD,
    GS,
    FLARE,
    CWS_P,
    LVL_CHG, // Optional internal non-MCP mode
    VNAV     // Optional internal non-MCP mode
};

enum class APStatus : uint8_t {
    OFF = 0,
    FD,
    CMD,
    SINGLE_CH,
    LAND_2,
    LAND_3,
    CWS_P,
    CWS_R
};

// Bitmask for the 9 FSX MCP pushbuttons + A/T ARM LED
namespace MCPLight {
    constexpr uint32_t NONE     = 0u;
    constexpr uint32_t N1       = 1u << 0;
    constexpr uint32_t SPEED    = 1u << 1;
    constexpr uint32_t HDG_SEL  = 1u << 2;
    constexpr uint32_t VOR_LOC  = 1u << 3;
    constexpr uint32_t APP      = 1u << 4;
    constexpr uint32_t ALT_HLD  = 1u << 5;
    constexpr uint32_t VS       = 1u << 6;
    constexpr uint32_t CMD      = 1u << 7;
    constexpr uint32_t AT_ARM   = 1u << 8;
    // C/O is unlit momentary (no LED bit)
}

// Formatted values + blanking flags for the 5 FSX 7-segment displays
struct MCPDisplays {
    int    courseDeg   = 340;
    bool   courseBlank = false;

    bool   isMachMode  = false;
    double iasMachVal  = 250.0; // knots when !isMachMode, Mach (0.60..0.82) when isMachMode
    bool   spdBlank    = false;

    int    headingDeg   = 360;
    bool   headingBlank = false;

    int    altitudeFt    = 10000;
    bool   altitudeBlank = false;

    int    vsFpm   = 0;
    bool   vsBlank = true; // Blank unless V/S mode is active
};

// Exact FSX B737-800 MCP physical hardware state (no non-FSX controls)
struct MCPState {
    // 5 Rotary Knobs / Thumbwheel set values
    int    courseDeg   = 340;   // 0..359
    double iasTargetKt = 250.0; // 100..340 kt
    double machTarget  = 0.74;  // 0.60..0.82 M
    bool   machMode    = false; // toggled by C/O pushbutton
    int    headingDeg  = 360;   // 0..359
    int    altitudeFt  = 10000; // 0..50000, 100 ft steps
    int    vsTargetFpm = 0;     // -7900..+6000

    // 2 Toggle Switches
    bool fdSwitch    = true;  // Single-pilot master Flight Director
    bool atArmSwitch = false; // Autothrottle ARM/OFF

    // External main-panel NAV/GPS switch (used by VOR LOC -> LNAV adaptation)
    bool navGpsIsGps = false;

    // Backlight bitmask (MCPLight::*) driven by mode_is_deselectable philosophy
    uint32_t lights = MCPLight::NONE;

    // Formatted 5 7-segment displays
    MCPDisplays displays;
};

// Published every simulation tick for the 64-bit PFD & MCP renderer
struct FMAState {
    ATMode    at_mode_active     = ATMode::NONE;
    RollMode  roll_mode_active   = RollMode::NONE;
    RollMode  roll_mode_armed    = RollMode::NONE;
    PitchMode pitch_mode_active  = PitchMode::NONE;
    PitchMode pitch_mode_armed   = PitchMode::NONE;
    APStatus  ap_status          = APStatus::OFF;

    uint32_t    mcp_lights = MCPLight::NONE;
    MCPDisplays mcp_displays;

    bool   ap_disengage_warning = false; // Flashing red A/P disconnect + cavalry charge until ack
    double fd_pitch_cmd_deg     = 0.0;
    double fd_bank_cmd_deg      = 0.0;
};

// Simulation inputs passed to AFDSController::update()
struct AFDSSimInputs {
    double dt = 0.016; // Fixed simulation timestep (seconds)

    double indicatedAltFt   = 0.0;
    double radioAltFt       = 0.0;
    double airspeedKts      = 0.0;
    double mach             = 0.0;
    double headingDeg       = 0.0;
    double pitchDeg         = 0.0;
    double bankDeg          = 0.0;
    double vsFpm            = 0.0;
    double n1Pct            = 24.0;
    double n1ClimbLimitPct  = 90.0;

    bool   onGround         = true;
    bool   hasPower         = true; // Battery + avionics bus

    // Manual yoke inputs (-1..+1)
    double yokePitch = 0.0;
    double yokeRoll  = 0.0;

    // Radio navigation inputs
    double nav1FreqMhz      = 110.30;
    double nav2FreqMhz      = 110.30;
    bool   nav1HasSignal    = false;
    bool   nav1IsIls        = false;
    bool   nav1HasGs        = false;
    double nav1CdiNorm      = 0.0;  // -1..+1
    double nav1GsNorm       = 0.0;  // -1..+1 (+ = glideslope above aircraft / fly up)
    double gpsDesiredTrkDeg = 0.0;
    double gpsXteNm         = 0.0;
    bool   gpsHasActiveLeg  = false;
};

// Double-precision servo commands produced by the 64-bit flight control PIDs
struct AFDSOutputs {
    bool   applyServos     = false; // True only when CMD is active
    bool   applyThrottle   = false; // True when A/T is actively commanding thrust
    double elevatorCmd     = 0.0;   // -0.5..+0.5 (+ = pull back / nose up)
    double aileronCmd      = 0.0;   // -0.75..+0.75 (+ = roll right)
    double stabTrimCmd     = 0.0;   // -1.0..+1.0
    double throttleCmd     = 0.0;   // 0.0..1.0
    double fdPitchTargetDeg = 0.0;
    double fdBankTargetDeg  = 0.0;
};

} // namespace openfsx::afds
