// Boeing 737-800 NG FCC / AFDS State Machine strictly scoped to the
// default FSX B737-800 MCP hardware inventory.
#pragma once

#include "AutopilotProfiles.hpp"
#include "FlightPID.hpp"
#include "MCPState.hpp"

namespace openfsx::afds {

class AFDSController {
public:
    AFDSController() = default;

    // --- Physical FSX MCP Toggle Switches (2) ---
    void setFlightDirector(bool on);
    void setAtArm(bool on);
    void setNavGpsSwitch(bool isGps);

    // --- Physical FSX MCP Pushbuttons (9) ---
    void pressChangeover(); // C/O (IAS <-> Mach)
    void pressN1();
    void pressSpeed();
    void pressHdgSel();
    void pressVorLoc();
    void pressApp();
    void pressAltHld(double currentIndicatedAltFt);
    void pressVS(double currentVsFpm);
    bool pressCmd(const AFDSSimInputs& in); // Returns true if CMD state changed as requested
    void disconnectAP();                    // Yoke AP disengage button / keybind
    void acknowledgeDisengageWarning();

    // --- Optional Internal FCC Modes (non-MCP; for FMS/keybind use) ---
    void commandLvlChg();
    void commandLnav();
    void commandVnav();
    void commandToga();
    void pressSpdIntv();
    void pressAltIntv();
    double cycleBankLimit(); // Cycles 10 -> 15 -> 20 -> 25 -> 30 deg
    void setN1LimitPct(double pct);
    double n1LimitPct() const { return m_n1LimitPct; }
    bool isSpdIntvActive() const { return m_spdIntvActive; }
    bool isAltIntvActive() const { return m_altIntvActive; }
    double bankLimitDeg() const { return m_defaultBankLimitDeg; }

    // --- Physical FSX MCP Rotary Knobs & Thumbwheel (5) ---
    void adjustCourse(int deltaDeg);
    void adjustSpeed(double delta); // knots in IAS mode, Mach in Mach mode
    void adjustHeading(int deltaDeg);
    void adjustAltitude(int deltaFt); // snapped to 100 ft increments
    void adjustVS(int deltaFpm, double currentVsFpm);

    // Fixed-timestep 64-bit simulation update
    AFDSOutputs update(const AFDSSimInputs& in, double currentThrottle);

    // Accessors for UI, cockpit bindings, and unit tests
    const MCPState& mcp() const { return m_mcp; }
    const FMAState& fma() const { return m_fma; }
    double heldAltitudeFt() const { return m_heldAltitudeFt; }
    bool isCmdEngaged() const { return m_cmdEngaged; }
    bool isAppArmed() const { return m_appArmed; }
    bool isDisengageWarningActive() const { return m_disengageWarning; }
    void setDefaultBankLimitDeg(double deg) { m_defaultBankLimitDeg = deg; }
    void setProfile(AircraftAPType type);
    const AutopilotProfile& profile() const { return m_profile; }

    // Inject live FMS/fs9gps LNAV/VNAV guidance targets into the AFDS
    struct RouteGuidance {
        bool   hasActiveLeg    = false;
        double desiredTrackDeg = 0.0;
        double xteNm           = 0.0;
        int    targetAltFt     = 0;
        int    targetVsFpm     = 0;
        int    targetSpeedKts  = 0;
        bool   handOffToApp    = false;
    };
    void applyRouteGuidance(const RouteGuidance& g);

    // Internal test access
    const FlightPID& pid() const { return m_pid; }

private:
    void resetPidOnModeChange(const AFDSSimInputs& in);
    void updateLightsAndDisplays();
    static double iasToMach(double iasKts, double altFt);
    static double machToIas(double mach, double altFt);

    MCPState         m_mcp;
    FMAState         m_fma;
    FlightPID        m_pid;
    AutopilotProfile m_profile;
    RouteGuidance    m_routeGuidance;

    bool   m_cmdEngaged        = false;
    bool   m_appArmed          = false;
    bool   m_disengageWarning  = false;
    bool   m_cwsPitch          = false;
    bool   m_cwsRoll           = false;
    double m_heldAltitudeFt    = 10000.0;
    double m_cwsHoldPitchDeg   = 0.0;
    double m_cwsHoldBankDeg    = 0.0;
    double m_defaultBankLimitDeg = 25.0;
    double m_n1LimitPct          = 90.0;
    bool   m_spdIntvActive       = false;
    bool   m_altIntvActive       = false;

    // Single-CMD Autoland state (adapted for FSX single CMD/FD/COURSE)
    bool   m_autolandArmed       = false;
    double m_autolandSelfTestSec = 0.0;
    bool   m_autolandActive      = false;
    bool   m_flareActive         = false;
    bool   m_retardActive        = false;

    // Mode change tracking for PID integrator reset
    bool      m_prevCmdEngaged = false;
    PitchMode m_prevPitchMode  = PitchMode::NONE;
    RollMode  m_prevRollMode   = RollMode::NONE;
};

} // namespace openfsx::afds
