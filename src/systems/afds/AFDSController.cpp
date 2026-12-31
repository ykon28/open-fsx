#include "AFDSController.hpp"

#include <cmath>

namespace openfsx::afds {

namespace {
constexpr double clampd(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
constexpr int clampi(int v, int lo, int hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
double wrap360(double deg) {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}
double wrap180(double deg) {
    double r = std::fmod(deg + 180.0, 360.0);
    if (r < 0.0) r += 360.0;
    return r - 180.0;
}
} // namespace

double AFDSController::iasToMach(double iasKts, double altFt) {
    // Smooth standard-atmosphere approximation for crossover conversion
    const double altRatio = clampd(altFt / 36000.0, 0.0, 1.2);
    const double aKts = 661.47 - altRatio * 88.0;
    return clampd(iasKts / aKts, 0.60, 0.82);
}

double AFDSController::machToIas(double mach, double altFt) {
    const double altRatio = clampd(altFt / 36000.0, 0.0, 1.2);
    const double aKts = 661.47 - altRatio * 88.0;
    return clampd(mach * aKts, 100.0, 340.0);
}

void AFDSController::setFlightDirector(bool on) {
    m_mcp.fdSwitch = on;
    if (!on && !m_cmdEngaged) {
        m_fma.roll_mode_active = RollMode::NONE;
        m_fma.roll_mode_armed  = RollMode::NONE;
        m_fma.pitch_mode_active = PitchMode::NONE;
        m_fma.pitch_mode_armed  = PitchMode::NONE;
        m_appArmed = false;
        m_autolandArmed = false;
        m_autolandActive = false;
        m_flareActive = false;
        m_mcp.displays.vsBlank = true;
    }
    updateLightsAndDisplays();
}

void AFDSController::setProfile(AircraftAPType type) {
    m_profile = makeAutopilotProfile(type);
    m_defaultBankLimitDeg = m_profile.defaultBankLimitDeg;
    if (!m_profile.hasAutothrottle) {
        m_mcp.atArmSwitch = false;
        m_fma.at_mode_active = ATMode::NONE;
    }
    if (!m_profile.hasFdSwitch) {
        m_mcp.fdSwitch = true;
    }
    updateLightsAndDisplays();
}

void AFDSController::applyRouteGuidance(const RouteGuidance& g) {
    m_routeGuidance = g;
    if (g.handOffToApp) return;
    if (m_fma.pitch_mode_active == PitchMode::VNAV && g.hasActiveLeg) {
        if (g.targetAltFt > 0) {
            m_heldAltitudeFt = static_cast<double>(g.targetAltFt);
        }
        if (g.targetSpeedKts > 0 && !m_mcp.machMode) {
            m_mcp.iasTargetKt = clampd(static_cast<double>(g.targetSpeedKts),
                                       m_profile.minIasKt, m_profile.maxIasKt);
        }
    }
}

void AFDSController::setAtArm(bool on) {
    if (!m_profile.hasAutothrottle && on) return;
    m_mcp.atArmSwitch = on;
    if (!on) {
        // Interlock: turning A/T ARM OFF immediately disengages active A/T modes
        m_fma.at_mode_active = ATMode::NONE;
        m_retardActive = false;
        m_pid.resetThrottle();
    } else if (m_fma.at_mode_active == ATMode::NONE) {
        m_fma.at_mode_active = ATMode::ARM;
    }
    updateLightsAndDisplays();
}

void AFDSController::setNavGpsSwitch(bool isGps) {
    m_mcp.navGpsIsGps = isGps;
}

void AFDSController::pressChangeover() {
    m_mcp.machMode = !m_mcp.machMode;
    if (m_mcp.machMode) {
        m_mcp.machTarget = iasToMach(m_mcp.iasTargetKt, m_heldAltitudeFt);
    } else {
        m_mcp.iasTargetKt = machToIas(m_mcp.machTarget, m_heldAltitudeFt);
    }
    updateLightsAndDisplays();
}

void AFDSController::pressN1() {
    if (!m_mcp.atArmSwitch) return; // A/T interlock
    m_fma.at_mode_active = (m_fma.at_mode_active == ATMode::N1) ? ATMode::ARM : ATMode::N1;
    m_retardActive = false;
    updateLightsAndDisplays();
}

void AFDSController::pressSpeed() {
    if (!m_mcp.atArmSwitch) return; // A/T interlock
    m_fma.at_mode_active = (m_fma.at_mode_active == ATMode::MCP_SPD) ? ATMode::ARM : ATMode::MCP_SPD;
    m_retardActive = false;
    m_pid.resetThrottle();
    updateLightsAndDisplays();
}

void AFDSController::pressHdgSel() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsRoll = false;
    m_appArmed = false;
    m_fma.roll_mode_armed = RollMode::NONE;
    m_fma.roll_mode_active = (m_fma.roll_mode_active == RollMode::HDG_SEL)
                           ? RollMode::NONE : RollMode::HDG_SEL;
    updateLightsAndDisplays();
}

void AFDSController::pressVorLoc() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsRoll = false;
    if (m_mcp.navGpsIsGps) {
        // Adapt VOR/LOC button to LNAV when cockpit NAV/GPS switch == GPS
        m_fma.roll_mode_active = (m_fma.roll_mode_active == RollMode::LNAV)
                               ? RollMode::NONE : RollMode::LNAV;
        m_fma.roll_mode_armed = RollMode::NONE;
    } else {
        if (m_fma.roll_mode_active == RollMode::VOR_LOC) {
            m_fma.roll_mode_active = RollMode::NONE;
            m_fma.roll_mode_armed  = RollMode::NONE;
        } else {
            m_fma.roll_mode_armed = RollMode::VOR_LOC;
        }
    }
    updateLightsAndDisplays();
}

void AFDSController::pressApp() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    // Toggle off only while APP is still deselectable (before both LOC + G/S capture)
    const bool bothCaptured = (m_fma.roll_mode_active == RollMode::VOR_LOC &&
                               m_fma.pitch_mode_active == PitchMode::GS);
    if (bothCaptured) return; // Exit requires TO/GA, CMD disconnect, or cycling F/D OFF

    m_appArmed = !m_appArmed;
    if (m_appArmed) {
        m_cwsRoll = false;
        m_cwsPitch = false;
        m_fma.roll_mode_armed  = RollMode::VOR_LOC;
        m_fma.pitch_mode_armed = PitchMode::GS;
    } else {
        if (m_fma.roll_mode_armed == RollMode::VOR_LOC) m_fma.roll_mode_armed = RollMode::NONE;
        if (m_fma.pitch_mode_armed == PitchMode::GS)    m_fma.pitch_mode_armed = PitchMode::NONE;
    }
    updateLightsAndDisplays();
}

void AFDSController::pressAltHld(double currentIndicatedAltFt) {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsPitch = false;
    if (m_fma.pitch_mode_active == PitchMode::ALT_HLD || m_fma.pitch_mode_active == PitchMode::ALT_ACQ) {
        m_fma.pitch_mode_active = PitchMode::NONE;
    } else {
        // FSX 737 MCP has no LVL CHG button:
        // If |mcp.altitudeFt - currentAlt| > 200 ft -> climb/descend in ALT_ACQ toward mcp.altitudeFt.
        // Otherwise hold current altitude in ALT_HLD.
        const double mcpAlt = static_cast<double>(m_mcp.altitudeFt);
        const double diff = mcpAlt - currentIndicatedAltFt;
        if (diff > 200.0) {
            m_heldAltitudeFt = mcpAlt;
            if (m_mcp.vsTargetFpm <= 0) m_mcp.vsTargetFpm = static_cast<int>(m_profile.defaultClimbVsFpm);
            m_fma.pitch_mode_active = PitchMode::ALT_ACQ;
        } else if (diff < -200.0) {
            m_heldAltitudeFt = mcpAlt;
            if (m_mcp.vsTargetFpm >= 0) m_mcp.vsTargetFpm = -static_cast<int>(m_profile.defaultDescVsFpm);
            m_fma.pitch_mode_active = PitchMode::ALT_ACQ;
        } else {
            m_heldAltitudeFt = currentIndicatedAltFt;
            m_mcp.vsTargetFpm = 0;
            m_fma.pitch_mode_active = PitchMode::ALT_HLD;
        }
        m_fma.pitch_mode_armed  = PitchMode::NONE;
        m_mcp.displays.vsBlank  = true;
    }
    updateLightsAndDisplays();
}

void AFDSController::pressVS(double currentVsFpm) {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsPitch = false;
    if (m_fma.pitch_mode_active == PitchMode::VS) {
        m_fma.pitch_mode_active = PitchMode::NONE;
        m_mcp.displays.vsBlank  = true;
    } else {
        // Initialize V/S display to current aircraft vertical speed (rounded to 100 fpm)
        int snap = static_cast<int>(std::floor(currentVsFpm / 100.0 + 0.5)) * 100;
        m_mcp.vsTargetFpm = clampi(snap, -7900, 6000);
        m_fma.pitch_mode_active = PitchMode::VS;
        m_mcp.displays.vsBlank  = false;
    }
    updateLightsAndDisplays();
}

bool AFDSController::pressCmd(const AFDSSimInputs& in) {
    if (m_cmdEngaged) {
        disconnectAP();
        return true;
    }
    // Block CMD engagement below aircraft profile AGL floor during climbout
    if (in.radioAltFt < m_profile.minCmdAgLFt) return false;
    // Reject CMD engagement outside yoke nullzone (|pitch| > 0.05 or |roll| > 0.05)
    if (std::fabs(in.yokePitch) > 0.05 || std::fabs(in.yokeRoll) > 0.05) return false;

    m_cmdEngaged = true;
    m_disengageWarning = false;
    m_cwsPitch = false;
    m_cwsRoll  = false;
    m_pid.resetAll();
    m_pid.syncAttitude(in.pitchDeg, in.bankDeg);
    updateLightsAndDisplays();
    return true;
}

void AFDSController::disconnectAP() {
    if (m_cmdEngaged) {
        m_cmdEngaged = false;
        m_disengageWarning = true;
    }
    m_cwsPitch = false;
    m_cwsRoll  = false;
    m_autolandArmed = false;
    m_autolandActive = false;
    m_autolandSelfTestSec = 0.0;
    m_flareActive = false;
    m_pid.resetPitch();
    m_pid.resetRoll();
    updateLightsAndDisplays();
}

void AFDSController::acknowledgeDisengageWarning() {
    m_disengageWarning = false;
}

void AFDSController::commandLvlChg() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsPitch = false;
    if (m_fma.pitch_mode_active == PitchMode::LVL_CHG) {
        m_fma.pitch_mode_active = PitchMode::NONE;
    } else {
        m_fma.pitch_mode_active = PitchMode::LVL_CHG;
        m_heldAltitudeFt = static_cast<double>(m_mcp.altitudeFt);
        m_mcp.displays.vsBlank = true;
    }
    updateLightsAndDisplays();
}

void AFDSController::pressSpdIntv() {
    m_spdIntvActive = !m_spdIntvActive;
    updateLightsAndDisplays();
}

void AFDSController::pressAltIntv() {
    m_altIntvActive = !m_altIntvActive;
    if (m_altIntvActive) {
        m_heldAltitudeFt = static_cast<double>(m_mcp.altitudeFt);
    }
    updateLightsAndDisplays();
}

double AFDSController::cycleBankLimit() {
    if (m_defaultBankLimitDeg < 14.0)      m_defaultBankLimitDeg = 15.0;
    else if (m_defaultBankLimitDeg < 19.0) m_defaultBankLimitDeg = 20.0;
    else if (m_defaultBankLimitDeg < 24.0) m_defaultBankLimitDeg = 25.0;
    else if (m_defaultBankLimitDeg < 29.0) m_defaultBankLimitDeg = 30.0;
    else                                   m_defaultBankLimitDeg = 10.0;
    return m_defaultBankLimitDeg;
}

void AFDSController::setN1LimitPct(double pct) {
    m_n1LimitPct = clampd(pct, 60.0, 102.0);
}

void AFDSController::commandLnav() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsRoll = false;
    m_fma.roll_mode_active = RollMode::LNAV;
    updateLightsAndDisplays();
}

void AFDSController::commandVnav() {
    if (!m_mcp.fdSwitch && !m_cmdEngaged) return;
    m_cwsPitch = false;
    m_fma.pitch_mode_active = PitchMode::VNAV;
    updateLightsAndDisplays();
}

void AFDSController::commandToga() {
    m_appArmed = false;
    m_autolandArmed = false;
    m_autolandActive = false;
    m_flareActive = false;
    m_retardActive = false;
    m_cwsPitch = false;
    m_cwsRoll  = false;
    m_fma.pitch_mode_active = PitchMode::TOGA;
    m_fma.roll_mode_active  = RollMode::NONE;
    if (m_mcp.atArmSwitch) m_fma.at_mode_active = ATMode::N1;
    updateLightsAndDisplays();
}

void AFDSController::adjustCourse(int deltaDeg) {
    m_mcp.courseDeg = static_cast<int>(wrap360(m_mcp.courseDeg + deltaDeg));
    updateLightsAndDisplays();
}

void AFDSController::adjustSpeed(double delta) {
    if (m_mcp.machMode) {
        m_mcp.machTarget = clampd(m_mcp.machTarget + delta, 0.60, 0.82);
    } else {
        m_mcp.iasTargetKt = clampd(m_mcp.iasTargetKt + delta, 100.0, 340.0);
    }
    updateLightsAndDisplays();
}

void AFDSController::adjustHeading(int deltaDeg) {
    int h = static_cast<int>(wrap360(m_mcp.headingDeg + deltaDeg));
    m_mcp.headingDeg = (h == 0) ? 0 : h;
    updateLightsAndDisplays();
}

void AFDSController::adjustAltitude(int deltaFt) {
    int snapped = ((m_mcp.altitudeFt + deltaFt) / 100) * 100;
    m_mcp.altitudeFt = clampi(snapped, 0, 50000);
    updateLightsAndDisplays();
}

void AFDSController::adjustVS(int deltaFpm, double currentVsFpm) {
    if (m_fma.pitch_mode_active != PitchMode::VS && (m_mcp.fdSwitch || m_cmdEngaged)) {
        int snap = static_cast<int>(std::floor(currentVsFpm / 100.0 + 0.5)) * 100;
        m_mcp.vsTargetFpm = clampi(snap, -7900, 6000);
        m_fma.pitch_mode_active = PitchMode::VS;
        m_mcp.displays.vsBlank = false;
    }
    m_mcp.vsTargetFpm = clampi(m_mcp.vsTargetFpm + deltaFpm, -7900, 6000);
    updateLightsAndDisplays();
}

void AFDSController::resetPidOnModeChange(const AFDSSimInputs& in) {
    const bool cmdRising   = (m_cmdEngaged && !m_prevCmdEngaged);
    const bool pitchChange = (m_fma.pitch_mode_active != m_prevPitchMode);
    const bool rollChange  = (m_fma.roll_mode_active  != m_prevRollMode);

    if (cmdRising || pitchChange) {
        m_pid.resetPitch();
        m_pid.syncAttitude(in.pitchDeg, m_pid.lastCmdBank());
    }
    if (cmdRising || rollChange) {
        m_pid.resetRoll();
        m_pid.syncAttitude(m_pid.lastCmdPitch(), in.bankDeg);
    }
    m_prevCmdEngaged = m_cmdEngaged;
    m_prevPitchMode  = m_fma.pitch_mode_active;
    m_prevRollMode   = m_fma.roll_mode_active;
}

AFDSOutputs AFDSController::update(const AFDSSimInputs& in, double currentThrottle) {
    AFDSOutputs out;
    const double dt = clampd(in.dt, 0.0, 0.05);
    if (!in.hasPower || dt <= 1e-6) {
        updateLightsAndDisplays();
        return out;
    }

    // 1. Automatic CWS reversion when manual yoke exceeds breakout threshold (0.12)
    if (m_cmdEngaged && m_profile.hasCws) {
        if (std::fabs(in.yokePitch) > 0.12) {
            if (!m_cwsPitch) {
                m_cwsPitch = true;
                m_fma.pitch_mode_active = PitchMode::CWS_P;
                m_cwsHoldPitchDeg = in.pitchDeg;
            }
        }
        if (std::fabs(in.yokeRoll) > 0.12) {
            if (!m_cwsRoll) {
                m_cwsRoll = true;
                m_fma.roll_mode_active = RollMode::CWS_R;
                m_cwsHoldBankDeg = in.bankDeg;
            }
        }
    }

    // 2. Armed VOR/LOC & G/S capture transitions
    if (m_fma.roll_mode_armed == RollMode::VOR_LOC && in.nav1HasSignal && std::fabs(in.nav1CdiNorm) < 0.75) {
        m_fma.roll_mode_active = RollMode::VOR_LOC;
        m_fma.roll_mode_armed  = RollMode::NONE;
    }
    if (m_fma.pitch_mode_armed == PitchMode::GS && in.nav1IsIls && in.nav1HasGs) {
        // Capture glideslope only from below (gsNorm <= +0.15 and approaching 0)
        if (in.nav1GsNorm >= -0.25 && in.nav1GsNorm <= 0.15) {
            m_fma.pitch_mode_active = PitchMode::GS;
            m_fma.pitch_mode_armed  = PitchMode::NONE;
            m_mcp.displays.vsBlank  = true;
        }
    }

    // 3. APP deselectable LED rule: extinguish APP once BOTH VOR/LOC and G/S are active
    const bool appBothActive = (m_fma.roll_mode_active == RollMode::VOR_LOC &&
                                m_fma.pitch_mode_active == PitchMode::GS);
    if (m_appArmed && appBothActive) {
        m_appArmed = false;
    }

    // 4. Single-CMD Autoland sequence (1500 ft self-test -> LAND 3 -> 50 ft FLARE -> 27 ft RETARD)
    const bool freqsMatch = std::fabs(in.nav1FreqMhz - in.nav2FreqMhz) < 0.01;
    if (m_profile.hasAutoland && appBothActive && m_cmdEngaged && m_mcp.fdSwitch && in.nav1IsIls && freqsMatch) {
        if (!m_autolandArmed && in.radioAltFt <= 1500.0 && !in.onGround) {
            m_autolandArmed = true;
            m_autolandSelfTestSec = 0.0;
        }
        if (m_autolandArmed && !m_autolandActive) {
            m_autolandSelfTestSec += dt;
            if (m_autolandSelfTestSec >= 2.0) {
                m_autolandActive = true;
                m_fma.pitch_mode_armed = PitchMode::FLARE;
                m_fma.roll_mode_armed  = RollMode::ROLLOUT;
            }
        }
        if (m_autolandActive && !m_flareActive && in.radioAltFt <= 50.0) {
            m_flareActive = true;
            m_fma.pitch_mode_active = PitchMode::FLARE;
            m_fma.pitch_mode_armed  = PitchMode::NONE;
        }
        if (m_autolandActive && !m_retardActive && in.radioAltFt <= 27.0) {
            m_retardActive = true;
            m_fma.at_mode_active = ATMode::RETARD;
        }
    }

    // 5. Altitude Capture (V/S or LVL CHG -> ALT ACQ -> ALT HLD) using lead = |vs_fpm| * 0.1
    if (m_fma.pitch_mode_active == PitchMode::VS || m_fma.pitch_mode_active == PitchMode::LVL_CHG) {
        const double altErr = static_cast<double>(m_mcp.altitudeFt) - in.indicatedAltFt;
        const double leadFt = std::fabs(in.vsFpm) * 0.1;
        const bool closing  = (altErr * in.vsFpm) > 0.0;
        if (closing && std::fabs(altErr) <= (leadFt > 20.0 ? leadFt : 20.0)) {
            m_fma.pitch_mode_active = PitchMode::ALT_ACQ;
            m_heldAltitudeFt = static_cast<double>(m_mcp.altitudeFt);
        }
    }
    if (m_fma.pitch_mode_active == PitchMode::ALT_ACQ) {
        const double altErr = m_heldAltitudeFt - in.indicatedAltFt;
        if (std::fabs(altErr) <= 35.0) {
            m_fma.pitch_mode_active = PitchMode::ALT_HLD;
            m_mcp.displays.vsBlank  = true;
        }
    }

    // Reset PID integrators on CMD OFF->ON or pitch/roll mode change
    resetPidOnModeChange(in);

    // 6. Compute Roll target (F/D)
    double bankLimit = m_defaultBankLimitDeg;
    double targetBankDeg = in.bankDeg;
    switch (m_fma.roll_mode_active) {
    case RollMode::HDG_SEL: {
        const double hdgErr = wrap180(static_cast<double>(m_mcp.headingDeg) - in.headingDeg);
        targetBankDeg = clampd(hdgErr * 1.2, -bankLimit, bankLimit);
        break;
    }
    case RollMode::VOR_LOC: {
        const double desired = static_cast<double>(m_mcp.courseDeg) + in.nav1CdiNorm * 35.0;
        targetBankDeg = clampd(wrap180(desired - in.headingDeg) * 1.2, -bankLimit, bankLimit);
        break;
    }
    case RollMode::LNAV: {
        if (in.radioAltFt < 200.0) bankLimit = 8.0;
        const bool   useInjected = m_routeGuidance.hasActiveLeg;
        const double trk  = useInjected ? m_routeGuidance.desiredTrackDeg : in.gpsDesiredTrkDeg;
        const double xte  = useInjected ? m_routeGuidance.xteNm : in.gpsXteNm;
        const bool   hasLeg = useInjected || in.gpsHasActiveLeg;
        const double desired = hasLeg ? (trk - xte * 25.0) : in.headingDeg;
        targetBankDeg = clampd(wrap180(desired - in.headingDeg) * 1.2, -bankLimit, bankLimit);
        break;
    }
    case RollMode::CWS_R: {
        if (std::fabs(in.yokeRoll) > 0.05) {
            m_cwsHoldBankDeg = clampd(m_cwsHoldBankDeg + in.yokeRoll * 20.0 * dt, -30.0, 30.0);
        } else if (std::fabs(in.bankDeg) <= 6.0) {
            m_cwsHoldBankDeg = 0.0; // Auto-level wings within 6 deg
        }
        targetBankDeg = m_cwsHoldBankDeg;
        break;
    }
    case RollMode::ROLLOUT:
        targetBankDeg = 0.0;
        break;
    default:
        break;
    }

    // 7. Compute Pitch target (F/D) via cascaded vertical loop
    double targetPitchDeg = in.pitchDeg;
    double elevatorCmd = 0.0;
    if (m_fma.pitch_mode_active == PitchMode::ALT_HLD || m_fma.pitch_mode_active == PitchMode::ALT_ACQ) {
        const double altErr = m_heldAltitudeFt - in.indicatedAltFt;
        const bool   hasUserVs = (std::abs(m_mcp.vsTargetFpm) >= 100);
        const double climbCap = hasUserVs ? static_cast<double>(std::abs(m_mcp.vsTargetFpm)) : 2100.0;
        const double descCap  = hasUserVs ? static_cast<double>(std::abs(m_mcp.vsTargetFpm)) : 2000.0;
        const double tgtVs    = clampd(altErr * 3.0, -descCap, climbCap);
        elevatorCmd = m_pid.computePitchFromVs(tgtVs, in.vsFpm, in.pitchDeg, in.indicatedAltFt, dt, targetPitchDeg);
    } else if (m_fma.pitch_mode_active == PitchMode::LVL_CHG) {
        // True pitch-for-speed LVL CHG: climb pitches for target IAS at N1 limit; descent pitches at idle
        const double tgtKts = m_mcp.machMode ? machToIas(m_mcp.machTarget, in.indicatedAltFt)
                                             : m_mcp.iasTargetKt;
        const bool climbing = (static_cast<double>(m_mcp.altitudeFt) >= in.indicatedAltFt);
        const double spdErr = in.airspeedKts - tgtKts; // positive = too fast -> pitch up
        const double baseVs = climbing ? m_profile.defaultClimbVsFpm : -m_profile.defaultDescVsFpm;
        const double tgtVs  = clampd(baseVs + spdErr * 45.0, -3000.0, 3000.0);
        elevatorCmd = m_pid.computePitchFromVs(tgtVs, in.vsFpm, in.pitchDeg, in.indicatedAltFt, dt, targetPitchDeg);
    } else if (m_fma.pitch_mode_active == PitchMode::VNAV && m_routeGuidance.hasActiveLeg) {
        const double tgtVs = clampd(static_cast<double>(m_routeGuidance.targetVsFpm),
                                    m_profile.minVsFpm, m_profile.maxVsFpm);
        elevatorCmd = m_pid.computePitchFromVs(tgtVs, in.vsFpm, in.pitchDeg, in.indicatedAltFt, dt, targetPitchDeg);
    } else if (m_fma.pitch_mode_active == PitchMode::VS) {
        const double tgtVs = clampd(static_cast<double>(m_mcp.vsTargetFpm), -2500.0, 2500.0);
        elevatorCmd = m_pid.computePitchFromVs(tgtVs, in.vsFpm, in.pitchDeg, in.indicatedAltFt, dt, targetPitchDeg);
    } else if (m_fma.pitch_mode_active == PitchMode::GS) {
        targetPitchDeg = clampd(-3.0 + in.nav1GsNorm * 4.0, -8.0, 12.0);
        elevatorCmd = m_pid.computePitchFromAngle(targetPitchDeg, in.pitchDeg, in.indicatedAltFt, dt);
    } else if (m_fma.pitch_mode_active == PitchMode::FLARE) {
        targetPitchDeg = 3.5;
        elevatorCmd = m_pid.computePitchFromAngle(targetPitchDeg, in.pitchDeg, in.indicatedAltFt, dt);
    } else if (m_fma.pitch_mode_active == PitchMode::TOGA) {
        targetPitchDeg = 8.0; // FSX pitch_takeoff_ga = 8
        elevatorCmd = m_pid.computePitchFromAngle(targetPitchDeg, in.pitchDeg, in.indicatedAltFt, dt);
    } else if (m_fma.pitch_mode_active == PitchMode::CWS_P) {
        if (std::fabs(in.yokePitch) > 0.05) {
            m_cwsHoldPitchDeg = clampd(m_cwsHoldPitchDeg + in.yokePitch * 12.0 * dt, -8.0, 12.0);
        }
        targetPitchDeg = m_cwsHoldPitchDeg;
        elevatorCmd = m_pid.computePitchFromAngle(targetPitchDeg, in.pitchDeg, in.indicatedAltFt, dt);
    }

    const double aileronCmd = m_pid.computeRollFromBank(targetBankDeg, in.bankDeg, bankLimit, dt);

    // 8. Autothrottle output
    if (m_fma.at_mode_active == ATMode::RETARD) {
        out.applyThrottle = true;
        out.throttleCmd = clampd(currentThrottle - 0.25 * dt, 0.0, 1.0);
    } else if (m_mcp.atArmSwitch && m_fma.pitch_mode_active == PitchMode::LVL_CHG) {
        out.applyThrottle = true;
        const bool climbing = (static_cast<double>(m_mcp.altitudeFt) >= in.indicatedAltFt);
        if (climbing) {
            const double maxThr = clampd(m_n1LimitPct * 0.01, 0.0, 0.98);
            out.throttleCmd = clampd(currentThrottle + 0.12 * dt, 0.0, maxThr);
        } else {
            out.throttleCmd = clampd(currentThrottle - 0.18 * dt, 0.08, 1.0); // idle descent
        }
    } else if (m_mcp.atArmSwitch && m_fma.at_mode_active == ATMode::N1) {
        out.applyThrottle = true;
        const double lim = (m_n1LimitPct > 0.0) ? m_n1LimitPct : in.n1ClimbLimitPct;
        const double maxThr = clampd(lim * 0.01, 0.0, 0.98);
        out.throttleCmd = clampd(currentThrottle + 0.10 * dt, 0.0, maxThr);
    } else if (m_mcp.atArmSwitch && m_fma.at_mode_active == ATMode::MCP_SPD) {
        out.applyThrottle = true;
        const double tgtKts = m_mcp.machMode ? machToIas(m_mcp.machTarget, in.indicatedAltFt)
                                             : m_mcp.iasTargetKt;
        out.throttleCmd = m_pid.computeThrottleForSpeed(tgtKts, in.airspeedKts, currentThrottle, 0.90, dt);
    }

    // 9. CMD strictly gates servo application
    out.fdPitchTargetDeg = targetPitchDeg;
    out.fdBankTargetDeg  = targetBankDeg;
    if (m_cmdEngaged && !in.onGround) {
        out.applyServos = true;
        out.elevatorCmd = elevatorCmd;
        out.aileronCmd  = aileronCmd;
        out.stabTrimCmd = m_pid.computeStabTrim(elevatorCmd, dt);
    }

    // 10. Publish FMA state
    if (m_autolandActive)     m_fma.ap_status = APStatus::LAND_3;
    else if (m_cmdEngaged && m_cwsPitch) m_fma.ap_status = APStatus::CWS_P;
    else if (m_cmdEngaged && m_cwsRoll)  m_fma.ap_status = APStatus::CWS_R;
    else if (m_cmdEngaged && appBothActive) m_fma.ap_status = APStatus::SINGLE_CH;
    else if (m_cmdEngaged)    m_fma.ap_status = APStatus::CMD;
    else if (m_mcp.fdSwitch)  m_fma.ap_status = APStatus::FD;
    else                      m_fma.ap_status = APStatus::OFF;

    m_fma.ap_disengage_warning = m_disengageWarning;
    m_fma.fd_pitch_cmd_deg = targetPitchDeg;
    m_fma.fd_bank_cmd_deg  = targetBankDeg;
    updateLightsAndDisplays();
    return out;
}

void AFDSController::updateLightsAndDisplays() {
    uint32_t lights = MCPLight::NONE;
    if (m_mcp.atArmSwitch)                                  lights |= MCPLight::AT_ARM;
    if (m_fma.at_mode_active == ATMode::N1)                 lights |= MCPLight::N1;
    if (m_fma.at_mode_active == ATMode::MCP_SPD)            lights |= MCPLight::SPEED;
    if (m_fma.roll_mode_active == RollMode::HDG_SEL)        lights |= MCPLight::HDG_SEL;
    if (m_fma.roll_mode_active == RollMode::VOR_LOC ||
        m_fma.roll_mode_armed  == RollMode::VOR_LOC)        lights |= MCPLight::VOR_LOC;
    // Deselectable-only philosophy: APP LED extinguishes once both VOR/LOC and G/S are active
    if (m_appArmed)                                         lights |= MCPLight::APP;
    if (m_fma.pitch_mode_active == PitchMode::ALT_HLD)      lights |= MCPLight::ALT_HLD;
    if (m_fma.pitch_mode_active == PitchMode::VS)           lights |= MCPLight::VS;
    if (m_cmdEngaged)                                       lights |= MCPLight::CMD;
    m_mcp.lights = lights;

    m_mcp.displays.courseDeg   = m_mcp.courseDeg;
    m_mcp.displays.isMachMode  = m_mcp.machMode;
    m_mcp.displays.iasMachVal  = m_mcp.machMode ? m_mcp.machTarget : m_mcp.iasTargetKt;
    m_mcp.displays.headingDeg  = m_mcp.headingDeg;
    m_mcp.displays.altitudeFt  = m_mcp.altitudeFt;
    m_mcp.displays.vsFpm       = m_mcp.vsTargetFpm;
    m_mcp.displays.vsBlank     = (m_fma.pitch_mode_active != PitchMode::VS);

    m_fma.mcp_lights   = m_mcp.lights;
    m_fma.mcp_displays = m_mcp.displays;
}

} // namespace openfsx::afds
