#include "FlightPID.hpp"

#include <algorithm>
#include <cmath>

namespace openfsx::afds {

namespace {
constexpr double clampd(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
} // namespace

void PIDState::reset() {
    integral = 0.0;
    prevError = 0.0;
}

double PIDState::update(double error, double dt) {
    if (dt <= 1e-6) return 0.0;
    integral = clampd(integral + error * dt, iMin, iMax);
    const double deriv = (error - prevError) / dt;
    prevError = error;
    return clampd(kp * error + ki * integral + kd * deriv, outMin, outMax);
}

FlightPID::FlightPID() {
    // Pitch loop: positive elevator = pull back / nose up
    m_pitchPid.kp = 0.08;
    m_pitchPid.ki = 0.025;
    m_pitchPid.kd = 0.012;
    m_pitchPid.iMin = -0.25;
    m_pitchPid.iMax = 0.25;
    m_pitchPid.outMin = -0.5;
    m_pitchPid.outMax = 0.5;

    // Roll loop: positive aileron = roll right
    m_rollPid.kp = 0.065;
    m_rollPid.ki = 0.015;
    m_rollPid.kd = 0.005;
    m_rollPid.iMin = -0.25;
    m_rollPid.iMax = 0.25;
    m_rollPid.outMin = -0.75;
    m_rollPid.outMax = 0.75;

    // Autothrottle speed loop
    m_thrPid.kp = 0.015;
    m_thrPid.ki = 0.002;
    m_thrPid.kd = 0.0;
    m_thrPid.iMin = -0.20;
    m_thrPid.iMax = 0.20;
    m_thrPid.outMin = 0.0;
    m_thrPid.outMax = 0.90;
}

void FlightPID::resetAll() {
    resetPitch();
    resetRoll();
    resetThrottle();
    m_stabTrim = 0.0;
}

void FlightPID::resetPitch() {
    m_pitchPid.reset();
}

void FlightPID::resetRoll() {
    m_rollPid.reset();
}

void FlightPID::resetThrottle() {
    m_thrPid.reset();
}

void FlightPID::syncAttitude(double pitchDeg, double bankDeg) {
    m_cmdPitchDeg = pitchDeg;
    m_cmdBankDeg  = bankDeg;
}

double FlightPID::computePitchFromVs(double targetVsFpm, double currentVsFpm,
                                     double currentPitchDeg, double altFt, double dt,
                                     double& outTargetPitchDeg) {
    const double clampedVs = clampd(targetVsFpm, -2500.0, 2500.0);
    const double targetPitch = clampd((clampedVs - currentVsFpm) * 0.008, -8.0, 12.0);
    outTargetPitchDeg = targetPitch;
    return computePitchFromAngle(targetPitch, currentPitchDeg, altFt, dt);
}

double FlightPID::computePitchFromAngle(double targetPitchDeg, double currentPitchDeg,
                                        double altFt, double dt) {
    if (dt <= 1e-6) return 0.0;
    const double clampedTgt = clampd(targetPitchDeg, -8.0, 12.0);
    // FSX B737-800 pitch rate limits: 2.0 deg/s below 20k ft, 1.5 deg/s above 28k ft
    const double maxPitchVel = (altFt < 20000.0) ? 2.0
                             : (altFt > 28000.0) ? 1.5
                             : (2.0 - 0.5 * (altFt - 20000.0) / 8000.0);
    const double maxDPitch = maxPitchVel * dt;
    const double dPitch = clampd(clampedTgt - m_cmdPitchDeg, -maxDPitch, maxDPitch);
    m_cmdPitchDeg += dPitch;

    const double pitchErr = m_cmdPitchDeg - currentPitchDeg;
    return m_pitchPid.update(pitchErr, dt);
}

double FlightPID::computeRollFromBank(double targetBankDeg, double currentBankDeg,
                                      double bankLimitDeg, double dt) {
    if (dt <= 1e-6) return 0.0;
    const double clampedTgt = clampd(targetBankDeg, -bankLimitDeg, bankLimitDeg);
    // FSX B737-800 bank rate limit: 3.0 deg/s
    const double maxDBank = 3.0 * dt;
    const double dBank = clampd(clampedTgt - m_cmdBankDeg, -maxDBank, maxDBank);
    m_cmdBankDeg += dBank;

    const double bankErr = m_cmdBankDeg - currentBankDeg;
    return m_rollPid.update(bankErr, dt);
}

double FlightPID::computeThrottleForSpeed(double targetKts, double currentKts,
                                          double currentThrottle, double maxThrottle, double dt) {
    if (dt <= 1e-6) return currentThrottle;
    const double err = targetKts - currentKts;
    const double rawDeriv = (err - m_thrPid.prevError) / dt;
    m_thrPid.prevError = err;
    // Smooth derivative & hold steady inside +/-1.0 kt deadband to prevent hunting
    if (std::fabs(err) <= 1.0 && std::fabs(rawDeriv) <= 0.35) {
        return clampd(currentThrottle, 0.0, maxThrottle);
    }
    const double maxRate = (std::fabs(err) < 8.0) ? 0.035 : 0.10;
    const double rateCmd = clampd(err * 0.0045 + rawDeriv * 0.022, -maxRate, maxRate);
    return clampd(currentThrottle + rateCmd * dt, 0.0, maxThrottle);
}

double FlightPID::computeStabTrim(double elevatorCmd, double dt) {
    if (dt <= 1e-6) return m_stabTrim;
    m_stabTrim = clampd(m_stabTrim + elevatorCmd * dt * 0.04, -1.0, 1.0);
    return m_stabTrim;
}

} // namespace openfsx::afds
