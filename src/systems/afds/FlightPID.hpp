// Double-precision fixed-timestep PID controller helpers for 64-bit AFDS.
#pragma once

namespace openfsx::afds {

struct PIDState {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double integral = 0.0;
    double prevError = 0.0;
    double outMin = -1.0;
    double outMax = 1.0;
    double iMin = -0.3;
    double iMax = 0.3;

    void reset();
    double update(double error, double dt);
};

// Complete double-precision flight control servo PID suite
class FlightPID {
public:
    FlightPID();

    void resetAll();
    void resetPitch();
    void resetRoll();
    void resetThrottle();

    // Cascaded vertical loop:
    //   alt/vs target -> target_vs (-1500..+1500 fpm) -> target_pitch (-8..+12 deg) -> elevator_cmd (-0.5..+0.5)
    // Positive elevatorCmd = pull back / nose up (matches sim1_shim.cpp convention).
    double computePitchFromVs(double targetVsFpm, double currentVsFpm, double currentPitchDeg,
                              double altFt, double dt, double& outTargetPitchDeg);
    double computePitchFromAngle(double targetPitchDeg, double currentPitchDeg,
                                 double altFt, double dt);

    // Lateral loop: target_bank (-bankLimit..+bankLimit deg) -> aileron_cmd (-0.75..+0.75)
    double computeRollFromBank(double targetBankDeg, double currentBankDeg,
                               double bankLimitDeg, double dt);

    // Autothrottle speed loop (rate-limited to FSX max_throttle_rate = 0.10/s)
    double computeThrottleForSpeed(double targetKts, double currentKts,
                                   double currentThrottle, double maxThrottle, double dt);

    // Stabilizer trim integrator (slowly offloads sustained elevator deflection)
    double computeStabTrim(double elevatorCmd, double dt);

    double lastCmdPitch() const { return m_cmdPitchDeg; }
    double lastCmdBank()  const { return m_cmdBankDeg; }
    void syncAttitude(double pitchDeg, double bankDeg);

    // Expose internal states for unit test verification
    double pitchIntegral() const { return m_pitchPid.integral; }
    double rollIntegral()  const { return m_rollPid.integral; }

private:
    PIDState m_pitchPid;
    PIDState m_rollPid;
    PIDState m_thrPid;
    double   m_cmdPitchDeg = 0.0;
    double   m_cmdBankDeg  = 0.0;
    double   m_stabTrim    = 0.0;
};

} // namespace openfsx::afds
