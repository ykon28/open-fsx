// Unit tests for 64-bit Boeing 737-800 AFDS & MCP (strict FSX hardware scope)
#include <cassert>
#include <cmath>
#include <cstdio>

#include "AFDSController.hpp"

using namespace openfsx::afds;

static AFDSSimInputs makeAirborneInputs() {
    AFDSSimInputs in;
    in.dt = 0.02;
    in.indicatedAltFt = 5000.0;
    in.radioAltFt = 4500.0;
    in.airspeedKts = 250.0;
    in.headingDeg = 90.0;
    in.pitchDeg = 2.0;
    in.bankDeg = 0.0;
    in.vsFpm = 0.0;
    in.onGround = false;
    in.hasPower = true;
    in.yokePitch = 0.0;
    in.yokeRoll = 0.0;
    in.nav1FreqMhz = 110.30;
    in.nav2FreqMhz = 110.30;
    return in;
}

static void test_cmd_engagement_gates() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();

    // 1. Blocked below 400 ft AGL
    in.radioAltFt = 350.0;
    assert(!afds.pressCmd(in));
    assert(!afds.isCmdEngaged());

    // 2. Blocked when yoke pitch outside nullzone (> 0.05)
    in.radioAltFt = 1000.0;
    in.yokePitch = 0.08;
    assert(!afds.pressCmd(in));
    assert(!afds.isCmdEngaged());

    // 3. Blocked when yoke roll outside nullzone (> 0.05)
    in.yokePitch = 0.0;
    in.yokeRoll = -0.07;
    assert(!afds.pressCmd(in));
    assert(!afds.isCmdEngaged());

    // 4. Succeeds at >= 400 ft AGL inside nullzone
    in.yokeRoll = 0.0;
    assert(afds.pressCmd(in));
    assert(afds.isCmdEngaged());

    // 5. Pressing CMD again disconnects and raises disengage warning
    assert(afds.pressCmd(in));
    assert(!afds.isCmdEngaged());
    assert(afds.isDisengageWarningActive());
    afds.acknowledgeDisengageWarning();
    assert(!afds.isDisengageWarningActive());

    std::printf("  [PASS] test_cmd_engagement_gates\n");
}

static void test_cws_reversion_and_recovery() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();
    afds.setFlightDirector(true);
    afds.pressHdgSel();
    afds.pressAltHld(5000.0);
    assert(afds.pressCmd(in));

    // Manual pitch override (> 0.12) reverts pitch to CWS_P
    in.yokePitch = 0.20;
    afds.update(in, 0.5);
    assert(afds.fma().pitch_mode_active == PitchMode::CWS_P);
    assert(afds.fma().roll_mode_active == RollMode::HDG_SEL);

    // Manual roll override (> 0.12) reverts roll to CWS_R
    in.yokePitch = 0.0;
    in.yokeRoll = 0.25;
    afds.update(in, 0.5);
    assert(afds.fma().roll_mode_active == RollMode::CWS_R);

    // Pressing mode buttons exits CWS back to CMD tracking
    in.yokeRoll = 0.0;
    afds.pressHdgSel();
    afds.pressAltHld(5000.0);
    afds.update(in, 0.5);
    assert(afds.fma().roll_mode_active == RollMode::HDG_SEL);
    assert(afds.fma().pitch_mode_active == PitchMode::ALT_HLD);
    assert(afds.fma().ap_status == APStatus::CMD);

    std::printf("  [PASS] test_cws_reversion_and_recovery\n");
}

static void test_alt_hld_snapshot_and_elevator_sign() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();
    afds.setFlightDirector(true);
    afds.adjustAltitude(-4800); // MCP window = 5200 ft (within 200 ft of 5234 ft)

    // Decoupled from CMD: HDG SEL & ALT HLD both activate with FD=1, CMD=0
    afds.pressHdgSel();
    assert(afds.fma().roll_mode_active == RollMode::HDG_SEL);
    afds.pressAltHld(5234.0);
    assert(afds.fma().pitch_mode_active == PitchMode::ALT_HLD);
    assert(std::fabs(afds.heldAltitudeFt() - 5234.0) < 0.1);
    assert(afds.mcp().displays.vsBlank);

    // Below held altitude -> should command nose-up (+elevatorCmd)
    in.indicatedAltFt = 5000.0;
    in.vsFpm = 0.0;
    in.pitchDeg = 0.0;
    assert(afds.pressCmd(in));
    AFDSOutputs out = afds.update(in, 0.5);
    assert(out.applyServos);
    assert(out.fdPitchTargetDeg > 0.0);
    assert(out.elevatorCmd > 0.0); // +elevator = pull back / nose up in sim1_shim.cpp!
    assert(out.elevatorCmd <= 0.5);

    // When MCP altitude is > 200 ft away, ALT HLD enters ALT_ACQ climbing toward MCP altitude
    afds.pressAltHld(5000.0); // toggle off
    afds.adjustAltitude(5000); // MCP window = 10200 ft (>200 ft away)
    afds.pressAltHld(5000.0);
    assert(afds.fma().pitch_mode_active == PitchMode::ALT_ACQ);
    assert(std::fabs(afds.heldAltitudeFt() - 10200.0) < 0.1);

    std::printf("  [PASS] test_alt_hld_snapshot_and_elevator_sign\n");
}

static void test_vs_alt_acq_alt_hld_capture() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();
    afds.setFlightDirector(true);
    // Target 10000 ft (default MCP altitude window)
    in.indicatedAltFt = 9000.0;
    in.vsFpm = 1000.0;
    afds.pressVS(1000.0);
    assert(afds.fma().pitch_mode_active == PitchMode::VS);
    assert(!afds.mcp().displays.vsBlank);
    assert(afds.mcp().displays.vsFpm == 1000);

    // Within closure lead (|1000| * 0.1 = 100 ft) -> transitions to ALT_ACQ
    in.indicatedAltFt = 9920.0;
    afds.update(in, 0.5);
    assert(afds.fma().pitch_mode_active == PitchMode::ALT_ACQ);

    // Close to target (within 35 ft) -> captures ALT_HLD and blanks V/S window
    in.indicatedAltFt = 9985.0;
    afds.update(in, 0.5);
    assert(afds.fma().pitch_mode_active == PitchMode::ALT_HLD);
    assert(afds.mcp().displays.vsBlank);

    std::printf("  [PASS] test_vs_alt_acq_alt_hld_capture\n");
}

static void test_app_led_and_autoland_sequence() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();
    afds.setFlightDirector(true);
    afds.setAtArm(true);
    afds.pressSpeed();
    assert(afds.pressCmd(in));

    // Arm APP -> APP LED illuminated
    in.nav1HasSignal = true;
    in.nav1IsIls = true;
    in.nav1HasGs = true;
    in.nav1CdiNorm = 0.2;
    in.nav1GsNorm = -0.5; // below glideslope
    afds.pressApp();
    assert(afds.isAppArmed());
    assert((afds.fma().mcp_lights & MCPLight::APP) != 0);

    // Capture LOC first -> APP still armed/lit
    afds.update(in, 0.5);
    assert(afds.fma().roll_mode_active == RollMode::VOR_LOC);
    assert((afds.fma().mcp_lights & MCPLight::APP) != 0);

    // Capture G/S from below -> APP LED MUST extinguish!
    in.nav1GsNorm = 0.0;
    afds.update(in, 0.5);
    assert(afds.fma().pitch_mode_active == PitchMode::GS);
    assert(!afds.isAppArmed());
    assert((afds.fma().mcp_lights & MCPLight::APP) == 0);

    // Descend through 1500 ft RA -> run 2-second self-test -> LAND_3 + arm FLARE/ROLLOUT
    in.radioAltFt = 1400.0;
    in.dt = 0.05;
    for (int i = 0; i < 45; ++i) afds.update(in, 0.5);
    assert(afds.fma().ap_status == APStatus::LAND_3);
    assert(afds.fma().pitch_mode_armed == PitchMode::FLARE);
    assert(afds.fma().roll_mode_armed == RollMode::ROLLOUT);

    // 50 ft RA -> FLARE active
    in.radioAltFt = 48.0;
    afds.update(in, 0.5);
    assert(afds.fma().pitch_mode_active == PitchMode::FLARE);

    // 27 ft RA -> RETARD active (idle thrust)
    in.radioAltFt = 25.0;
    AFDSOutputs out = afds.update(in, 0.5);
    assert(afds.fma().at_mode_active == ATMode::RETARD);
    assert(out.applyThrottle && out.throttleCmd < 0.5);

    std::printf("  [PASS] test_app_led_and_autoland_sequence\n");
}

static void test_at_interlock() {
    AFDSController afds;
    // Blocked while A/T ARM is OFF
    afds.pressN1();
    assert(afds.fma().at_mode_active == ATMode::NONE);
    afds.pressSpeed();
    assert(afds.fma().at_mode_active == ATMode::NONE);

    // Allowed when A/T ARM is ON
    afds.setAtArm(true);
    afds.pressSpeed();
    assert(afds.fma().at_mode_active == ATMode::MCP_SPD);

    // Turning A/T ARM OFF disengages active A/T mode immediately
    afds.setAtArm(false);
    assert(afds.fma().at_mode_active == ATMode::NONE);

    std::printf("  [PASS] test_at_interlock\n");
}

static void test_lvl_chg_n1_bank_and_intv() {
    AFDSController afds;
    AFDSSimInputs in = makeAirborneInputs();
    afds.setFlightDirector(true);
    afds.setAtArm(true);

    // N1 thrust limit
    afds.setN1LimitPct(98.0);
    assert(std::fabs(afds.n1LimitPct() - 98.0) < 0.01);
    afds.pressN1();
    assert(afds.fma().at_mode_active == ATMode::N1);
    AFDSOutputs n1Out = afds.update(in, 0.5);
    assert(n1Out.applyThrottle && n1Out.throttleCmd > 0.5);

    // Bank limit cycling (25 -> 30 -> 10 -> 15 -> 20 -> 25)
    assert(std::fabs(afds.cycleBankLimit() - 30.0) < 0.01);
    assert(std::fabs(afds.cycleBankLimit() - 10.0) < 0.01);
    assert(std::fabs(afds.cycleBankLimit() - 15.0) < 0.01);
    assert(std::fabs(afds.cycleBankLimit() - 20.0) < 0.01);
    assert(std::fabs(afds.cycleBankLimit() - 25.0) < 0.01);

    // LVL CHG pitch-for-speed & auto-capture
    afds.commandLvlChg();
    assert(afds.fma().pitch_mode_active == PitchMode::LVL_CHG);
    assert(afds.pressCmd(in));
    AFDSOutputs lcOut = afds.update(in, 0.5);
    assert(lcOut.applyServos);

    // SPD INTV / ALT INTV toggles
    afds.pressSpdIntv();
    assert(afds.isSpdIntvActive());
    afds.pressAltIntv();
    assert(afds.isAltIntvActive());

    std::printf("  [PASS] test_lvl_chg_n1_bank_and_intv\n");
}

int main() {
    std::printf("Running 64-bit B737-800 AFDS/MCP unit tests...\n");
    test_cmd_engagement_gates();
    test_cws_reversion_and_recovery();
    test_alt_hld_snapshot_and_elevator_sign();
    test_vs_alt_acq_alt_hld_capture();
    test_app_led_and_autoland_sequence();
    test_at_interlock();
    test_lvl_chg_n1_bank_and_intv();
    std::printf("All 7 AFDS tests passed!\n");
    return 0;
}
