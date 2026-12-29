// Clean-room sim1.dll powered by JSBSim 6-DoF Flight Dynamics Model (FGFDMExec)
#include "FGFDMExec.h"
#include "initialization/FGInitialCondition.h"
#include "models/FGPropagate.h"
#include "models/FGAuxiliary.h"
#include "models/FGInertial.h"
#include "models/FGPropulsion.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <ctype.h>
#include <math.h>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

struct FSX_AircraftState {
    double latDeg;
    double lonDeg;
    double altMeters;
    double airspeedKts;
    double headingDeg;
    double pitchDeg;
    double bankDeg;
    double verticalSpeedFpm;
    double rpm;
};

struct FSX_AircraftParams {
    double flapsUpStallSpeed;     // kts
    double cruiseSpeed;           // kts
    double maxIndicatedSpeed;     // kts
    double maxRatedRpm;           // RPM
    double maxRatedHp;            // HP
    double powerScalar;           // 1.0
    double parasiteDragScalar;    // 1.0
    double elevatorEffectiveness; // 1.0
    double aileronEffectiveness;  // 1.0
    double rudderEffectiveness;   // 1.0
    double emptyWeightLbs;        // lbs
    double maxGrossWeightLbs;     // lbs
};

struct FSX_ControlInputs {
    double throttle; // 0..1
    double elevator; // -1..1 (+ = pull back / nose up)
    double aileron;  // -1..1
    double rudder;   // -1..1
};

struct FSX_SystemsInput {
    double mixture;        // 0..1
    double propPitch;      // 0..1
    double trim;           // -1..1
    double spoilers;       // 0..1
    int    gearDownCmd;    // 0 or 1
    int    magnetos;       // 0=OFF, 1=R, 2=L, 3=BOTH, 4=START
    int    masterBattery;  // 0 or 1
    int    alternatorOn;   // 0 or 1
    int    avionicsMaster; // 0 or 1
    int    fuelSelector;   // 0=OFF, 1=LEFT, 2=RIGHT, 3=BOTH
    int    pitotHeat;      // 0 or 1
    int    lightMask;      // bit0=Nav,1=Bcn,2=Ldg,3=Taxi,4=Strobe,5=Panel
};

struct FSX_SystemsState {
    double gearPos;          // 0=up .. 1=down
    int    gearRetractable;  // 0 or 1
    int    gearWarning;      // 0 or 1
    double fuelLeftGal;
    double fuelRightGal;
    double fuelCapGal;
    double fuelFlowGph;
    double busVolts;
    double batteryAmps;
    double oilTempC;
    double oilPressPsi;
    double egtDegC;
    double vacuumInHg;
    double trimPos;
    double spoilerPos;
    double mixturePos;
    double propPos;
    int    engineRunning;
    int    isJet;
    int    isGlider;
    int    hasConstantSpeedProp;
    double eyeX, eyeY, eyeZ; // [Views] eyepoint in FSX body coords (meters: right, up, forward)
};

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 1.0 / 0.3048;
constexpr double kGearHeightMeters = 1.35;

JSBSim::FGFDMExec* g_fdm = nullptr;
std::mutex g_simMutex;
FSX_AircraftState g_state = {};
FSX_AircraftParams g_params = {53.0, 115.0, 163.0, 2700.0, 180.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1663.0, 2550.0};
FSX_ControlInputs g_controls = {0.75, 0.0, 0.0, 0.0};
FSX_SystemsInput  g_sysIn = {1.0, 1.0, 0.0, 0.0, 1, 3, 1, 1, 1, 3, 0, 1};
FSX_SystemsState  g_sysOut = {1.0, 0, 0, 26.5, 26.5, 53.0, 8.5, 28.0, 2.0, 82.0, 65.0, 680.0, 5.0, 0.0, 0.0, 1.0, 1.0, 1, 0, 0, 0, -0.26, 0.55, 0.10};
char   g_jsbsimModel[64] = "c172r";
bool g_sim1Initialized = false;
double g_groundAltMeters = 0.0;
bool g_onGround = false;
double g_flaps = 0.0;
bool g_isStalling = false;
bool g_brakesOn = false;
bool g_touchdownPending = false;
double g_initLat = 47.4502;
double g_initLon = -122.3088;
double g_initAltM = 1000.0;
double g_initHdg = 360.0;
double g_initKts = 120.0;
double g_batterySoc = 1.0;
bool g_isHelo = false;
double g_wxWindDirDeg = 0.0;
double g_wxWindSpeedKts = 0.0;
double g_wxTurbulence = 0.0;
double g_wxTimeAccum = 0.0;

const char* resolve_jsbsim_root(char* buf, size_t bufSz) {
    auto has_c172 = [](const char* root) -> bool {
        char p[512] = {0};
        _snprintf_s(p, sizeof(p), _TRUNCATE, "%s/aircraft/c172r/c172r.xml", root);
        return GetFileAttributesA(p) != INVALID_FILE_ATTRIBUTES;
    };
    char modPath[512] = {0};
    HMODULE hm = nullptr;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       reinterpret_cast<LPCSTR>(&resolve_jsbsim_root), &hm);
    if (GetModuleFileNameA(hm, modPath, sizeof(modPath)) > 0) {
        char* sl = strrchr(modPath, '\\');
        if (!sl) sl = strrchr(modPath, '/');
        if (sl) {
            *sl = '\0';
            _snprintf_s(buf, bufSz, _TRUNCATE, "%s\\third_party\\jsbsim", modPath);
            if (has_c172(buf)) return buf;
        }
    }
    _snprintf_s(buf, bufSz, _TRUNCATE, "third_party/jsbsim");
    if (has_c172(buf)) return buf;
#ifdef FSX_JSBSIM_ROOT
    _snprintf_s(buf, bufSz, _TRUNCATE, "%s", FSX_JSBSIM_ROOT);
    return buf;
#else
    return buf;
#endif
}

const char* map_cfg_to_jsbsim_model(const char* cfgPath, int isJet, int isGlider, int isHelo, int engineCount) {
    char low[512] = {};
    if (cfgPath) {
        for (size_t i = 0; i + 1 < sizeof(low) && cfgPath[i]; ++i) {
            low[i] = static_cast<char>(tolower(static_cast<unsigned char>(cfgPath[i])));
        }
    }
    if (isHelo || strstr(low, "bell") || strstr(low, "206") || strstr(low, "eh101") || strstr(low, "r22") || strstr(low, "ah1")) return "ah1s";
    if (strstr(low, "b737")) return "737";
    if (strstr(low, "crj") || strstr(low, "md_83")) return "fokker100";
    if (strstr(low, "a321") || strstr(low, "a320")) return "A320";
    if (strstr(low, "b747") || strstr(low, "747")) return "B747";
    if (strstr(low, "lear45")) return "global5000";
    if (strstr(low, "fa-18") || strstr(low, "f18")) return "f15";
    if (strstr(low, "p51")) return "p51d";
    if (strstr(low, "baron")) return "c310";
    if (strstr(low, "dash8")) return "fokker50";
    if (strstr(low, "king_air") || strstr(low, "dc3")) return "DHC6";
    if (strstr(low, "goose")) return "Short_S23";
    if (strstr(low, "extra")) return "pc7";
    if (strstr(low, "mooney") || strstr(low, "c208") || strstr(low, "beaver") || strstr(low, "maule")) return "c182";
    if (strstr(low, "pa28")) return "pa28";
    if (strstr(low, "j3cub") || strstr(low, "aircreation")) return "J3Cub";
    if (strstr(low, "dg808") || isGlider) return "sgs233";
    if (isJet) return (engineCount >= 4) ? "B747" : "737";
    if (engineCount >= 2) return "c310";
    return "c172r";
}

void trim_inplace(char* s) {
    char* p = s;
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t len = strlen(s);
    while (len > 0 && isspace(static_cast<unsigned char>(s[len - 1]))) {
        s[--len] = '\0';
    }
}

void apply_all_engine_cmds(double effThr, double effMix, int magCmd, bool starterOn, bool hasFuel) {
    if (!g_fdm) return;
    unsigned int nEng = static_cast<unsigned int>(g_fdm->GetPropulsion()->GetNumEngines());
    double cutoffVal = (hasFuel && magCmd > 0) ? 0.0 : 1.0;
    for (unsigned int i = 0; i < nEng; ++i) {
        char pBuf[64];
        _snprintf_s(pBuf, sizeof(pBuf), _TRUNCATE, "fcs/throttle-cmd-norm[%u]", i);
        g_fdm->SetPropertyValue(pBuf, effThr);
        _snprintf_s(pBuf, sizeof(pBuf), _TRUNCATE, "fcs/mixture-cmd-norm[%u]", i);
        g_fdm->SetPropertyValue(pBuf, effMix);
        _snprintf_s(pBuf, sizeof(pBuf), _TRUNCATE, "fcs/advance-cmd-norm[%u]", i);
        g_fdm->SetPropertyValue(pBuf, g_sysIn.propPitch);
        if (g_sysOut.isJet) {
            _snprintf_s(pBuf, sizeof(pBuf), _TRUNCATE, "propulsion/engine[%u]/cutoff", i);
            g_fdm->SetPropertyValue(pBuf, cutoffVal);
        }
        if (starterOn) {
            _snprintf_s(pBuf, sizeof(pBuf), _TRUNCATE, "propulsion/engine[%u]/starter", i);
            g_fdm->SetPropertyValue(pBuf, 1.0);
        }
    }
    if (g_isHelo) {
        g_fdm->SetPropertyValue("fcs/collective-cmd-norm", effThr);
    }
}

double g_hydPressA = 0.0;       // Hydraulic system A (nominal 3000 psi on jets, 0 on light GA)
double g_hydPressB = 0.0;       // Hydraulic system B
double g_cabinDiffPsi = 0.0;    // Cabin pressurization differential (psi)
double g_apuN1 = 0.0;           // APU spool % (0..100)
double g_apuEgtC = 22.0;        // APU EGT (deg C)
double g_fuelScale = 1.0;       // Per-aircraft JSBSim fuel burn tuning factor

void apply_aircraft_jsbsim_tuning(const char* jsbModel) {
    g_fuelScale = 1.0;
    if (!jsbModel) return;
    if (strcmp(jsbModel, "737") == 0) {
        g_params.elevatorEffectiveness = 0.92;
        g_params.aileronEffectiveness  = 0.95;
        g_params.rudderEffectiveness   = 0.90;
        g_fuelScale = 1.08;
    } else if (strcmp(jsbModel, "A320") == 0) {
        g_params.elevatorEffectiveness = 0.88;
        g_params.aileronEffectiveness  = 0.92;
        g_params.rudderEffectiveness   = 0.88;
        g_fuelScale = 0.96;
    } else if (strcmp(jsbModel, "B747") == 0) {
        g_params.elevatorEffectiveness = 0.80;
        g_params.aileronEffectiveness  = 0.78;
        g_params.rudderEffectiveness   = 0.82;
        g_fuelScale = 2.15;
    } else if (strcmp(jsbModel, "fokker100") == 0) { // CRJ_700
        g_params.elevatorEffectiveness = 0.96;
        g_params.aileronEffectiveness  = 1.00;
        g_params.rudderEffectiveness   = 0.94;
        g_fuelScale = 0.82;
    } else if (strcmp(jsbModel, "global5000") == 0) { // Lear45
        g_params.elevatorEffectiveness = 1.05;
        g_params.aileronEffectiveness  = 1.12;
        g_params.rudderEffectiveness   = 0.98;
        g_fuelScale = 0.72;
    } else if (strcmp(jsbModel, "f15") == 0) { // FA-18
        g_params.elevatorEffectiveness = 1.25;
        g_params.aileronEffectiveness  = 1.30;
        g_params.rudderEffectiveness   = 1.10;
        g_fuelScale = 1.95;
    } else if (strcmp(jsbModel, "c310") == 0) { // Baron 58
        g_params.elevatorEffectiveness = 0.98;
        g_params.aileronEffectiveness  = 1.02;
        g_params.rudderEffectiveness   = 0.95;
        g_fuelScale = 1.15;
    } else if (strcmp(jsbModel, "J3Cub") == 0) {
        g_params.elevatorEffectiveness = 1.04;
        g_params.aileronEffectiveness  = 0.92;
        g_params.rudderEffectiveness   = 1.08;
        g_fuelScale = 0.45;
    }
}

void sync_state_from_jsbsim() {
    if (!g_fdm) return;
    auto prop = g_fdm->GetPropagate();
    auto aux  = g_fdm->GetAuxiliary();
    g_state.latDeg = prop->GetLatitudeDeg();
    g_state.lonDeg = prop->GetLongitudeDeg();
    g_state.altMeters = prop->GetAltitudeASL() * kFeetToMeters;
    g_state.airspeedKts = aux->GetVcalibratedKTS();
    double psi = prop->GetEulerDeg(JSBSim::FGJSBBase::ePsi);
    g_state.headingDeg = fmod(psi + 360.0, 360.0);
    g_state.pitchDeg = prop->GetEulerDeg(JSBSim::FGJSBBase::eTht);
    g_state.bankDeg  = prop->GetEulerDeg(JSBSim::FGJSBBase::ePhi);
    g_state.verticalSpeedFpm = -prop->GetVel(JSBSim::FGJSBBase::eDown) * 60.0;
    if (g_sysOut.isGlider) {
        g_state.rpm = 0.0;
    } else if (g_sysOut.isJet) {
        double n1 = g_fdm->GetPropertyValue("propulsion/engine[0]/n1");
        g_state.rpm = (n1 > 1.0) ? (n1 * 27.0) : (600.0 + g_controls.throttle * 2100.0);
    } else {
        double rpm = g_fdm->GetPropertyValue("propulsion/engine/engine-rpm");
        g_state.rpm = (rpm > 100.0) ? rpm : (650.0 + g_controls.throttle * 2000.0);
    }
}

void apply_ic_to_jsbsim() {
    if (!g_fdm) return;
    g_fdm->GetInertial()->SetTerrainElevation(g_groundAltMeters * kMetersToFeet);
    auto ic = g_fdm->GetIC();
    ic->InitializeIC();
    ic->SetLatitudeDegIC(g_initLat);
    ic->SetLongitudeDegIC(g_initLon);
    ic->SetTerrainElevationFtIC(g_groundAltMeters * kMetersToFeet);
    ic->SetAltitudeASLFtIC(g_initAltM * kMetersToFeet);
    ic->SetPsiDegIC(g_initHdg);
    if (g_initAltM > g_groundAltMeters + 5.0) {
        ic->SetThetaDegIC(1.5); // Gentle level-flight AoA
    }
    ic->SetVcalibratedKtsIC(g_initKts);
    g_fdm->RunIC();
    g_fdm->SetPropertyValue("propulsion/magneto_cmd", g_sysIn.magnetos >= 3 ? 3 : g_sysIn.magnetos);
    g_fdm->SetPropertyValue("fcs/mixture-cmd-norm", g_sysIn.mixture);
    g_fdm->SetPropertyValue("fcs/throttle-cmd-norm", g_controls.throttle);
    apply_all_engine_cmds(g_controls.throttle, g_sysIn.mixture, g_sysIn.magnetos >= 3 ? 3 : g_sysIn.magnetos, false, !g_sysOut.isGlider);
    g_fdm->SetPropertyValue("gear/gear-cmd-norm", g_sysIn.gearDownCmd ? 1.0 : 0.0);
    if (!g_sysOut.isGlider) g_fdm->GetPropulsion()->InitRunning(-1);
    sync_state_from_jsbsim();
}

} // namespace

extern "C" {

int __cdecl Sim1_Init(void) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (g_fdm) {
        delete g_fdm;
        g_fdm = nullptr;
    }
    g_controls = {0.75, 0.0, 0.0, 0.0};
    g_groundAltMeters = 0.0;
    g_onGround = false;
    g_flaps = 0.0;
    g_isStalling = false;
    g_brakesOn = false;
    g_touchdownPending = false;
    g_initLat = 47.4502;
    g_initLon = -122.3088;
    g_initAltM = 1000.0;
    g_initHdg = 360.0;
    g_initKts = 120.0;

    char jsbRoot[512] = {0};
    resolve_jsbsim_root(jsbRoot, sizeof(jsbRoot));
    g_fdm = new JSBSim::FGFDMExec();
    g_fdm->SetDebugLevel(0);
    g_fdm->SetRootDir(SGPath(jsbRoot));
    g_fdm->SetAircraftPath(SGPath("aircraft"));
    g_fdm->SetEnginePath(SGPath("engine"));
    g_fdm->SetSystemsPath(SGPath("systems"));

    if (!g_fdm->LoadModel("c172r")) {
        delete g_fdm;
        g_fdm = nullptr;
        return -1;
    }
    g_fdm->Setdt(1.0 / 120.0);
    apply_ic_to_jsbsim();
    g_sim1Initialized = true;
    return 0;
}

void __cdecl Sim1_Deinit(void) {
    g_sim1Initialized = false;
    if (g_fdm) {
        delete g_fdm;
        g_fdm = nullptr;
    }
}

void __cdecl Sim1_SetControls(double throttle, double elevator, double aileron, double rudder) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    g_controls.throttle = (throttle < 0.0) ? 0.0 : (throttle > 1.0 ? 1.0 : throttle);
    g_controls.elevator = elevator;
    g_controls.aileron = aileron;
    g_controls.rudder = rudder;
}

int __cdecl Sim1_Step(double dtSeconds) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (!g_sim1Initialized || !g_fdm || dtSeconds <= 0.0) return -1;

    const bool prevOnGround = g_onGround;
    const double prevVsFpm = g_state.verticalSpeedFpm;

    g_fdm->GetInertial()->SetTerrainElevation(g_groundAltMeters * kMetersToFeet);
    bool hasFuel = (g_sysIn.fuelSelector == 1 && g_sysOut.fuelLeftGal > 0.01) ||
                   (g_sysIn.fuelSelector == 2 && g_sysOut.fuelRightGal > 0.01) ||
                   (g_sysIn.fuelSelector == 3 && (g_sysOut.fuelLeftGal > 0.01 || g_sysOut.fuelRightGal > 0.01));
    if (g_sysOut.isGlider) hasFuel = false;

    int magCmd = (g_sysIn.magnetos == 4) ? 3 : g_sysIn.magnetos;
    bool starterOn = (g_sysIn.magnetos == 4 && g_sysIn.masterBattery && g_sysOut.busVolts > 9.0 && hasFuel);
    double effMix = (hasFuel && magCmd > 0) ? g_sysIn.mixture : 0.0;
    double effThr = (g_sysOut.isGlider || !hasFuel || magCmd == 0) ? 0.0 : g_controls.throttle;

    g_fdm->SetPropertyValue("propulsion/magneto_cmd", magCmd);
    g_fdm->SetPropertyValue("propulsion/starter_cmd", starterOn ? 1 : 0);
    g_fdm->SetPropertyValue("fcs/mixture-cmd-norm", effMix);
    g_fdm->SetPropertyValue("fcs/advance-cmd-norm", g_sysIn.propPitch);
    g_fdm->SetPropertyValue("fcs/throttle-cmd-norm", effThr);
    apply_all_engine_cmds(effThr, effMix, magCmd, starterOn, hasFuel);
    // JSBSim elevator convention: negative = pull back (nose up)
    g_fdm->SetPropertyValue("fcs/elevator-cmd-norm", -g_controls.elevator * g_params.elevatorEffectiveness);
    g_fdm->SetPropertyValue("fcs/pitch-trim-cmd-norm", -g_sysIn.trim);
    g_fdm->SetPropertyValue("fcs/aileron-cmd-norm", g_controls.aileron * g_params.aileronEffectiveness);
    // JSBSim yaw convention: positive rudder-cmd-norm yaws LEFT (Cn < 0),
    // whereas positive steer-cmd-norm steers nosewheel RIGHT (SteerAngle > 0).
    // FSX g_controls.rudder convention: negative = Left (Num0/LT), positive = Right (Enter/RT).
    double yawCmd = g_controls.rudder * g_params.rudderEffectiveness + (g_onGround ? g_controls.aileron * 0.6 : 0.0);
    g_fdm->SetPropertyValue("fcs/rudder-cmd-norm", -yawCmd);
    g_fdm->SetPropertyValue("fcs/steer-cmd-norm", g_onGround ? yawCmd : 0.0);
    g_fdm->SetPropertyValue("fcs/flap-cmd-norm", g_flaps);
    g_fdm->SetPropertyValue("fcs/speedbrake-cmd-norm", g_sysIn.spoilers);
    g_fdm->SetPropertyValue("gear/gear-cmd-norm", g_sysOut.gearRetractable ? (g_sysIn.gearDownCmd ? 1.0 : 0.0) : 1.0);
    g_fdm->SetPropertyValue("fcs/left-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);
    g_fdm->SetPropertyValue("fcs/right-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);
    g_fdm->SetPropertyValue("fcs/center-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);

    g_wxTimeAccum += dtSeconds;
    double ktsToFps = 1.68781;
    double toRad = (g_wxWindDirDeg + 180.0) * (3.14159265358979323846 / 180.0);
    double gust = g_wxTurbulence * (sin(g_wxTimeAccum * 1.7) * 0.6 + sin(g_wxTimeAccum * 4.3) * 0.4) * 12.0;
    double wFps = (g_wxWindSpeedKts + gust) * ktsToFps;
    if (wFps < 0.0) wFps = 0.0;
    g_fdm->SetPropertyValue("atmosphere/wind-north-fps", cos(toRad) * wFps);
    g_fdm->SetPropertyValue("atmosphere/wind-east-fps",  sin(toRad) * wFps);
    g_fdm->SetPropertyValue("atmosphere/turbulence/magnitude-norm", g_wxTurbulence);

    int subSteps = static_cast<int>(dtSeconds * 120.0 + 0.5);
    if (subSteps < 1) subSteps = 1;
    if (subSteps > 24) subSteps = 24;
    for (int i = 0; i < subSteps; ++i) {
        g_fdm->Run();
    }

    sync_state_from_jsbsim();
    if (!hasFuel || magCmd == 0) {
        g_state.rpm = starterOn ? 320.0 : (g_state.airspeedKts > 45.0 ? g_state.airspeedKts * 8.0 : 0.0);
    }
    g_sysOut.engineRunning = (hasFuel && magCmd > 0 && g_state.rpm > 450.0) ? 1 : 0;

    // Gear transit & warning
    if (g_sysOut.gearRetractable) {
        double targetG = g_sysIn.gearDownCmd ? 1.0 : 0.0;
        double rateG = dtSeconds / 3.5;
        if (g_sysOut.gearPos < targetG) g_sysOut.gearPos = (g_sysOut.gearPos + rateG > targetG) ? targetG : (g_sysOut.gearPos + rateG);
        else if (g_sysOut.gearPos > targetG) g_sysOut.gearPos = (g_sysOut.gearPos - rateG < targetG) ? targetG : (g_sysOut.gearPos - rateG);
    } else {
        g_sysOut.gearPos = 1.0;
    }
    double aglM = g_state.altMeters - g_groundAltMeters;
    g_sysOut.gearWarning = (g_sysOut.gearRetractable && g_sysOut.gearPos < 0.95 &&
                            g_controls.throttle < 0.25 && aglM < 150.0 && !g_onGround) ? 1 : 0;

    // Fuel consumption (scaled by per-aircraft JSBSim tuning profile)
    if (g_sysOut.engineRunning) {
        double baseGph = g_sysOut.isJet ? (180.0 + g_controls.throttle * 620.0) * g_fuelScale
                                        : (3.5 + (g_params.maxRatedHp / 180.0) * g_controls.throttle * (0.4 + 0.6 * g_sysIn.mixture) * 11.0) * g_fuelScale;
        g_sysOut.fuelFlowGph = baseGph;
        double burned = baseGph * (dtSeconds / 3600.0);
        if (g_sysIn.fuelSelector == 1) {
            g_sysOut.fuelLeftGal = (g_sysOut.fuelLeftGal > burned) ? (g_sysOut.fuelLeftGal - burned) : 0.0;
        } else if (g_sysIn.fuelSelector == 2) {
            g_sysOut.fuelRightGal = (g_sysOut.fuelRightGal > burned) ? (g_sysOut.fuelRightGal - burned) : 0.0;
        } else if (g_sysIn.fuelSelector == 3) {
            double half = burned * 0.5;
            g_sysOut.fuelLeftGal  = (g_sysOut.fuelLeftGal  > half) ? (g_sysOut.fuelLeftGal  - half) : 0.0;
            g_sysOut.fuelRightGal = (g_sysOut.fuelRightGal > half) ? (g_sysOut.fuelRightGal - half) : 0.0;
        }
    } else {
        g_sysOut.fuelFlowGph = 0.0;
    }

    // Electrical bus & battery dynamics
    double loadAmps = 0.0;
    if (g_sysIn.masterBattery) {
        loadAmps += 2.5;
        if (g_sysIn.avionicsMaster) loadAmps += 6.0;
        if (g_sysIn.pitotHeat) loadAmps += 8.0;
        if (g_sysIn.lightMask & 4) loadAmps += 10.0; // landing lights
        if (g_sysIn.lightMask & (1 | 2 | 8 | 16 | 32)) loadAmps += 4.5;
        if (starterOn) loadAmps += 85.0;
    }
    bool altCharging = (g_sysOut.engineRunning && g_sysIn.alternatorOn && g_sysIn.masterBattery);
    if (altCharging) {
        g_batterySoc += dtSeconds * 0.008;
        if (g_batterySoc > 1.0) g_batterySoc = 1.0;
        g_sysOut.busVolts = 28.0;
        g_sysOut.batteryAmps = (g_batterySoc < 0.99) ? 14.0 : 1.5;
    } else if (g_sysIn.masterBattery) {
        g_batterySoc -= (loadAmps * dtSeconds) / (24.0 * 3600.0);
        if (g_batterySoc < 0.0) g_batterySoc = 0.0;
        g_sysOut.busVolts = (g_batterySoc > 0.02) ? (20.0 + 4.8 * g_batterySoc - (starterOn ? 3.5 : 0.0)) : 0.0;
        g_sysOut.batteryAmps = -loadAmps;
    } else {
        g_sysOut.busVolts = 0.0;
        g_sysOut.batteryAmps = 0.0;
    }

    // Engine temps & vacuum
    double targetOilT = g_sysOut.engineRunning ? (68.0 + g_controls.throttle * 28.0) : 22.0;
    double targetOilP = g_sysOut.engineRunning ? (45.0 + (g_state.rpm / 2700.0) * 35.0) : 0.0;
    double targetEgt  = g_sysOut.engineRunning ? (540.0 + g_controls.throttle * 260.0) : 22.0;
    double targetVac  = g_sysOut.engineRunning ? (4.8 + 0.3 * (g_state.rpm / 2700.0)) : 0.0;
    double alphaT = (dtSeconds * 0.4 > 1.0) ? 1.0 : (dtSeconds * 0.4);
    g_sysOut.oilTempC    += (targetOilT - g_sysOut.oilTempC) * alphaT;
    g_sysOut.oilPressPsi += (targetOilP - g_sysOut.oilPressPsi) * alphaT;
    g_sysOut.egtDegC     += (targetEgt  - g_sysOut.egtDegC) * alphaT;
    g_sysOut.vacuumInHg  += (targetVac  - g_sysOut.vacuumInHg) * alphaT;

    // Hydraulics A/B, cabin pressurization & APU spool/bleed sequence
    if (g_sysOut.isJet) {
        double targetHyd = g_sysOut.engineRunning ? 3000.0 : (g_sysIn.masterBattery && g_apuN1 > 90.0 ? 2850.0 : 0.0);
        g_hydPressA += (targetHyd - g_hydPressA) * (dtSeconds * 1.2 > 1.0 ? 1.0 : dtSeconds * 1.2);
        g_hydPressB += (targetHyd * 0.98 - g_hydPressB) * (dtSeconds * 0.95 > 1.0 ? 1.0 : dtSeconds * 0.95);
        double altFt = g_state.altMeters * kMetersToFeet;
        double targetDiff = (g_sysOut.engineRunning && altFt > 4000.0)
            ? ((altFt - 4000.0) / 31000.0) * 8.35
            : 0.0;
        if (targetDiff > 8.6) targetDiff = 8.6;
        g_cabinDiffPsi += (targetDiff - g_cabinDiffPsi) * (dtSeconds * 0.25 > 1.0 ? 1.0 : dtSeconds * 0.25);
        // APU auto-assists during cold/dark start until engine spool is stable
        double apuTarget = (g_sysIn.masterBattery && (!g_sysOut.engineRunning || starterOn)) ? 100.0 : 0.0;
        g_apuN1 += (apuTarget - g_apuN1) * (dtSeconds * 0.18 > 1.0 ? 1.0 : dtSeconds * 0.18);
        double targetApuEgt = (g_apuN1 > 5.0) ? (220.0 + g_apuN1 * 4.1) : 22.0;
        g_apuEgtC += (targetApuEgt - g_apuEgtC) * alphaT;
    } else {
        g_hydPressA = 0.0;
        g_hydPressB = 0.0;
        g_cabinDiffPsi = 0.0;
        g_apuN1 = 0.0;
        g_apuEgtC = 22.0;
    }

    g_sysOut.trimPos      = g_sysIn.trim;
    g_sysOut.spoilerPos   = g_sysIn.spoilers;
    g_sysOut.mixturePos   = g_sysIn.mixture;
    g_sysOut.propPos      = g_sysIn.propPitch;

    bool wow = (g_fdm->GetPropertyValue("gear/unit[0]/WOW") > 0.5) ||
               (g_fdm->GetPropertyValue("gear/unit[1]/WOW") > 0.5) ||
               (g_fdm->GetPropertyValue("gear/unit[2]/WOW") > 0.5);
    g_onGround = wow;
    if (!prevOnGround && g_onGround && prevVsFpm < -60.0) {
        g_touchdownPending = true;
    }

    double alphaDeg = g_fdm->GetAuxiliary()->Getalpha(JSBSim::FGJSBBase::inDegrees);
    double stallKts = g_params.flapsUpStallSpeed - 5.0 * g_flaps;
    g_isStalling = !g_onGround && (alphaDeg > 14.5 || g_state.airspeedKts < stallKts * 0.90);
    return 0;
}

int __cdecl Sim1_GetAircraftState(FSX_AircraftState* outState) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (!g_sim1Initialized || !outState) return -1;
    *outState = g_state;
    return 0;
}

void __cdecl Sim1_SetPosition(double latDeg, double lonDeg, double altMeters, double headingDeg) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    g_initLat = latDeg;
    g_initLon = lonDeg;
    g_initAltM = altMeters;
    g_initHdg = headingDeg;
    g_onGround = (altMeters <= g_groundAltMeters + kGearHeightMeters + 0.25);
    apply_ic_to_jsbsim();
}

int __cdecl Sim1_LoadAircraftConfig(const char* cfgPath) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (!cfgPath || !*cfgPath) return -1;
    FILE* fp = nullptr;
    if (fopen_s(&fp, cfgPath, "r") != 0 || !fp) return -1;

    char line[512] = {};
    char section[64] = {};
    int isJet = 0, isGlider = 0, isHelo = 0, engCount = 1, retractGear = 0, constProp = 0;
    double leftCap = 0.0, rightCap = 0.0, centerCap = 0.0;
    double refLonFt = 0.0, refLatFt = 0.0, refVertFt = 0.0;
    double rawEyeLonFt = 0.0, rawEyeLatFt = 0.0, rawEyeVertFt = 0.0;
    bool hasEyepoint = false;
    while (fgets(line, sizeof(line), fp)) {
        if (char* sc = strchr(line, ';')) *sc = '\0';
        if (char* sl = strstr(line, "//")) *sl = '\0';
        trim_inplace(line);
        if (!line[0]) continue;
        if (line[0] == '[') {
            char* rb = strchr(line, ']');
            if (rb) {
                *rb = '\0';
                _snprintf_s(section, sizeof(section), _TRUNCATE, "%s", line + 1);
                for (char* c = section; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
            }
            continue;
        }
        char* eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char* key = line;
        char* val = eq + 1;
        trim_inplace(key);
        trim_inplace(val);
        for (char* c = key; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
        double dval = atof(val);
        if (strcmp(section, "reference speeds") == 0) {
            if (strcmp(key, "flaps_up_stall_speed") == 0 && dval > 0.0) g_params.flapsUpStallSpeed = dval;
            else if (strcmp(key, "cruise_speed") == 0 && dval > 0.0) g_params.cruiseSpeed = dval;
            else if (strcmp(key, "max_indicated_speed") == 0 && dval > 0.0) g_params.maxIndicatedSpeed = dval;
        } else if (strcmp(section, "piston_engine") == 0) {
            if (strcmp(key, "max_rated_rpm") == 0 && dval > 0.0) g_params.maxRatedRpm = dval;
            else if (strcmp(key, "max_rated_hp") == 0 && dval > 0.0) g_params.maxRatedHp = dval;
            else if (strcmp(key, "power_scalar") == 0 && dval > 0.0) g_params.powerScalar = dval;
        } else if (strcmp(section, "turbineenginedata") == 0 || strcmp(section, "jet_engine") == 0) {
            isJet = 1;
            if (strcmp(key, "static_thrust") == 0 && dval > 0.0) g_params.maxRatedHp = dval * 0.1;
        } else if (strcmp(section, "generalenginedata") == 0) {
            if (strcmp(key, "engine_type") == 0) {
                int et = atoi(val);
                if (et == 1 || et == 5) isJet = 1;
                else if (et == 2) isGlider = 1;
                else if (et == 3) isHelo = 1;
            } else if (strncmp(key, "engine.", 7) == 0) {
                int idx = atoi(key + 7) + 1;
                if (idx > engCount) engCount = idx;
            }
        } else if (strcmp(section, "propeller") == 0) {
            if (strcmp(key, "propeller_type") == 0 && atoi(val) == 0) constProp = 1;
        } else if (strcmp(section, "contact_points") == 0) {
            if (strncmp(key, "point.", 6) == 0) {
                // FSX point.N = class, lon, lat, vert, impact, brake, wheel_rad, steer, static_comp, max_stat, damp, ext_time, ret_time
                double fields[16] = {};
                int nf = 0;
                const char* p = val;
                while (*p && nf < 16) {
                    fields[nf++] = atof(p);
                    const char* comma = strchr(p, ',');
                    if (!comma) break;
                    p = comma + 1;
                }
                if (nf >= 13 && static_cast<int>(fields[0]) == 1 && fields[11] > 0.5 && fields[12] > 0.5) {
                    retractGear = 1;
                }
            }
        } else if (strcmp(section, "fuel") == 0) {
            const char* comma = val;
            for (int c = 0; c < 3 && comma; ++c) comma = strchr(comma + (c ? 1 : 0), ',');
            if (comma) {
                double gal = atof(comma + 1);
                if (strcmp(key, "leftmain") == 0) leftCap = gal;
                else if (strcmp(key, "rightmain") == 0) rightCap = gal;
                else if (strcmp(key, "center1") == 0) centerCap = gal;
            }
        } else if (strcmp(section, "views") == 0) {
            if (strcmp(key, "eyepoint") == 0) {
                if (sscanf_s(val, "%lf , %lf , %lf", &rawEyeLonFt, &rawEyeLatFt, &rawEyeVertFt) >= 2) {
                    hasEyepoint = true;
                }
            }
        } else if (strcmp(section, "flight_tuning") == 0) {
            if (strcmp(key, "parasite_drag_scalar") == 0 && dval > 0.0) g_params.parasiteDragScalar = dval;
            else if (strcmp(key, "elevator_effectiveness") == 0 && dval > 0.0) g_params.elevatorEffectiveness = dval;
            else if (strcmp(key, "aileron_effectiveness") == 0 && dval > 0.0) g_params.aileronEffectiveness = dval;
            else if (strcmp(key, "rudder_effectiveness") == 0 && dval > 0.0) g_params.rudderEffectiveness = dval;
        } else if (strcmp(section, "weight_and_balance") == 0) {
            if (strcmp(key, "empty_weight") == 0 && dval > 0.0) g_params.emptyWeightLbs = dval;
            else if (strcmp(key, "max_gross_weight") == 0 && dval > 0.0) g_params.maxGrossWeightLbs = dval;
            else if (strcmp(key, "reference_datum_position") == 0) {
                sscanf_s(val, "%lf , %lf , %lf", &refLonFt, &refLatFt, &refVertFt);
            }
        }
    }
    fclose(fp);

    g_sysOut.isJet = isJet;
    g_sysOut.isGlider = isGlider;
    g_isHelo = (isHelo != 0);
    g_sysOut.gearRetractable = retractGear;
    g_sysOut.hasConstantSpeedProp = constProp;
    g_sysOut.gearPos = 1.0;
    if (hasEyepoint) {
        g_sysOut.eyeX = (rawEyeLatFt + refLatFt) * kFeetToMeters;
        g_sysOut.eyeY = (rawEyeVertFt + refVertFt) * kFeetToMeters;
        g_sysOut.eyeZ = (rawEyeLonFt + refLonFt) * kFeetToMeters;
    } else {
        g_sysOut.eyeX = -0.26;
        g_sysOut.eyeY = 0.55;
        g_sysOut.eyeZ = 0.10;
    }
    double totalCap = leftCap + rightCap + centerCap;
    if (totalCap > 1.0) {
        g_sysOut.fuelCapGal = totalCap;
        g_sysOut.fuelLeftGal = (leftCap > 0.0) ? leftCap : totalCap * 0.5;
        g_sysOut.fuelRightGal = (rightCap > 0.0) ? rightCap : (totalCap - g_sysOut.fuelLeftGal);
    }

    // Prefer a converted per-aircraft JSBSim model if present (except C172 which uses tuned c172r)
    char convertedId[64] = {0};
    const char* targetModel = map_cfg_to_jsbsim_model(cfgPath, isJet, isGlider, isHelo, engCount);
    if (cfgPath) {
        const char* p1 = strrchr(cfgPath, '\\');
        const char* p2 = strrchr(cfgPath, '/');
        const char* slash = (p1 && p2) ? (p1 > p2 ? p1 : p2) : (p1 ? p1 : p2);
        if (slash && slash > cfgPath) {
            const char* q = slash - 1;
            while (q > cfgPath && *q != '\\' && *q != '/') --q;
            if (*q == '\\' || *q == '/') ++q;
            size_t len = static_cast<size_t>(slash - q);
            size_t oi = 0;
            for (size_t i = 0; i < len && oi + 1 < sizeof(convertedId); ++i) {
                char c = q[i];
                if (isalnum(static_cast<unsigned char>(c))) convertedId[oi++] = static_cast<char>(tolower(static_cast<unsigned char>(c)));
                else if (c == '_' || c == '-') convertedId[oi++] = '_';
            }
            convertedId[oi] = '\0';
            if (oi > 0 && strcmp(convertedId, "c172") != 0) {
                char jsbRoot[512] = {0};
                resolve_jsbsim_root(jsbRoot, sizeof(jsbRoot));
                char xmlCheck[512] = {0};
                _snprintf_s(xmlCheck, sizeof(xmlCheck), _TRUNCATE, "%s/aircraft/%s/%s.xml", jsbRoot, convertedId, convertedId);
                FILE* fx = nullptr;
                if (fopen_s(&fx, xmlCheck, "rb") == 0 && fx) {
                    fclose(fx);
                    targetModel = convertedId;
                }
            }
        }
    }
    if (g_fdm && strcmp(g_jsbsimModel, targetModel) != 0) {
        char jsbRoot[512] = {0};
        resolve_jsbsim_root(jsbRoot, sizeof(jsbRoot));
        auto* nextFdm = new JSBSim::FGFDMExec();
        nextFdm->SetDebugLevel(0);
        nextFdm->SetRootDir(SGPath(jsbRoot));
        nextFdm->SetAircraftPath(SGPath("aircraft"));
        nextFdm->SetEnginePath(SGPath("engine"));
        nextFdm->SetSystemsPath(SGPath("systems"));
        if (nextFdm->LoadModel(targetModel)) {
            if (g_sim1Initialized && g_state.latDeg != 0.0) {
                g_initLat = g_state.latDeg;
                g_initLon = g_state.lonDeg;
                g_initAltM = g_state.altMeters;
                g_initHdg = g_state.headingDeg;
                g_initKts = g_state.airspeedKts;
            }
            delete g_fdm;
            g_fdm = nextFdm;
            _snprintf_s(g_jsbsimModel, sizeof(g_jsbsimModel), _TRUNCATE, "%s", targetModel);
            apply_aircraft_jsbsim_tuning(g_jsbsimModel);
            g_fdm->Setdt(1.0 / 120.0);
            apply_ic_to_jsbsim();
        } else {
            delete nextFdm;
        }
    }
    return 0;
}

int __cdecl Sim1_GetAircraftParams(FSX_AircraftParams* outParams) {
    if (!outParams) return -1;
    *outParams = g_params;
    return 0;
}

void __cdecl Sim1_SetGroundElevation(double groundMeters) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    g_groundAltMeters = groundMeters;
    if (g_fdm) g_fdm->GetInertial()->SetTerrainElevation(groundMeters * kMetersToFeet);
}

int __cdecl Sim1_GetOnGround(void) { return g_onGround ? 1 : 0; }

void __cdecl Sim1_SetFlaps(double flaps01) {
    g_flaps = (flaps01 < 0.0) ? 0.0 : (flaps01 > 1.0 ? 1.0 : flaps01);
}

double __cdecl Sim1_GetFlaps(void) { return g_flaps; }
int __cdecl Sim1_IsStalling(void) { return g_isStalling ? 1 : 0; }

int __cdecl Sim1_ConsumeTouchdown(void) {
    if (!g_touchdownPending) return 0;
    g_touchdownPending = false;
    return 1;
}

void __cdecl Sim1_SetBrakes(int brakesOn) { g_brakesOn = (brakesOn != 0); }

void __cdecl Sim1_SetAirspeed(double kts) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    g_initKts = (kts < 0.0) ? 0.0 : kts;
    apply_ic_to_jsbsim();
}

void __cdecl Sim1_SetSystemsInput(const FSX_SystemsInput* inSys) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (!inSys) return;
    g_sysIn = *inSys;
    if (g_sysIn.mixture < 0.0) g_sysIn.mixture = 0.0; else if (g_sysIn.mixture > 1.0) g_sysIn.mixture = 1.0;
    if (g_sysIn.propPitch < 0.0) g_sysIn.propPitch = 0.0; else if (g_sysIn.propPitch > 1.0) g_sysIn.propPitch = 1.0;
    if (g_sysIn.trim < -1.0) g_sysIn.trim = -1.0; else if (g_sysIn.trim > 1.0) g_sysIn.trim = 1.0;
    if (g_sysIn.spoilers < 0.0) g_sysIn.spoilers = 0.0; else if (g_sysIn.spoilers > 1.0) g_sysIn.spoilers = 1.0;
}

int __cdecl Sim1_GetSystemsState(FSX_SystemsState* outSys) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    if (!outSys) return -1;
    *outSys = g_sysOut;
    return 0;
}

void __cdecl Sim1_SetWeatherWind(double windDirDeg, double windSpeedKts, double turbulence) {
    std::lock_guard<std::mutex> lock(g_simMutex);
    g_wxWindDirDeg = windDirDeg;
    g_wxWindSpeedKts = (windSpeedKts < 0.0) ? 0.0 : windSpeedKts;
    g_wxTurbulence = (turbulence < 0.0) ? 0.0 : (turbulence > 1.0 ? 1.0 : turbulence);
}

} // extern "C"
