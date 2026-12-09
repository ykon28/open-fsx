// Clean-room sim1.dll powered by JSBSim 6-DoF Flight Dynamics Model (FGFDMExec)
#include "FGFDMExec.h"
#include "initialization/FGInitialCondition.h"
#include "models/FGPropagate.h"
#include "models/FGAuxiliary.h"
#include "models/FGInertial.h"
#include "models/FGPropulsion.h"

#include <ctype.h>
#include <math.h>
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

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 1.0 / 0.3048;
constexpr double kGearHeightMeters = 1.35;

JSBSim::FGFDMExec* g_fdm = nullptr;
FSX_AircraftState g_state = {};
FSX_AircraftParams g_params = {53.0, 115.0, 163.0, 2700.0, 180.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1663.0, 2550.0};
FSX_ControlInputs g_controls = {0.75, 0.0, 0.0, 0.0};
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

void trim_inplace(char* s) {
    char* p = s;
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (p != s) memmove(s, p, strlen(p) + 1);
    size_t len = strlen(s);
    while (len > 0 && isspace(static_cast<unsigned char>(s[len - 1]))) {
        s[--len] = '\0';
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
    double rpm = g_fdm->GetPropertyValue("propulsion/engine/engine-rpm");
    g_state.rpm = (rpm > 100.0) ? rpm : (650.0 + g_controls.throttle * 2000.0);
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
    g_fdm->SetPropertyValue("propulsion/magneto_cmd", 3);
    g_fdm->SetPropertyValue("fcs/mixture-cmd-norm", 1.0);
    g_fdm->SetPropertyValue("fcs/throttle-cmd-norm", g_controls.throttle);
    g_fdm->GetPropulsion()->InitRunning(-1);
    sync_state_from_jsbsim();
}

} // namespace

extern "C" {

int __cdecl Sim1_Init(void) {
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

    g_fdm = new JSBSim::FGFDMExec();
    g_fdm->SetDebugLevel(0);
#ifdef FSX_JSBSIM_ROOT
    g_fdm->SetRootDir(SGPath(FSX_JSBSIM_ROOT));
#else
    g_fdm->SetRootDir(SGPath("third_party/jsbsim"));
#endif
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
    g_controls.throttle = (throttle < 0.0) ? 0.0 : (throttle > 1.0 ? 1.0 : throttle);
    g_controls.elevator = elevator;
    g_controls.aileron = aileron;
    g_controls.rudder = rudder;
}

int __cdecl Sim1_Step(double dtSeconds) {
    if (!g_sim1Initialized || !g_fdm || dtSeconds <= 0.0) return -1;

    const bool prevOnGround = g_onGround;
    const double prevVsFpm = g_state.verticalSpeedFpm;

    g_fdm->GetInertial()->SetTerrainElevation(g_groundAltMeters * kMetersToFeet);
    g_fdm->SetPropertyValue("propulsion/magneto_cmd", 3);
    g_fdm->SetPropertyValue("fcs/mixture-cmd-norm", 1.0);
    g_fdm->SetPropertyValue("fcs/throttle-cmd-norm", g_controls.throttle);
    // JSBSim elevator convention: negative = pull back (nose up)
    g_fdm->SetPropertyValue("fcs/elevator-cmd-norm", -g_controls.elevator);
    g_fdm->SetPropertyValue("fcs/aileron-cmd-norm", g_controls.aileron);
    g_fdm->SetPropertyValue("fcs/rudder-cmd-norm", g_controls.rudder + (g_onGround ? g_controls.aileron * 0.6 : 0.0));
    g_fdm->SetPropertyValue("fcs/flap-cmd-norm", g_flaps);
    g_fdm->SetPropertyValue("fcs/left-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);
    g_fdm->SetPropertyValue("fcs/right-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);
    g_fdm->SetPropertyValue("fcs/center-brake-cmd-norm", g_brakesOn ? 1.0 : 0.0);

    int subSteps = static_cast<int>(dtSeconds * 120.0 + 0.5);
    if (subSteps < 1) subSteps = 1;
    if (subSteps > 24) subSteps = 24;
    for (int i = 0; i < subSteps; ++i) {
        g_fdm->Run();
    }

    sync_state_from_jsbsim();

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
    if (!g_sim1Initialized || !outState) return -1;
    *outState = g_state;
    return 0;
}

void __cdecl Sim1_SetPosition(double latDeg, double lonDeg, double altMeters, double headingDeg) {
    g_initLat = latDeg;
    g_initLon = lonDeg;
    g_initAltM = altMeters;
    g_initHdg = headingDeg;
    g_onGround = (altMeters <= g_groundAltMeters + kGearHeightMeters + 0.25);
    apply_ic_to_jsbsim();
}

int __cdecl Sim1_LoadAircraftConfig(const char* cfgPath) {
    if (!cfgPath || !*cfgPath) return -1;
    FILE* fp = nullptr;
    if (fopen_s(&fp, cfgPath, "r") != 0 || !fp) return -1;

    char line[512] = {};
    char section[64] = {};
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
        } else if (strcmp(section, "flight_tuning") == 0) {
            if (strcmp(key, "parasite_drag_scalar") == 0 && dval > 0.0) g_params.parasiteDragScalar = dval;
            else if (strcmp(key, "elevator_effectiveness") == 0 && dval > 0.0) g_params.elevatorEffectiveness = dval;
            else if (strcmp(key, "aileron_effectiveness") == 0 && dval > 0.0) g_params.aileronEffectiveness = dval;
            else if (strcmp(key, "rudder_effectiveness") == 0 && dval > 0.0) g_params.rudderEffectiveness = dval;
        } else if (strcmp(section, "weight_and_balance") == 0) {
            if (strcmp(key, "empty_weight") == 0 && dval > 0.0) g_params.emptyWeightLbs = dval;
            else if (strcmp(key, "max_gross_weight") == 0 && dval > 0.0) g_params.maxGrossWeightLbs = dval;
        }
    }
    fclose(fp);
    return 0;
}

int __cdecl Sim1_GetAircraftParams(FSX_AircraftParams* outParams) {
    if (!outParams) return -1;
    *outParams = g_params;
    return 0;
}

void __cdecl Sim1_SetGroundElevation(double groundMeters) {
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
    g_initKts = (kts < 0.0) ? 0.0 : kts;
    apply_ic_to_jsbsim();
}

} // extern "C"
