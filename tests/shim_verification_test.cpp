#include "../fsx_shared_types.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

template <typename Fn>
static Fn resolve_ordinal(HMODULE mod, WORD ord) {
    FARPROC proc = GetProcAddress(mod, MAKEINTRESOURCEA(ord));
    assert(proc != nullptr && "Missing expected ordinal export");
    return reinterpret_cast<Fn>(reinterpret_cast<void*>(proc));
}

static void test_util_dll() {
    HMODULE hUtil = LoadLibraryA("util.dll");
    assert(hUtil != nullptr);

    using ToDegFn    = void(__cdecl*)(const LATLONALT*, double*);
    using ToMetersFn = void(__cdecl*)(const LATLONALT*, const LATLONALT*, XYZF64*);
    using MetersToLlaFn = void(__cdecl*)(const XYZF64*, LATLONALT*);
    using AddOffsetFn = void(__cdecl*)(const XYZF64*, const LATLONALT*, LATLONALT*);
    using ParseGuidFn = int(__cdecl*)(const char*, UUID*);
    using QiFn        = int(__cdecl*)(void*, const GUID*, const GUID*, void**);

    auto pToDeg      = resolve_ordinal<ToDegFn>(hUtil, 116);
    auto pToMeters   = resolve_ordinal<ToMetersFn>(hUtil, 109);
    auto pMetersToLla = resolve_ordinal<MetersToLlaFn>(hUtil, 114);
    auto pAddOffset  = resolve_ordinal<AddOffsetFn>(hUtil, 117);
    auto pParseGuid  = resolve_ordinal<ParseGuidFn>(hUtil, 210);
    auto pQI         = resolve_ordinal<QiFn>(hUtil, 1);

    // Geodesy round-trip
    XYZF64 origin_m = {0.0, 250.0, 0.0};
    LATLONALT base_lla = {};
    pMetersToLla(&origin_m, &base_lla);

    XYZF64 delta_m = {500.0, 50.0, 1000.0};
    LATLONALT moved_lla = {};
    pAddOffset(&delta_m, &base_lla, &moved_lla);

    double deg[3] = {};
    pToDeg(&moved_lla, deg);
    assert(fabs(deg[2] - 300.0) < 1e-3);

    XYZF64 zero_delta = {1.0, 1.0, 1.0};
    pToMeters(&moved_lla, &moved_lla, &zero_delta);
    assert(fabs(zero_delta.x) < 1e-9);
    assert(fabs(zero_delta.y) < 1e-9);
    assert(fabs(zero_delta.z) < 1e-9);

    // GUID parsing
    UUID g1 = {}, g2 = {};
    assert(pParseGuid("{12345678-1234-5678-9ABC-DEF012345678}", &g1) == 1);
    assert(pParseGuid("12345678-1234-5678-9abc-def012345678", &g2) == 1);
    assert(g1.Data1 == 0x12345678 && g1.Data2 == 0x1234 && g1.Data3 == 0x5678);
    assert(memcmp(&g1, &g2, sizeof(UUID)) == 0);
    assert(pParseGuid("not-a-guid", &g1) == 0);

    // QueryInterface helper
    int dummyObj = 42;
    void* outObj = nullptr;
    assert(pQI(&dummyObj, &g1, &g2, &outObj) == S_OK && outObj == &dummyObj);

    FreeLibrary(hUtil);
    printf("[PASS] util.dll ordinal verification\n");
}

static void test_api_dll() {
    HMODULE hApi = LoadLibraryA("API.dll");
    assert(hApi != nullptr);

    using MemInitFn     = int(__cdecl*)(void);
    using MemShutdownFn = void(__cdecl*)(void);
    using MemAllocFn    = int(__cdecl*)(int, SIZE_T, void**, int);
    using MemFreeFn     = int(__cdecl*)(void**);
    using MemMoveFn     = int(__cdecl*)(void*, const void*, size_t);
    using StrNCopyFn    = LPSTR(__cdecl*)(LPSTR, const char*, int);
    using SafeStrLenFn  = int(__cdecl*)(const char*);
    using GetAppFn      = void**(__cdecl*)(void);

    auto pMemInit     = resolve_ordinal<MemInitFn>(hApi, 104);
    auto pMemShutdown = resolve_ordinal<MemShutdownFn>(hApi, 105);
    auto pMemAlloc    = resolve_ordinal<MemAllocFn>(hApi, 107);
    auto pMemFree     = resolve_ordinal<MemFreeFn>(hApi, 109);
    auto pMemMove     = resolve_ordinal<MemMoveFn>(hApi, 111);
    auto pStrNCopy    = resolve_ordinal<StrNCopyFn>(hApi, 158);
    auto pSafeStrLen  = resolve_ordinal<SafeStrLenFn>(hApi, 160);
    auto pGetApp      = reinterpret_cast<GetAppFn>(reinterpret_cast<void*>(GetProcAddress(hApi, "GetApplication")));
    assert(pGetApp != nullptr);

    assert(pMemInit() == 1);
    void* buf = nullptr;
    assert(pMemAlloc(0, 64, &buf, 1) == 1 && buf != nullptr);
    const char* msg = "FSX_SHIM";
    assert(pMemMove(buf, msg, 9) == 1);
    assert(strcmp(static_cast<const char*>(buf), "FSX_SHIM") == 0);
    assert(pMemFree(&buf) == 1 && buf == nullptr);
    pMemShutdown();

    char outStr[8] = {};
    pStrNCopy(outStr, "ABCDEFGHIJ", sizeof(outStr));
    assert(pSafeStrLen(outStr) == 7);
    assert(pSafeStrLen(nullptr) == 0);
    assert(pGetApp() != nullptr);

    FreeLibrary(hApi);
    printf("[PASS] API.dll ordinal verification\n");
}

static void test_simscheduler_dll() {
    HMODULE hSched = LoadLibraryA("simscheduler.dll");
    assert(hSched != nullptr);

    using InitFn       = int(__cdecl*)(void);
    using DeinitFn     = void(__cdecl*)(void);
    using GetSchedFn   = void*(__cdecl*)(void);
    using SetCbFn      = void(__cdecl*)(void*);
    using SetSimObjFn  = void(__cdecl*)(int*);
    using GetDtFn      = double(__cdecl*)(void);
    using GetEffRateFn = int32_t(__cdecl*)(void);
    using SetRateFn    = void(__cdecl*)(int32_t);
    using GetRateFn    = int32_t(__cdecl*)(void);

    auto pInit       = resolve_ordinal<InitFn>(hSched, 1);
    auto pDeinit     = resolve_ordinal<DeinitFn>(hSched, 2);
    auto pGetSched   = resolve_ordinal<GetSchedFn>(hSched, 3);
    auto pSetCb      = resolve_ordinal<SetCbFn>(hSched, 4);
    auto pSetSimObj  = resolve_ordinal<SetSimObjFn>(hSched, 5);
    auto pGetDt      = resolve_ordinal<GetDtFn>(hSched, 6);
    auto pGetEffRate = resolve_ordinal<GetEffRateFn>(hSched, 7);
    auto pSetRate    = resolve_ordinal<SetRateFn>(hSched, 8);
    auto pGetRate    = resolve_ordinal<GetRateFn>(hSched, 9);

    assert(pInit() == 1);
    assert(pGetSched() != nullptr);
    int fakeObj = 7;
    pSetCb(reinterpret_cast<void*>(0x1234));
    pSetSimObj(&fakeObj);
    assert(pGetDt() > 0.0);

    pSetRate(25);
    assert(pGetRate() == 25);
    assert(pGetEffRate() == 25);

    pSetRate(120);
    assert(pGetRate() == 120);
    assert(pGetEffRate() == 60); // Clamped to maxRate (60)

    pDeinit();
    FreeLibrary(hSched);
    printf("[PASS] simscheduler.dll ordinal verification\n");
}

static void test_sim1_systems_and_multiaircraft() {
    HMODULE hSim1 = LoadLibraryA("sim1.dll");
    assert(hSim1 != nullptr);

    struct FSX_SystemsInput {
        double mixture, propPitch, trim, spoilers;
        int    gearDownCmd, magnetos, masterBattery, alternatorOn, avionicsMaster, fuelSelector, pitotHeat, lightMask;
    };
    struct FSX_SystemsState {
        double gearPos;
        int    gearRetractable, gearWarning;
        double fuelLeftGal, fuelRightGal, fuelCapGal, fuelFlowGph;
        double busVolts, batteryAmps, oilTempC, oilPressPsi, egtDegC, vacuumInHg;
        double trimPos, spoilerPos, mixturePos, propPos;
        int    engineRunning, isJet, isGlider, hasConstantSpeedProp;
        double eyeX, eyeY, eyeZ;
    };

    using InitFn     = int(__cdecl*)(void);
    using DeinitFn   = void(__cdecl*)(void);
    using StepFn     = int(__cdecl*)(double);
    using LoadCfgFn  = int(__cdecl*)(const char*);
    using SetSysFn   = void(__cdecl*)(const FSX_SystemsInput*);
    using GetSysFn   = int(__cdecl*)(FSX_SystemsState*);

    auto pInit    = resolve_ordinal<InitFn>(hSim1, 1);
    auto pDeinit  = resolve_ordinal<DeinitFn>(hSim1, 2);
    auto pStep    = resolve_ordinal<StepFn>(hSim1, 3);
    auto pLoadCfg = resolve_ordinal<LoadCfgFn>(hSim1, 7);
    auto pSetSys  = resolve_ordinal<SetSysFn>(hSim1, 17);
    auto pGetSys  = resolve_ordinal<GetSysFn>(hSim1, 18);

    assert(pInit() == 0);
    FSX_SystemsState st = {};
    assert(pGetSys(&st) == 0);
    assert(st.busVolts > 20.0);

    // Fuel cutoff stops fuel flow & engine
    FSX_SystemsInput si = {1.0, 1.0, 0.0, 0.0, 1, 3, 1, 1, 1, 0, 0, 3};
    pSetSys(&si);
    assert(pStep(0.05) == 0);
    assert(pGetSys(&st) == 0);
    assert(st.fuelFlowGph == 0.0);
    assert(st.engineRunning == 0);

    // Master battery off drops bus voltage to 0
    si.masterBattery = 0;
    pSetSys(&si);
    assert(pStep(0.05) == 0);
    assert(pGetSys(&st) == 0);
    assert(st.busVolts == 0.0);

    // Multi-aircraft config switch to B737_800 if installed
    const char* b737Cfg = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\SimObjects\\Airplanes\\B737_800\\aircraft.cfg";
    if (GetFileAttributesA(b737Cfg) != INVALID_FILE_ATTRIBUTES) {
        assert(pLoadCfg(b737Cfg) == 0);
        si.fuelSelector = 3;
        si.masterBattery = 1;
        si.gearDownCmd = 0;
        pSetSys(&si);
        for (int i = 0; i < 40; ++i) assert(pStep(0.1) == 0);
        assert(pGetSys(&st) == 0);
        assert(st.isJet == 1);
        assert(st.gearRetractable == 1);
        assert(st.gearPos < 0.05);
    }

    assert(GetProcAddress(hSim1, MAKEINTRESOURCEA(19)) != nullptr);
    pDeinit();
    FreeLibrary(hSim1);

    HMODULE hG3d = LoadLibraryA("g3d.dll");
    assert(hG3d != nullptr);
    assert(GetProcAddress(hG3d, MAKEINTRESOURCEA(29)) != nullptr);
    assert(GetProcAddress(hG3d, MAKEINTRESOURCEA(30)) != nullptr);
    assert(GetProcAddress(hG3d, MAKEINTRESOURCEA(31)) != nullptr);
    FreeLibrary(hG3d);

    printf("[PASS] sim1 systems & multi-aircraft + g3d VC ordinal verification\n");
}

static void test_weather_dll() {
    HMODULE hWx = LoadLibraryA("weather.dll");
    assert(hWx != nullptr);

    struct FSX_SkyState {
        double sunDirX, sunDirY, sunDirZ, visibilityMeters, cloudCoverage, windDirDeg, windSpeedKts, timeOfDayHours;
        double cloudBaseM, cloudTopM;
        int    precipType;
        double precipIntensity, turbulence;
    };

    using InitFn      = void(__cdecl*)(void);
    using DeinitFn    = void(__cdecl*)(void);
    using MetarFn     = int(__cdecl*)(const char*);
    using GetSkyFn    = int(__cdecl*)(FSX_SkyState*);
    using SetPresetFn = int(__cdecl*)(int);

    auto pInit   = resolve_ordinal<InitFn>(hWx, 1);
    auto pDeinit = resolve_ordinal<DeinitFn>(hWx, 2);
    auto pMetar  = resolve_ordinal<MetarFn>(hWx, 35);
    auto pGetSky = resolve_ordinal<GetSkyFn>(hWx, 41);
    auto pPreset = resolve_ordinal<SetPresetFn>(hWx, 42);

    pInit();
    assert(pMetar("LGAV 24018G28KT 3SM +TSRA OVC015 Q0998") == 0);
    FSX_SkyState sky = {};
    assert(pGetSky(&sky) == 0);
    assert(sky.windDirDeg == 240.0);
    assert(sky.windSpeedKts == 18.0);
    assert(sky.cloudCoverage > 0.85);
    assert(sky.precipType == 1);
    assert(sky.turbulence > 0.3);

    assert(pPreset(6) == 0); // Heavy Snows preset (whiteout.WTB)
    assert(pGetSky(&sky) == 0);
    assert(sky.precipType == 2);

    pDeinit();
    FreeLibrary(hWx);
    printf("[PASS] weather.dll METAR, presets & sky state verification\n");
}

static void test_sound_dll() {
    HMODULE hSnd = LoadLibraryA("sound.dll");
    assert(hSnd != nullptr);

    struct FSX_SpatialSoundSource {
        int    kind;
        double x, y, z;
        double speedKts;
    };

    using InitFn     = int(__cdecl*)(void);
    using DeinitFn   = void(__cdecl*)(void);
    using ListenFn   = void(__cdecl*)(double, double, double, int);
    using LoadSetFn  = int(__cdecl*)(const char*);
    using SpatialFn  = void(__cdecl*)(const FSX_SpatialSoundSource*, int, double);
    using EnvFn      = void(__cdecl*)(double, int, int, int, int, int);

    auto pInit    = resolve_ordinal<InitFn>(hSnd, 3);
    auto pDeinit  = resolve_ordinal<DeinitFn>(hSnd, 4);
    auto pListen  = resolve_ordinal<ListenFn>(hSnd, 5);
    auto pLoadSet = resolve_ordinal<LoadSetFn>(hSnd, 9);
    auto pSpatial = resolve_ordinal<SpatialFn>(hSnd, 10);
    auto pEnv     = resolve_ordinal<EnvFn>(hSnd, 11);

    assert(pInit() == 0);
    pListen(0.0, 100.0, 0.0, 1); // muted for CI test
    const char* b737Snd = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\SimObjects\\Airplanes\\B737_800\\sound";
    if (GetFileAttributesA(b737Snd) != INVALID_FILE_ATTRIBUTES) {
        assert(pLoadSet(b737Snd) == 0);
    }
    FSX_SpatialSoundSource src = {1, 80.0, 100.0, 50.0, 140.0};
    pSpatial(&src, 1, 0.0);
    pEnv(120.0, 0, 1, 1, 0, 1);
    pDeinit();
    FreeLibrary(hSnd);
    printf("[PASS] sound.dll sound.cfg & stereo spatial audio verification\n");
}

static void test_ui_and_graphics_polish() {
    HMODULE hG2d = LoadLibraryA("g2d.dll");
    assert(hG2d != nullptr);
    using DrawSetupFn = int(__cdecl*)(const void*);
    using HitSetupFn  = int(__cdecl*)(int, int, int*);
    auto pDrawSetup = resolve_ordinal<DrawSetupFn>(hG2d, 27);
    auto pHitSetup  = resolve_ordinal<HitSetupFn>(hG2d, 28);
    assert(pDrawSetup != nullptr);
    int act = -1;
    assert(pHitSetup(0, 0, &act) == 0);
    FreeLibrary(hG2d);

    HMODULE hG3d = LoadLibraryA("g3d.dll");
    assert(hG3d != nullptr);
    using SetGfxFn = void(__cdecl*)(int, int);
    auto pSetGfx = resolve_ordinal<SetGfxFn>(hG3d, 34);
    assert(pSetGfx != nullptr);
    pSetGfx(1, 1);
    FreeLibrary(hG3d);
    printf("[PASS] g2d.dll Flight Setup UI & g3d.dll graphics options verification\n");
}

int main() {
    test_util_dll();
    test_api_dll();
    test_simscheduler_dll();
    test_sim1_systems_and_multiaircraft();
    test_weather_dll();
    test_sound_dll();
    test_ui_and_graphics_polish();
    printf("All FSX ordinal DLL shim tests passed!\n");
    return 0;
}
