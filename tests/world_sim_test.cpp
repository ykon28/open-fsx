#include "../shims/simconnect_server.h"
#include <windows.h>
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

template <typename Fn>
static Fn resolve_ord(HMODULE mod, WORD ord) {
    FARPROC proc = GetProcAddress(mod, MAKEINTRESOURCEA(ord));
    assert(proc != nullptr);
    return reinterpret_cast<Fn>(reinterpret_cast<void*>(proc));
}

struct FSX_AircraftState {
    double latDeg, lonDeg, altMeters;
    double airspeedKts, headingDeg, pitchDeg, bankDeg, verticalSpeedFpm, rpm;
};

struct FSX_Atmosphere {
    double temperatureC, pressureHpa, windDirDeg, windSpeedKts, visibilityMeters;
};

static void test_terrain_and_sim1() {
    HMODULE hTerrain = LoadLibraryA("terrain.dll");
    HMODULE hSim1    = LoadLibraryA("sim1.dll");
    assert(hTerrain && hSim1);

    auto pTerrInit  = resolve_ord<void(__cdecl*)(void)>(hTerrain, 1);
    auto pTerrDeinit = resolve_ord<void(__cdecl*)(void)>(hTerrain, 2);
    auto pGetElev   = resolve_ord<int(__cdecl*)(double, double, double*)>(hTerrain, 10);
    auto pGetSurf   = resolve_ord<int(__cdecl*)(double, double, int32_t*)>(hTerrain, 11);
    auto pGetLod    = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 22);

    pTerrInit();
    assert(pGetLod() == 13);
    double groundElev = -1.0;
    int32_t surfType = -1;
    assert(pGetElev(47.4502, -122.3088, &groundElev) == 0 && groundElev >= 0.0);
    assert(pGetSurf(47.4502, -122.3088, &surfType) == 0 && (surfType == 0 || surfType == 1));

    // Real FSX Greece BGL test (LGAD Andravida & LGZA Zakynthos)
    const char* bglPath = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\APX53180.bgl";
    if (GetFileAttributesA(bglPath) != INVALID_FILE_ATTRIBUTES) {
        struct FSX_BGLRunway { double latDeg, lonDeg; float altMeters, lengthMeters, widthMeters, headingDeg; uint8_t rwyNumber; };
        struct FSX_BGLAirport { char icao[8]; double latDeg, lonDeg; float altMeters; int32_t runwayCount; FSX_BGLRunway runways[4]; };
        auto pLoadBgl = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 23);
        auto pApCount = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 24);
        auto pGetAp   = resolve_ord<int(__cdecl*)(int32_t, FSX_BGLAirport*)>(hTerrain, 25);

        int loaded = pLoadBgl(bglPath);
        assert(loaded > 0 && pApCount() == loaded);
        auto pTaxiCt  = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 26);
        auto pApronCt = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 28);
        assert(pTaxiCt() > 0 && pApronCt() > 0);
        bool foundLgad = false, foundLgza = false;
        for (int32_t i = 0; i < loaded; ++i) {
            FSX_BGLAirport ap = {};
            assert(pGetAp(i, &ap) == 0);
            if (strcmp(ap.icao, "LGAD") == 0) {
                foundLgad = true;
                assert(ap.runwayCount >= 1 && ap.runways[0].lengthMeters > 3000.0f);
            } else if (strcmp(ap.icao, "LGZA") == 0) {
                foundLgza = true;
                assert(ap.runwayCount >= 1 && ap.runways[0].lengthMeters > 2100.0f);
            }
        }
        assert(foundLgad && foundLgza);
        printf("[PASS] Real FSX APX53180.bgl parsed (%d Greek airports, LGAD + LGZA verified)\n", loaded);
    }

    // LGAV (Athens) ground operations: parking spots, taxiways, and COM frequencies
    const char* lgavBgl = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\APX54180.bgl";
    if (GetFileAttributesA(lgavBgl) != INVALID_FILE_ATTRIBUTES) {
        auto pLoadBgl  = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 23);
        auto pTaxiCt   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 26);
        auto pParkCt   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 44);
        auto pComCt    = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 61);
        assert(pLoadBgl(lgavBgl) > 0);
        assert(pParkCt() >= 50 && pTaxiCt() >= 500 && pComCt() > 0);
        printf("[PASS] Real FSX LGAV APX54180.bgl ground ops verified (parking=%d, taxiways=%d, coms=%d)\n",
               pParkCt(), pTaxiCt(), pComCt());
    }

    const char* obxPath = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\OBX53180.bgl";
    if (GetFileAttributesA(obxPath) != INVALID_FILE_ATTRIBUTES) {
        auto pLoadObx = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 30);
        auto pObjCt   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 31);
        int objLoaded = pLoadObx(obxPath);
        assert(objLoaded > 0 && pObjCt() == objLoaded);
        printf("[PASS] Real FSX OBX53180.bgl parsed (%d scenery objects)\n", objLoaded);
    }

    const char* cvxPath = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\cvx5318.bgl";
    if (GetFileAttributesA(cvxPath) != INVALID_FILE_ATTRIBUTES) {
        auto pLoadCvx   = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 33);
        auto pWaterCt   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 34);
        auto pShoreCt   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 35);
        auto pIsWater   = resolve_ord<int(__cdecl*)(double, double)>(hTerrain, 38);
        int cvxLoaded = pLoadCvx(cvxPath);
        assert(cvxLoaded > 0 && pWaterCt() > 0 && pShoreCt() > 0);
        // Ionian Sea between Zakynthos and Peloponnese is water (0.0m); LGZA runway is land
        assert(pIsWater(37.82, 21.05) == 1);
        assert(pIsWater(37.7509, 20.8843) == 0);
        double seaAlt = -1.0;
        assert(pGetElev(37.82, 21.05, &seaAlt) == 0 && seaAlt == 0.0);
        printf("[PASS] Real FSX cvx5318.bgl parsed (%d water polys, %d shorelines)\n", pWaterCt(), pShoreCt());
    }

    const char* demPath = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\dem0602.bgl";
    if (GetFileAttributesA(demPath) != INVALID_FILE_ATTRIBUTES) {
        auto pLoadTrq1 = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 39);
        auto pTrq1Ct   = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 40);
        int tiles = pLoadTrq1(demPath);
        assert(tiles == 9983 && pTrq1Ct() == 9983);
        printf("[PASS] Real FSX dem0602.bgl TRQ1 parsed (%d QMID tiles)\n", tiles);
    }

    const char* nvxPath = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\Scenery\\0602\\scenery\\NVX06020.bgl";
    if (GetFileAttributesA(nvxPath) != INVALID_FILE_ATTRIBUTES) {
        struct FSX_BGLNavaid {
            char ident[8]; char name[32]; uint8_t type, hasDme, hasGs, reserved;
            double latDeg, lonDeg;
            float altMeters, freqKhz, rangeNm, magVarDeg, locHeadingDeg, locWidthDeg;
            double gsLatDeg, gsLonDeg; float gsAltMeters, gsPitchDeg;
        };
        struct FSX_BGLComFreq { char airportIcao[8]; char name[32]; uint16_t comType, reserved; float freqMhz; };
        struct FSX_NavRadioState {
            int tuned, hasDme, hasGs, toFrom; char ident[8]; char name[32];
            float radialDeg, bearingDeg, cdiDeflection, gsDeflection, dmeNm;
        };
        auto pLoadNvx  = resolve_ord<int(__cdecl*)(const char*)>(hTerrain, 58);
        auto pNavCt    = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 59);
        auto pGetNav   = resolve_ord<int(__cdecl*)(int32_t, FSX_BGLNavaid*)>(hTerrain, 60);
        auto pComCt    = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 61);
        auto pGetCom   = resolve_ord<int(__cdecl*)(int32_t, FSX_BGLComFreq*)>(hTerrain, 62);
        auto pCompNav  = resolve_ord<int(__cdecl*)(double, double, double, float, float, int, FSX_NavRadioState*)>(hTerrain, 64);

        int nCnt = pLoadNvx(nvxPath);
        assert(nCnt > 100 && pNavCt() == nCnt && pComCt() > 0);
        bool foundAra = false, foundIprv = false, foundLgadCom = false;
        for (int32_t i = 0; i < nCnt; ++i) {
            FSX_BGLNavaid nv = {};
            assert(pGetNav(i, &nv) == 0);
            if (strcmp(nv.ident, "ARA") == 0 && fabsf(nv.freqKhz - 112700.0f) < 5.0f) foundAra = true;
            if (strcmp(nv.ident, "IPRV") == 0 && nv.type == 6 && nv.hasGs && nv.hasDme) foundIprv = true;
        }
        for (int32_t i = 0; i < pComCt(); ++i) {
            FSX_BGLComFreq cf = {};
            assert(pGetCom(i, &cf) == 0);
            if (strcmp(cf.airportIcao, "LGAD") == 0 && fabsf(cf.freqMhz - 120.65f) < 0.05f) foundLgadCom = true;
        }
        assert(foundAra && foundIprv && foundLgadCom);

        FSX_NavRadioState rx = {};
        assert(pCompNav(37.92013, 21.29265, 300.0, 112700.0f, 30.0f, 0, &rx) == 0);
        assert(rx.tuned == 1 && strcmp(rx.ident, "ARA") == 0 && rx.hasDme == 1 && rx.dmeNm > 5.0f && rx.dmeNm < 25.0f);

        FSX_NavRadioState ilsRx = {};
        assert(pCompNav(38.90, 20.68, 500.0, 110900.0f, 70.0f, 0, &ilsRx) == 0);
        assert(ilsRx.tuned == 1 && strcmp(ilsRx.ident, "IPRV") == 0 && ilsRx.hasGs == 1 && ilsRx.hasDme == 1);
        printf("[PASS] Real FSX NVX06020/APX53180 Navaids & COM verified (%d navaids, %d COMs, ARA DME=%.1fnm, IPRV GS=%.2f)\n",
               nCnt, pComCt(), rx.dmeNm, ilsRx.gsDeflection);
    }

    auto pSimInit   = resolve_ord<int(__cdecl*)(void)>(hSim1, 1);
    auto pSimDeinit = resolve_ord<void(__cdecl*)(void)>(hSim1, 2);
    auto pSimStep   = resolve_ord<int(__cdecl*)(double)>(hSim1, 3);
    auto pGetState  = resolve_ord<int(__cdecl*)(FSX_AircraftState*)>(hSim1, 4);
    auto pSetCtrl   = resolve_ord<void(__cdecl*)(double, double, double, double)>(hSim1, 5);

    assert(pSimInit() == 0);
    const char* c172Cfg = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX\\SimObjects\\Airplanes\\C172\\aircraft.cfg";
    if (GetFileAttributesA(c172Cfg) != INVALID_FILE_ATTRIBUTES) {
        struct FSX_AircraftParams {
            double flapsUpStallSpeed, cruiseSpeed, maxIndicatedSpeed;
            double maxRatedRpm, maxRatedHp, powerScalar, parasiteDragScalar;
            double elevatorEffectiveness, aileronEffectiveness, rudderEffectiveness;
            double emptyWeightLbs, maxGrossWeightLbs;
        };
        auto pLoadCfg   = resolve_ord<int(__cdecl*)(const char*)>(hSim1, 7);
        auto pGetParams = resolve_ord<int(__cdecl*)(FSX_AircraftParams*)>(hSim1, 8);
        assert(pLoadCfg(c172Cfg) == 0);
        FSX_AircraftParams prm = {};
        assert(pGetParams(&prm) == 0);
        assert(fabs(prm.cruiseSpeed - 115.0) < 1e-6);
        assert(fabs(prm.maxRatedRpm - 2700.0) < 1e-6);
        printf("[PASS] Real FSX C172 aircraft.cfg loaded (cruise=%.1fkt, maxRPM=%.0f)\n", prm.cruiseSpeed, prm.maxRatedRpm);
    }
    FSX_AircraftState s0 = {}, s1 = {};
    assert(pGetState(&s0) == 0);
    pSetCtrl(1.0, 0.2, 0.0, 0.0); // Full throttle, gentle climb
    for (int i = 0; i < 10; ++i) {
        assert(pSimStep(0.1) == 0);
    }
    assert(pGetState(&s1) == 0);
    assert(s1.latDeg > s0.latDeg);
    assert(s1.altMeters > s0.altMeters);
    assert(s1.rpm > s0.rpm);

    // Ground physics, takeoff roll & flaps test
    auto pSetGnd  = resolve_ord<void(__cdecl*)(double)>(hSim1, 9);
    auto pOnGnd   = resolve_ord<int(__cdecl*)(void)>(hSim1, 10);
    auto pSetFlp  = resolve_ord<void(__cdecl*)(double)>(hSim1, 11);
    auto pSetPos  = resolve_ord<void(__cdecl*)(double, double, double, double)>(hSim1, 6);
    auto pSetKts  = resolve_ord<void(__cdecl*)(double)>(hSim1, 16);
    pSetGnd(10.0);
    pSetPos(37.92, 21.29, 11.35, 167.0);
    pSetKts(0.0);
    pSetFlp(0.5);
    assert(pOnGnd() == 1);
    pSetCtrl(1.0, 0.4, 0.0, 0.0);
    for (int i = 0; i < 180; ++i) assert(pSimStep(0.1) == 0);
    FSX_AircraftState toState = {};
    assert(pGetState(&toState) == 0);
    printf("  [JSBSim Takeoff] alt=%.2fm kts=%.1f pitch=%.1f rpm=%.0f onGnd=%d\n",
           toState.altMeters, toState.airspeedKts, toState.pitchDeg, toState.rpm, pOnGnd());
    assert(pOnGnd() == 0); // Rotated & lifted off runway!

    // Idle-throttle glide descent test (aerodynamic sink without pushing nose down)
    FSX_AircraftState preGlide = {}, postGlide = {};
    pSetPos(37.92, 21.29, 1000.0, 167.0);
    pSetKts(75.0);
    pSetFlp(0.0);
    pSetCtrl(0.0, 0.0, 0.0, 0.0);
    assert(pGetState(&preGlide) == 0);
    for (int i = 0; i < 50; ++i) assert(pSimStep(0.1) == 0);
    assert(pGetState(&postGlide) == 0);
    assert(postGlide.altMeters < preGlide.altMeters && postGlide.verticalSpeedFpm < -50.0);
    printf("[PASS] Ground physics, takeoff roll & aerodynamic glide descent verified\n");

    pSimDeinit();
    pTerrDeinit();
    FreeLibrary(hSim1);
    FreeLibrary(hTerrain);
    printf("[PASS] terrain.dll + sim1.dll flight integration\n");
}

static void test_weather_and_sound() {
    HMODULE hWeather = LoadLibraryA("weather.dll");
    HMODULE hSound   = LoadLibraryA("sound.dll");
    assert(hWeather && hSound);

    auto pWxInit    = resolve_ord<void(__cdecl*)(void)>(hWeather, 1);
    auto pWxDeinit  = resolve_ord<void(__cdecl*)(void)>(hWeather, 2);
    auto pWxDefault = resolve_ord<int(__cdecl*)(FSX_Atmosphere*)>(hWeather, 4);
    auto pWxMetar   = resolve_ord<int(__cdecl*)(const char*)>(hWeather, 35);
    auto pWxAtAlt   = resolve_ord<int(__cdecl*)(double, FSX_Atmosphere*)>(hWeather, 39);

    pWxInit();
    FSX_Atmosphere isa = {}, at1k = {};
    assert(pWxDefault(&isa) == 0);
    assert(fabs(isa.temperatureC - 15.0) < 1e-6);
    assert(fabs(isa.pressureHpa - 1013.2) < 1e-6);

    assert(pWxMetar("KSEA 18012KT Q1015") == 0);
    assert(pWxAtAlt(1000.0, &at1k) == 0);
    assert(fabs(at1k.temperatureC - 8.5) < 1e-3);
    assert(at1k.pressureHpa < 910.0 && at1k.pressureHpa > 890.0);
    assert(fabs(at1k.windDirDeg - 180.0) < 1e-6 && fabs(at1k.windSpeedKts - 12.0) < 1e-6);
    pWxDeinit();

    auto pSndInit   = resolve_ord<int(__cdecl*)(void)>(hSound, 3);
    auto pSndDeinit = resolve_ord<void(__cdecl*)(void)>(hSound, 4);
    auto pSndListen = resolve_ord<void(__cdecl*)(double, double, double, int)>(hSound, 5);
    auto pSndMuted  = resolve_ord<int(__cdecl*)(void)>(hSound, 6);
    auto pSndEng    = resolve_ord<void(__cdecl*)(double, double)>(hSound, 7);

    assert(pSndInit() == 0);
    pSndListen(0.0, 1000.0, 0.0, 1);
    assert(pSndMuted() == 1);
    pSndEng(2400.0, 0.75);
    pSndDeinit();

    // Live SimConnect TCP server loopback test (ephemeral port 0)
    CleanSimConnectServer srv;
    assert(srv.start(0) && srv.port() > 0);
    SOCKET cli = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    assert(cli != INVALID_SOCKET);
    sockaddr_in sa = {};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(srv.port());
    assert(connect(cli, reinterpret_cast<const sockaddr*>(&sa), sizeof(sa)) == 0);
    const char* req = "GET_STATE\n";
    send(cli, req, static_cast<int>(strlen(req)), 0);
    srv.pump(37.92013, 21.29265, 280.0, 115.0, 167.0, 0.0, 0.0, 0.0, 2400.0);
    char rx[256] = {};
    int n = recv(cli, rx, sizeof(rx) - 1, 0);
    assert(n > 0 && strstr(rx, "\"lat\":37.920130") != nullptr);
    closesocket(cli);
    srv.stop();
    printf("[PASS] Live SimConnect TCP server telemetry verified (port=%u)\n", srv.port());

    FreeLibrary(hSound);
    FreeLibrary(hWeather);
    printf("[PASS] weather.dll + sound.dll verification\n");
}

static void test_europe_scenery_streaming() {
    const char* fsxRoot = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX";
    if (GetFileAttributesA(fsxRoot) == INVALID_FILE_ATTRIBUTES) return;

    HMODULE hTerrain = LoadLibraryA("terrain.dll");
    assert(hTerrain != nullptr);
    auto pInit   = resolve_ord<void(__cdecl*)(void)>(hTerrain, 1);
    auto pDeinit = resolve_ord<void(__cdecl*)(void)>(hTerrain, 2);
    auto pElev   = resolve_ord<int(__cdecl*)(double, double, double*)>(hTerrain, 10);
    auto pTrqCt  = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 40);
    auto pLoadRg = resolve_ord<int(__cdecl*)(const char*, double, double)>(hTerrain, 46);
    auto pFindAp = resolve_ord<int(__cdecl*)(const char*, const char*, void*)>(hTerrain, 47);
    auto pVecCt  = resolve_ord<int32_t(__cdecl*)(void)>(hTerrain, 54);

    pDeinit();
    pInit();
    struct ApStub { char icao[8]; char name[64]; double lat, lon; float alt; int32_t rwyCt; uint8_t pad[1024]; };
    const struct { const char* icao; double lat, lon; } hubs[4] = {
        {"EGLL", 51.4706, -0.4619},
        {"LFPG", 49.0097,  2.5479},
        {"EDDF", 50.0379,  8.5622},
        {"LGAV", 37.9364, 23.9445},
    };
    for (int i = 0; i < 4; ++i) {
        assert(pLoadRg(fsxRoot, hubs[i].lat, hubs[i].lon) == 0);
        ApStub ap = {};
        assert(pFindAp(fsxRoot, hubs[i].icao, &ap) == 0);
        double alt = -9999.0;
        assert(pElev(hubs[i].lat, hubs[i].lon, &alt) == 0 && alt > -50.0 && alt < 3000.0);
    }
    assert(pTrqCt() > 0 && pVecCt() > 0);
    printf("[PASS] Europe-wide DEM + CVX + EURW/EURE + Airport streaming verified (TRQ1=%d, CVXVec=%d)\n",
           pTrqCt(), pVecCt());
    pDeinit();
    FreeLibrary(hTerrain);
}

int main() {
    test_terrain_and_sim1();
    test_weather_and_sound();
    test_europe_scenery_streaming();
    printf("All Stage 3 world/sim/weather/sound tests passed!\n");
    return 0;
}
