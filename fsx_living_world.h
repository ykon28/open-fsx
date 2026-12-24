// True Living World manager for Open-FSX:
//   - Animated telescoping Jetways (Ctrl+J dock/undock near parking gates)
//   - Expanded airport ground vehicles (Fuel, Catering, Apron Bus, Fire Rescue)
//   - Perimeter road traffic cars grounded on terrain
//   - Coastal/ocean ships (Cargo, Ferry, Boat) cruising open water with wave bobbing
#pragma once

#include <windows.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>

struct FSX_LivingDrawState {
    int   slot;
    float wx, wy, wz;
    float pitchDeg, bankDeg, headingDeg;
};

struct FSX_JetwayInstance {
    float wx = 0, wy = 0, wz = 0;
    float headingDeg = 0;
    float progress = 0.0f;   // 0 = retracted, 1 = docked
    float target   = 0.0f;
};

struct FSX_RoadVehicle {
    int   slot = 7;
    float cx = 0, cz = 0;    // loop center or start
    float rx = 600.0f, rz = 400.0f;
    float phase = 0.0f;
    float speed = 0.04f;     // rad/sec
    int   dir = 1;
    float baseWy = 0.0f;
    float wx = 0, wy = 0, wz = 0, hdgDeg = 0;
};

struct FSX_OceanShip {
    int   slot = 9;
    float wx = 0, wz = 0;
    float headingDeg = 0;
    float speedMps = 6.0f;
    float wavePhase = 0.0f;
    float originX = 0, originZ = 0;
    float maxRangeM = 6000.0f;
};

class FsxLivingWorld {
public:
    static constexpr int kSlotFuel     = 3;
    static constexpr int kSlotCatering = 4;
    static constexpr int kSlotBus      = 5;
    static constexpr int kSlotFire     = 6;
    static constexpr int kSlotCarRed   = 7;
    static constexpr int kSlotCarGreen = 8;
    static constexpr int kSlotCargo    = 9;
    static constexpr int kSlotFerry    = 10;
    static constexpr int kSlotBoat     = 11;

    // Locate the first existing .mdl inside <fsxRoot>\SimObjects\<cat>\<folder>\model\*.mdl
    static bool findModelFile(const char* fsxRoot, const char* relModelDir, char* outPath, size_t outSz) {
        if (!fsxRoot || !relModelDir || !outPath || outSz == 0) return false;
        outPath[0] = '\0';
        char pattern[MAX_PATH] = {};
        _snprintf_s(pattern, sizeof(pattern), _TRUNCATE, "%s\\%s\\*.mdl", fsxRoot, relModelDir);
        WIN32_FIND_DATAA fd = {};
        HANDLE h = FindFirstFileA(pattern, &fd);
        if (h == INVALID_HANDLE_VALUE) return false;
        _snprintf_s(outPath, outSz, _TRUNCATE, "%s\\%s\\%s", fsxRoot, relModelDir, fd.cFileName);
        FindClose(h);
        return true;
    }

    void registerModels(const char* fsxRoot, int(__cdecl* pRegAi)(int, const char*)) {
        if (!fsxRoot || !pRegAi || m_modelsRegistered) return;
        struct SlotSpec { int slot; const char* dirs[3]; };
        static const SlotSpec kSpecs[] = {
            { kSlotCatering, { "SimObjects\\GroundVehicles\\VEH_Air_CateringTruckGrey_sm\\model",
                               "SimObjects\\GroundVehicles\\VEH_Air_BagTractor_Euro_White_sm\\model", nullptr } },
            { kSlotBus,      { "SimObjects\\GroundVehicles\\Veh_Air_TransBus_Euro_White_sm\\model",
                               "SimObjects\\GroundVehicles\\Veh_BlueBus_sm\\model", nullptr } },
            { kSlotFire,     { "SimObjects\\GroundVehicles\\VEH_Air_FireTruck_Euro_sm\\model",
                               "SimObjects\\GroundVehicles\\Veh_firetruck_sm\\model", nullptr } },
            { kSlotCarRed,   { "SimObjects\\GroundVehicles\\Veh_Car_Mini1_Red_sm\\model",
                               "SimObjects\\GroundVehicles\\Automobile\\model", nullptr } },
            { kSlotCarGreen, { "SimObjects\\GroundVehicles\\Veh_Car_Mini2_DarkGreen_sm\\model",
                               "SimObjects\\GroundVehicles\\Veh_Car_Mini1_Blue_sm\\model", nullptr } },
            { kSlotCargo,    { "SimObjects\\Boats\\CargoA\\model", nullptr, nullptr } },
            { kSlotFerry,    { "SimObjects\\Boats\\ferry1\\model",
                               "SimObjects\\Boats\\cruise_linerA_sm\\model", nullptr } },
            { kSlotBoat,     { "SimObjects\\Boats\\PBoat_30ft_Bluehull_sm\\model",
                               "SimObjects\\Boats\\PBoat_25ft_Bluehull_sm\\model", nullptr } },
        };
        char pathBuf[MAX_PATH] = {};
        for (const auto& sp : kSpecs) {
            for (int i = 0; i < 3 && sp.dirs[i]; ++i) {
                if (findModelFile(fsxRoot, sp.dirs[i], pathBuf, sizeof(pathBuf))) {
                    if (pRegAi(sp.slot, pathBuf) >= 0) {
                        m_slotLoaded[sp.slot] = true;
                        break;
                    }
                }
            }
        }
        m_modelsRegistered = true;
    }

    // Spawn jetways, perimeter road traffic cars, and nearby open-water ships around the airport.
    void populateForAirport(float rwyX, float rwyZ, float apAltM, float rwyHdgDeg,
                            double originLat, double originLon,
                            int(__cdecl* pTerrElev)(double, double, double*),
                            const std::vector<FSX_JetwayInstance>& gateSpots) {
        m_jetways.clear();
        m_roadCars.clear();
        m_ships.clear();
        m_statusMsg[0] = '\0';
        m_statusTimer = 0.0f;

        // 1. Jetways: spawn ONLY where the original airport explicitly provides jetway gates (no synthetic fallback).
        if (!gateSpots.empty()) {
            size_t take = (std::min)(gateSpots.size(), size_t(12));
            for (size_t i = 0; i < take; ++i) m_jetways.push_back(gateSpots[i]);
        }

        // 2. Road traffic: 8 cars looping along a perimeter arterial around the airport.
        float rad = rwyHdgDeg * (3.14159265f / 180.0f);
        float rgtX = cosf(rad), rgtZ = -sinf(rad);
        float roadCx = rwyX + rgtX * 520.0f;
        float roadCz = rwyZ + rgtZ * 520.0f;
        for (int i = 0; i < 8; ++i) {
            FSX_RoadVehicle rv;
            rv.slot = (i % 2 == 0) ? (m_slotLoaded[kSlotCarRed] ? kSlotCarRed : kSlotFuel)
                                   : (m_slotLoaded[kSlotCarGreen] ? kSlotCarGreen : kSlotFuel);
            rv.cx = roadCx;
            rv.cz = roadCz;
            rv.rx = 380.0f + (i % 2) * 14.0f;
            rv.rz = 680.0f + (i % 2) * 14.0f;
            rv.phase = (static_cast<float>(i) / 8.0f) * 6.2831853f;
            rv.dir = (i % 2 == 0) ? 1 : -1;
            rv.speed = 0.032f + (i % 3) * 0.008f;
            rv.baseWy = apAltM;
            rv.wx = rv.cx + cosf(rv.phase) * rv.rx;
            rv.wz = rv.cz + sinf(rv.phase) * rv.rz;
            rv.wy = apAltM;
            m_roadCars.push_back(rv);
        }

        // 3. Ships/Boats/Carriers are driven strictly by original trafficBoats.bgl & trafficCarriers.bgl
        //    on the dedicated background thread in FsxTrafficEngine (no synthetic boat traffic).
        (void)pTerrElev;
    }

    // Ctrl+J: toggle nearest jetway extend/retract.
    bool toggleNearestJetway(float userX, float userZ) {
        if (m_jetways.empty()) return false;
        size_t bestIdx = 0;
        float bestD2 = 1e30f;
        for (size_t i = 0; i < m_jetways.size(); ++i) {
            float dx = m_jetways[i].wx - userX, dz = m_jetways[i].wz - userZ;
            float d2 = dx * dx + dz * dz;
            if (d2 < bestD2) { bestD2 = d2; bestIdx = i; }
        }
        auto& jw = m_jetways[bestIdx];
        jw.target = (jw.target > 0.5f) ? 0.0f : 1.0f;
        _snprintf_s(m_statusMsg, sizeof(m_statusMsg), _TRUNCATE,
                    "JETWAY: %s (Ctrl+J)", jw.target > 0.5f ? "DOCKING..." : "RETRACTING...");
        m_statusTimer = 3.5f;
        return true;
    }

    void update(float dt, double originLat, double originLon,
                int(__cdecl* pTerrElev)(double, double, double*),
                std::vector<FSX_LivingDrawState>& outDraws) {
        if (dt <= 0.0f || dt > 0.25f) dt = 0.016f;
        if (m_statusTimer > 0.0f) m_statusTimer = (std::max)(0.0f, m_statusTimer - dt);

        // Animate jetways smoothly
        for (auto& jw : m_jetways) {
            float diff = jw.target - jw.progress;
            float step = dt * 0.25f;
            if (fabsf(diff) <= step) jw.progress = jw.target;
            else jw.progress += (diff > 0.0f ? step : -step);
        }

        double mPerLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);
        if (fabs(mPerLon) < 100.0) mPerLon = 100.0;

        // Update road traffic cars
        for (auto& rv : m_roadCars) {
            rv.phase += rv.speed * static_cast<float>(rv.dir) * dt;
            float nx = rv.cx + cosf(rv.phase) * rv.rx;
            float nz = rv.cz + sinf(rv.phase) * rv.rz;
            float dx = nx - rv.wx, dz = nz - rv.wz;
            if (dx * dx + dz * dz > 1e-4f) {
                rv.hdgDeg = fmodf(atan2f(dx, dz) * 57.2957795f + 360.0f, 360.0f);
            }
            rv.wx = nx;
            rv.wz = nz;
            if (pTerrElev) {
                double lat = originLat + static_cast<double>(rv.wz) / 111130.55;
                double lon = originLon + static_cast<double>(rv.wx) / mPerLon;
                double elev = rv.baseWy;
                if (pTerrElev(lat, lon, &elev) == 0 && elev > -10.0) rv.wy = static_cast<float>(elev);
            }
            outDraws.push_back({ rv.slot, rv.wx, rv.wy, rv.wz, 0.0f, 0.0f, rv.hdgDeg });
        }

        // Update ocean ships with gentle wave pitch/roll bobbing
        for (auto& sh : m_ships) {
            sh.wavePhase += dt * 1.15f;
            float rad = sh.headingDeg * (3.14159265f / 180.0f);
            sh.wx += sinf(rad) * sh.speedMps * dt;
            sh.wz += cosf(rad) * sh.speedMps * dt;
            float ox = sh.wx - sh.originX, oz = sh.wz - sh.originZ;
            if (ox * ox + oz * oz > sh.maxRangeM * sh.maxRangeM) {
                sh.headingDeg = fmodf(sh.headingDeg + 180.0f, 360.0f);
            }
            float pitchBob = sinf(sh.wavePhase) * 0.6f;
            float rollBob  = cosf(sh.wavePhase * 0.78f) * 1.1f;
            outDraws.push_back({ sh.slot, sh.wx, 0.0f, sh.wz, pitchBob, rollBob, sh.headingDeg });
        }
    }

    const std::vector<FSX_JetwayInstance>& jetways() const { return m_jetways; }
    size_t roadCarCount() const { return m_roadCars.size(); }
    size_t shipCount() const { return m_ships.size(); }
    bool hasStatusToast() const { return m_statusTimer > 0.0f && m_statusMsg[0] != '\0'; }
    const char* statusMsg() const { return m_statusMsg; }
    bool slotLoaded(int s) const { return (s >= 0 && s < 12) ? m_slotLoaded[s] : false; }

private:
    bool m_modelsRegistered = false;
    bool m_slotLoaded[12] = {};
    std::vector<FSX_JetwayInstance> m_jetways;
    std::vector<FSX_RoadVehicle> m_roadCars;
    std::vector<FSX_OceanShip> m_ships;
    char m_statusMsg[96] = {};
    float m_statusTimer = 0.0f;
};
