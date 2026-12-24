// Multithreaded Original FSX Traffic BGL Engine (TDBB format).
// Reads trafficAircraft.bgl, trafficBoats.bgl, and trafficCarriers.bgl from
// <fsxRoot>\Scenery\World\scenery\ on a dedicated background CPU thread so
// traffic parsing and simulation never stall the main render/flight thread.
#pragma once

#include <windows.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <math.h>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <thread>
#include <vector>

struct FSX_TrafficSnapshotItem {
    int   slot;
    float wx, wy, wz;
    float pitchDeg, bankDeg, headingDeg;
};

struct FSX_TrafficStats {
    bool parsed = false;
    int  aircraftTypes = 0;
    int  airports      = 0;
    int  boatTypes     = 0;
    int  boatRoutes    = 0;
    int  carrierRoutes = 0;
    int  activeAir     = 0;
    int  activeShips   = 0;
};

namespace fsx_traffic_detail {

inline double decode_tdbb_lat(int32_t rawLat) {
    return static_cast<double>(rawLat) * (90.0 / 10001750.0);
}

inline double decode_tdbb_lon(int32_t rawLon) {
    return static_cast<double>(rawLon) * (360.0 / 4294967296.0);
}

struct TdbbSection {
    uint32_t count = 0;
    uint32_t subCount = 0;
    uint32_t flags = 0;
    uint32_t type = 0;
    uint32_t offset = 0;
};

struct TdbbAirport {
    char   icao[5] = {};
    double latDeg = 0;
    double lonDeg = 0;
    float  altM = 0;
};

struct TdbbNamedType {
    uint32_t id = 0;
    uint16_t cruiseKts = 150;
    std::string title;
    int renderSlot = 0;
};

struct TdbbBoatTrack {
    int renderSlot = 9;
    float speedMps = 5.0f;
    std::vector<std::pair<double, double>> wpts; // (lat, lon)
    size_t idx = 0;
    double lat = 0, lon = 0;
    float hdgDeg = 0;
    float wavePhase = 0;
};

struct ActiveAirTraffic {
    int renderSlot = 1;
    float wx = 0, wy = 1000.0f, wz = 0;
    float hdgDeg = 0;
    float speedMps = 110.0f;
    float orbitRadius = 4500.0f;
    float orbitAngle = 0.0f;
    int   dir = 1;
};

inline bool read_file_bytes(const char* path, std::vector<uint8_t>& out) {
    out.clear();
    FILE* f = nullptr;
    if (fopen_s(&f, path, "rb") != 0 || !f) return false;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 0xD0) { fclose(f); return false; }
    out.resize(static_cast<size_t>(sz));
    size_t got = fread(out.data(), 1, out.size(), f);
    fclose(f);
    return got == out.size();
}

inline std::vector<TdbbSection> parse_tdbb_dir(const std::vector<uint8_t>& buf) {
    std::vector<TdbbSection> secs;
    if (buf.size() < 0xC0) return secs;
    uint32_t nsec = 0;
    memcpy(&nsec, &buf[0xA8], 4);
    if (nsec == 0 || nsec > 16) return secs;
    for (uint32_t i = 0; i < nsec; ++i) {
        size_t o = 0xAC + static_cast<size_t>(i) * 20;
        if (o + 20 > buf.size()) break;
        TdbbSection s;
        memcpy(&s.count,    &buf[o +  0], 4);
        memcpy(&s.subCount, &buf[o +  4], 4);
        memcpy(&s.flags,    &buf[o +  8], 4);
        memcpy(&s.type,     &buf[o + 12], 4);
        memcpy(&s.offset,   &buf[o + 16], 4);
        secs.push_back(s);
    }
    return secs;
}

inline int classify_aircraft_slot(const std::string& title) {
    std::string low = title;
    for (char& c : low) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
    if (low.find("airbus") != std::string::npos || low.find("a32") != std::string::npos ||
        low.find("a31") != std::string::npos || low.find("a33") != std::string::npos) return 2;
    if (low.find("boeing") != std::string::npos || low.find("737") != std::string::npos ||
        low.find("747") != std::string::npos || low.find("md") != std::string::npos ||
        low.find("crj") != std::string::npos || low.find("lear") != std::string::npos) return 1;
    return 0;
}

inline int classify_boat_slot(const std::string& title) {
    std::string low = title;
    for (char& c : low) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
    if (low.find("ferry") != std::string::npos || low.find("cruise") != std::string::npos) return 10;
    if (low.find("pboat") != std::string::npos || low.find("sail") != std::string::npos ||
        low.find("yacht") != std::string::npos || low.find("boat") != std::string::npos) return 11;
    return 9; // CargoA / carrier fallback
}

inline void parse_named_types(const std::vector<uint8_t>& buf, const TdbbSection& sec,
                              bool isBoat, std::vector<TdbbNamedType>& outTypes) {
    outTypes.clear();
    if (sec.count == 0 || sec.count > 4096) return;
    if (static_cast<size_t>(sec.offset) + static_cast<size_t>(sec.count) * 8 > buf.size()) return;
    outTypes.reserve(sec.count);
    for (uint32_t i = 0; i < sec.count; ++i) {
        uint32_t id = 0, recOff = 0;
        memcpy(&id,     &buf[sec.offset + i * 8],     4);
        memcpy(&recOff, &buf[sec.offset + i * 8 + 4], 4);
        if (static_cast<size_t>(recOff) + 12 > buf.size()) continue;
        uint32_t recSz = 0;
        uint16_t cruise = 0;
        memcpy(&recSz,  &buf[recOff],     4);
        memcpy(&cruise, &buf[recOff + 8], 2);
        const char* strPtr = reinterpret_cast<const char*>(&buf[recOff + 10]);
        size_t maxLen = (recSz > 10 && recOff + recSz <= buf.size()) ? (recSz - 10) : (buf.size() - recOff - 10);
        size_t len = strnlen(strPtr, maxLen);
        TdbbNamedType nt;
        nt.id = id;
        nt.cruiseKts = cruise;
        nt.title.assign(strPtr, len);
        nt.renderSlot = isBoat ? classify_boat_slot(nt.title) : classify_aircraft_slot(nt.title);
        outTypes.push_back(std::move(nt));
    }
}

inline void parse_airports(const std::vector<uint8_t>& buf, const TdbbSection& sec,
                           std::vector<TdbbAirport>& outAps) {
    outAps.clear();
    if (sec.count == 0 || sec.count > 40000) return;
    if (static_cast<size_t>(sec.offset) + static_cast<size_t>(sec.count) * 8 > buf.size()) return;
    outAps.reserve(sec.count);
    for (uint32_t i = 0; i < sec.count; ++i) {
        uint32_t recOff = 0;
        memcpy(&recOff, &buf[sec.offset + i * 8 + 4], 4);
        if (static_cast<size_t>(recOff) + 16 > buf.size()) continue;
        TdbbAirport ap;
        memcpy(ap.icao, &buf[recOff], 4);
        ap.icao[4] = '\0';
        int32_t rawLat = 0, rawLon = 0;
        uint32_t rawAlt = 0;
        memcpy(&rawLat, &buf[recOff + 4],  4);
        memcpy(&rawLon, &buf[recOff + 8],  4);
        memcpy(&rawAlt, &buf[recOff + 12], 4);
        ap.latDeg = decode_tdbb_lat(rawLat);
        ap.lonDeg = decode_tdbb_lon(rawLon);
        ap.altM   = static_cast<float>(rawAlt);
        if (ap.latDeg >= -90.0 && ap.latDeg <= 90.0 && ap.lonDeg >= -180.0 && ap.lonDeg <= 180.0) {
            outAps.push_back(ap);
        }
    }
}

inline void parse_boat_tracks_from_bgl(const char* path,
                                       std::vector<TdbbNamedType>& outTypes,
                                       std::vector<std::vector<std::pair<double, double>>>& outTracks,
                                       int& outRouteCount) {
    outRouteCount = 0;
    std::vector<uint8_t> buf;
    if (!read_file_bytes(path, buf)) return;
    auto secs = parse_tdbb_dir(buf);
    TdbbSection typeSec = {}, routeSec = {};
    bool hasTypes = false, hasRoutes = false;
    for (const auto& s : secs) {
        if (s.type == 2) { typeSec = s; hasTypes = true; }
        else if (s.type == 7) { routeSec = s; hasRoutes = true; }
    }
    if (hasTypes) parse_named_types(buf, typeSec, true, outTypes);
    if (!hasRoutes || routeSec.count == 0 || routeSec.count > 20000) return;
    outRouteCount = static_cast<int>(routeSec.count);
    if (static_cast<size_t>(routeSec.offset) + static_cast<size_t>(routeSec.count) * 8 > buf.size()) return;
    for (uint32_t i = 0; i < routeSec.count; ++i) {
        uint32_t recOff = 0;
        memcpy(&recOff, &buf[routeSec.offset + i * 8 + 4], 4);
        if (static_cast<size_t>(recOff) + 16 > buf.size()) continue;
        // Scan packed (rawLat, rawLon) pairs starting after route header
        uint32_t recEnd = (i + 1 < routeSec.count) ? 0 : static_cast<uint32_t>(buf.size());
        if (i + 1 < routeSec.count) {
            memcpy(&recEnd, &buf[routeSec.offset + (i + 1) * 8 + 4], 4);
        }
        if (recEnd <= recOff + 16 || recEnd > buf.size()) continue;
        std::vector<std::pair<double, double>> pts;
        for (size_t p = static_cast<size_t>(recOff) + 12; p + 8 <= recEnd && pts.size() < 64; p += 8) {
            int32_t rl = 0, rn = 0;
            memcpy(&rl, &buf[p], 4);
            memcpy(&rn, &buf[p + 4], 4);
            double lat = decode_tdbb_lat(rl);
            double lon = decode_tdbb_lon(rn);
            if (lat >= -85.0 && lat <= 85.0 && lon >= -180.0 && lon <= 180.0 && (fabs(lat) > 0.05 || fabs(lon) > 0.05)) {
                pts.emplace_back(lat, lon);
            }
        }
        if (pts.size() >= 2) outTracks.push_back(std::move(pts));
    }
}

} // namespace fsx_traffic_detail

class FsxTrafficEngine {
public:
    FsxTrafficEngine() = default;
    ~FsxTrafficEngine() { stop(); }

    FsxTrafficEngine(const FsxTrafficEngine&) = delete;
    FsxTrafficEngine& operator=(const FsxTrafficEngine&) = delete;

    // Starts the dedicated background traffic CPU thread (returns immediately).
    void start(const char* fsxRoot) {
        if (m_running.load()) return;
        m_fsxRoot = fsxRoot ? fsxRoot : "";
        m_running.store(true);
        m_worker = std::thread(&FsxTrafficEngine::threadMain, this);
    }

    void stop() {
        if (!m_running.exchange(false)) return;
        m_cv.notify_all();
        if (m_worker.joinable()) m_worker.join();
    }

    // Non-blocking: queues a new airport origin for the background thread to populate traffic around.
    void setActiveAirport(const char* icao, double originLat, double originLon, float apAltM, float rwyHdgDeg) {
        {
            std::lock_guard<std::mutex> lk(m_cmdMtx);
            m_reqIcao = icao ? icao : "";
            m_reqLat = originLat;
            m_reqLon = originLon;
            m_reqAltM = apAltM;
            m_reqRwyHdg = rwyHdgDeg;
            m_airportDirty = true;
        }
        m_cv.notify_one();
    }

    // Sub-microsecond snapshot read on the main render thread.
    void pollSnapshot(std::vector<FSX_TrafficSnapshotItem>& outItems) const {
        std::lock_guard<std::mutex> lk(m_snapMtx);
        outItems = m_snapshot;
    }

    FSX_TrafficStats stats() const {
        std::lock_guard<std::mutex> lk(m_snapMtx);
        return m_stats;
    }

private:
    void threadMain() {
        using namespace fsx_traffic_detail;
        std::vector<TdbbNamedType> acTypes, boatTypes, carrierTypes;
        std::vector<TdbbAirport>   airports;
        std::vector<std::vector<std::pair<double, double>>> boatRawTracks, carrierRawTracks;
        FSX_TrafficStats st;

        // 1. Auto-discover and parse ALL traffic*.bgl files from <fsxRoot>\Scenery\World\scenery\ off the main thread.
        if (!m_fsxRoot.empty()) {
            char pattern[MAX_PATH] = {};
            _snprintf_s(pattern, sizeof(pattern), _TRUNCATE, "%s\\Scenery\\World\\scenery\\traffic*.bgl", m_fsxRoot.c_str());
            WIN32_FIND_DATAA fd = {};
            HANDLE hFind = FindFirstFileA(pattern, &fd);
            if (hFind != INVALID_HANDLE_VALUE) {
                do {
                    if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
                    std::string lowName = fd.cFileName;
                    for (char& c : lowName) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
                    char fullPath[MAX_PATH] = {};
                    _snprintf_s(fullPath, sizeof(fullPath), _TRUNCATE, "%s\\Scenery\\World\\scenery\\%s",
                                m_fsxRoot.c_str(), fd.cFileName);

                    const bool isCarrier = (lowName.find("carrier") != std::string::npos);
                    const bool isBoat    = (lowName.find("boat") != std::string::npos ||
                                            lowName.find("ship") != std::string::npos ||
                                            lowName.find("ferry") != std::string::npos);
                    if (isCarrier) {
                        std::vector<TdbbNamedType> extraTypes;
                        int extraRoutes = 0;
                        parse_boat_tracks_from_bgl(fullPath, extraTypes, carrierRawTracks, extraRoutes);
                        carrierTypes.insert(carrierTypes.end(), extraTypes.begin(), extraTypes.end());
                        st.carrierRoutes += extraRoutes;
                    } else if (isBoat) {
                        std::vector<TdbbNamedType> extraTypes;
                        int extraRoutes = 0;
                        parse_boat_tracks_from_bgl(fullPath, extraTypes, boatRawTracks, extraRoutes);
                        boatTypes.insert(boatTypes.end(), extraTypes.begin(), extraTypes.end());
                        st.boatRoutes += extraRoutes;
                    } else {
                        std::vector<uint8_t> airBuf;
                        if (read_file_bytes(fullPath, airBuf)) {
                            auto secs = parse_tdbb_dir(airBuf);
                            std::vector<TdbbAirport> extraAps;
                            std::vector<TdbbNamedType> extraTypes;
                            for (const auto& s : secs) {
                                if (s.type == 1) parse_airports(airBuf, s, extraAps);
                                else if (s.type == 2) parse_named_types(airBuf, s, false, extraTypes);
                            }
                            airports.insert(airports.end(), extraAps.begin(), extraAps.end());
                            acTypes.insert(acTypes.end(), extraTypes.begin(), extraTypes.end());
                        }
                    }
                } while (FindNextFileA(hFind, &fd));
                FindClose(hFind);
            }
            st.aircraftTypes = static_cast<int>(acTypes.size());
            st.airports      = static_cast<int>(airports.size());
            st.boatTypes     = static_cast<int>(boatTypes.size());
            st.parsed        = (!airports.empty() || !boatRawTracks.empty() || !carrierRawTracks.empty());
        }

        double curLat = 37.9367, curLon = 23.9445;
        float curAltM = 90.0f;
        std::vector<ActiveAirTraffic> airUnits;
        std::vector<TdbbBoatTrack>    shipUnits;
        auto lastTick = std::chrono::steady_clock::now();

        while (m_running.load()) {
            // Check for pending airport switch command
            bool rebuild = false;
            std::string reqIcao;
            float reqRwyHdg = 0.0f;
            {
                std::lock_guard<std::mutex> lk(m_cmdMtx);
                if (m_airportDirty) {
                    curLat = m_reqLat;
                    curLon = m_reqLon;
                    curAltM = m_reqAltM;
                    reqIcao = m_reqIcao;
                    reqRwyHdg = m_reqRwyHdg;
                    m_airportDirty = false;
                    rebuild = true;
                }
            }

            if (rebuild) {
                airUnits.clear();
                shipUnits.clear();

                // Populate AI aircraft strictly from airports present in trafficAircraft.bgl within 25 km
                // (so small airports absent from trafficAircraft.bgl like LGAD have zero phantom jet traffic).
                size_t nearbyAps = 0;
                for (const auto& ap : airports) {
                    bool icaoMatch = (!reqIcao.empty() && _stricmp(ap.icao, reqIcao.c_str()) == 0);
                    double dlat = (ap.latDeg - curLat) * 111.13;
                    double dlon = (ap.lonDeg - curLon) * 111.13 * cos(curLat * 3.14159265358979323846 / 180.0);
                    double km = hypot(dlat, dlon);
                    if ((icaoMatch || km < 25.0) && nearbyAps < 10) {
                        ActiveAirTraffic u;
                        u.renderSlot = !acTypes.empty() ? acTypes[(nearbyAps * 7) % acTypes.size()].renderSlot : (nearbyAps % 3);
                        u.orbitRadius = 3200.0f + static_cast<float>(nearbyAps % 5) * 1600.0f;
                        u.orbitAngle = static_cast<float>(nearbyAps) * 0.52f;
                        u.wy = curAltM + 420.0f + static_cast<float>(nearbyAps % 6) * 240.0f;
                        u.speedMps = (u.renderSlot == 0) ? 55.0f : 115.0f;
                        u.dir = (nearbyAps % 2 == 0) ? 1 : -1;
                        u.wx = cosf(u.orbitAngle) * u.orbitRadius;
                        u.wz = sinf(u.orbitAngle) * u.orbitRadius;
                        airUnits.push_back(u);
                        ++nearbyAps;
                    }
                }
                (void)reqIcao; (void)reqRwyHdg;

                // Populate nearby real boat tracks from trafficBoats.bgl
                auto addNearbyTracks = [&](const std::vector<std::vector<std::pair<double, double>>>& tracks,
                                           const std::vector<TdbbNamedType>& types) {
                    for (size_t ti = 0; ti < tracks.size() && shipUnits.size() < 8; ++ti) {
                        const auto& tr = tracks[ti];
                        if (tr.empty()) continue;
                        double dlat = (tr[0].first - curLat) * 111.13;
                        double dlon = (tr[0].second - curLon) * 111.13 * cos(curLat * 3.14159265358979323846 / 180.0);
                        if (hypot(dlat, dlon) <= 45.0) {
                            TdbbBoatTrack bt;
                            bt.renderSlot = !types.empty() ? types[ti % types.size()].renderSlot : 9;
                            bt.speedMps = (bt.renderSlot == 11) ? 7.0f : 4.5f;
                            bt.wpts = tr;
                            bt.lat = tr[0].first;
                            bt.lon = tr[0].second;
                            bt.idx = 1 % tr.size();
                            bt.wavePhase = static_cast<float>(shipUnits.size()) * 1.3f;
                            shipUnits.push_back(std::move(bt));
                        }
                    }
                };
                addNearbyTracks(boatRawTracks, boatTypes);
                addNearbyTracks(carrierRawTracks, carrierTypes);

                st.activeAir = static_cast<int>(airUnits.size());
                st.activeShips = static_cast<int>(shipUnits.size());
            }

            auto now = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(now - lastTick).count();
            lastTick = now;
            if (dt <= 0.0f || dt > 0.25f) dt = 0.033f;

            double mPerLon = 111130.55 * cos(curLat * 3.14159265358979323846 / 180.0);
            if (fabs(mPerLon) < 100.0) mPerLon = 100.0;

            std::vector<FSX_TrafficSnapshotItem> snap;
            snap.reserve(airUnits.size() + shipUnits.size());

            for (auto& u : airUnits) {
                float omega = u.speedMps / (u.orbitRadius > 100.0f ? u.orbitRadius : 100.0f);
                u.orbitAngle += omega * static_cast<float>(u.dir) * dt;
                float nx = cosf(u.orbitAngle) * u.orbitRadius;
                float nz = sinf(u.orbitAngle) * u.orbitRadius;
                float dx = nx - u.wx, dz = nz - u.wz;
                if (dx * dx + dz * dz > 1e-3f) u.hdgDeg = fmodf(atan2f(dx, dz) * 57.2957795f + 360.0f, 360.0f);
                u.wx = nx;
                u.wz = nz;
                snap.push_back({ u.renderSlot, u.wx, u.wy, u.wz, 0.0f, u.dir * 8.0f, u.hdgDeg });
            }

            for (auto& sh : shipUnits) {
                if (sh.wpts.size() >= 2) {
                    auto tgt = sh.wpts[sh.idx];
                    double dlatM = (tgt.first - sh.lat) * 111130.55;
                    double dlonM = (tgt.second - sh.lon) * mPerLon;
                    double dist = hypot(dlonM, dlatM);
                    if (dist < 25.0) {
                        sh.idx = (sh.idx + 1) % sh.wpts.size();
                    } else {
                        double step = static_cast<double>(sh.speedMps * dt);
                        sh.lat += (dlatM / dist) * (step / 111130.55);
                        sh.lon += (dlonM / dist) * (step / mPerLon);
                        sh.hdgDeg = static_cast<float>(fmod(atan2(dlonM, dlatM) * 57.2957795 + 360.0, 360.0));
                    }
                }
                sh.wavePhase += dt * 1.1f;
                float wx = static_cast<float>((sh.lon - curLon) * mPerLon);
                float wz = static_cast<float>((sh.lat - curLat) * 111130.55);
                if (wx * wx + wz * wz < 35000.0f * 35000.0f) {
                    snap.push_back({ sh.renderSlot, wx, 0.0f, wz,
                                     sinf(sh.wavePhase) * 0.55f, cosf(sh.wavePhase * 0.78f) * 1.0f, sh.hdgDeg });
                }
            }

            {
                std::lock_guard<std::mutex> lk(m_snapMtx);
                m_snapshot.swap(snap);
                m_stats = st;
            }

            // Sleep ~33 ms (~30 Hz) on the background thread so CPU usage stays minimal.
            std::unique_lock<std::mutex> lk(m_cmdMtx);
            m_cv.wait_for(lk, std::chrono::milliseconds(33), [this]() {
                return !m_running.load() || m_airportDirty;
            });
        }
    }

    std::string m_fsxRoot;
    std::atomic<bool> m_running{false};
    std::thread m_worker;

    std::mutex m_cmdMtx;
    std::condition_variable m_cv;
    bool m_airportDirty = false;
    std::string m_reqIcao;
    double m_reqLat = 37.9367, m_reqLon = 23.9445;
    float m_reqAltM = 90.0f, m_reqRwyHdg = 0.0f;

    mutable std::mutex m_snapMtx;
    std::vector<FSX_TrafficSnapshotItem> m_snapshot;
    FSX_TrafficStats m_stats;
};
