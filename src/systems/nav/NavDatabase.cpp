#include "NavDatabase.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace openfsx::nav {

namespace {

std::string toUpper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

std::string decodeIcao5(uint32_t packed) {
    // FSX BGL encodes airport/waypoint ICAO idents in base-38 shifted by 5 bits
    static constexpr char kCharset[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    uint32_t v = packed >> 5;
    std::string out;
    while (v > 0 && out.size() < 5) {
        const uint32_t rem = v % 38u;
        v /= 38u;
        if (rem < sizeof(kCharset) - 1) out.push_back(kCharset[rem]);
    }
    std::reverse(out.begin(), out.end());
    // Trim leading/trailing spaces
    while (!out.empty() && out.front() == ' ') out.erase(out.begin());
    while (!out.empty() && out.back() == ' ') out.pop_back();
    return out;
}

double decodeBglLat(int32_t rawLat) {
    return 90.0 - static_cast<double>(rawLat) * (180.0 / 3.0 / 10001750.0);
}

double decodeBglLon(int32_t rawLon) {
    return static_cast<double>(rawLon) * (360.0 / 3.0 / 536870912.0) - 180.0;
}

uint16_t rdU16(const uint8_t* p) {
    uint16_t v = 0;
    std::memcpy(&v, p, 2);
    return v;
}

uint32_t rdU32(const uint8_t* p) {
    uint32_t v = 0;
    std::memcpy(&v, p, 4);
    return v;
}

int32_t rdI32(const uint8_t* p) {
    int32_t v = 0;
    std::memcpy(&v, p, 4);
    return v;
}

float rdF32(const uint8_t* p) {
    float v = 0.0f;
    std::memcpy(&v, p, 4);
    return v;
}

int parseRwyNum(const std::string& rwy) {
    int n = 0;
    for (char c : rwy) {
        if (c >= '0' && c <= '9') n = n * 10 + (c - '0');
        else break;
    }
    return n;
}

bool runwaysMatch(const std::string& a, const std::string& b) {
    if (toUpper(a) == toUpper(b)) return true;
    const int n1 = parseRwyNum(a);
    const int n2 = parseRwyNum(b);
    const int diff = std::abs(n1 - n2);
    if (diff == 1 || diff == 35) {
        const char s1 = (!a.empty() && std::isalpha(static_cast<unsigned char>(a.back()))) ? static_cast<char>(std::toupper(a.back())) : ' ';
        const char s2 = (!b.empty() && std::isalpha(static_cast<unsigned char>(b.back()))) ? static_cast<char>(std::toupper(b.back())) : ' ';
        return s1 == s2;
    }
    return false;
}

std::string rwyDesignator(uint8_t num, uint8_t suffix) {
    char buf[8];
    if (num >= 1 && num <= 36) std::snprintf(buf, sizeof(buf), "%02u", num);
    else if (num == 37) std::snprintf(buf, sizeof(buf), "N");
    else if (num == 38) std::snprintf(buf, sizeof(buf), "NE");
    else if (num == 39) std::snprintf(buf, sizeof(buf), "E");
    else if (num == 40) std::snprintf(buf, sizeof(buf), "SE");
    else if (num == 41) std::snprintf(buf, sizeof(buf), "S");
    else if (num == 42) std::snprintf(buf, sizeof(buf), "SW");
    else if (num == 43) std::snprintf(buf, sizeof(buf), "W");
    else if (num == 44) std::snprintf(buf, sizeof(buf), "NW");
    else return "";
    std::string s(buf);
    if (suffix == 1) s.push_back('L');
    else if (suffix == 2) s.push_back('R');
    else if (suffix == 3) s.push_back('C');
    else if (suffix == 4) s.push_back('W');
    return s;
}

} // namespace

// ---------------------------------------------------------------------------
// Geodesy
// ---------------------------------------------------------------------------
double wrap360(double deg) {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

double angleDiff(double targetDeg, double currentDeg) {
    return wrap360(targetDeg - currentDeg + 180.0) - 180.0;
}

double greatCircleDistNm(double lat1, double lon1, double lat2, double lon2) {
    const double dLat = (lat2 - lat1) * kDegToRad;
    const double dLon = (lon2 - lon1) * kDegToRad;
    const double s1 = std::sin(dLat * 0.5);
    const double s2 = std::sin(dLon * 0.5);
    const double a = s1 * s1 + std::cos(lat1 * kDegToRad) * std::cos(lat2 * kDegToRad) * s2 * s2;
    const double c = std::max(0.0, std::min(1.0, 1.0 - a));
    return 2.0 * kEarthRNm * std::atan2(std::sqrt(a), std::sqrt(c));
}

double initialBearingTrue(double lat1, double lon1, double lat2, double lon2) {
    const double p1 = lat1 * kDegToRad;
    const double p2 = lat2 * kDegToRad;
    const double dLon = (lon2 - lon1) * kDegToRad;
    const double y = std::sin(dLon) * std::cos(p2);
    const double x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dLon);
    return wrap360(std::atan2(y, x) * kRadToDeg);
}

double crossTrackErrorNm(double acLat, double acLon,
                         double fromLat, double fromLon,
                         double toLat, double toLon) {
    const double d13 = greatCircleDistNm(fromLat, fromLon, acLat, acLon) / kEarthRNm;
    const double t13 = initialBearingTrue(fromLat, fromLon, acLat, acLon) * kDegToRad;
    const double t12 = initialBearingTrue(fromLat, fromLon, toLat, toLon) * kDegToRad;
    const double arg = std::max(-1.0, std::min(1.0, std::sin(d13) * std::sin(t13 - t12)));
    return std::asin(arg) * kEarthRNm;
}

// ---------------------------------------------------------------------------
// Approach Reference
// ---------------------------------------------------------------------------
ApproachRef computeApproachRef(double grossWeightLbs,
                               const NavAirport* destApt,
                               const std::string& selectedRwy) {
    ApproachRef ref;
    ref.grossWeightLbs = grossWeightLbs;
    const double wFactor = std::max(0.0, std::min(1.0, (grossWeightLbs - 100000.0) / 55000.0));
    ref.vref40 = static_cast<int>(std::lround(122.0 + wFactor * 27.0));
    ref.vref30 = static_cast<int>(std::lround(129.0 + wFactor * 27.0));
    ref.vref15 = static_cast<int>(std::lround(138.0 + wFactor * 28.0));
    if (!destApt || destApt->runways.empty()) return ref;

    const NavRunway* chosen = &destApt->runways.front();
    if (!selectedRwy.empty()) {
        for (const auto& r : destApt->runways) {
            if (runwaysMatch(selectedRwy, r.ident)) {
                chosen = &r;
                break;
            }
        }
    }
    ref.rwyIdent     = chosen->ident;
    ref.rwyLengthFt  = static_cast<int>(std::lround(chosen->lengthFt));
    ref.rwyLengthM   = static_cast<int>(std::lround(chosen->lengthFt * 0.3048));
    ref.rwyCourseMag = static_cast<int>(std::lround(wrap360(chosen->headingTrueDeg - destApt->magVar)));
    ref.ilsFreqMhz   = chosen->ilsFreqMhz;
    return ref;
}

// ---------------------------------------------------------------------------
// LNAV / VNAV Computer (adapted from fsx-b737-fmc/src/lnav_vnav.h)
// ---------------------------------------------------------------------------
void LnavVnavComputer::reset() {
    m_hasPrevWp = false;
    m_prevLat   = 0.0;
    m_prevLon   = 0.0;
    m_sequenced = 0;
}

LnavVnavState LnavVnavComputer::update(FlightPlan& plan, const AircraftNavInputs& ac) {
    LnavVnavState st;
    if (ac.appHoldOn) {
        st.handOffToApp = true;
        return st;
    }
    if (plan.activeRoute.empty()) return st;

    const auto& wp = plan.activeRoute.front();
    const double distToWp = greatCircleDistNm(ac.latDeg, ac.lonDeg, wp.lat, wp.lon);
    const double brgToWp  = initialBearingTrue(ac.latDeg, ac.lonDeg, wp.lat, wp.lon);

    // Waypoint sequencing with turn anticipation (25° standard bank)
    double seqDistNm = 0.35;
    if (!wp.overfly && plan.activeRoute.size() >= 2 && ac.gsKts > 80.0) {
        const auto& nextWp = plan.activeRoute[1];
        const double nextBrg = initialBearingTrue(wp.lat, wp.lon, nextWp.lat, nextWp.lon);
        const double turnRad = std::fabs(angleDiff(nextBrg, brgToWp)) * kDegToRad;
        const double vFps    = ac.gsKts * 1.68781;
        const double rNm     = (vFps * vFps) / (32.174 * std::tan(25.0 * kDegToRad)) / 6076.12;
        const double lead    = rNm * std::tan(std::min(turnRad, 1.9) * 0.5);
        seqDistNm            = std::max(0.5, std::min(4.0, lead));
    }

    if (distToWp <= seqDistNm && plan.activeRoute.size() > 1) {
        m_prevLat   = wp.lat;
        m_prevLon   = wp.lon;
        m_hasPrevWp = true;
        ++m_sequenced;
        plan.activeRoute.erase(plan.activeRoute.begin());
        return update(plan, ac);
    }

    st.hasActiveLeg   = true;
    st.activeIdent    = wp.ident;
    st.activeLegIndex = m_sequenced;
    st.distToWpNm     = distToWp;
    st.bearingTrueDeg = brgToWp;

    // LNAV cross-track intercept + wind correction angle
    double desiredTrackTrue = brgToWp;
    if (m_hasPrevWp) {
        const double legTrack  = initialBearingTrue(m_prevLat, m_prevLon, wp.lat, wp.lon);
        const double xteNm     = crossTrackErrorNm(ac.latDeg, ac.lonDeg, m_prevLat, m_prevLon, wp.lat, wp.lon);
        const double intercept = std::max(-30.0, std::min(30.0, -xteNm * 20.0));
        st.xteNm               = xteNm;
        desiredTrackTrue       = wrap360(legTrack + intercept);
    }
    const double wca = (ac.gsKts > 60.0) ? angleDiff(ac.hdgTrueDeg, ac.trkTrueDeg) : 0.0;
    st.desiredTrackDeg = wrap360(desiredTrackTrue + wca - ac.magVarDeg);

    // VNAV lookahead for next binding altitude constraint
    double distToConstr = distToWp;
    int targetAlt = plan.cruiseAltFt;
    bool hasConstr = false;
    for (size_t i = 0; i < plan.activeRoute.size(); ++i) {
        if (i > 0) {
            distToConstr += greatCircleDistNm(
                plan.activeRoute[i - 1].lat, plan.activeRoute[i - 1].lon,
                plan.activeRoute[i].lat,     plan.activeRoute[i].lon);
        }
        if (plan.activeRoute[i].altFt > 0) {
            if (plan.activeRoute[i].altType == AltConstraintType::AT_OR_ABOVE &&
                ac.altFt >= plan.activeRoute[i].altFt - 100.0) {
                continue;
            }
            targetAlt = plan.activeRoute[i].altFt;
            hasConstr = true;
            break;
        }
    }

    int cmdSpd = (wp.speedKts > 0) ? wp.speedKts : ((ac.altFt < 10000.0) ? 250 : 320);
    if (ac.altFt < 10000.0) cmdSpd = std::min(cmdSpd, 250);
    else                    cmdSpd = std::min(cmdSpd, 320);
    st.targetSpeedKts = std::max(140, cmdSpd);

    const int desiredAlt = hasConstr ? targetAlt : ac.mcpAltFt;
    st.targetAltFt = desiredAlt;

    if (desiredAlt > ac.altFt + 100.0) {
        st.targetVsFpm = (ac.altFt < 18000.0) ? 2150 : 1600;
        st.inDescent   = false;
    } else if (hasConstr && desiredAlt < ac.altFt - 100.0) {
        const double altDiff   = ac.altFt - static_cast<double>(desiredAlt);
        // -1800 fpm descent at ~290 kt GS -> ~372 ft/NM
        const double todDistNm = altDiff / 372.4;
        st.todDistNm           = todDistNm;
        if (distToConstr <= todDistNm + 1.0 && distToConstr > 0.2) {
            st.inDescent = true;
            const double gs = std::max(ac.gsKts, 120.0);
            double reqVs = -(gs / 60.0) * (altDiff / distToConstr);
            int vs = static_cast<int>(std::max(-2600.0, std::min(-1800.0, reqVs)));
            if (ac.iasKts > 325.0)                vs = std::max(vs, -500);
            else if (ac.iasKts > 315.0)           vs = std::max(vs, -1200);
            else if (ac.iasKts > cmdSpd + 15.0)   vs = std::max(vs, -1500);
            st.targetVsFpm = (vs / 100) * 100;
        } else {
            st.targetAltFt = static_cast<int>(std::lround(ac.altFt / 100.0)) * 100;
            st.targetVsFpm = 0;
        }
    } else {
        st.targetVsFpm = 0;
    }
    return st;
}

// ---------------------------------------------------------------------------
// NavDatabase
// ---------------------------------------------------------------------------
NavDatabase::NavDatabase() {
    seedBuiltInCatalog();
}

void NavDatabase::upsertAirport(const NavAirport& apt) {
    if (apt.icao.empty()) return;
    m_airports[toUpper(apt.icao)] = apt;
}

void NavDatabase::upsertNavaid(const NavNavaid& nav) {
    if (nav.ident.empty()) return;
    auto& vec = m_navaids[toUpper(nav.ident)];
    for (auto& existing : vec) {
        if (existing.type == nav.type && greatCircleDistNm(existing.lat, existing.lon, nav.lat, nav.lon) < 0.5) {
            existing = nav;
            return;
        }
    }
    vec.push_back(nav);
}

void NavDatabase::registerAirway(const NavAirway& awy) {
    if (awy.name.empty()) return;
    m_airways[toUpper(awy.name)] = awy;
}

void NavDatabase::registerProcedures(const std::string& icao, const std::vector<NavProcedure>& procs) {
    auto& list = m_procedures[toUpper(icao)];
    for (const auto& p : procs) list.push_back(p);
}

const NavAirport* NavDatabase::findAirport(const std::string& icao) const {
    auto it = m_airports.find(toUpper(icao));
    return (it != m_airports.end()) ? &it->second : nullptr;
}

const NavNavaid* NavDatabase::findNavaid(const std::string& ident, double refLat, double refLon, bool useRef) const {
    const std::string key = toUpper(ident);
    auto it = m_navaids.find(key);
    if (it == m_navaids.end() || it->second.empty()) {
        // Allow airport ICAOs to resolve as waypoints
        auto ait = m_airports.find(key);
        if (ait != m_airports.end()) {
            static thread_local NavNavaid tmp;
            tmp.ident = ait->second.icao;
            tmp.type  = NavaidType::WAYPOINT;
            tmp.lat   = ait->second.lat;
            tmp.lon   = ait->second.lon;
            tmp.magVar = ait->second.magVar;
            return &tmp;
        }
        return nullptr;
    }
    if (!useRef || it->second.size() == 1) return &it->second.front();
    const NavNavaid* best = &it->second.front();
    double bestD = greatCircleDistNm(refLat, refLon, best->lat, best->lon);
    for (size_t i = 1; i < it->second.size(); ++i) {
        const double d = greatCircleDistNm(refLat, refLon, it->second[i].lat, it->second[i].lon);
        if (d < bestD) { bestD = d; best = &it->second[i]; }
    }
    return best;
}

std::vector<NavProcedure> NavDatabase::getProcedures(const std::string& icao, ProcedureType type) const {
    std::vector<NavProcedure> out;
    auto it = m_procedures.find(toUpper(icao));
    if (it == m_procedures.end()) return out;
    for (const auto& p : it->second) {
        if (p.type == type) out.push_back(p);
    }
    return out;
}

const NavAirway* NavDatabase::findAirway(const std::string& name) const {
    auto it = m_airways.find(toUpper(name));
    return (it != m_airways.end()) ? &it->second : nullptr;
}

std::vector<NavNavaid> NavDatabase::queryNearbyNavaids(double lat, double lon, double radiusNm) const {
    std::vector<NavNavaid> out;
    for (const auto& kv : m_navaids) {
        for (const auto& n : kv.second) {
            if (greatCircleDistNm(lat, lon, n.lat, n.lon) <= radiusNm) {
                out.push_back(n);
            }
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// FSX BGL Parser (Airports 0x03, VOR/ILS 0x13, NDB 0x17, Waypoint 0x22)
// ---------------------------------------------------------------------------
int NavDatabase::loadFromBglFile(const std::string& bglPath) {
    std::ifstream f(bglPath, std::ios::binary | std::ios::ate);
    if (!f) return 0;
    const std::streamsize sz = f.tellg();
    if (sz < 56) return 0;
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    f.seekg(0, std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(buf.data()), sz)) return 0;

    // Validate FSX BGL magic 0x19920201
    if (rdU32(&buf[0]) != 0x19920201u) return 0;
    const uint32_t hdrSize = rdU32(&buf[4]);
    const uint32_t secCount = rdU32(&buf[20]);
    if (hdrSize < 56 || secCount == 0 || secCount > 64) return 0;

    int added = 0;
    for (uint32_t s = 0; s < secCount; ++s) {
        const size_t sp = hdrSize + static_cast<size_t>(s) * 20;
        if (sp + 20 > buf.size()) break;
        const uint32_t secType  = rdU32(&buf[sp + 0]);
        const uint32_t subCount = rdU32(&buf[sp + 8]);
        const uint32_t subOff   = rdU32(&buf[sp + 12]);
        if (secType != 0x03 && secType != 0x13 && secType != 0x17 && secType != 0x22) continue;

        for (uint32_t k = 0; k < subCount; ++k) {
            const size_t qp = static_cast<size_t>(subOff) + static_cast<size_t>(k) * 16;
            if (qp + 16 > buf.size()) break;
            const uint32_t recOff = rdU32(&buf[qp + 8]);
            const uint32_t recSz  = rdU32(&buf[qp + 12]);
            if (recOff >= buf.size() || recOff + recSz > buf.size()) continue;

            size_t p = recOff;
            const size_t end = recOff + recSz;
            while (p + 6 <= end) {
                const uint16_t rid = rdU16(&buf[p]);
                const uint32_t rsz = rdU32(&buf[p + 2]);
                if (rsz < 6 || p + rsz > end) break;

                if (secType == 0x03 && rid == 0x003C && rsz >= 56) {
                    NavAirport apt;
                    apt.lon    = decodeBglLon(rdI32(&buf[p + 12]));
                    apt.lat    = decodeBglLat(rdI32(&buf[p + 16]));
                    apt.elevFt = static_cast<double>(rdI32(&buf[p + 20])) * 0.001 * 3.28084;
                    apt.magVar = static_cast<double>(rdF32(&buf[p + 28]));
                    apt.icao   = decodeIcao5(rdU32(&buf[p + 32]));
                    // Parse airport sub-records (runways 0x0004, COM 0x0012, name 0x0019)
                    size_t sub = p + 56;
                    while (sub + 6 <= p + rsz) {
                        const uint16_t sid = rdU16(&buf[sub]);
                        const uint32_t ssz = rdU32(&buf[sub + 2]);
                        if (ssz < 6 || sub + ssz > p + rsz) break;
                        if (sid == 0x0019 && ssz > 6) {
                            apt.name.assign(reinterpret_cast<const char*>(&buf[sub + 6]),
                                            strnlen(reinterpret_cast<const char*>(&buf[sub + 6]), ssz - 6));
                        } else if (sid == 0x0012 && ssz >= 12) {
                            NavComFreq cf;
                            cf.type    = static_cast<uint8_t>(rdU16(&buf[sub + 6]) & 0xFF);
                            cf.freqMhz = static_cast<double>(rdU32(&buf[sub + 8])) * 1e-6;
                            if (ssz > 12) {
                                cf.name.assign(reinterpret_cast<const char*>(&buf[sub + 12]),
                                               strnlen(reinterpret_cast<const char*>(&buf[sub + 12]), ssz - 12));
                            }
                            apt.coms.push_back(cf);
                        } else if (sid == 0x0004 && ssz >= 44) {
                            NavRunway rwy;
                            const uint8_t pNum = buf[sub + 8];
                            const uint8_t pSuf = buf[sub + 9];
                            const uint8_t sNum = buf[sub + 10];
                            const uint8_t sSuf = buf[sub + 11];
                            rwy.lon            = decodeBglLon(rdI32(&buf[sub + 16]));
                            rwy.lat            = decodeBglLat(rdI32(&buf[sub + 20]));
                            rwy.elevFt         = static_cast<double>(rdI32(&buf[sub + 24])) * 0.001 * 3.28084;
                            rwy.lengthFt       = static_cast<double>(rdF32(&buf[sub + 28])) * 3.28084;
                            rwy.widthFt        = static_cast<double>(rdF32(&buf[sub + 32])) * 3.28084;
                            rwy.headingTrueDeg = wrap360(static_cast<double>(rdF32(&buf[sub + 36])));
                            rwy.ident          = rwyDesignator(pNum, pSuf);
                            if (!rwy.ident.empty()) apt.runways.push_back(rwy);
                            // Opposite end
                            std::string oppIdent = rwyDesignator(sNum, sSuf);
                            if (!oppIdent.empty()) {
                                NavRunway opp = rwy;
                                opp.ident = oppIdent;
                                opp.headingTrueDeg = wrap360(rwy.headingTrueDeg + 180.0);
                                apt.runways.push_back(opp);
                            }
                        }
                        sub += ssz;
                    }
                    if (!apt.icao.empty()) {
                        upsertAirport(apt);
                        ++added;
                    }
                } else if (secType == 0x13 && rid == 0x0013 && rsz >= 40) {
                    NavNavaid nav;
                    const uint8_t vtype = buf[p + 6];
                    nav.type   = (vtype == 4) ? NavaidType::ILS : (vtype == 2 ? NavaidType::VORDME : NavaidType::VOR);
                    nav.lon    = decodeBglLon(rdI32(&buf[p + 8]));
                    nav.lat    = decodeBglLat(rdI32(&buf[p + 12]));
                    nav.freq   = static_cast<double>(rdU32(&buf[p + 20])) * 1e-6;
                    nav.magVar = static_cast<double>(rdF32(&buf[p + 28]));
                    nav.ident  = decodeIcao5(rdU32(&buf[p + 32]));
                    if (!nav.ident.empty()) { upsertNavaid(nav); ++added; }
                } else if (secType == 0x17 && rid == 0x0017 && rsz >= 40) {
                    NavNavaid nav;
                    nav.type   = NavaidType::NDB;
                    nav.lon    = decodeBglLon(rdI32(&buf[p + 12]));
                    nav.lat    = decodeBglLat(rdI32(&buf[p + 16]));
                    nav.freq   = static_cast<double>(rdU32(&buf[p + 24])) * 1e-3;
                    nav.magVar = static_cast<double>(rdF32(&buf[p + 28]));
                    nav.ident  = decodeIcao5(rdU32(&buf[p + 32]));
                    if (!nav.ident.empty()) { upsertNavaid(nav); ++added; }
                } else if (secType == 0x22 && rid == 0x0022 && rsz >= 24) {
                    NavNavaid nav;
                    nav.type   = NavaidType::WAYPOINT;
                    nav.lon    = decodeBglLon(rdI32(&buf[p + 8]));
                    nav.lat    = decodeBglLat(rdI32(&buf[p + 12]));
                    nav.magVar = static_cast<double>(rdF32(&buf[p + 16]));
                    nav.ident  = decodeIcao5(rdU32(&buf[p + 20]));
                    if (!nav.ident.empty()) { upsertNavaid(nav); ++added; }
                }
                p += rsz;
            }
        }
    }
    return added;
}

int NavDatabase::loadFromFsxSceneryRoot(const std::string& fsxRoot) {
    namespace fs = std::filesystem;
    const fs::path sceneryDir = fs::path(fsxRoot) / "Scenery";
    if (!fs::exists(sceneryDir)) return 0;
    int total = 0;
    std::error_code ec;
    for (const auto& entry : fs::recursive_directory_iterator(sceneryDir, ec)) {
        if (ec || !entry.is_regular_file()) continue;
        const std::string name = toUpper(entry.path().filename().string());
        if ((name.rfind("APX", 0) == 0 || name.rfind("NVX", 0) == 0) &&
            entry.path().extension() == ".bgl") {
            total += loadFromBglFile(entry.path().string());
        }
    }
    return total;
}

// ---------------------------------------------------------------------------
// Flight plan builder
// ---------------------------------------------------------------------------
bool NavDatabase::buildDirectPlan(FlightPlan& plan, const std::string& originIcao,
                                  const std::string& destIcao, int cruiseAltFt) const {
    const NavAirport* orig = findAirport(originIcao);
    const NavAirport* dest = findAirport(destIcao);
    if (!orig || !dest) return false;
    plan.clear();
    plan.originIcao  = orig->icao;
    plan.destIcao    = dest->icao;
    plan.cruiseAltFt = cruiseAltFt;
    if (!orig->runways.empty()) plan.depRunway = orig->runways.front().ident;
    if (!dest->runways.empty()) plan.arrRunway = dest->runways.front().ident;

    NavRouteLeg legOrig;
    legOrig.ident = orig->icao;
    legOrig.lat   = orig->lat;
    legOrig.lon   = orig->lon;
    legOrig.altFt = static_cast<int>(std::lround(orig->elevFt));
    plan.activeRoute.push_back(legOrig);

    NavRouteLeg legDest;
    legDest.ident   = dest->icao;
    legDest.lat     = dest->lat;
    legDest.lon     = dest->lon;
    legDest.altFt   = static_cast<int>(std::lround(dest->elevFt));
    legDest.altType = AltConstraintType::AT;
    plan.activeRoute.push_back(legDest);
    return true;
}

bool NavDatabase::insertWaypoint(FlightPlan& plan, const std::string& ident,
                                 int altFt, AltConstraintType altType, int speedKts) const {
    double refLat = 0.0, refLon = 0.0;
    bool useRef = false;
    if (!plan.activeRoute.empty()) {
        refLat = plan.activeRoute.back().lat;
        refLon = plan.activeRoute.back().lon;
        useRef = true;
    }
    const NavNavaid* nav = findNavaid(ident, refLat, refLon, useRef);
    if (!nav) return false;
    NavRouteLeg leg;
    leg.ident    = nav->ident;
    leg.lat      = nav->lat;
    leg.lon      = nav->lon;
    leg.altFt    = altFt;
    leg.altType  = altType;
    leg.speedKts = speedKts;

    if (plan.activeRoute.size() >= 2 && plan.activeRoute.back().ident == plan.destIcao) {
        plan.activeRoute.insert(plan.activeRoute.end() - 1, leg);
    } else {
        plan.activeRoute.push_back(leg);
    }
    return true;
}

bool NavDatabase::insertAirway(FlightPlan& plan, const std::string& airwayName,
                               const std::string& fromFix, const std::string& toFix) const {
    const NavAirway* awy = findAirway(airwayName);
    if (!awy) return false;
    const std::string uFrom = toUpper(fromFix);
    const std::string uTo   = toUpper(toFix);
    auto itA = std::find(awy->fixes.begin(), awy->fixes.end(), uFrom);
    auto itB = std::find(awy->fixes.begin(), awy->fixes.end(), uTo);
    if (itA == awy->fixes.end() || itB == awy->fixes.end()) return false;

    const ptrdiff_t iA = std::distance(awy->fixes.begin(), itA);
    const ptrdiff_t iB = std::distance(awy->fixes.begin(), itB);
    const int step = (iB >= iA) ? 1 : -1;
    bool inserted = false;
    for (ptrdiff_t i = iA; ; i += step) {
        if (insertWaypoint(plan, awy->fixes[static_cast<size_t>(i)])) {
            const size_t idx = (plan.activeRoute.size() >= 2 && plan.activeRoute.back().ident == plan.destIcao)
                             ? plan.activeRoute.size() - 2
                             : plan.activeRoute.size() - 1;
            plan.activeRoute[idx].isAirway = true;
            plan.activeRoute[idx].airwayName = awy->name;
            inserted = true;
        }
        if (i == iB) break;
    }
    return inserted;
}

bool NavDatabase::insertProcedure(FlightPlan& plan, const std::string& icao,
                                  ProcedureType type, const std::string& procName,
                                  const std::string& runwayIdent) const {
    const auto procs = getProcedures(icao, type);
    const std::string uName = toUpper(procName);
    for (const auto& p : procs) {
        if (toUpper(p.name) != uName) continue;
        std::vector<NavRouteLeg> legs = p.legs;
        if (!runwayIdent.empty()) {
            const std::string uRwy = toUpper(runwayIdent);
            auto tit = p.transitions.find(uRwy);
            if (tit == p.transitions.end()) tit = p.transitions.find("RW" + uRwy);
            if (tit != p.transitions.end()) {
                if (type == ProcedureType::SID) {
                    legs.insert(legs.begin(), tit->second.begin(), tit->second.end());
                } else {
                    legs.insert(legs.end(), tit->second.begin(), tit->second.end());
                }
            }
        }
        // Real Navigraph AIRAC procedures often store all legs inside transitions
        if (legs.empty() && !p.transitions.empty()) {
            const auto& firstTrans = p.transitions.begin()->second;
            legs.insert(legs.end(), firstTrans.begin(), firstTrans.end());
        }
        if (legs.empty()) return false;
        if (type == ProcedureType::SID) {
            plan.sidName = p.name;
            size_t pos = (!plan.activeRoute.empty() && plan.activeRoute.front().ident == plan.originIcao) ? 1 : 0;
            plan.activeRoute.insert(plan.activeRoute.begin() + static_cast<ptrdiff_t>(pos), legs.begin(), legs.end());
        } else {
            if (type == ProcedureType::STAR) plan.starName = p.name;
            else plan.approachName = p.name;
            size_t pos = (!plan.activeRoute.empty() && plan.activeRoute.back().ident == plan.destIcao)
                       ? plan.activeRoute.size() - 1 : plan.activeRoute.size();
            plan.activeRoute.insert(plan.activeRoute.begin() + static_cast<ptrdiff_t>(pos), legs.begin(), legs.end());
        }
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// FSX XML .PLN Export / Import
// ---------------------------------------------------------------------------
bool NavDatabase::exportFsxPln(const std::string& filePath, const FlightPlan& plan, const NavDatabase* db) {
    if (plan.activeRoute.empty()) return false;
    std::ofstream out(filePath);
    if (!out) return false;

    const auto& first = plan.activeRoute.front();
    const auto& last  = plan.activeRoute.back();
    const NavAirport* orig = db ? db->findAirport(plan.originIcao) : nullptr;
    const NavAirport* dest = db ? db->findAirport(plan.destIcao) : nullptr;

    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<SimBase.Document Type=\"AceXML\" version=\"1,0\">\n";
    out << "  <Descr>AceXML Document</Descr>\n";
    out << "  <FlightPlan.FlightPlan>\n";
    out << "    <Title>" << plan.originIcao << " to " << plan.destIcao << "</Title>\n";
    out << "    <FPType>IFR</FPType>\n";
    out << "    <CruisingAlt>" << plan.cruiseAltFt << "</CruisingAlt>\n";
    out << "    <DepartureID>" << plan.originIcao << "</DepartureID>\n";
    out << "    <DepartureLLA>" << (orig ? orig->lat : first.lat) << "," << (orig ? orig->lon : first.lon) << "," << (orig ? orig->elevFt : first.altFt) << "</DepartureLLA>\n";
    out << "    <DestinationID>" << plan.destIcao << "</DestinationID>\n";
    out << "    <DestinationLLA>" << (dest ? dest->lat : last.lat) << "," << (dest ? dest->lon : last.lon) << "," << (dest ? dest->elevFt : last.altFt) << "</DestinationLLA>\n";

    for (const auto& leg : plan.activeRoute) {
        out << "    <ATCWaypoint id=\"" << leg.ident << "\">\n";
        out << "      <ATCWaypointType>" << ((leg.ident == plan.originIcao || leg.ident == plan.destIcao) ? "Airport" : "Intersection") << "</ATCWaypointType>\n";
        out << "      <WorldPosition>" << leg.lat << "," << leg.lon << "," << leg.altFt << "</WorldPosition>\n";
        out << "    </ATCWaypoint>\n";
    }
    out << "  </FlightPlan.FlightPlan>\n";
    out << "</SimBase.Document>\n";
    return true;
}

bool NavDatabase::importFsxPln(const std::string& filePath, FlightPlan& plan) {
    std::ifstream in(filePath);
    if (!in) return false;
    std::stringstream ss;
    ss << in.rdbuf();
    const std::string xml = ss.str();

    auto tagVal = [&](const std::string& tag, size_t start = 0) -> std::string {
        const std::string open = "<" + tag + ">";
        const std::string close = "</" + tag + ">";
        const size_t a = xml.find(open, start);
        if (a == std::string::npos) return "";
        const size_t b = xml.find(close, a + open.size());
        if (b == std::string::npos) return "";
        return xml.substr(a + open.size(), b - (a + open.size()));
    };

    plan.clear();
    plan.originIcao  = tagVal("DepartureID");
    plan.destIcao    = tagVal("DestinationID");
    const std::string altStr = tagVal("CruisingAlt");
    plan.cruiseAltFt = altStr.empty() ? 32000 : std::atoi(altStr.c_str());

    size_t pos = 0;
    while (true) {
        const size_t wp = xml.find("<ATCWaypoint id=\"", pos);
        if (wp == std::string::npos) break;
        const size_t idStart = wp + 17;
        const size_t idEnd = xml.find('"', idStart);
        if (idEnd == std::string::npos) break;
        NavRouteLeg leg;
        leg.ident = xml.substr(idStart, idEnd - idStart);
        const std::string lla = tagVal("WorldPosition", idEnd);
        if (!lla.empty()) {
            double lat = 0.0, lon = 0.0, alt = 0.0;
            if (std::sscanf(lla.c_str(), "%lf,%lf,%lf", &lat, &lon, &alt) >= 2) {
                leg.lat = lat;
                leg.lon = lon;
                leg.altFt = static_cast<int>(std::lround(alt));
            }
        }
        plan.activeRoute.push_back(leg);
        pos = idEnd + 1;
    }
    return !plan.activeRoute.empty();
}

// ---------------------------------------------------------------------------
// fs9gps-compatible query interface
// ---------------------------------------------------------------------------
void NavDatabase::setGpsAirportIcao(const std::string& icao) {
    m_gpsAptIcao = toUpper(icao);
}

int NavDatabase::gpsAirportRunwaysNumber() const {
    const NavAirport* apt = findAirport(m_gpsAptIcao);
    return apt ? static_cast<int>(apt->runways.size()) : 0;
}

const NavRunway* NavDatabase::gpsAirportRunway(int index) const {
    const NavAirport* apt = findAirport(m_gpsAptIcao);
    if (!apt || index < 0 || index >= static_cast<int>(apt->runways.size())) return nullptr;
    return &apt->runways[static_cast<size_t>(index)];
}

int NavDatabase::gpsFlightPlanWaypointsNumber(const FlightPlan& plan) {
    return static_cast<int>(plan.activeRoute.size());
}

const NavRouteLeg* NavDatabase::gpsFlightPlanWaypoint(const FlightPlan& plan, int index) {
    if (index < 0 || index >= static_cast<int>(plan.activeRoute.size())) return nullptr;
    return &plan.activeRoute[static_cast<size_t>(index)];
}

// ---------------------------------------------------------------------------
// Built-in catalog (Greece + Major Europe/US hubs for offline/unit tests)
// ---------------------------------------------------------------------------
void NavDatabase::seedBuiltInCatalog() {
    auto addApt = [&](const char* icao, const char* name, double lat, double lon, double elevFt, double magVar,
                      std::vector<NavRunway> rwys, std::vector<NavComFreq> coms) {
        NavAirport a;
        a.icao = icao; a.name = name; a.lat = lat; a.lon = lon; a.elevFt = elevFt; a.magVar = magVar;
        a.runways = std::move(rwys);
        a.coms = std::move(coms);
        upsertAirport(a);
    };

    addApt("LGAV", "Athens Eleftherios Venizelos", 37.9364, 23.9445, 308.0, 4.5,
           {{"03R", 34.0, 13123.0, 148.0, 37.9364, 23.9630, 308.0, 111.10, 30.0, true},
            {"21L", 214.0, 13123.0, 148.0, 37.9364, 23.9630, 308.0, 109.50, 210.0, true},
            {"03L", 34.0, 12467.0, 148.0, 37.9430, 23.9300, 308.0, 110.50, 30.0, true},
            {"21R", 214.0, 12467.0, 148.0, 37.9430, 23.9300, 308.0, 109.90, 210.0, true}},
           {{6, 118.625, "ATHENS TOWER"}, {8, 121.750, "ATHENS GROUND"},
            {7, 121.975, "ATHENS DELIVERY"}, {9, 132.975, "ATHENS APPROACH"},
            {10, 121.100, "ATHENS DEPARTURE"}, {11, 125.200, "ATHINAI CONTROL"}});

    addApt("LGZA", "Zakynthos Dionysios Solomos", 37.7509, 20.8843, 15.0, 4.0,
           {{"16", 163.0, 7310.0, 148.0, 37.7509, 20.8843, 15.0, 0.0, 0.0, false},
            {"34", 343.0, 7310.0, 148.0, 37.7509, 20.8843, 15.0, 0.0, 0.0, false}},
           {{6, 118.250, "ZAKYNTHOS TOWER"}, {9, 120.750, "ANDRAVIDA APPROACH"}, {11, 125.200, "ATHINAI CONTROL"}});

    addApt("LGAD", "Andravida AB", 37.9207, 21.2926, 55.0, 4.0,
           {{"16R", 164.0, 10300.0, 148.0, 37.9207, 21.2926, 55.0, 109.10, 160.0, true},
            {"34L", 344.0, 10300.0, 148.0, 37.9207, 21.2926, 55.0, 0.0, 0.0, false}},
           {{6, 122.100, "ANDRAVIDA TOWER"}, {9, 120.750, "ANDRAVIDA APPROACH"}});

    addApt("LGTS", "Thessaloniki Makedonia", 40.5197, 22.9709, 22.0, 4.2,
           {{"16", 166.0, 8005.0, 148.0, 40.5197, 22.9709, 22.0, 110.30, 162.0, true},
            {"34", 346.0, 8005.0, 148.0, 40.5197, 22.9709, 22.0, 0.0, 0.0, false}},
           {{6, 118.100, "MAKEDONIA TOWER"}, {8, 121.700, "MAKEDONIA GROUND"}, {9, 120.800, "MAKEDONIA APPROACH"}});

    addApt("KSEA", "Seattle-Tacoma Intl", 47.4490, -122.3093, 433.0, 15.5,
           {{"16L", 180.0, 11901.0, 150.0, 47.4490, -122.3077, 433.0, 110.30, 164.0, true},
            {"34R", 0.0, 11901.0, 150.0, 47.4490, -122.3077, 433.0, 110.30, 344.0, true}},
           {{6, 119.900, "SEATTLE TOWER"}, {8, 121.700, "SEATTLE GROUND"},
            {7, 128.000, "SEATTLE CLEARANCE"}, {9, 119.200, "SEATTLE APPROACH"}, {11, 124.200, "SEATTLE CENTER"}});

    // Key Greek VORs / fixes
    upsertNavaid({"ATV", NavaidType::VORDME, 37.9022, 23.9445, 114.40, 4.5});
    upsertNavaid({"ZAK", NavaidType::VORDME, 37.7520, 20.8850, 110.80, 4.0});
    upsertNavaid({"ARL", NavaidType::VORDME, 37.9210, 21.2930, 113.50, 4.0});
    upsertNavaid({"TSL", NavaidType::VORDME, 40.4717, 22.9781, 112.10, 4.2});
    upsertNavaid({"KRO", NavaidType::WAYPOINT, 38.0100, 22.8500, 0.0, 4.2});
    upsertNavaid({"KOR", NavaidType::VORDME, 37.9260, 22.9270, 116.50, 4.2});
    upsertNavaid({"SKP", NavaidType::VORDME, 39.1200, 23.6200, 112.70, 4.3});
    upsertNavaid({"SEA", NavaidType::VORDME, 47.4354, -122.3096, 116.80, 15.5});

    // Airways
    registerAirway({"UL613", {"ATV", "KOR", "ARL", "ZAK"}});
    registerAirway({"UT74",  {"ATV", "SKP", "TSL"}});

    // Sample SID/STAR/ILS for LGAV
    NavProcedure lgavSid;
    lgavSid.name = "KOR1E";
    lgavSid.type = ProcedureType::SID;
    lgavSid.runways = {"03L", "03R"};
    lgavSid.legs = {
        {"ATV", 37.9022, 23.9445, 3000, AltConstraintType::AT_OR_ABOVE, 220, false, false, ""},
        {"KRO", 38.0100, 22.8500, 9000, AltConstraintType::AT_OR_ABOVE, 250, false, false, ""},
        {"KOR", 37.9260, 22.9270, 12000, AltConstraintType::AT_OR_ABOVE, 280, false, false, ""}
    };

    NavProcedure lgavStar;
    lgavStar.name = "KOR1G";
    lgavStar.type = ProcedureType::STAR;
    lgavStar.runways = {"03L", "03R"};
    lgavStar.legs = {
        {"KOR", 37.9260, 22.9270, 11000, AltConstraintType::AT_OR_BELOW, 250, false, false, ""},
        {"KRO", 38.0100, 22.8500, 6000,  AltConstraintType::AT_OR_BELOW, 220, false, false, ""}
    };

    NavProcedure lgavIls;
    lgavIls.name = "ILS03R";
    lgavIls.type = ProcedureType::APPROACH;
    lgavIls.runways = {"03R"};
    lgavIls.legs = {
        {"ATV", 37.9022, 23.9445, 3000, AltConstraintType::AT, 180, false, false, ""},
        {"RW03R", 37.9180, 23.9520, 358, AltConstraintType::AT, 140, true, false, ""}
    };
    // Check built-in catalog + AIRAC loader helper
    m_fsxRoot = "H:\\SteamLibrary\\steamapps\\common\\FSX";
    registerProcedures("LGAV", {lgavSid, lgavStar, lgavIls});
}

// ---------------------------------------------------------------------------
// Dynamic winsqlite3.dll AIRAC loader (e_dfd_PMDG.s3db + legacy .txt fallback)
// ---------------------------------------------------------------------------
namespace {
struct WinSqliteApi {
    HMODULE mod = nullptr;
    int  (__cdecl *open_v2)(const char*, void**, int, const char*) = nullptr;
    int  (__cdecl *close)(void*) = nullptr;
    int  (__cdecl *prepare_v2)(void*, const char*, int, void**, const char**) = nullptr;
    int  (__cdecl *bind_text)(void*, int, const char*, int, void(*)(void*)) = nullptr;
    int  (__cdecl *step)(void*) = nullptr;
    int  (__cdecl *finalize)(void*) = nullptr;
    const unsigned char* (__cdecl *column_text)(void*, int) = nullptr;
    double (__cdecl *column_double)(void*, int) = nullptr;
    int  (__cdecl *column_int)(void*, int) = nullptr;
    int  (__cdecl *column_type)(void*, int) = nullptr;

    bool load() {
        if (open_v2) return true;
        mod = LoadLibraryA("winsqlite3.dll");
        if (!mod) return false;
        open_v2       = reinterpret_cast<decltype(open_v2)>(GetProcAddress(mod, "sqlite3_open_v2"));
        close         = reinterpret_cast<decltype(close)>(GetProcAddress(mod, "sqlite3_close"));
        prepare_v2    = reinterpret_cast<decltype(prepare_v2)>(GetProcAddress(mod, "sqlite3_prepare_v2"));
        bind_text     = reinterpret_cast<decltype(bind_text)>(GetProcAddress(mod, "sqlite3_bind_text"));
        step          = reinterpret_cast<decltype(step)>(GetProcAddress(mod, "sqlite3_step"));
        finalize      = reinterpret_cast<decltype(finalize)>(GetProcAddress(mod, "sqlite3_finalize"));
        column_text   = reinterpret_cast<decltype(column_text)>(GetProcAddress(mod, "sqlite3_column_text"));
        column_double = reinterpret_cast<decltype(column_double)>(GetProcAddress(mod, "sqlite3_column_double"));
        column_int    = reinterpret_cast<decltype(column_int)>(GetProcAddress(mod, "sqlite3_column_int"));
        column_type   = reinterpret_cast<decltype(column_type)>(GetProcAddress(mod, "sqlite3_column_type"));
        return open_v2 && close && prepare_v2 && bind_text && step && finalize &&
               column_text && column_double && column_int && column_type;
    }
};
WinSqliteApi& getSqlite() {
    static WinSqliteApi api;
    return api;
}
constexpr int kSqliteOk = 0;
constexpr int kSqliteRow = 100;
constexpr int kSqliteNull = 5;
constexpr int kSqliteOpenReadOnly = 0x00000001;
} // namespace

bool NavDatabase::openAiracDatabase(const std::string& fsxRoot) {
    if (!fsxRoot.empty()) m_fsxRoot = fsxRoot;
    if (m_airacOpen && m_sqliteDb) return true;

    std::string base = m_fsxRoot;
    if (!base.empty() && base.back() != '\\' && base.back() != '/') base.push_back('\\');
    const std::string candidates[] = {
        base + "B737_FMC\\NavData\\SIDSTARS\\e_dfd_PMDG.s3db",
        base + "B737_FMC\\NavData\\e_dfd_PMDG.s3db",
        "H:\\SteamLibrary\\steamapps\\common\\FSX\\B737_FMC\\NavData\\SIDSTARS\\e_dfd_PMDG.s3db"
    };
    std::string found;
    for (const auto& c : candidates) {
        if (GetFileAttributesA(c.c_str()) != INVALID_FILE_ATTRIBUTES) { found = c; break; }
    }
    if (found.empty()) return false;

    auto& sq = getSqlite();
    if (!sq.load()) return false;
    void* db = nullptr;
    if (sq.open_v2(found.c_str(), &db, kSqliteOpenReadOnly, nullptr) != kSqliteOk || !db) {
        if (db) sq.close(db);
        return false;
    }
    m_sqliteDb = db;
    m_airacDbPath = found;
    m_airacOpen = true;

    void* stmt = nullptr;
    if (sq.prepare_v2(m_sqliteDb, "SELECT current_airac FROM tbl_header LIMIT 1;", -1, &stmt, nullptr) == kSqliteOk) {
        if (sq.step(stmt) == kSqliteRow) {
            const char* cyc = reinterpret_cast<const char*>(sq.column_text(stmt, 0));
            if (cyc && *cyc) m_airacCycle = cyc;
        }
        sq.finalize(stmt);
    }
    return true;
}

bool NavDatabase::loadAirportFromAirac(const std::string& icaoRaw) {
    const std::string icao = toUpper(icaoRaw);
    if (icao.empty()) return false;
    if (!m_airacOpen) openAiracDatabase(m_fsxRoot);

    auto& sq = getSqlite();
    if (m_airacOpen && m_sqliteDb) {
        NavAirport apt;
        apt.icao = icao;
        if (const NavAirport* existing = findAirport(icao)) apt = *existing;

        // 1. Airport coords & elevation
        void* stmt = nullptr;
        if (sq.prepare_v2(m_sqliteDb,
                "SELECT airport_ref_latitude, airport_ref_longitude, elevation FROM tbl_airports WHERE airport_identifier = ?;",
                -1, &stmt, nullptr) == kSqliteOk) {
            sq.bind_text(stmt, 1, icao.c_str(), -1, nullptr);
            if (sq.step(stmt) == kSqliteRow) {
                apt.lat = sq.column_double(stmt, 0);
                apt.lon = sq.column_double(stmt, 1);
                apt.elevFt = static_cast<double>(sq.column_int(stmt, 2));
            }
            sq.finalize(stmt);
        }

        // 2. Runways
        if (sq.prepare_v2(m_sqliteDb,
                "SELECT runway_identifier, runway_length, runway_true_bearing FROM tbl_runways WHERE airport_identifier = ? ORDER BY runway_identifier;",
                -1, &stmt, nullptr) == kSqliteOk) {
            sq.bind_text(stmt, 1, icao.c_str(), -1, nullptr);
            std::vector<NavRunway> rwys;
            while (sq.step(stmt) == kSqliteRow) {
                const char* r = reinterpret_cast<const char*>(sq.column_text(stmt, 0));
                if (!r || !*r) continue;
                NavRunway nr;
                nr.ident = r;
                if (nr.ident.rfind("RW", 0) == 0 && nr.ident.size() > 2) nr.ident = nr.ident.substr(2);
                nr.lengthFt = static_cast<double>(sq.column_int(stmt, 1));
                nr.headingTrueDeg = sq.column_double(stmt, 2);
                nr.lat = apt.lat; nr.lon = apt.lon; nr.elevFt = apt.elevFt;
                rwys.push_back(nr);
            }
            sq.finalize(stmt);
            if (!rwys.empty()) apt.runways = std::move(rwys);
        }
        if (apt.lat != 0.0 || !apt.runways.empty()) upsertAirport(apt);

        // 3. SIDs & STARs
        auto loadTable = [&](const char* table, ProcedureType ptype) {
            std::string sql = std::string("SELECT procedure_identifier, transition_identifier, waypoint_identifier, ") +
                              "waypoint_latitude, waypoint_longitude, altitude_description, altitude1, altitude2, " +
                              "speed_limit, waypoint_description_code FROM " + table +
                              " WHERE airport_identifier = ? ORDER BY procedure_identifier, transition_identifier, seqno;";
            void* st = nullptr;
            if (sq.prepare_v2(m_sqliteDb, sql.c_str(), -1, &st, nullptr) != kSqliteOk) return;
            sq.bind_text(st, 1, icao.c_str(), -1, nullptr);
            std::vector<NavProcedure> procs;
            std::unordered_map<std::string, size_t> pmap;
            while (sq.step(st) == kSqliteRow) {
                const char* pn = reinterpret_cast<const char*>(sq.column_text(st, 0));
                if (!pn || !*pn) continue;
                const char* tr = reinterpret_cast<const char*>(sq.column_text(st, 1));
                std::string trans = tr ? tr : "";
                NavRouteLeg leg;
                const char* wp = reinterpret_cast<const char*>(sq.column_text(st, 2));
                if (wp) leg.ident = wp;
                if (sq.column_type(st, 3) != kSqliteNull) leg.lat = sq.column_double(st, 3);
                if (sq.column_type(st, 4) != kSqliteNull) leg.lon = sq.column_double(st, 4);
                const char* ad = reinterpret_cast<const char*>(sq.column_text(st, 5));
                int a1 = sq.column_int(st, 6);
                int a2 = sq.column_int(st, 7);
                if (ad && *ad) {
                    if (*ad == '+')      { leg.altType = AltConstraintType::AT_OR_ABOVE; leg.altFt = a1; }
                    else if (*ad == '-') { leg.altType = AltConstraintType::AT_OR_BELOW; leg.altFt = a1; }
                    else if (*ad == '@') { leg.altType = AltConstraintType::AT;          leg.altFt = a1; }
                    else if (*ad == 'B') { leg.altType = AltConstraintType::AT_OR_ABOVE; leg.altFt = (a2 > 0) ? a2 : a1; }
                } else if (a1 > 0) {
                    leg.altType = AltConstraintType::AT;
                    leg.altFt = a1;
                }
                int spd = sq.column_int(st, 8);
                if (spd > 0) leg.speedKts = spd;
                const char* dc = reinterpret_cast<const char*>(sq.column_text(st, 9));
                if (dc && (std::strchr(dc, 'Y') || std::strchr(dc, 'B'))) leg.overfly = true;
                if (leg.ident.empty() && std::fabs(leg.lat) < 1e-4) continue;

                auto it = pmap.find(pn);
                if (it == pmap.end()) {
                    NavProcedure np;
                    np.name = pn;
                    np.type = ptype;
                    procs.push_back(np);
                    pmap[pn] = procs.size() - 1;
                    it = pmap.find(pn);
                }
                if (trans.empty() || trans == "ALL" || trans == "NONE") {
                    procs[it->second].legs.push_back(leg);
                } else {
                    procs[it->second].transitions[toUpper(trans)].push_back(leg);
                    if (trans.rfind("RW", 0) == 0) {
                        std::string rn = trans.substr(2);
                        if (std::find(procs[it->second].runways.begin(), procs[it->second].runways.end(), rn) == procs[it->second].runways.end())
                            procs[it->second].runways.push_back(rn);
                    }
                }
            }
            sq.finalize(st);
            if (!procs.empty()) {
                // Replace existing procs of same type so we don't duplicate
                auto& dst = m_procedures[icao];
                dst.erase(std::remove_if(dst.begin(), dst.end(),
                    [ptype](const NavProcedure& p) { return p.type == ptype; }), dst.end());
                for (auto& p : procs) dst.push_back(std::move(p));
            }
        };
        loadTable("tbl_sids", ProcedureType::SID);
        loadTable("tbl_stars", ProcedureType::STAR);
        return true;
    }
    return false;
}

} // namespace openfsx::nav
