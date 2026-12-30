#include "ATCController.hpp"

#include <cmath>
#include <cstdio>

namespace openfsx::atc {

namespace {
uint8_t comTypeForFacility(ATCFacility fac) {
    switch (fac) {
    case ATCFacility::CLEARANCE: return 7;
    case ATCFacility::GROUND:    return 8;
    case ATCFacility::TOWER:     return 6;
    case ATCFacility::APPROACH:  return 9;
    case ATCFacility::DEPARTURE: return 10;
    case ATCFacility::CENTER:    return 11;
    default:                     return 6;
    }
}
} // namespace

std::string ATCController::selectActiveRunway(const nav::NavAirport* apt,
                                              double windFromDeg, double windKts) {
    if (!apt || apt->runways.empty()) return "";
    const nav::NavRunway* best = &apt->runways.front();
    double bestScore = -1e9;
    for (const auto& r : apt->runways) {
        const double diffRad = nav::angleDiff(r.headingTrueDeg, windFromDeg) * nav::kDegToRad;
        const double headwind = (windKts > 0.5) ? std::cos(diffRad) * windKts : 0.0;
        // Prefer headwind strongly, break ties by ILS + runway length
        const double score = headwind * 100.0 + (r.ilsFreqMhz > 0.0 ? 25.0 : 0.0) + r.lengthFt * 0.001;
        if (score > bestScore) {
            bestScore = score;
            best = &r;
        }
    }
    return best->ident;
}

double ATCController::lookupFreq(const nav::NavAirport* apt, ATCFacility fac, double fallback) const {
    if (!apt) return fallback;
    const uint8_t target = comTypeForFacility(fac);
    for (const auto& c : apt->coms) {
        if (c.type == target) return c.freqMhz;
    }
    // Fallback to tower if specialized facility missing
    for (const auto& c : apt->coms) {
        if (c.type == 6) return c.freqMhz;
    }
    return fallback;
}

void ATCController::emit(ATCFacility fac, double freq, const std::string& text, bool urgent) {
    m_facility = fac;
    m_activeFreqMhz = freq;
    ATCMessage msg{fac, freq, text, urgent};
    m_history.push_back(msg);
    if (m_history.size() > 64) m_history.erase(m_history.begin());
    if (m_onMessage) m_onMessage(msg);
}

bool ATCController::hasRunwayConflict(const nav::NavAirport* apt, const std::string& rwyIdent,
                                      const std::vector<ATCTrafficActor>& traffic) const {
    if (!apt) return false;
    double refLat = apt->lat;
    double refLon = apt->lon;
    for (const auto& r : apt->runways) {
        if (r.ident == rwyIdent) {
            refLat = r.lat;
            refLon = r.lon;
            break;
        }
    }
    for (const auto& t : traffic) {
        const double distNm = nav::greatCircleDistNm(refLat, refLon, t.latDeg, t.lonDeg);
        const double agl    = t.altFt - apt->elevFt;
        // Conflict if another aircraft is on/near runway or on short final (< 1.5 NM, < 600 ft AGL)
        if (distNm < 1.5 && agl < 600.0) {
            return true;
        }
    }
    return false;
}

void ATCController::startSession(const nav::NavDatabase& db, const nav::FlightPlan& plan,
                                 double windFromDeg, double windKts) {
    m_originIcao     = plan.originIcao;
    m_destIcao       = plan.destIcao;
    m_cruiseAltFt    = plan.cruiseAltFt;
    m_phase          = ATCPhase::PREFLIGHT;
    m_goAroundIssued = false;
    m_history.clear();

    const nav::NavAirport* orig = db.findAirport(m_originIcao);
    const nav::NavAirport* dest = db.findAirport(m_destIcao);
    m_activeRunway = selectActiveRunway(orig, windFromDeg, windKts);
    m_destRunway   = !plan.arrRunway.empty() ? plan.arrRunway : selectActiveRunway(dest, windFromDeg, windKts);
    m_facility     = ATCFacility::CLEARANCE;
    m_activeFreqMhz = lookupFreq(orig, ATCFacility::CLEARANCE, 121.975);
}

std::vector<ATCMenuOption> ATCController::menuOptions() const {
    switch (m_phase) {
    case ATCPhase::PREFLIGHT:
        return {{1, "Request IFR Clearance"}};
    case ATCPhase::IFR_CLEARED:
        return {{1, "Request Taxi to Active Runway"}};
    case ATCPhase::TAXI_OUT:
        return {{1, "Contact Tower (Ready for Departure)"}};
    case ATCPhase::HOLD_SHORT:
        return {{1, "Request Takeoff Clearance"}};
    case ATCPhase::TAKEOFF_CLEARED:
        return {{1, "Report Airborne / Contact Departure"}};
    case ATCPhase::AIRBORNE_DEP:
        return {{1, "Check in with Center"}};
    case ATCPhase::ENROUTE_CENTER:
        return {{1, "Request Descent & Approach"}};
    case ATCPhase::APPROACH_CLEARED:
        return {{1, "Contact Tower (Inbound Landing)"}};
    case ATCPhase::LANDING_CLEARED:
        return {{1, "Clear of Runway / Request Taxi to Gate"},
                {2, "Going Around"}};
    case ATCPhase::TAXI_IN:
        return {{1, "Park & Shutdown"}};
    case ATCPhase::SHUTDOWN:
        return {{1, "Request IFR Clearance"}};
    }
    return {};
}

bool ATCController::selectMenuOption(int key, const nav::NavDatabase& db,
                                     const ATCAircraftState& ac,
                                     const std::vector<ATCTrafficActor>& traffic) {
    const nav::NavAirport* orig = db.findAirport(m_originIcao);
    const nav::NavAirport* dest = db.findAirport(m_destIcao);
    char buf[256];

    if (m_phase == ATCPhase::PREFLIGHT || m_phase == ATCPhase::SHUTDOWN) {
        if (key != 1) return false;
        m_activeRunway = selectActiveRunway(orig, ac.windFromDeg, ac.windKts);
        const double f = lookupFreq(orig, ATCFacility::CLEARANCE, 121.975);
        std::snprintf(buf, sizeof(buf),
                      "%s, cleared to %s as filed, runway %s, climb and maintain %d feet, squawk %04d.",
                      m_callsign.c_str(), m_destIcao.c_str(), m_activeRunway.c_str(), m_cruiseAltFt, m_squawk);
        emit(ATCFacility::CLEARANCE, f, buf);
        m_phase = ATCPhase::IFR_CLEARED;
        return true;
    }
    if (m_phase == ATCPhase::IFR_CLEARED && key == 1) {
        const double f = lookupFreq(orig, ATCFacility::GROUND, 121.750);
        std::snprintf(buf, sizeof(buf),
                      "%s, taxi to and hold short of runway %s via main taxiway.",
                      m_callsign.c_str(), m_activeRunway.c_str());
        emit(ATCFacility::GROUND, f, buf);
        m_phase = ATCPhase::TAXI_OUT;
        return true;
    }
    if (m_phase == ATCPhase::TAXI_OUT && key == 1) {
        const double f = lookupFreq(orig, ATCFacility::TOWER, 118.625);
        if (hasRunwayConflict(orig, m_activeRunway, traffic)) {
            std::snprintf(buf, sizeof(buf),
                          "%s, hold short runway %s, traffic on runway/final.",
                          m_callsign.c_str(), m_activeRunway.c_str());
            emit(ATCFacility::TOWER, f, buf, true);
            m_phase = ATCPhase::HOLD_SHORT;
        } else {
            std::snprintf(buf, sizeof(buf),
                          "%s, runway %s, cleared for takeoff, wind %03.0f at %.0f.",
                          m_callsign.c_str(), m_activeRunway.c_str(), ac.windFromDeg, ac.windKts);
            emit(ATCFacility::TOWER, f, buf);
            m_phase = ATCPhase::TAKEOFF_CLEARED;
        }
        return true;
    }
    if (m_phase == ATCPhase::HOLD_SHORT && key == 1) {
        const double f = lookupFreq(orig, ATCFacility::TOWER, 118.625);
        if (hasRunwayConflict(orig, m_activeRunway, traffic)) {
            std::snprintf(buf, sizeof(buf),
                          "%s, continue holding short runway %s, traffic still clearing.",
                          m_callsign.c_str(), m_activeRunway.c_str());
            emit(ATCFacility::TOWER, f, buf, true);
            return true;
        }
        std::snprintf(buf, sizeof(buf),
                      "%s, runway %s, cleared for takeoff.",
                      m_callsign.c_str(), m_activeRunway.c_str());
        emit(ATCFacility::TOWER, f, buf);
        m_phase = ATCPhase::TAKEOFF_CLEARED;
        return true;
    }
    if (m_phase == ATCPhase::TAKEOFF_CLEARED && key == 1) {
        const double f = lookupFreq(orig, ATCFacility::DEPARTURE, 121.100);
        std::snprintf(buf, sizeof(buf),
                      "%s, radar contact, climb and maintain %d feet.",
                      m_callsign.c_str(), m_cruiseAltFt);
        emit(ATCFacility::DEPARTURE, f, buf);
        m_phase = ATCPhase::AIRBORNE_DEP;
        return true;
    }
    if (m_phase == ATCPhase::AIRBORNE_DEP && key == 1) {
        const double f = lookupFreq(orig, ATCFacility::CENTER, 125.200);
        std::snprintf(buf, sizeof(buf),
                      "%s, roger, proceed on course to %s, maintain %d feet.",
                      m_callsign.c_str(), m_destIcao.c_str(), m_cruiseAltFt);
        emit(ATCFacility::CENTER, f, buf);
        m_phase = ATCPhase::ENROUTE_CENTER;
        return true;
    }
    if (m_phase == ATCPhase::ENROUTE_CENTER && key == 1) {
        m_destRunway = selectActiveRunway(dest, ac.windFromDeg, ac.windKts);
        const double f = lookupFreq(dest, ATCFacility::APPROACH, 120.750);
        std::snprintf(buf, sizeof(buf),
                      "%s, cleared approach runway %s at %s, contact tower on %.3f when established.",
                      m_callsign.c_str(), m_destRunway.c_str(), m_destIcao.c_str(),
                      lookupFreq(dest, ATCFacility::TOWER, 118.250));
        emit(ATCFacility::APPROACH, f, buf);
        m_phase = ATCPhase::APPROACH_CLEARED;
        m_goAroundIssued = false;
        return true;
    }
    if (m_phase == ATCPhase::APPROACH_CLEARED && key == 1) {
        const double f = lookupFreq(dest, ATCFacility::TOWER, 118.250);
        if (hasRunwayConflict(dest, m_destRunway, traffic)) {
            std::snprintf(buf, sizeof(buf),
                          "%s, go around! Traffic on runway %s, climb and maintain 3000.",
                          m_callsign.c_str(), m_destRunway.c_str());
            emit(ATCFacility::TOWER, f, buf, true);
            m_goAroundIssued = true;
            m_phase = ATCPhase::APPROACH_CLEARED;
        } else {
            std::snprintf(buf, sizeof(buf),
                          "%s, runway %s, cleared to land, wind %03.0f at %.0f.",
                          m_callsign.c_str(), m_destRunway.c_str(), ac.windFromDeg, ac.windKts);
            emit(ATCFacility::TOWER, f, buf);
            m_phase = ATCPhase::LANDING_CLEARED;
            m_goAroundIssued = false;
        }
        return true;
    }
    if (m_phase == ATCPhase::LANDING_CLEARED) {
        if (key == 1) {
            const double f = lookupFreq(dest, ATCFacility::GROUND, 121.750);
            std::snprintf(buf, sizeof(buf),
                          "%s, welcome to %s, taxi to the gate via main taxiway.",
                          m_callsign.c_str(), m_destIcao.c_str());
            emit(ATCFacility::GROUND, f, buf);
            m_phase = ATCPhase::TAXI_IN;
            return true;
        }
        if (key == 2) {
            const double f = lookupFreq(dest, ATCFacility::APPROACH, 120.750);
            std::snprintf(buf, sizeof(buf),
                          "%s, roger going around, climb runway heading to 3000, contact approach.",
                          m_callsign.c_str());
            emit(ATCFacility::APPROACH, f, buf, true);
            m_goAroundIssued = true;
            m_phase = ATCPhase::APPROACH_CLEARED;
            return true;
        }
    }
    if (m_phase == ATCPhase::TAXI_IN && key == 1) {
        emit(ATCFacility::GROUND, m_activeFreqMhz, m_callsign + ", frequency change approved. Good day.");
        m_phase = ATCPhase::SHUTDOWN;
        return true;
    }
    return false;
}

void ATCController::update(const nav::NavDatabase& db, const ATCAircraftState& ac,
                           const std::vector<ATCTrafficActor>& traffic, double dt) {
    m_checkTimerSec += dt;
    if (m_checkTimerSec < 1.0) return;
    m_checkTimerSec = 0.0;

    // Automatic airborne handoff after takeoff
    if (m_phase == ATCPhase::TAKEOFF_CLEARED && !ac.onGround && ac.radioAltFt > 1000.0) {
        const nav::NavAirport* orig = db.findAirport(m_originIcao);
        const double f = lookupFreq(orig, ATCFacility::DEPARTURE, 121.100);
        char buf[160];
        std::snprintf(buf, sizeof(buf), "%s, contact departure on %.3f.", m_callsign.c_str(), f);
        emit(ATCFacility::TOWER, f, buf);
        m_phase = ATCPhase::AIRBORNE_DEP;
        return;
    }

    // Automatic center-to-approach advisory when within 35 NM of destination
    if (m_phase == ATCPhase::ENROUTE_CENTER && !m_destIcao.empty()) {
        if (const nav::NavAirport* dest = db.findAirport(m_destIcao)) {
            const double dist = nav::greatCircleDistNm(ac.latDeg, ac.lonDeg, dest->lat, dest->lon);
            if (dist < 35.0) {
                m_destRunway = selectActiveRunway(dest, ac.windFromDeg, ac.windKts);
                const double f = lookupFreq(dest, ATCFacility::APPROACH, 120.750);
                char buf[192];
                std::snprintf(buf, sizeof(buf),
                              "%s, contact %s approach on %.3f, expect runway %s.",
                              m_callsign.c_str(), m_destIcao.c_str(), f, m_destRunway.c_str());
                emit(ATCFacility::CENTER, f, buf);
                m_phase = ATCPhase::APPROACH_CLEARED;
                return;
            }
        }
    }

    // Runway incursion go-around warning on short final
    if (m_phase == ATCPhase::LANDING_CLEARED && !ac.onGround && ac.radioAltFt < 500.0 && ac.radioAltFt > 50.0) {
        const nav::NavAirport* dest = db.findAirport(m_destIcao);
        if (hasRunwayConflict(dest, m_destRunway, traffic)) {
            const double f = lookupFreq(dest, ATCFacility::TOWER, 118.250);
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "%s, GO AROUND! Runway %s occupied by traffic.",
                          m_callsign.c_str(), m_destRunway.c_str());
            emit(ATCFacility::TOWER, f, buf, true);
            m_goAroundIssued = true;
            m_phase = ATCPhase::APPROACH_CLEARED;
        }
    }
}

} // namespace openfsx::atc
