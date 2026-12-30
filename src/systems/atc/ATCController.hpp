// 64-bit ATC State Machine (Clearance / Ground / Tower / Departure / Center / Approach)
// Coordinates active runway selection, flight plan clearances, AI traffic conflicts,
// frequency tuning, and classic numbered FSX ATC menu options.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "../nav/NavDatabase.hpp"

namespace openfsx::atc {

enum class ATCFacility : uint8_t {
    NONE = 0,
    CLEARANCE,
    GROUND,
    TOWER,
    DEPARTURE,
    CENTER,
    APPROACH
};

enum class ATCPhase : uint8_t {
    PREFLIGHT = 0,
    IFR_CLEARED,
    TAXI_OUT,
    HOLD_SHORT,
    TAKEOFF_CLEARED,
    AIRBORNE_DEP,
    ENROUTE_CENTER,
    APPROACH_CLEARED,
    LANDING_CLEARED,
    TAXI_IN,
    SHUTDOWN
};

struct ATCTrafficActor {
    std::string callsign;
    double      latDeg = 0.0;
    double      lonDeg = 0.0;
    double      altFt  = 0.0;
    double      gsKts  = 0.0;
    bool        onGround = false;
};

struct ATCAircraftState {
    double latDeg      = 0.0;
    double lonDeg      = 0.0;
    double altFt       = 0.0;
    double radioAltFt  = 0.0;
    double gsKts       = 0.0;
    double windFromDeg = 0.0;
    double windKts     = 0.0;
    bool   onGround    = true;
    double com1FreqMhz = 118.0;
};

struct ATCMessage {
    ATCFacility facility = ATCFacility::NONE;
    double      freqMhz  = 118.0;
    std::string text;
    bool        isUrgent = false; // e.g., GO AROUND / HOLD SHORT
};

struct ATCMenuOption {
    int         key = 1; // 1..9
    std::string label;
};

class ATCController {
public:
    using MessageCallback = std::function<void(const ATCMessage&)>;

    ATCController() = default;

    void setCallsign(const std::string& callsign) { m_callsign = callsign; }
    const std::string& callsign() const { return m_callsign; }

    void setMessageCallback(MessageCallback cb) { m_onMessage = std::move(cb); }

    // Bind active flight plan & nav database
    void startSession(const nav::NavDatabase& db, const nav::FlightPlan& plan,
                      double windFromDeg = 0.0, double windKts = 5.0);

    // Select best runway for given wind (maximizes headwind component, prefers longest tie-break)
    static std::string selectActiveRunway(const nav::NavAirport* apt,
                                          double windFromDeg, double windKts);

    // Returns numbered FSX-style ATC menu options for the current phase
    std::vector<ATCMenuOption> menuOptions() const;

    // Handle user pressing ATC menu key (1..9)
    bool selectMenuOption(int key, const nav::NavDatabase& db,
                          const ATCAircraftState& ac,
                          const std::vector<ATCTrafficActor>& traffic);

    // Periodic simulation tick: checks phase handoffs & AI traffic conflicts
    void update(const nav::NavDatabase& db, const ATCAircraftState& ac,
                const std::vector<ATCTrafficActor>& traffic, double dt);

    ATCFacility facility() const { return m_facility; }
    ATCPhase    phase()    const { return m_phase; }
    double      activeFreqMhz() const { return m_activeFreqMhz; }
    const std::string& activeRunway() const { return m_activeRunway; }
    const std::string& destRunway()   const { return m_destRunway; }
    int         squawk() const { return m_squawk; }
    bool        goAroundIssued() const { return m_goAroundIssued; }
    const std::vector<ATCMessage>& history() const { return m_history; }
    const ATCMessage* lastMessage() const {
        return m_history.empty() ? nullptr : &m_history.back();
    }

private:
    double lookupFreq(const nav::NavAirport* apt, ATCFacility fac, double fallback) const;
    void emit(ATCFacility fac, double freq, const std::string& text, bool urgent = false);
    bool hasRunwayConflict(const nav::NavAirport* apt, const std::string& rwyIdent,
                           const std::vector<ATCTrafficActor>& traffic) const;

    std::string m_callsign = "OLYMPIC 737";
    std::string m_originIcao;
    std::string m_destIcao;
    std::string m_activeRunway;
    std::string m_destRunway;
    int         m_cruiseAltFt = 32000;
    int         m_squawk      = 2412;

    ATCFacility m_facility      = ATCFacility::NONE;
    ATCPhase    m_phase         = ATCPhase::PREFLIGHT;
    double      m_activeFreqMhz = 121.750;
    bool        m_goAroundIssued = false;
    double      m_checkTimerSec  = 0.0;

    std::vector<ATCMessage> m_history;
    MessageCallback         m_onMessage;
};

} // namespace openfsx::atc
