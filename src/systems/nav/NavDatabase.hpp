// 64-bit Navigation Database, Flight Planner, fs9gps query interface, and
// LNAV/VNAV guidance computer (adapted from fsx-b737-fmc).
#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace openfsx::nav {

constexpr double kPi        = 3.14159265358979323846;
constexpr double kDegToRad  = kPi / 180.0;
constexpr double kRadToDeg  = 180.0 / kPi;
constexpr double kEarthRNm  = 3440.065;

// ---------------------------------------------------------------------------
// Geodesy helpers (shared across NavDatabase, LNAV/VNAV, and ATC)
// ---------------------------------------------------------------------------
double wrap360(double deg);
double angleDiff(double targetDeg, double currentDeg);
double greatCircleDistNm(double lat1, double lon1, double lat2, double lon2);
double initialBearingTrue(double lat1, double lon1, double lat2, double lon2);
double crossTrackErrorNm(double acLat, double acLon,
                         double fromLat, double fromLon,
                         double toLat, double toLon);

// ---------------------------------------------------------------------------
// Core navigation database types
// ---------------------------------------------------------------------------
enum class AltConstraintType : uint8_t {
    NONE = 0,
    AT,
    AT_OR_ABOVE,
    AT_OR_BELOW
};

enum class NavaidType : uint8_t {
    WAYPOINT = 0,
    VOR,
    VORDME,
    NDB,
    ILS,
    LOC
};

enum class ProcedureType : uint8_t {
    SID = 0,
    STAR,
    APPROACH
};

struct NavRunway {
    std::string ident;      // e.g. "03L", "21R", "16"
    double headingTrueDeg = 0.0;
    double lengthFt       = 0.0;
    double widthFt        = 0.0;
    double lat            = 0.0;
    double lon            = 0.0;
    double elevFt         = 0.0;
    double ilsFreqMhz     = 0.0; // 0 if non-ILS
    double ilsCourseDeg   = 0.0;
    bool   hasGlideslope  = false;
};

struct NavComFreq {
    uint8_t     type = 0;   // 1=ATIS, 6=TOWER, 7=CLEARANCE, 8=GROUND, 9=APPROACH, 10=DEPARTURE, 11=CENTER
    double      freqMhz = 118.0;
    std::string name;
};

struct NavAirport {
    std::string icao;
    std::string name;
    double lat    = 0.0;
    double lon    = 0.0;
    double elevFt = 0.0;
    double magVar = 0.0;
    std::vector<NavRunway>  runways;
    std::vector<NavComFreq> coms;
};

struct NavNavaid {
    std::string ident;
    NavaidType  type    = NavaidType::WAYPOINT;
    double      lat     = 0.0;
    double      lon     = 0.0;
    double      freq    = 0.0; // MHz for VOR/ILS, kHz for NDB
    double      magVar  = 0.0;
};

struct NavRouteLeg {
    std::string       ident;
    double            lat      = 0.0;
    double            lon      = 0.0;
    int               altFt    = 0;
    AltConstraintType altType  = AltConstraintType::NONE;
    int               speedKts = 0;
    bool              overfly  = false;
    bool              isAirway = false;
    std::string       airwayName;
};

struct NavProcedure {
    std::string   name;
    ProcedureType type = ProcedureType::SID;
    std::vector<std::string> runways;
    std::vector<NavRouteLeg> legs;
    std::unordered_map<std::string, std::vector<NavRouteLeg>> transitions;
};

struct NavAirway {
    std::string name;
    std::vector<std::string> fixes;
};

struct FlightPlan {
    std::string originIcao;
    std::string destIcao;
    std::string depRunway;
    std::string arrRunway;
    std::string sidName;
    std::string starName;
    std::string approachName;
    int         cruiseAltFt = 32000;
    std::vector<NavRouteLeg> activeRoute;

    void clear() {
        originIcao.clear();
        destIcao.clear();
        depRunway.clear();
        arrRunway.clear();
        sidName.clear();
        starName.clear();
        approachName.clear();
        cruiseAltFt = 32000;
        activeRoute.clear();
    }
};

// ---------------------------------------------------------------------------
// Approach Reference (Vref 15/30/40 + BGL runway matching)
// ---------------------------------------------------------------------------
struct ApproachRef {
    double grossWeightLbs = 130000.0;
    int    vref15         = 152;
    int    vref30         = 143;
    int    vref40         = 136;
    std::string rwyIdent;
    int    rwyLengthFt    = 0;
    int    rwyLengthM     = 0;
    int    rwyCourseMag   = 0;
    double ilsFreqMhz     = 0.0;
};

ApproachRef computeApproachRef(double grossWeightLbs,
                               const NavAirport* destApt,
                               const std::string& selectedRwy);

// ---------------------------------------------------------------------------
// LNAV / VNAV Guidance Output (fed directly into AFDSController)
// ---------------------------------------------------------------------------
struct LnavVnavState {
    bool   hasActiveLeg    = false;
    std::string activeIdent;
    int    activeLegIndex  = 0;
    double distToWpNm      = 0.0;
    double bearingTrueDeg  = 0.0;
    double desiredTrackDeg = 0.0; // magnetic desired track (with XTE + WCA)
    double xteNm           = 0.0;
    double todDistNm       = 0.0;
    bool   inDescent       = false;
    int    targetAltFt     = 0;
    int    targetVsFpm     = 0;
    int    targetSpeedKts  = 250;
    bool   handOffToApp    = false;
};

struct AircraftNavInputs {
    double latDeg      = 0.0;
    double lonDeg      = 0.0;
    double altFt       = 0.0;
    double iasKts      = 0.0;
    double gsKts       = 0.0;
    double magVarDeg   = 0.0;
    double hdgTrueDeg  = 0.0;
    double trkTrueDeg  = 0.0;
    int    mcpAltFt    = 10000;
    bool   appHoldOn   = false;
};

class LnavVnavComputer {
public:
    void reset();
    LnavVnavState update(FlightPlan& plan, const AircraftNavInputs& ac);

private:
    bool   m_hasPrevWp = false;
    double m_prevLat   = 0.0;
    double m_prevLon   = 0.0;
    int    m_sequenced = 0;
};

// ---------------------------------------------------------------------------
// Navigation Database & Interactive Flight Planner
// ---------------------------------------------------------------------------
class NavDatabase {
public:
    NavDatabase();

    // Load real FSX BGL airport/navaid files (APX*.bgl, NVX*.bgl) from a
    // scenery directory. Returns number of new airports/navaids parsed.
    int loadFromBglFile(const std::string& bglPath);
    int loadFromFsxSceneryRoot(const std::string& fsxRoot);

    // Load real Navigraph AIRAC SQLite database (e_dfd_PMDG.s3db) or legacy
    // B737_FMC\NavData\SIDSTARS\<ICAO>.txt procedures via winsqlite3.dll.
    bool openAiracDatabase(const std::string& fsxRoot);
    bool loadAirportFromAirac(const std::string& icao);
    bool isAiracOpen() const { return m_airacOpen; }
    const std::string& airacCycle() const { return m_airacCycle; }

    // Built-in default catalog (always available for offline/unit tests)
    void seedBuiltInCatalog();

    void upsertAirport(const NavAirport& apt);
    void upsertNavaid(const NavNavaid& nav);
    void registerAirway(const NavAirway& awy);
    void registerProcedures(const std::string& icao, const std::vector<NavProcedure>& procs);

    // Queries
    const NavAirport* findAirport(const std::string& icao) const;
    const NavNavaid*  findNavaid(const std::string& ident, double refLat = 0.0, double refLon = 0.0,
                                 bool useRef = false) const;
    std::vector<NavProcedure> getProcedures(const std::string& icao, ProcedureType type) const;
    const NavAirway* findAirway(const std::string& name) const;
    std::vector<NavNavaid> queryNearbyNavaids(double lat, double lon, double radiusNm) const;

    size_t airportCount() const { return m_airports.size(); }
    size_t navaidCount()  const { return m_navaids.size(); }

    // Interactive flight-plan builder
    bool buildDirectPlan(FlightPlan& plan, const std::string& originIcao,
                         const std::string& destIcao, int cruiseAltFt) const;
    bool insertWaypoint(FlightPlan& plan, const std::string& ident,
                        int altFt = 0, AltConstraintType altType = AltConstraintType::NONE,
                        int speedKts = 0) const;
    bool insertAirway(FlightPlan& plan, const std::string& airwayName,
                      const std::string& fromFix, const std::string& toFix) const;
    bool insertProcedure(FlightPlan& plan, const std::string& icao,
                         ProcedureType type, const std::string& procName,
                         const std::string& runwayIdent = "") const;

    // FSX XML .PLN import / export
    static bool exportFsxPln(const std::string& filePath, const FlightPlan& plan,
                             const NavDatabase* db = nullptr);
    static bool importFsxPln(const std::string& filePath, FlightPlan& plan);

    // fs9gps-compatible query interface
    void setGpsAirportIcao(const std::string& icao);
    int  gpsAirportRunwaysNumber() const;
    const NavRunway* gpsAirportRunway(int index) const;
    static int gpsFlightPlanWaypointsNumber(const FlightPlan& plan);
    static const NavRouteLeg* gpsFlightPlanWaypoint(const FlightPlan& plan, int index);

private:
    std::unordered_map<std::string, NavAirport>                  m_airports;
    std::unordered_map<std::string, std::vector<NavNavaid>>      m_navaids;
    std::unordered_map<std::string, NavAirway>                   m_airways;
    std::unordered_map<std::string, std::vector<NavProcedure>>   m_procedures;
    std::string                                                  m_gpsAptIcao;
    std::string                                                  m_fsxRoot;
    std::string                                                  m_airacDbPath;
    std::string                                                  m_airacCycle = "BUILTIN";
    void*                                                        m_sqliteDb   = nullptr;
    bool                                                         m_airacOpen  = false;
};

} // namespace openfsx::nav
