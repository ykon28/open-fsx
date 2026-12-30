// Unit tests for 64-bit NavDatabase, Flight Planner / fs9gps, LNAV/VNAV,
// ATCController, and AFDS fleet autopilot profiles.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>

#include "AFDSController.hpp"
#include "ATCController.hpp"
#include "NavDatabase.hpp"

using namespace openfsx::nav;
using namespace openfsx::atc;
using namespace openfsx::afds;

#define CHECK(expr)                                                                 \
    do {                                                                            \
        if (!(expr)) {                                                              \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #expr); \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)

static void test_geodesy_and_approach_ref() {
    const double d = greatCircleDistNm(37.9364, 23.9445, 37.7509, 20.8843); // LGAV -> LGZA
    CHECK(d > 140.0 && d < 155.0);
    const double brg = initialBearingTrue(37.9364, 23.9445, 37.7509, 20.8843);
    CHECK(brg > 260.0 && brg < 275.0);
    const double xte = crossTrackErrorNm(37.9364, 23.9445, 37.9364, 23.9445, 37.7509, 20.8843);
    CHECK(std::fabs(xte) < 0.01);

    NavDatabase db;
    const NavAirport* lgav = db.findAirport("LGAV");
    CHECK(lgav != nullptr);
    ApproachRef ref = computeApproachRef(135000.0, lgav, "03R");
    CHECK(ref.rwyIdent == "03R");
    CHECK(ref.rwyLengthFt > 12000);
    CHECK(ref.vref30 > ref.vref40 && ref.vref15 > ref.vref30);
    CHECK(std::fabs(ref.ilsFreqMhz - 111.10) < 0.01);

    std::printf("  [PASS] test_geodesy_and_approach_ref\n");
}

static void test_flight_plan_airway_procedures_pln_and_gps() {
    NavDatabase db;
    FlightPlan plan;
    CHECK(db.buildDirectPlan(plan, "LGAV", "LGZA", 24000));
    CHECK(plan.activeRoute.size() == 2);

    CHECK(db.insertProcedure(plan, "LGAV", ProcedureType::SID, "KOR1E"));
    CHECK(db.insertAirway(plan, "UL613", "KOR", "ZAK"));
    CHECK(plan.activeRoute.size() >= 6);

    // fs9gps queries
    db.setGpsAirportIcao("LGAV");
    CHECK(db.gpsAirportRunwaysNumber() == 4);
    const NavRunway* r0 = db.gpsAirportRunway(0);
    CHECK(r0 != nullptr && !r0->ident.empty());
    CHECK(NavDatabase::gpsFlightPlanWaypointsNumber(plan) == static_cast<int>(plan.activeRoute.size()));
    CHECK(NavDatabase::gpsFlightPlanWaypoint(plan, 0)->ident == "LGAV");

    // FSX .PLN export / import roundtrip
    const std::string tmpPath = (std::filesystem::temp_directory_path() / "openfsx_test_route.pln").string();
    CHECK(NavDatabase::exportFsxPln(tmpPath, plan, &db));
    FlightPlan imported;
    CHECK(NavDatabase::importFsxPln(tmpPath, imported));
    CHECK(imported.originIcao == "LGAV");
    CHECK(imported.destIcao == "LGZA");
    CHECK(imported.cruiseAltFt == 24000);
    CHECK(imported.activeRoute.size() == plan.activeRoute.size());
    std::filesystem::remove(tmpPath);

    std::printf("  [PASS] test_flight_plan_airway_procedures_pln_and_gps\n");
}

static void test_lnav_vnav_guidance_and_afds_injection() {
    NavDatabase db;
    FlightPlan plan;
    CHECK(db.buildDirectPlan(plan, "LGAV", "LGZA", 24000));
    CHECK(db.insertProcedure(plan, "LGAV", ProcedureType::SID, "KOR1E"));
    // Drop origin airport so first active leg is ATV
    plan.activeRoute.erase(plan.activeRoute.begin());

    LnavVnavComputer comp;
    AircraftNavInputs ac;
    ac.latDeg     = 37.9050;
    ac.lonDeg     = 23.9445;
    ac.altFt      = 2000.0;
    ac.iasKts     = 210.0;
    ac.gsKts      = 220.0;
    ac.magVarDeg  = 4.5;
    ac.hdgTrueDeg = 270.0;
    ac.trkTrueDeg = 270.0;
    ac.mcpAltFt   = 12000;

    LnavVnavState st = comp.update(plan, ac);
    CHECK(st.hasActiveLeg);
    // ATV is within turn-anticipation / 0.35 NM so it sequences cleanly to KRO
    CHECK(st.activeIdent == "KRO");
    CHECK(st.targetSpeedKts <= 250); // below 10,000 ft speed cap
    CHECK(st.targetAltFt >= 9000);   // AT_OR_ABOVE constraint climb target
    CHECK(st.targetVsFpm > 0);

    // Inject live route guidance into AFDSController
    AFDSController afds;
    afds.setFlightDirector(true);
    afds.commandLnav();
    afds.commandVnav();
    AFDSController::RouteGuidance rg;
    rg.hasActiveLeg    = st.hasActiveLeg;
    rg.desiredTrackDeg = st.desiredTrackDeg;
    rg.xteNm           = st.xteNm;
    rg.targetAltFt     = st.targetAltFt;
    rg.targetVsFpm     = st.targetVsFpm;
    rg.targetSpeedKts  = st.targetSpeedKts;
    afds.applyRouteGuidance(rg);

    AFDSSimInputs in;
    in.dt = 0.02;
    in.indicatedAltFt = 2000.0;
    in.radioAltFt = 1700.0;
    in.airspeedKts = 210.0;
    in.headingDeg = 270.0;
    in.pitchDeg = 4.0;
    in.vsFpm = 1200.0;
    in.onGround = false;
    CHECK(afds.pressCmd(in));
    AFDSOutputs out = afds.update(in, 0.7);
    CHECK(out.applyServos);
    CHECK(afds.fma().roll_mode_active == RollMode::LNAV);
    CHECK(afds.fma().pitch_mode_active == PitchMode::VNAV);

    // APP hold cleanly triggers handOffToApp
    ac.appHoldOn = true;
    LnavVnavState appSt = comp.update(plan, ac);
    CHECK(appSt.handOffToApp);

    std::printf("  [PASS] test_lnav_vnav_guidance_and_afds_injection\n");
}

static void test_atc_full_flow_and_traffic_conflict() {
    NavDatabase db;
    FlightPlan plan;
    CHECK(db.buildDirectPlan(plan, "LGAV", "LGZA", 18000));

    ATCController atc;
    atc.setCallsign("OLYMPIC 402");
    atc.startSession(db, plan, 30.0, 12.0); // wind from 030 favors runway 03R
    CHECK(atc.activeRunway() == "03R" || atc.activeRunway() == "03L");

    ATCAircraftState ac;
    ac.latDeg = 37.9364; ac.lonDeg = 23.9445; ac.altFt = 308.0;
    ac.windFromDeg = 30.0; ac.windKts = 12.0; ac.onGround = true;

    // 1. IFR Clearance -> Taxi Out
    CHECK(atc.selectMenuOption(1, db, ac, {}));
    CHECK(atc.phase() == ATCPhase::IFR_CLEARED);
    CHECK(atc.selectMenuOption(1, db, ac, {}));
    CHECK(atc.phase() == ATCPhase::TAXI_OUT);

    // 2. AI traffic on active runway forces HOLD SHORT
    ATCTrafficActor blocker{"AEGEAN 101", 37.9364, 23.9630, 308.0, 10.0, true};
    CHECK(atc.selectMenuOption(1, db, ac, {blocker}));
    CHECK(atc.phase() == ATCPhase::HOLD_SHORT);
    CHECK(atc.lastMessage() != nullptr && atc.lastMessage()->isUrgent);

    // 3. Clear traffic -> Takeoff clearance -> Airborne handoff
    CHECK(atc.selectMenuOption(1, db, ac, {}));
    CHECK(atc.phase() == ATCPhase::TAKEOFF_CLEARED);
    ac.onGround = false; ac.radioAltFt = 1500.0;
    atc.update(db, ac, {}, 1.2);
    CHECK(atc.phase() == ATCPhase::AIRBORNE_DEP);

    // 4. Center -> Approach auto-handoff within 35 NM of LGZA
    CHECK(atc.selectMenuOption(1, db, ac, {}));
    CHECK(atc.phase() == ATCPhase::ENROUTE_CENTER);
    ac.latDeg = 37.7509; ac.lonDeg = 21.1500; ac.altFt = 9000.0; ac.radioAltFt = 8900.0;
    atc.update(db, ac, {}, 1.2);
    CHECK(atc.phase() == ATCPhase::APPROACH_CLEARED);

    // 5. Cleared to land -> Runway incursion triggers GO AROUND
    CHECK(atc.selectMenuOption(1, db, ac, {}));
    CHECK(atc.phase() == ATCPhase::LANDING_CLEARED);
    ac.radioAltFt = 300.0;
    ATCTrafficActor incursion{"RYANAIR 88", 37.7509, 20.8843, 15.0, 5.0, true};
    atc.update(db, ac, {incursion}, 1.2);
    CHECK(atc.goAroundIssued());
    CHECK(atc.phase() == ATCPhase::APPROACH_CLEARED);

    std::printf("  [PASS] test_atc_full_flow_and_traffic_conflict\n");
}

static void test_afds_fleet_profiles() {
    AFDSController afds;

    // A321 permits CMD engagement at 100 ft AGL
    afds.setProfile(AircraftAPType::A321);
    AFDSSimInputs in;
    in.dt = 0.02; in.indicatedAltFt = 500.0; in.radioAltFt = 120.0;
    in.airspeedKts = 160.0; in.onGround = false; in.hasPower = true;
    CHECK(afds.pressCmd(in));
    afds.disconnectAP();

    // KAP140 (GA) disables A/T & autoland, 20 deg bank limit
    afds.setProfile(AircraftAPType::KAP140);
    CHECK(!afds.profile().hasAutothrottle);
    CHECK(!afds.profile().hasAutoland);
    CHECK(std::fabs(afds.profile().defaultBankLimitDeg - 20.0) < 0.01);
    afds.setAtArm(true);
    CHECK(!afds.mcp().atArmSwitch);

    // CRJ-700 & Lear45 profiles load cleanly without A/T
    afds.setProfile(AircraftAPType::CRJ_700);
    CHECK(!afds.profile().hasAutothrottle);
    afds.setProfile(AircraftAPType::Lear45);
    CHECK(std::fabs(afds.profile().defaultClimbVsFpm - 2800.0) < 0.01);
    afds.setProfile(AircraftAPType::B747_400);
    CHECK(afds.profile().hasAutoland);

    std::printf("  [PASS] test_afds_fleet_profiles\n");
}

int main() {
    std::printf("Running 64-bit Nav/Planner/fs9gps, ATC & AFDS fleet tests...\n");
    test_geodesy_and_approach_ref();
    test_flight_plan_airway_procedures_pln_and_gps();
    test_lnav_vnav_guidance_and_afds_injection();
    test_atc_full_flow_and_traffic_conflict();
    test_afds_fleet_profiles();
    std::printf("All 5 Nav/ATC/Fleet tests passed!\n");
    return 0;
}
