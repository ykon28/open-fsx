// FSX Aircraft & Gauge Converter (fsx_aircraft_converter.exe)
// Converts FSX aircraft (aircraft.cfg + binary .air) -> JSBSim 6-DoF XML models
// and extracts/ports 32-bit .gau/.dll gauge bitmaps + 64-bit C++ gauge shims.

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <urlmon.h>
#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::string to_lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string sanitize_id(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (std::isalnum(static_cast<unsigned char>(c))) {
            out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
        } else if (c == '_' || c == '-') {
            out.push_back('_');
        }
    }
    return out.empty() ? "aircraft" : out;
}

std::string trim(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}

std::string strip_ini_comment(const std::string& s) {
    bool inQuotes = false;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '"') inQuotes = !inQuotes;
        else if (!inQuotes && (s[i] == ';' || (s[i] == '/' && i + 1 < s.size() && s[i + 1] == '/'))) {
            return s.substr(0, i);
        }
    }
    return s;
}

using IniMap = std::map<std::string, std::map<std::string, std::string>>;

IniMap parse_ini(const fs::path& p) {
    IniMap ini;
    std::ifstream in(p);
    if (!in) return ini;
    std::string line, section;
    while (std::getline(in, line)) {
        std::string clean = trim(strip_ini_comment(line));
        if (clean.empty()) continue;
        if (clean.front() == '[' && clean.back() == ']') {
            section = to_lower(trim(clean.substr(1, clean.size() - 2)));
        } else if (!section.empty()) {
            size_t eq = clean.find('=');
            if (eq != std::string::npos) {
                std::string k = to_lower(trim(clean.substr(0, eq)));
                std::string v = trim(clean.substr(eq + 1));
                ini[section][k] = v;
            }
        }
    }
    return ini;
}

double get_ini_double(const IniMap& ini, const std::string& sec, const std::string& key, double defVal) {
    auto sit = ini.find(sec);
    if (sit == ini.end()) return defVal;
    auto kit = sit->second.find(key);
    if (kit == sit->second.end()) return defVal;
    char* endp = nullptr;
    double v = std::strtod(kit->second.c_str(), &endp);
    return (endp != kit->second.c_str()) ? v : defVal;
}

int get_ini_int(const IniMap& ini, const std::string& sec, const std::string& key, int defVal) {
    auto sit = ini.find(sec);
    if (sit == ini.end()) return defVal;
    auto kit = sit->second.find(key);
    if (kit == sit->second.end()) return defVal;
    char* endp = nullptr;
    long v = std::strtol(kit->second.c_str(), &endp, 10);
    return (endp != kit->second.c_str()) ? static_cast<int>(v) : defVal;
}

std::string get_ini_str(const IniMap& ini, const std::string& sec, const std::string& key, const std::string& defVal = "") {
    auto sit = ini.find(sec);
    if (sit == ini.end()) return defVal;
    auto kit = sit->second.find(key);
    return (kit != sit->second.end()) ? kit->second : defVal;
}

std::vector<double> parse_csv_doubles(const std::string& s) {
    std::vector<double> out;
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        tok = trim(tok);
        if (tok.empty()) out.push_back(0.0);
        else out.push_back(std::atof(tok.c_str()));
    }
    return out;
}

struct AirSummary {
    int recordCount = 0;
    bool has1101 = false;
    bool hasTurbine = false;
    std::vector<uint32_t> recordIds;
    double clAlpha = 4.4;
    double cd0 = 0.025;
    double cmAlpha = -0.8;
    double clp = -0.47;
    double clda = 0.12;
};

AirSummary parse_air_file(const fs::path& airPath) {
    AirSummary res;
    std::ifstream in(airPath, std::ios::binary);
    if (!in) return res;
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t off = 0;
    while (off + 8 <= buf.size()) {
        uint32_t recId = 0, recSize = 0;
        std::memcpy(&recId, &buf[off], 4);
        std::memcpy(&recSize, &buf[off + 4], 4);
        off += 8;
        if (recSize > buf.size() - off) break;
        res.recordCount++;
        res.recordIds.push_back(recId);
        if (recId == 0x1101 && recSize >= 200) {
            res.has1101 = true;
            // FSX 0x1101 stores scaled int16 aero derivatives
            int16_t rawCd0 = 0;
            std::memcpy(&rawCd0, &buf[off + 0x5C], 2);
            if (rawCd0 > 10 && rawCd0 < 5000) {
                res.cd0 = static_cast<double>(rawCd0) / 2048.0;
                if (res.cd0 < 0.012 || res.cd0 > 0.12) res.cd0 = 0.025;
            }
        }
        if (recId >= 0x1501 && recId <= 0x1508) {
            res.hasTurbine = true;
        }
        off += recSize;
    }
    return res;
}

struct GearPoint {
    int type = 0; // 1=wheel, 2=scrape, 3=skid, 4=float
    double lonFt = 0, latFt = 0, vertFt = 0;
    double maxSteerDeg = 0;
    int brakeGroup = 0; // 0=none, 1=left, 2=right
    bool retractable = false;
};

struct AircraftSpec {
    std::string id;
    std::string title;
    fs::path srcDir;
    fs::path airPath;
    int engineType = 0; // 0=piston, 1=jet, 2=glider, 3=helo, 5=turboprop
    int engineCount = 1;
    double emptyWeightLbs = 1663.0;
    double maxGrossLbs = 2550.0;
    double wingAreaSqFt = 174.0;
    double wingSpanFt = 36.0;
    double wingChordFt = 4.9;
    double htailAreaSqFt = 25.0;
    double htailArmFt = 14.5;
    double vtailAreaSqFt = 16.0;
    double vtailArmFt = 14.5;
    double cruiseKts = 115.0;
    double maxKts = 163.0;
    double stallKts = 53.0;
    double maxHp = 180.0;
    double maxRpm = 2700.0;
    double staticThrustLbs = 24000.0;
    double propDiaFt = 6.25;
    double elevEff = 1.0, ailEff = 1.0, rudEff = 1.0;
    double parasiticDragScalar = 1.0;
    double fuelCapGal = 53.0;
    std::vector<std::array<double, 3>> engineCoordsFt;
    std::vector<GearPoint> gear;
    AirSummary air;
};

AircraftSpec extract_aircraft_spec(const fs::path& acDir) {
    AircraftSpec s;
    s.srcDir = acDir;
    s.id = sanitize_id(acDir.filename().string());
    fs::path cfgPath = acDir / "aircraft.cfg";
    IniMap ini = parse_ini(cfgPath);

    s.title = get_ini_str(ini, "fltsim.0", "title", s.id);
    std::string simName = get_ini_str(ini, "fltsim.0", "sim", "");
    if (!simName.empty()) {
        fs::path cand = acDir / (simName + ".air");
        if (fs::exists(cand)) s.airPath = cand;
    }
    if (s.airPath.empty()) {
        for (const auto& entry : fs::directory_iterator(acDir)) {
            if (to_lower(entry.path().extension().string()) == ".air") {
                s.airPath = entry.path();
                break;
            }
        }
    }
    if (!s.airPath.empty()) s.air = parse_air_file(s.airPath);

    s.engineType = get_ini_int(ini, "generalenginedata", "engine_type", 0);
    for (int i = 0; i < 4; ++i) {
        std::string key = "engine." + std::to_string(i);
        std::string val = get_ini_str(ini, "generalenginedata", key, "");
        if (!val.empty()) {
            auto c = parse_csv_doubles(val);
            if (c.size() >= 3) s.engineCoordsFt.push_back({c[0], c[1], c[2]});
        }
    }
    if (s.engineCoordsFt.empty() && s.engineType != 2) {
        s.engineCoordsFt.push_back({3.0, 0.0, 0.0});
    }
    s.engineCount = (s.engineType == 2) ? 0 : static_cast<int>(s.engineCoordsFt.size());

    s.emptyWeightLbs = get_ini_double(ini, "weight_and_balance", "empty_weight", 1663.0);
    s.maxGrossLbs    = get_ini_double(ini, "weight_and_balance", "max_gross_weight", s.emptyWeightLbs * 1.45);

    s.wingAreaSqFt  = get_ini_double(ini, "airplane_geometry", "wing_area", 174.0);
    s.wingSpanFt    = get_ini_double(ini, "airplane_geometry", "wing_span", 36.0);
    s.wingChordFt   = get_ini_double(ini, "airplane_geometry", "wing_root_chord", s.wingAreaSqFt / std::max(1.0, s.wingSpanFt));
    s.htailAreaSqFt = get_ini_double(ini, "airplane_geometry", "htail_area", s.wingAreaSqFt * 0.16);
    s.htailArmFt    = std::abs(get_ini_double(ini, "airplane_geometry", "htail_pos_lon", 14.5));
    s.vtailAreaSqFt = get_ini_double(ini, "airplane_geometry", "vtail_area", s.wingAreaSqFt * 0.10);
    s.vtailArmFt    = std::abs(get_ini_double(ini, "airplane_geometry", "vtail_pos_lon", 14.5));

    s.cruiseKts = get_ini_double(ini, "reference speeds", "cruise_speed", 115.0);
    s.maxKts    = get_ini_double(ini, "reference speeds", "max_indicated_speed", 163.0);
    s.stallKts  = get_ini_double(ini, "reference speeds", "flaps_up_stall_speed", 53.0);

    s.elevEff = get_ini_double(ini, "flight_tuning", "elevator_effectiveness", 1.0);
    s.ailEff  = get_ini_double(ini, "flight_tuning", "aileron_effectiveness", 1.0);
    s.rudEff  = get_ini_double(ini, "flight_tuning", "rudder_effectiveness", 1.0);
    s.parasiticDragScalar = get_ini_double(ini, "flight_tuning", "parasite_drag_scalar", 1.0);

    s.maxHp    = get_ini_double(ini, "piston_engine", "max_rated_hp", 180.0);
    s.maxRpm   = get_ini_double(ini, "piston_engine", "max_rated_rpm", 2700.0);
    s.propDiaFt = get_ini_double(ini, "propeller", "propeller_diameter", 6.25);
    if (s.engineType == 5) { // turboprop
        double shp = get_ini_double(ini, "turboprop_engine", "maximum_torque", 0.0);
        if (shp > 0.0) s.maxHp = std::max(450.0, shp * 0.5);
        else s.maxHp = std::max(550.0, s.emptyWeightLbs * 0.16);
    }
    s.staticThrustLbs = get_ini_double(ini, "turbineenginedata", "static_thrust", 24000.0);

    double fuelLeft = 0, fuelRight = 0, fuelCenter = 0;
    auto parse_tank = [&](const char* k) -> double {
        auto v = parse_csv_doubles(get_ini_str(ini, "fuel", k, ""));
        return (v.size() >= 4) ? v[3] : 0.0;
    };
    fuelLeft = parse_tank("leftmain");
    fuelRight = parse_tank("rightmain");
    fuelCenter = parse_tank("center1");
    double totFuel = fuelLeft + fuelRight + fuelCenter;
    if (totFuel > 1.0) s.fuelCapGal = totFuel;

    // Parse [contact_points] point.0 .. point.15
    for (int i = 0; i < 16; ++i) {
        std::string val = get_ini_str(ini, "contact_points", "point." + std::to_string(i), "");
        if (val.empty()) continue;
        auto c = parse_csv_doubles(val);
        if (c.size() >= 8) {
            int ptype = static_cast<int>(c[0]);
            if (ptype == 1 || ptype == 3 || ptype == 4) {
                GearPoint gp;
                gp.type = ptype;
                gp.lonFt = c[1];
                gp.latFt = c[2];
                gp.vertFt = c[3];
                gp.brakeGroup = (c.size() >= 7) ? static_cast<int>(c[6]) : 0;
                gp.maxSteerDeg = (c.size() >= 8) ? std::abs(c[7]) : 0.0;
                gp.retractable = (c.size() >= 11 && c[10] > 0.1);
                s.gear.push_back(gp);
            }
        }
    }
    if (s.gear.empty()) {
        s.gear.push_back({1,  4.0,  0.0, -4.5, 15.0, 0, false});
        s.gear.push_back({1, -2.0, -4.0, -4.5,  0.0, 1, false});
        s.gear.push_back({1, -2.0,  4.0, -4.5,  0.0, 2, false});
    }
    return s;
}

bool write_text_file(const fs::path& p, const std::string& content) {
    fs::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary);
    if (!out) return false;
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    return true;
}

void generate_jsbsim_model(const AircraftSpec& s, const fs::path& jsbsimRoot) {
    std::string engName = s.id + "_eng";
    std::string propName = s.id + "_prop";

    // 1. Engine & Thruster XMLs
    if (s.engineType == 1) { // Jet turbine
        std::ostringstream ej;
        ej << "<?xml version=\"1.0\"?>\n"
           << "<turbine_engine name=\"" << engName << "\">\n"
           << "  <milthrust unit=\"LBS\"> " << s.staticThrustLbs << " </milthrust>\n"
           << "  <maxthrust unit=\"LBS\"> " << (s.staticThrustLbs * 1.15) << " </maxthrust>\n"
           << "  <bypassratio> 4.5 </bypassratio>\n"
           << "  <tsfc> 0.55 </tsfc>\n"
           << "  <atsfc> 1.50 </atsfc>\n"
           << "  <bleed> 0.03 </bleed>\n"
           << "  <idlen1> 22.0 </idlen1>\n"
           << "  <idlen2> 58.0 </idlen2>\n"
           << "  <maxn1> 100.0 </maxn1>\n"
           << "  <maxn2> 100.0 </maxn2>\n"
           << "  <augmented> 0 </augmented>\n"
           << "  <injected> 0 </injected>\n"
           << "</turbine_engine>\n";
        write_text_file(jsbsimRoot / "engine" / (engName + ".xml"), ej.str());

        std::ostringstream dr;
        dr << "<?xml version=\"1.0\"?>\n<direct name=\"" << propName << "\"/>\n";
        write_text_file(jsbsimRoot / "engine" / (propName + ".xml"), dr.str());
    } else if (s.engineType != 2) { // Piston / Turboprop
        std::ostringstream ep;
        ep << "<?xml version=\"1.0\"?>\n"
           << "<piston_engine name=\"" << engName << "\">\n"
           << "  <minmp unit=\"INHG\"> 6.0 </minmp>\n"
           << "  <maxmp unit=\"INHG\"> 29.9 </maxmp>\n"
           << "  <displacement unit=\"IN3\"> " << std::max(180.0, s.maxHp * 2.0) << " </displacement>\n"
           << "  <maxhp> " << s.maxHp << " </maxhp>\n"
           << "  <cycles> 4.0 </cycles>\n"
           << "  <idlerpm> 650.0 </idlerpm>\n"
           << "  <maxrpm> " << s.maxRpm << " </maxrpm>\n"
           << "  <maxthrottle> 1.0 </maxthrottle>\n"
           << "  <minthrottle> 0.1 </minthrottle>\n"
           << "</piston_engine>\n";
        write_text_file(jsbsimRoot / "engine" / (engName + ".xml"), ep.str());

        double diaIn = std::max(48.0, s.propDiaFt * 12.0);
        std::ostringstream pr;
        pr << "<?xml version=\"1.0\"?>\n"
           << "<propeller name=\"" << propName << "\">\n"
           << "  <ixx> 2.5 </ixx>\n"
           << "  <diameter unit=\"IN\"> " << diaIn << " </diameter>\n"
           << "  <numblades> 2 </numblades>\n"
           << "  <minpitch> 18 </minpitch>\n"
           << "  <maxpitch> 28 </maxpitch>\n"
           << "  <table name=\"C_THRUST\" type=\"internal\">\n"
           << "    <tableData>\n"
           << "      0.0 0.095\n"
           << "      0.4 0.080\n"
           << "      0.8 0.045\n"
           << "      1.1 0.005\n"
           << "    </tableData>\n"
           << "  </table>\n"
           << "  <table name=\"C_POWER\" type=\"internal\">\n"
           << "    <tableData>\n"
           << "      0.0 0.048\n"
           << "      0.5 0.046\n"
           << "      0.9 0.036\n"
           << "      1.1 0.020\n"
           << "    </tableData>\n"
           << "  </table>\n"
           << "</propeller>\n";
        write_text_file(jsbsimRoot / "engine" / (propName + ".xml"), pr.str());
    }

    // 2. Main Aircraft XML
    // Estimate realistic moments of inertia from mass & wing span/length
    double massFactor = s.emptyWeightLbs / 1663.0;
    double spanRatio = s.wingSpanFt / 36.0;
    double ixx = 948.0 * massFactor * spanRatio * spanRatio;
    double iyy = 1346.0 * massFactor * spanRatio * spanRatio;
    double izz = 1967.0 * massFactor * spanRatio * spanRatio;
    double cd0 = std::max(0.014, s.air.cd0 * s.parasiticDragScalar);
    double clda = 0.115 * s.ailEff;

    std::ostringstream ax;
    ax << "<?xml version=\"1.0\"?>\n"
       << "<?xml-stylesheet type=\"text/xsl\" href=\"http://jsbsim.sourceforge.net/JSBSim.xsl\"?>\n"
       << "<fdm_config name=\"" << s.id << "\" version=\"2.0\" release=\"ALPHA\" "
       << "xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\">\n"
       << "  <fileheader>\n"
       << "    <author>FSX Aircraft Converter</author>\n"
       << "    <description>Converted from FSX " << s.id << "</description>\n"
       << "  </fileheader>\n\n"
       << "  <metrics>\n"
       << "    <wingarea unit=\"FT2\"> " << s.wingAreaSqFt << " </wingarea>\n"
       << "    <wingspan unit=\"FT\"> " << s.wingSpanFt << " </wingspan>\n"
       << "    <chord unit=\"FT\"> " << s.wingChordFt << " </chord>\n"
       << "    <htailarea unit=\"FT2\"> " << s.htailAreaSqFt << " </htailarea>\n"
       << "    <htailarm unit=\"FT\"> " << s.htailArmFt << " </htailarm>\n"
       << "    <vtailarea unit=\"FT2\"> " << s.vtailAreaSqFt << " </vtailarea>\n"
       << "    <vtailarm unit=\"FT\"> " << s.vtailArmFt << " </vtailarm>\n"
       << "    <location name=\"AERORP\" unit=\"IN\">\n      <x> 0 </x>\n      <y> 0 </y>\n      <z> 0 </z>\n    </location>\n"
       << "    <location name=\"EYEPOINT\" unit=\"IN\">\n      <x> -12 </x>\n      <y> -10 </y>\n      <z> 24 </z>\n    </location>\n"
       << "  </metrics>\n\n"
       << "  <mass_balance>\n"
       << "    <ixx unit=\"SLUG*FT2\"> " << ixx << " </ixx>\n"
       << "    <iyy unit=\"SLUG*FT2\"> " << iyy << " </iyy>\n"
       << "    <izz unit=\"SLUG*FT2\"> " << izz << " </izz>\n"
       << "    <emptywt unit=\"LBS\"> " << s.emptyWeightLbs << " </emptywt>\n"
       << "    <location name=\"CG\" unit=\"IN\">\n      <x> 0 </x>\n      <y> 0 </y>\n      <z> 0 </z>\n    </location>\n"
       << "  </mass_balance>\n\n"
       << "  <ground_reactions>\n";

    int gIdx = 0;
    for (const auto& gp : s.gear) {
        // FSX contact_points: lon (+fwd), lat (+right), vert (+up) in ft -> JSBSim: x (+aft = -lon*12), y (+right = lat*12), z (+up = vert*12)
        double jx = -gp.lonFt * 12.0;
        double jy =  gp.latFt * 12.0;
        double jz =  gp.vertFt * 12.0;
        double kSpring = s.maxGrossLbs * 0.85;
        double kDamp   = s.maxGrossLbs * 0.25;
        const char* bGrp = (gp.brakeGroup == 1) ? "LEFT" : (gp.brakeGroup == 2 ? "RIGHT" : "NONE");
        ax << "    <contact type=\"BOGEY\" name=\"GEAR_" << gIdx++ << "\">\n"
           << "      <location unit=\"IN\">\n"
           << "        <x> " << jx << " </x>\n"
           << "        <y> " << jy << " </y>\n"
           << "        <z> " << jz << " </z>\n"
           << "      </location>\n"
           << "      <static_friction> 0.80 </static_friction>\n"
           << "      <dynamic_friction> 0.50 </dynamic_friction>\n"
           << "      <rolling_friction> 0.02 </rolling_friction>\n"
           << "      <spring_coeff unit=\"LBS/FT\"> " << kSpring << " </spring_coeff>\n"
           << "      <damping_coeff unit=\"LBS/FT/SEC\"> " << kDamp << " </damping_coeff>\n"
           << "      <max_steer unit=\"DEG\"> " << gp.maxSteerDeg << " </max_steer>\n"
           << "      <brake_group> " << bGrp << " </brake_group>\n"
           << "      <retractable> " << (gp.retractable ? 1 : 0) << " </retractable>\n"
           << "    </contact>\n";
    }
    ax << "  </ground_reactions>\n\n";

    ax << "  <propulsion>\n";
    for (int e = 0; e < s.engineCount; ++e) {
        double ex = -s.engineCoordsFt[e][0] * 12.0;
        double ey =  s.engineCoordsFt[e][1] * 12.0;
        double ez =  s.engineCoordsFt[e][2] * 12.0;
        ax << "    <engine file=\"" << engName << "\">\n"
           << "      <location unit=\"IN\"><x> " << ex << " </x><y> " << ey << " </y><z> " << ez << " </z></location>\n"
           << "      <feed>0</feed>\n"
           << "      <thruster file=\"" << propName << "\">\n"
           << "        <location unit=\"IN\"><x> " << (ex - 6.0) << " </x><y> " << ey << " </y><z> " << ez << " </z></location>\n"
           << "        <sense> 1 </sense>\n"
           << "      </thruster>\n"
           << "    </engine>\n";
    }
    double tankLbs = std::max(50.0, s.fuelCapGal * 6.0);
    ax << "    <tank type=\"FUEL\">\n"
       << "      <location unit=\"IN\"><x> 0 </x><y> 0 </y><z> 0 </z></location>\n"
       << "      <capacity unit=\"LBS\"> " << tankLbs << " </capacity>\n"
       << "      <contents unit=\"LBS\"> " << (tankLbs * 0.8) << " </contents>\n"
       << "    </tank>\n"
       << "  </propulsion>\n\n";

    ax << "  <flight_control name=\"FCS: " << s.id << "\">\n"
       << "    <channel name=\"Pitch\">\n"
       << "      <summer name=\"Pitch Trim Sum\"><input>fcs/elevator-cmd-norm</input><input>fcs/pitch-trim-cmd-norm</input><clipto><min>-1</min><max>1</max></clipto></summer>\n"
       << "      <aerosurface_scale name=\"Elevator Control\"><input>fcs/pitch-trim-sum</input><gain>0.01745</gain><range><min>-24</min><max>20</max></range><output>fcs/elevator-pos-rad</output></aerosurface_scale>\n"
       << "    </channel>\n"
       << "    <channel name=\"Roll\">\n"
       << "      <summer name=\"Roll Trim Sum\"><input>fcs/aileron-cmd-norm</input><input>fcs/roll-trim-cmd-norm</input><clipto><min>-1</min><max>1</max></clipto></summer>\n"
       << "      <aerosurface_scale name=\"Left Aileron Control\"><input>fcs/roll-trim-sum</input><gain>0.01745</gain><range><min>-18</min><max>15</max></range><output>fcs/left-aileron-pos-rad</output></aerosurface_scale>\n"
       << "    </channel>\n"
       << "    <channel name=\"Yaw\">\n"
       << "      <summer name=\"Yaw Trim Sum\"><input>fcs/rudder-cmd-norm</input><input>fcs/yaw-trim-cmd-norm</input><clipto><min>-1</min><max>1</max></clipto></summer>\n"
       << "      <aerosurface_scale name=\"Rudder Control\"><input>fcs/yaw-trim-sum</input><gain>0.01745</gain><range><min>-18</min><max>18</max></range><output>fcs/rudder-pos-rad</output></aerosurface_scale>\n"
       << "    </channel>\n"
       << "    <channel name=\"Flaps\">\n"
       << "      <kinematic name=\"Flaps Control\"><input>fcs/flap-cmd-norm</input><traverse><setting><position>0</position><time>0</time></setting><setting><position>30</position><time>3</time></setting></traverse><output>fcs/flap-pos-deg</output></kinematic>\n"
       << "    </channel>\n"
       << "  </flight_control>\n\n";

    ax << "  <aerodynamics>\n"
       << "    <axis name=\"LIFT\">\n"
       << "      <function name=\"aero/force/Lift_alpha\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property>\n"
       << "          <table><independentVar>aero/alpha-rad</independentVar>\n"
       << "            <tableData>\n"
       << "              -0.25 -0.80\n"
       << "               0.00  0.25\n"
       << "               0.26  1.45\n"
       << "               0.40  0.95\n"
       << "            </tableData>\n"
       << "          </table>\n"
       << "        </product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/force/Lift_flap\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>fcs/flap-pos-deg</property><value>0.015</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "    <axis name=\"DRAG\">\n"
       << "      <function name=\"aero/force/Drag_basic\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><value>" << cd0 << "</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/force/Drag_induced\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>aero/cl-squared</property><value>0.045</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "    <axis name=\"SIDE\">\n"
       << "      <function name=\"aero/force/Side_beta\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>aero/beta-rad</property><value>-0.40</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "    <axis name=\"ROLL\">\n"
       << "      <function name=\"aero/moment/Roll_beta\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>aero/beta-rad</property><value>-0.08</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Roll_damp\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>aero/bi2vel</property><property>velocities/p-aero-rad_sec</property><value>-0.47</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Roll_aileron\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>fcs/left-aileron-pos-rad</property><value>" << clda << "</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "    <axis name=\"PITCH\">\n"
       << "      <function name=\"aero/moment/Pitch_alpha\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>aero/alpha-rad</property><value>-0.90</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Pitch_damp\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>aero/ci2vel</property><property>velocities/q-aero-rad_sec</property><value>-12.0</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Pitch_elevator\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/cbarw-ft</property><property>fcs/elevator-pos-rad</property><value>-1.10</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "    <axis name=\"YAW\">\n"
       << "      <function name=\"aero/moment/Yaw_beta\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>aero/beta-rad</property><value>0.12</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Yaw_damp\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>aero/bi2vel</property><property>velocities/r-aero-rad_sec</property><value>-0.15</value></product>\n"
       << "      </function>\n"
       << "      <function name=\"aero/moment/Yaw_rudder\">\n"
       << "        <product><property>aero/qbar-psf</property><property>metrics/Sw-sqft</property><property>metrics/bw-ft</property><property>fcs/rudder-pos-rad</property><value>-0.06</value></product>\n"
       << "      </function>\n"
       << "    </axis>\n"
       << "  </aerodynamics>\n"
       << "</fdm_config>\n";

    write_text_file(jsbsimRoot / "aircraft" / s.id / (s.id + ".xml"), ax.str());
}

// 32-bit/64-bit PE resource & bitmap extractor for .gau/.dll gauges
struct PeSection {
    uint32_t vaddr = 0, vsize = 0, rawPtr = 0, rawSize = 0;
};

uint32_t rva_to_raw(uint32_t rva, const std::vector<PeSection>& secs) {
    for (const auto& s : secs) {
        uint32_t span = std::max(s.vsize, s.rawSize);
        if (rva >= s.vaddr && rva < s.vaddr + span) {
            return s.rawPtr + (rva - s.vaddr);
        }
    }
    return 0;
}

struct GaugeConvertResult {
    bool is32Bit = false;
    bool is64Bit = false;
    int bitmapsExtracted = 0;
    std::vector<std::string> exportsFound;
};

void walk_res_dir(const std::vector<uint8_t>& pe, uint32_t resBaseRaw, uint32_t dirOff,
                  int level, uint32_t typeId, uint32_t resId,
                  const std::vector<PeSection>& secs, const fs::path& outBmpDir,
                  const std::string& modName, int& count) {
    if (dirOff + 16 > pe.size()) return;
    uint16_t numNamed = 0, numId = 0;
    std::memcpy(&numNamed, &pe[dirOff + 12], 2);
    std::memcpy(&numId,    &pe[dirOff + 14], 2);
    uint32_t total = static_cast<uint32_t>(numNamed) + static_cast<uint32_t>(numId);
    for (uint32_t i = 0; i < total; ++i) {
        uint32_t eOff = dirOff + 16 + i * 8;
        if (eOff + 8 > pe.size()) break;
        uint32_t nameOrId = 0, offToData = 0;
        std::memcpy(&nameOrId,  &pe[eOff], 4);
        std::memcpy(&offToData, &pe[eOff + 4], 4);
        bool isSub = (offToData & 0x80000000u) != 0;
        uint32_t rel = offToData & 0x7FFFFFFFu;

        uint32_t nextType = (level == 0) ? nameOrId : typeId;
        uint32_t nextId   = (level == 1) ? nameOrId : resId;
        if (level == 0 && nextType != 2) continue; // Only RT_BITMAP (2)

        if (isSub) {
            walk_res_dir(pe, resBaseRaw, resBaseRaw + rel, level + 1, nextType, nextId, secs, outBmpDir, modName, count);
        } else {
            uint32_t dOff = resBaseRaw + rel;
            if (dOff + 16 > pe.size()) continue;
            uint32_t dataRva = 0, dataSize = 0;
            std::memcpy(&dataRva,  &pe[dOff], 4);
            std::memcpy(&dataSize, &pe[dOff + 4], 4);
            uint32_t rawData = rva_to_raw(dataRva, secs);
            if (rawData == 0 || dataSize < 40 || rawData + dataSize > pe.size()) continue;

            uint32_t biSize = 0, biCompression = 0, biClrUsed = 0;
            uint16_t biBitCount = 0;
            std::memcpy(&biSize,        &pe[rawData + 0],  4);
            std::memcpy(&biBitCount,    &pe[rawData + 14], 2);
            std::memcpy(&biCompression, &pe[rawData + 16], 4);
            std::memcpy(&biClrUsed,     &pe[rawData + 32], 4);
            uint32_t palBytes = 0;
            if (biBitCount <= 8) {
                uint32_t cols = (biClrUsed > 0) ? biClrUsed : (1u << biBitCount);
                palBytes = cols * 4u;
            } else if (biCompression == 3) {
                palBytes = 12u;
            }
            uint32_t bfOffBits = 14u + biSize + palBytes;
            uint32_t bfSize    = 14u + dataSize;
            uint8_t bfh[14] = {'B', 'M', 0,0,0,0, 0,0, 0,0, 0,0,0,0};
            std::memcpy(&bfh[2],  &bfSize, 4);
            std::memcpy(&bfh[10], &bfOffBits, 4);

            char fname[128];
            _snprintf_s(fname, sizeof(fname), _TRUNCATE, "%s_%u.bmp", modName.c_str(), nextId & 0xFFFFu);
            fs::create_directories(outBmpDir);
            std::ofstream out(outBmpDir / fname, std::ios::binary);
            if (out) {
                out.write(reinterpret_cast<const char*>(bfh), 14);
                out.write(reinterpret_cast<const char*>(&pe[rawData]), dataSize);
                count++;
            }
        }
    }
}

GaugeConvertResult convert_pe_gauge(const fs::path& pePath, const fs::path& outDir, const std::string& modName) {
    GaugeConvertResult res;
    std::ifstream in(pePath, std::ios::binary);
    if (!in) return res;
    std::vector<uint8_t> pe((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (pe.size() < 0x100 || pe[0] != 'M' || pe[1] != 'Z') return res;

    uint32_t peOff = 0;
    std::memcpy(&peOff, &pe[0x3C], 4);
    if (peOff + 24 > pe.size() || pe[peOff] != 'P' || pe[peOff + 1] != 'E') return res;

    uint16_t machine = 0, numSec = 0, optSize = 0;
    std::memcpy(&machine, &pe[peOff + 4], 2);
    std::memcpy(&numSec,  &pe[peOff + 6], 2);
    std::memcpy(&optSize, &pe[peOff + 20], 2);
    res.is32Bit = (machine == 0x014C);
    res.is64Bit = (machine == 0x8664);

    uint32_t optOff = peOff + 24;
    uint32_t secOff = optOff + optSize;
    std::vector<PeSection> secs;
    for (uint16_t i = 0; i < numSec; ++i) {
        uint32_t s = secOff + i * 40;
        if (s + 40 > pe.size()) break;
        PeSection ps;
        std::memcpy(&ps.vsize,   &pe[s + 8],  4);
        std::memcpy(&ps.vaddr,   &pe[s + 12], 4);
        std::memcpy(&ps.rawSize, &pe[s + 16], 4);
        std::memcpy(&ps.rawPtr,  &pe[s + 20], 4);
        secs.push_back(ps);
    }

    uint16_t magic = 0;
    std::memcpy(&magic, &pe[optOff], 2);
    uint32_t ddOff = optOff + (magic == 0x020B ? 112 : 96);
    if (ddOff + 24 <= pe.size()) {
        // Export directory (index 0)
        uint32_t expRva = 0;
        std::memcpy(&expRva, &pe[ddOff], 4);
        uint32_t expRaw = rva_to_raw(expRva, secs);
        if (expRaw > 0 && expRaw + 40 <= pe.size()) {
            uint32_t numNames = 0, namesRva = 0;
            std::memcpy(&numNames, &pe[expRaw + 24], 4);
            std::memcpy(&namesRva, &pe[expRaw + 32], 4);
            uint32_t namesRaw = rva_to_raw(namesRva, secs);
            for (uint32_t i = 0; i < std::min<uint32_t>(numNames, 64); ++i) {
                uint32_t nRva = 0;
                if (namesRaw + i * 4 + 4 > pe.size()) break;
                std::memcpy(&nRva, &pe[namesRaw + i * 4], 4);
                uint32_t nRaw = rva_to_raw(nRva, secs);
                if (nRaw > 0 && nRaw < pe.size()) {
                    res.exportsFound.emplace_back(reinterpret_cast<const char*>(&pe[nRaw]));
                }
            }
        }
        // Resource directory (index 2)
        uint32_t resRva = 0;
        std::memcpy(&resRva, &pe[ddOff + 16], 4);
        uint32_t resRaw = rva_to_raw(resRva, secs);
        if (resRaw > 0) {
            walk_res_dir(pe, resRaw, resRaw, 0, 0, 0, secs, outDir / "bitmaps", modName, res.bitmapsExtracted);
        }
    }
    return res;
}

void generate_64bit_gauge_shim(const fs::path& outDir, const std::string& modName,
                               const std::vector<std::string>& gaugeNames, int bmpCount) {
    std::string safeMod = sanitize_id(modName);
    std::ostringstream cpp;
    cpp << "// Auto-generated 64-bit Gauge Shim for " << modName << "\n"
        << "#include <windows.h>\n"
        << "#include <stdint.h>\n\n"
        << "struct GAUGEHDR_64 {\n"
        << "    int32_t gauge_id;\n"
        << "    const char* gauge_name;\n"
        << "    int32_t bitmap_count;\n"
        << "};\n\n"
        << "static GAUGEHDR_64 g_gauges[] = {\n";
    int idx = 0;
    for (const auto& gn : gaugeNames) {
        cpp << "    { " << idx++ << ", \"" << gn << "\", " << bmpCount << " },\n";
    }
    if (gaugeNames.empty()) {
        cpp << "    { 0, \"" << modName << "_default\", " << bmpCount << " },\n";
    }
    cpp << "};\n\n"
        << "extern \"C\" {\n"
        << "__declspec(dllexport) int32_t __cdecl FSX64_GetGaugeCount(void) { return "
        << (gaugeNames.empty() ? 1 : static_cast<int>(gaugeNames.size())) << "; }\n"
        << "__declspec(dllexport) const GAUGEHDR_64* __cdecl FSX64_GetGaugeTable(void) { return g_gauges; }\n"
        << "}\n";
    write_text_file(outDir / "src" / (safeMod + "_64.cpp"), cpp.str());
}

void convert_gauges_for_aircraft(const AircraftSpec& s, const fs::path& fsxRoot, const fs::path& outGaugesRoot) {
    fs::path panelCfg = s.srcDir / "panel" / "panel.cfg";
    if (!fs::exists(panelCfg)) return;
    IniMap pIni = parse_ini(panelCfg);
    fs::path outDir = outGaugesRoot / s.id;
    fs::create_directories(outDir);

    std::map<std::string, std::set<std::string>> moduleGauges;
    for (const auto& sec : pIni) {
        if (sec.first.rfind("window", 0) != 0 && sec.first.rfind("vcockpit", 0) != 0) continue;
        for (const auto& kv : sec.second) {
            if (kv.first.rfind("gauge", 0) != 0) continue;
            size_t bang = kv.second.find('!');
            size_t comma = kv.second.find(',');
            if (bang == std::string::npos) continue;
            std::string mod = trim(kv.second.substr(0, bang));
            std::string gname = (comma != std::string::npos && comma > bang)
                                    ? trim(kv.second.substr(bang + 1, comma - bang - 1))
                                    : trim(kv.second.substr(bang + 1));
            if (!mod.empty() && !gname.empty()) moduleGauges[mod].insert(gname);
        }
    }

    std::ostringstream manifest;
    manifest << "[ConvertedGauges]\naircraft=" << s.id << "\n";
    std::ostringstream cmake;
    cmake << "cmake_minimum_required(VERSION 3.16)\nproject(" << s.id << "_gauges64 LANGUAGES CXX)\n";

    int modCount = 0;
    for (const auto& mg : moduleGauges) {
        const std::string& mod = mg.first;
        fs::path pePath;
        const char* exts[] = {".dll", ".gau", ".DLL", ".GAU"};
        for (const char* ext : exts) {
            fs::path p1 = s.srcDir / "panel" / (mod + ext);
            fs::path p2 = fsxRoot / "Gauges" / (mod + ext);
            if (fs::exists(p1)) { pePath = p1; break; }
            if (fs::exists(p2)) { pePath = p2; break; }
        }
        if (pePath.empty()) {
            manifest << mod << "=xml_or_cab\n";
            continue;
        }
        GaugeConvertResult gr = convert_pe_gauge(pePath, outDir, sanitize_id(mod));
        std::vector<std::string> gnames(mg.second.begin(), mg.second.end());
        generate_64bit_gauge_shim(outDir, mod, gnames, gr.bitmapsExtracted);
        std::string safeMod = sanitize_id(mod);
        cmake << "add_library(" << safeMod << "_64 SHARED " << safeMod << "_64.cpp)\n";
        manifest << mod << "=" << (gr.is32Bit ? "x86_to_x64" : (gr.is64Bit ? "x64" : "pe"))
                 << ",bitmaps=" << gr.bitmapsExtracted << ",gauges=" << gnames.size() << "\n";
        modCount++;
    }
    write_text_file(outDir / "converted_gauges.ini", manifest.str());
    if (modCount > 0) write_text_file(outDir / "src" / "CMakeLists.txt", cmake.str());
}

std::string find_official_jsbsim_model(const std::string& id) {
    if (id.find("b737") != std::string::npos) return "737";
    if (id.find("crj") != std::string::npos || id.find("md_83") != std::string::npos) return "fokker100";
    if (id.find("a321") != std::string::npos || id.find("a320") != std::string::npos) return "A320";
    if (id.find("b747") != std::string::npos) return "B747";
    if (id.find("lear45") != std::string::npos) return "global5000";
    if (id.find("fa_18") != std::string::npos || id.find("f18") != std::string::npos) return "f15";
    if (id.find("p51") != std::string::npos) return "p51d";
    if (id.find("baron") != std::string::npos) return "c310";
    if (id.find("dash8") != std::string::npos) return "fokker50";
    if (id.find("king_air") != std::string::npos || id.find("dc3") != std::string::npos) return "DHC6";
    if (id.find("goose") != std::string::npos) return "Short_S23";
    if (id.find("extra") != std::string::npos) return "pc7";
    if (id.find("mooney") != std::string::npos || id.find("c208") != std::string::npos ||
        id.find("beaver") != std::string::npos || id.find("maule") != std::string::npos) return "c182";
    if (id.find("pa28") != std::string::npos) return "pa28";
    if (id.find("j3cub") != std::string::npos || id.find("aircreation") != std::string::npos) return "J3Cub";
    if (id.find("dg808") != std::string::npos) return "sgs233";
    if (id == "c172") return "c172r";
    return "";
}

bool ensure_official_jsbsim_xml(const std::string& officialModel, const fs::path& jsbsimRoot) {
    fs::path targetXml = jsbsimRoot / "aircraft" / officialModel / (officialModel + ".xml");
    if (fs::exists(targetXml)) return true;
    fs::create_directories(targetXml.parent_path());
    std::string url = "https://raw.githubusercontent.com/JSBSim-Team/jsbsim/master/aircraft/" +
                      officialModel + "/" + officialModel + ".xml";
    std::printf("[Converter] Downloading official JSBSim XML: %s\n", url.c_str());
    HRESULT hr = URLDownloadToFileA(nullptr, url.c_str(), targetXml.string().c_str(), 0, nullptr);
    return SUCCEEDED(hr) && fs::exists(targetXml);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: fsx_aircraft_converter <aircraft_dir_or_fsx_root> [--all] [--out-jsbsim <dir>] [--out-gauges <dir>]\n");
        return 1;
    }

    fs::path inputPath = argv[1];
    bool convertAll = false;
    fs::path outJsbsim = "third_party/jsbsim";
    fs::path outGauges = "converted_gauges";

    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--all") == 0) convertAll = true;
        else if (std::strcmp(argv[i], "--out-jsbsim") == 0 && i + 1 < argc) outJsbsim = argv[++i];
        else if (std::strcmp(argv[i], "--out-gauges") == 0 && i + 1 < argc) outGauges = argv[++i];
    }

    std::vector<fs::path> targets;
    fs::path fsxRoot = inputPath;
    if (convertAll) {
        fs::path airRoot = inputPath / "SimObjects" / "Airplanes";
        if (fs::exists(airRoot)) {
            for (const auto& entry : fs::directory_iterator(airRoot)) {
                if (entry.is_directory() && fs::exists(entry.path() / "aircraft.cfg")) {
                    targets.push_back(entry.path());
                }
            }
        }
    } else {
        targets.push_back(inputPath);
        if (inputPath.has_parent_path() && inputPath.parent_path().has_parent_path() &&
            inputPath.parent_path().parent_path().has_parent_path()) {
            fsxRoot = inputPath.parent_path().parent_path().parent_path();
        }
    }

    int converted = 0;
    for (const auto& acDir : targets) {
        if (!fs::exists(acDir / "aircraft.cfg")) continue;
        AircraftSpec spec = extract_aircraft_spec(acDir);
        std::string official = find_official_jsbsim_model(spec.id);
        const char* fdmSource = "generated";
        if (!official.empty() && ensure_official_jsbsim_xml(official, outJsbsim)) {
            fdmSource = official.c_str();
        } else {
            generate_jsbsim_model(spec, outJsbsim);
        }
        convert_gauges_for_aircraft(spec, fsxRoot, outGauges);
        std::printf("[Converter] %s -> JSBSim (%s, source=%s, eng=%d type=%d, airRecords=%d) + Gauges\n",
                    acDir.filename().string().c_str(), spec.id.c_str(), fdmSource,
                    spec.engineCount, spec.engineType, spec.air.recordCount);
        converted++;
    }

    std::printf("Converted %d aircraft.\n", converted);
    return (converted > 0) ? 0 : 1;
}
