// Clean-room FSX AceXML (.cab) Gauge Parser & D3D11 Renderer
// Parses original FSX SimGauge.Gauge XML documents (pfd.xml, mfd.xml, eicas.xml,
// autopilot.xml, efis_control_panel.xml, overhead_popup.xml, etc.) and renders
// them 1:1 using the aircraft's own BMP textures directly onto a VC render target.
#pragma once

#include <d3d11.h>
#include <d3dcompiler.h>
#include <windows.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <unordered_map>
#include <vector>

struct FSX_AceTelemetry {
    float pitchDeg = 0.0f;
    float bankDeg = 0.0f;
    float airspeedKts = 0.0f;
    float altMeters = 0.0f;
    float headingDeg = 0.0f;
    float verticalSpeedFpm = 0.0f;
    float rpm = 0.0f;
    float throttle = 0.0f;
    float flaps = 0.0f;
    float kollsmanHpa = 1013.25f;
    float headingBugDeg = 360.0f;
    float obs1Deg = 360.0f;
    float apAltTargetFt = 2500.0f;
    float nav1Cdi = 0.0f;
    float nav1Gs = 0.0f;
    float nav1DmeNm = 0.0f;
    int   masterBat = 1;
    int   avionicsOn = 1;
    int   panelLightsOn = 0;
    int   brakesOn = 0;
    int   gearDown = 1;
    int   apMaster = 0;
    int   apHdgHold = 0;
    int   apNavHold = 0;
    int   apAprHold = 0;
    int   apAltHold = 0;
    int   apAtArm = 0;
    int   apSpdHold = 0;
    int   apFdActive = 1;
    int   navGpsMode = 0;
    float apSpdTargetKts = 250.0f;
    float apVsTargetFpm = 0.0f;
    int   com1Khz = 118500;
    int   nav1Khz = 110300;
    int   adfKhz = 350;
    int   xpdrCode = 1200;
    int   nav1HasGs = 0;
    int   nav1HasDme = 0;
    float adfBearingDeg = 0.0f;
    float fuelCtrLbs = 28500.0f;
    float fuelLeftLbs = 8625.0f;
    float fuelRightLbs = 8625.0f;
    float n1Pct = 24.4f;
    float n2Pct = 55.9f;
    float egtC = 493.6f;
    float oatC = 20.0f;
    float timeSec = 0.0f;
};

namespace fsx_ace_detail {

struct XmlNode {
    std::string tag;
    std::string text;
    std::unordered_map<std::string, std::string> attrs;
    std::vector<XmlNode> children;

    const XmlNode* find(const char* name) const {
        for (const auto& c : children) {
            if (_stricmp(c.tag.c_str(), name) == 0) return &c;
        }
        return nullptr;
    }
    const std::string& attr(const char* name) const {
        static const std::string kEmpty;
        auto it = attrs.find(name);
        return (it != attrs.end()) ? it->second : kEmpty;
    }
};

inline std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

inline std::string unescape_xml(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '&') {
            if (s.compare(i, 4, "&lt;") == 0) { out.push_back('<'); i += 3; continue; }
            if (s.compare(i, 4, "&gt;") == 0) { out.push_back('>'); i += 3; continue; }
            if (s.compare(i, 5, "&amp;") == 0) { out.push_back('&'); i += 4; continue; }
            if (s.compare(i, 6, "&quot;") == 0) { out.push_back('"'); i += 5; continue; }
            if (s.compare(i, 6, "&apos;") == 0) { out.push_back('\''); i += 5; continue; }
        }
        out.push_back(s[i]);
    }
    return out;
}

inline bool parse_xml(const char* src, size_t len, XmlNode& outRoot) {
    size_t p = 0;
    auto skipWs = [&]() {
        while (p < len && isspace(static_cast<unsigned char>(src[p]))) ++p;
    };
    auto parseNode = [&](auto& self, XmlNode& node) -> bool {
        skipWs();
        if (p >= len || src[p] != '<') return false;
        ++p;
        if (p < len && src[p] == '?') {
            while (p + 1 < len && !(src[p] == '?' && src[p + 1] == '>')) ++p;
            p = (p + 2 <= len) ? p + 2 : len;
            return false;
        }
        if (p + 2 < len && src[p] == '!' && src[p + 1] == '-' && src[p + 2] == '-') {
            p += 3;
            while (p + 2 < len && !(src[p] == '-' && src[p + 1] == '-' && src[p + 2] == '>')) ++p;
            p = (p + 3 <= len) ? p + 3 : len;
            return false;
        }
        if (p < len && src[p] == '/') return false;
        size_t t0 = p;
        while (p < len && !isspace(static_cast<unsigned char>(src[p])) && src[p] != '>' && src[p] != '/') ++p;
        node.tag.assign(src + t0, p - t0);
        // Parse attributes
        while (p < len) {
            skipWs();
            if (p >= len) return true;
            if (src[p] == '/' && p + 1 < len && src[p + 1] == '>') { p += 2; return true; }
            if (src[p] == '>') { ++p; break; }
            size_t a0 = p;
            while (p < len && src[p] != '=' && !isspace(static_cast<unsigned char>(src[p])) && src[p] != '>') ++p;
            std::string k(src + a0, p - a0);
            skipWs();
            std::string v;
            if (p < len && src[p] == '=') {
                ++p; skipWs();
                if (p < len && (src[p] == '"' || src[p] == '\'')) {
                    char q = src[p++];
                    size_t v0 = p;
                    while (p < len && src[p] != q) ++p;
                    v.assign(src + v0, p - v0);
                    if (p < len) ++p;
                }
            }
            if (!k.empty()) node.attrs[k] = unescape_xml(v);
        }
        // Parse children & text until </tag>
        while (p < len) {
            if (src[p] == '<') {
                if (p + 1 < len && src[p + 1] == '/') {
                    while (p < len && src[p] != '>') ++p;
                    if (p < len) ++p;
                    break;
                }
                if (p + 3 < len && src[p + 1] == '!' && src[p + 2] == '-' && src[p + 3] == '-') {
                    p += 4;
                    while (p + 2 < len && !(src[p] == '-' && src[p + 1] == '-' && src[p + 2] == '>')) ++p;
                    p = (p + 3 <= len) ? p + 3 : len;
                    continue;
                }
                if (p + 1 < len && src[p + 1] == '?') {
                    p += 2;
                    while (p + 1 < len && !(src[p] == '?' && src[p + 1] == '>')) ++p;
                    p = (p + 2 <= len) ? p + 2 : len;
                    continue;
                }
                XmlNode child;
                if (self(self, child) && !child.tag.empty()) {
                    node.children.push_back(std::move(child));
                }
            } else {
                size_t tx0 = p;
                while (p < len && src[p] != '<') ++p;
                node.text.append(src + tx0, p - tx0);
            }
        }
        node.text = unescape_xml(trim(node.text));
        return true;
    };

    while (p < len) {
        skipWs();
        if (p >= len) break;
        if (src[p] == '<') {
            if (parseNode(parseNode, outRoot) && !outRoot.tag.empty()) return true;
        } else {
            ++p;
        }
    }
    return false;
}

inline bool parse_pair(const std::string& s, float& x, float& y) {
    const char* c = s.c_str();
    char* end = nullptr;
    x = strtof(c, &end);
    if (end == c) return false;
    while (*end && (*end == ',' || isspace(static_cast<unsigned char>(*end)))) ++end;
    y = strtof(end, nullptr);
    return true;
}

inline uint32_t parse_hex_color(const std::string& s) {
    if (s.empty()) return 0xFFFFFFFFu;
    std::string t = trim(s);
    if (!t.empty() && t[0] == '#') {
        unsigned long v = strtoul(t.c_str() + 1, nullptr, 16);
        return static_cast<uint32_t>(v | 0xFF000000u);
    }
    if (_stricmp(t.c_str(), "white") == 0) return 0xFFFFFFFFu;
    if (_stricmp(t.c_str(), "black") == 0) return 0xFF000000u;
    if (_stricmp(t.c_str(), "green") == 0) return 0xFF00FF00u;
    if (_stricmp(t.c_str(), "red") == 0) return 0xFFFF0000u;
    if (_stricmp(t.c_str(), "yellow") == 0) return 0xFFFFFF00u;
    if (_stricmp(t.c_str(), "cyan") == 0) return 0xFF00FFFFu;
    if (_stricmp(t.c_str(), "magenta") == 0) return 0xFFFF00FFu;
    if (_stricmp(t.c_str(), "orange") == 0) return 0xFFFFA500u;
    return 0xFFFFFFFFu;
}

inline std::string to_lower(const std::string& s) {
    std::string r = s;
    for (char& ch : r) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
    return r;
}

// Lookup FSX (A:SimVar, unit) values from telemetry
inline double eval_simvar(const std::string& rawVar, const FSX_AceTelemetry& t) {
    std::string s = to_lower(trim(rawVar));
    // Strip leading "a:" if present
    if (s.size() >= 2 && s[0] == 'a' && s[1] == ':') s = s.substr(2);
    std::string unit;
    size_t comma = s.find(',');
    if (comma != std::string::npos) {
        unit = trim(s.substr(comma + 1));
        s = trim(s.substr(0, comma));
    }
    const double altFt = static_cast<double>(t.altMeters) * 3.28084;
    const double kPi = 3.14159265358979323846;

    if (s.find("circuit general panel") != std::string::npos || s.find("electrical master battery") != std::string::npos) return t.masterBat ? 1.0 : 0.0;
    if (s.find("electrical avionics bus voltage") != std::string::npos) return (t.masterBat && t.avionicsOn) ? 28.0 : 0.0;
    if (s.find("electrical main bus voltage") != std::string::npos) return t.masterBat ? 28.0 : 0.0;
    if (s.find("avionics master") != std::string::npos) return t.avionicsOn ? 1.0 : 0.0;
    if (s.find("attitude indicator pitch") != std::string::npos) {
        // FSX Attitude indicator pitch degrees simvar is negative for nose-up
        // (pfd.xml / attitude_backup.xml use negative Y Shift Scale).
        double v = -static_cast<double>(t.pitchDeg);
        return (unit.find("rad") != std::string::npos) ? (v * kPi / 180.0) : v;
    }
    if (s.find("attitude indicator bank") != std::string::npos) {
        double v = static_cast<double>(t.bankDeg);
        return (unit.find("rad") != std::string::npos) ? (v * kPi / 180.0) : v;
    }
    if (s.find("airspeed indicated") != std::string::npos || s.find("airspeed select indicated") != std::string::npos) return t.airspeedKts;
    if (s.find("airspeed barber pole") != std::string::npos) return 340.0;
    if (s.find("design speed vs0") != std::string::npos) return 115.0;
    if (s.find("design speed vs1") != std::string::npos) return 130.0;
    if (s.find("airspeed mach") != std::string::npos) return t.airspeedKts / 661.0;
    if (s.find("indicated altitude") != std::string::npos || s.find("plane altitude") != std::string::npos) return altFt;
    if (s.find("vertical speed") != std::string::npos) return t.verticalSpeedFpm;
    if (s.find("heading indicator") != std::string::npos || s.find("plane heading degrees magnetic") != std::string::npos || s.find("plane heading degrees gyro") != std::string::npos) {
        double v = fmod(static_cast<double>(t.headingDeg) + 360.0, 360.0);
        return (unit.find("rad") != std::string::npos) ? (v * kPi / 180.0) : v;
    }
    if (s.find("whisker") != std::string::npos || s.find("magnetic compass") != std::string::npos) {
        double v = fmod(static_cast<double>(t.headingDeg) + 360.0, 360.0);
        return (unit.find("rad") != std::string::npos) ? (v * kPi / 180.0) : v;
    }
    if (s.find("autopilot master") != std::string::npos) return t.apMaster ? 1.0 : 0.0;
    if (s.find("autopilot heading lock dir") != std::string::npos) return fmod(static_cast<double>(t.headingBugDeg) + 360.0, 360.0);
    if (s.find("autopilot heading lock") != std::string::npos) return t.apHdgHold ? 1.0 : 0.0;
    if (s.find("autopilot altitude lock var") != std::string::npos) return t.apAltTargetFt;
    if (s.find("autopilot altitude lock") != std::string::npos) return t.apAltHold ? 1.0 : 0.0;
    if (s.find("autopilot nav1 lock") != std::string::npos) return t.apNavHold ? 1.0 : 0.0;
    if (s.find("autopilot approach hold") != std::string::npos) return t.apAprHold ? 1.0 : 0.0;
    if (s.find("autopilot flight director") != std::string::npos) return t.apFdActive ? 1.0 : 0.0;
    if (s.find("autopilot throttle arm") != std::string::npos) return t.apAtArm ? 1.0 : 0.0;
    if (s.find("autopilot airspeed lock") != std::string::npos || s.find("autopilot airspeed hold") != std::string::npos && s.find("var") == std::string::npos) return t.apSpdHold ? 1.0 : 0.0;
    if (s.find("autopilot airspeed hold var") != std::string::npos) return t.apSpdTargetKts;
    if (s.find("autopilot vertical hold var") != std::string::npos) return t.apVsTargetFpm;
    if (s.find("autopilot vertical hold") != std::string::npos) return t.apAltHold ? 1.0 : 0.0;
    if (s.find("nav1 obs") != std::string::npos) return fmod(static_cast<double>(t.obs1Deg) + 360.0, 360.0);
    if (s.find("nav obs:1") != std::string::npos) return fmod(static_cast<double>(t.obs1Deg) + 360.0, 360.0);
    if (s.find("nav obs:2") != std::string::npos) return fmod(static_cast<double>(t.obs1Deg) + 360.0, 360.0);
    if (s.find("nav dme") != std::string::npos) return t.nav1DmeNm;
    if (s.find("nav cdi") != std::string::npos) return t.nav1Cdi;
    if (s.find("nav gsi") != std::string::npos) return t.nav1Gs;
    if (s.find("nav has glide") != std::string::npos) return t.nav1HasGs ? 1.0 : 0.0;
    if (s.find("nav has dme") != std::string::npos) return t.nav1HasDme ? 1.0 : 0.0;
    if (s.find("adf radial") != std::string::npos) return t.adfBearingDeg;
    if (s.find("kohlsman setting hg") != std::string::npos) return t.kollsmanHpa * 0.02952998;
    if (s.find("kohlsman setting mb") != std::string::npos) return t.kollsmanHpa;
    if (s.find("flaps handle percent") != std::string::npos || s.find("trailing edge flaps left percent") != std::string::npos) return t.flaps * 100.0;
    if (s.find("gear handle position") != std::string::npos || s.find("gear total pct") != std::string::npos || s.find("gear center position") != std::string::npos || s.find("gear left position") != std::string::npos || s.find("gear right position") != std::string::npos) return t.gearDown ? (unit.find("percent") != std::string::npos ? 100.0 : 1.0) : 0.0;
    if (s.find("turb eng corrected n1") != std::string::npos || s.find("turb eng n1") != std::string::npos) return t.n1Pct;
    if (s.find("turb eng corrected n2") != std::string::npos || s.find("turb eng n2") != std::string::npos) return t.n2Pct;
    if (s.find("eng exhaust gas temperature") != std::string::npos || s.find("general eng exhaust gas temperature") != std::string::npos) return t.egtC;
    if (s.find("ambient temperature") != std::string::npos || s.find("total air temperature") != std::string::npos) return t.oatC;
    if (s.find("fuel tank center quantity") != std::string::npos) return t.fuelCtrLbs / 6.7;
    if (s.find("fuel tank left main quantity") != std::string::npos) return t.fuelLeftLbs / 6.7;
    if (s.find("fuel tank right main quantity") != std::string::npos) return t.fuelRightLbs / 6.7;
    if (s.find("fuel total quantity weight") != std::string::npos) return t.fuelCtrLbs + t.fuelLeftLbs + t.fuelRightLbs;
    if (s.find("brake parking") != std::string::npos) return t.brakesOn ? 1.0 : 0.0;
    if (s.find("light panel") != std::string::npos) return t.panelLightsOn ? 1.0 : 0.0;
    if (s.find("gps drives nav1") != std::string::npos) return t.navGpsMode ? 1.0 : 0.0;
    if (s.find("local time") != std::string::npos || s.find("zulu time") != std::string::npos) return t.timeSec;
    if (s.find("general eng throttle") != std::string::npos) return t.throttle * 100.0;
    return 0.0;
}

// Lightweight FSX RPN expression evaluator
inline double eval_rpn(const std::string& expr, const FSX_AceTelemetry& t) {
    if (expr.empty()) return 0.0;
    double st[64] = {};
    int sp = 0;
    double regs[10] = {};
    auto push = [&](double v) { if (sp < 64) st[sp++] = v; };
    auto pop  = [&]() -> double { return (sp > 0) ? st[--sp] : 0.0; };

    const size_t n = expr.size();
    size_t i = 0;
    const double kPi = 3.14159265358979323846;

    while (i < n) {
        while (i < n && isspace(static_cast<unsigned char>(expr[i]))) ++i;
        if (i >= n) break;
        if (expr[i] == '(') {
            size_t j = i + 1;
            int depth = 1;
            while (j < n && depth > 0) {
                if (expr[j] == '(') ++depth;
                else if (expr[j] == ')') --depth;
                ++j;
            }
            std::string inner = expr.substr(i + 1, (j > i + 1 ? j - i - 2 : 0));
            i = j;
            std::string il = to_lower(trim(inner));
            if (il.size() >= 2 && il[0] == 'a' && il[1] == ':') {
                push(eval_simvar(inner, t));
            } else if (il.size() >= 2 && il[0] == 'l' && il[1] == ':') {
                if (il.find("mfd centered") != std::string::npos) push(1.0);
                else push(0.0);
            } else if (il.size() >= 2 && (il[0] == 'g' || il[0] == 'p') && il[1] == ':') {
                push(0.0);
            } else {
                push(eval_rpn(inner, t));
            }
            continue;
        }
        if (expr[i] == '\'') {
            ++i;
            while (i < n && expr[i] != '\'') ++i;
            if (i < n) ++i;
            push(0.0);
            continue;
        }
        size_t j = i;
        while (j < n && !isspace(static_cast<unsigned char>(expr[j])) && expr[j] != '(' && expr[j] != ')') ++j;
        std::string tok = expr.substr(i, j - i);
        i = j;
        if (tok.empty()) continue;

        // Number?
        char* endp = nullptr;
        double num = strtod(tok.c_str(), &endp);
        if (endp != tok.c_str() && *endp == '\0') { push(num); continue; }

        if (tok == "+") { double b = pop(), a = pop(); push(a + b); }
        else if (tok == "-") { double b = pop(), a = pop(); push(a - b); }
        else if (tok == "*") { double b = pop(), a = pop(); push(a * b); }
        else if (tok == "/") { double b = pop(), a = pop(); push(fabs(b) > 1e-9 ? a / b : 0.0); }
        else if (tok == "%") { double b = pop(), a = pop(); push(fabs(b) > 1e-9 ? fmod(a, b) : 0.0); }
        else if (tok == "==" || tok == "=") { double b = pop(), a = pop(); push(fabs(a - b) < 1e-6 ? 1.0 : 0.0); }
        else if (tok == "!=") { double b = pop(), a = pop(); push(fabs(a - b) >= 1e-6 ? 1.0 : 0.0); }
        else if (tok == "<") { double b = pop(), a = pop(); push(a < b ? 1.0 : 0.0); }
        else if (tok == "<=") { double b = pop(), a = pop(); push(a <= b ? 1.0 : 0.0); }
        else if (tok == ">") { double b = pop(), a = pop(); push(a > b ? 1.0 : 0.0); }
        else if (tok == ">=") { double b = pop(), a = pop(); push(a >= b ? 1.0 : 0.0); }
        else if (tok == "!" || tok == "not") { push(pop() == 0.0 ? 1.0 : 0.0); }
        else if (tok == "&&" || tok == "and") { double b = pop(), a = pop(); push((a != 0.0 && b != 0.0) ? 1.0 : 0.0); }
        else if (tok == "||" || tok == "or") { double b = pop(), a = pop(); push((a != 0.0 || b != 0.0) ? 1.0 : 0.0); }
        else if (tok == "/-/") { push(-pop()); }
        else if (tok == "abs") { push(fabs(pop())); }
        else if (tok == "near") { push(floor(pop() + 0.5)); }
        else if (tok == "flr") { push(floor(pop())); }
        else if (tok == "ceil") { push(ceil(pop())); }
        else if (tok == "int") { push(trunc(pop())); }
        else if (tok == "min") { double b = pop(), a = pop(); push(a < b ? a : b); }
        else if (tok == "max") { double b = pop(), a = pop(); push(a > b ? a : b); }
        else if (tok == "rng") { double hi = pop(), lo = pop(), v = pop(); push((v >= lo && v <= hi) ? 1.0 : 0.0); }
        else if (tok == "dgrd") { push(pop() * kPi / 180.0); }
        else if (tok == "rddg") { push(pop() * 180.0 / kPi); }
        else if (tok == "sin") { push(sin(pop())); }
        else if (tok == "cos") { push(cos(pop())); }
        else if (tok == "sqrt") { double v = pop(); push(v > 0.0 ? sqrt(v) : 0.0); }
        else if (tok == "dup") { if (sp > 0) push(st[sp - 1]); }
        else if (tok == "pop") { pop(); }
        else if (tok == "swap") { if (sp >= 2) std::swap(st[sp - 1], st[sp - 2]); }
        else if (tok == "dnor") { double v = fmod(pop(), 360.0); if (v < 0.0) v += 360.0; push(v); }
        else if (tok.size() == 3 && tok[0] == 's' && tok[1] == 'p' && isdigit(static_cast<unsigned char>(tok[2]))) {
            regs[tok[2] - '0'] = pop();
        } else if (tok.size() == 2 && tok[0] == 'l' && isdigit(static_cast<unsigned char>(tok[1]))) {
            push(regs[tok[1] - '0']);
        } else if (tok == "if{") {
            // Skip block if top of stack is false; track result for matching els{
            double cond = pop();
            regs[9] = cond;
            if (cond == 0.0) {
                int depth = 1;
                while (i < n && depth > 0) {
                    if (expr[i] == '{') ++depth;
                    else if (expr[i] == '}') --depth;
                    ++i;
                }
            }
        } else if (tok == "els{") {
            if (regs[9] != 0.0) {
                int depth = 1;
                while (i < n && depth > 0) {
                    if (expr[i] == '{') ++depth;
                    else if (expr[i] == '}') --depth;
                    ++i;
                }
            }
        }
    }
    return (sp > 0) ? st[sp - 1] : 0.0;
}

// Evaluate FSX <GaugeString> including %((expr))%!03d! and %{if}...%{else}...%{end}
inline std::string format_gauge_string(const std::string& fmt, const FSX_AceTelemetry& t) {
    std::string out;
    size_t i = 0, n = fmt.size();
    double lastVal = 0.0;
    // Conditional branch stack: 0 = emitting, 1 = skipping until else/end, 2 = already emitted then-branch (skip else)
    int condStack[16] = {};
    int condTop = 0;
    auto isEmitting = [&]() -> bool {
        for (int k = 0; k < condTop; ++k) {
            if (condStack[k] != 0) return false;
        }
        return true;
    };
    while (i < n) {
        if (fmt[i] == '%' && i + 1 < n) {
            if (fmt[i + 1] == '%') {
                if (isEmitting()) out.push_back('%');
                i += 2; continue;
            }
            if (fmt[i + 1] == '{') {
                size_t closeB = fmt.find('}', i + 2);
                if (closeB != std::string::npos) {
                    std::string kw = to_lower(trim(fmt.substr(i + 2, closeB - (i + 2))));
                    if (kw == "if") {
                        if (condTop < 16) condStack[condTop++] = (lastVal != 0.0) ? 0 : 1;
                    } else if (kw == "else" || kw == "els") {
                        if (condTop > 0) condStack[condTop - 1] = (condStack[condTop - 1] == 1) ? 0 : 2;
                    } else if (kw == "end") {
                        if (condTop > 0) --condTop;
                    }
                    i = closeB + 1;
                    continue;
                }
            }
            if (fmt[i + 1] == '(') {
                size_t j = i + 2;
                int depth = 1;
                while (j < n && depth > 0) {
                    if (fmt[j] == '(') ++depth;
                    else if (fmt[j] == ')') --depth;
                    ++j;
                }
                if (isEmitting()) {
                    std::string expr = fmt.substr(i + 2, (j > i + 2 ? j - i - 3 : 0));
                    lastVal = eval_rpn(expr, t);
                }
                i = j;
                continue;
            }
            if (fmt[i + 1] == '!') {
                size_t endB = fmt.find('!', i + 2);
                if (endB != std::string::npos) {
                    if (isEmitting()) {
                        std::string spec = fmt.substr(i + 2, endB - (i + 2));
                        char buf[64] = {};
                        if (!spec.empty()) {
                            char cfmt[32] = {};
                            _snprintf_s(cfmt, sizeof(cfmt), _TRUNCATE, "%%%s", spec.c_str());
                            char last = spec.back();
                            if (last == 'd' || last == 'i' || last == 'u' || last == 'x' || last == 'X') {
                                _snprintf_s(buf, sizeof(buf), _TRUNCATE, cfmt, static_cast<int>(floor(lastVal + 0.5)));
                            } else if (last == 'f' || last == 'F' || last == 'e' || last == 'g') {
                                _snprintf_s(buf, sizeof(buf), _TRUNCATE, cfmt, lastVal);
                            }
                        }
                        out += buf;
                    }
                    i = endB + 1;
                    continue;
                }
            }
        }
        if (isEmitting()) out.push_back(fmt[i]);
        ++i;
    }
    return out;
}

// Compact 5x7 ASCII bitmap font (32..95)
inline const uint8_t* glyph5x7(char c) {
    static const uint8_t kBlank[7] = {0,0,0,0,0,0,0};
    static const uint8_t kDigits[10][7] = {
        {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, // 0
        {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, // 1
        {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, // 2
        {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E}, // 3
        {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, // 4
        {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, // 5
        {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, // 6
        {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, // 7
        {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, // 8
        {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}, // 9
    };
    static const uint8_t kAlpha[26][7] = {
        {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}, // A
        {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, // B
        {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}, // C
        {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}, // D
        {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, // E
        {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}, // F
        {0x0E,0x11,0x10,0x17,0x11,0x11,0x0E}, // G
        {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, // H
        {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}, // I
        {0x07,0x02,0x02,0x02,0x02,0x12,0x0C}, // J
        {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, // K
        {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, // L
        {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}, // M
        {0x11,0x19,0x15,0x13,0x11,0x11,0x11}, // N
        {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, // O
        {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, // P
        {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, // Q
        {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, // R
        {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, // S
        {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, // T
        {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, // U
        {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, // V
        {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, // W
        {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, // X
        {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, // Y
        {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}, // Z
    };
    static const uint8_t kDot[7]   = {0,0,0,0,0,0x0C,0x0C};
    static const uint8_t kMinus[7] = {0,0,0,0x1F,0,0,0};
    static const uint8_t kPlus[7]  = {0,0x04,0x04,0x1F,0x04,0x04,0};
    static const uint8_t kColon[7] = {0,0x0C,0x0C,0,0x0C,0x0C,0};
    static const uint8_t kSlash[7] = {0x01,0x02,0x02,0x04,0x08,0x08,0x10};
    if (c >= '0' && c <= '9') return kDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kAlpha[c - 'A'];
    if (c >= 'a' && c <= 'z') return kAlpha[c - 'a'];
    if (c == '.') return kDot;
    if (c == '-') return kMinus;
    if (c == '+') return kPlus;
    if (c == ':') return kColon;
    if (c == '/') return kSlash;
    return kBlank;
}

} // namespace fsx_ace_detail

struct FSX_AceTex {
    ID3D11ShaderResourceView* srv = nullptr;
    int w = 0, h = 0;
};

struct FSX_AceNonlinPt {
    float val = 0.0f;
    float px = 0.0f, py = 0.0f;
    float deg = 0.0f;
    bool hasDeg = false;
};

struct FSX_AceSelectCase {
    double resultVal = 0.0;
    std::string imageName;
    float axisX = 0.0f, axisY = 0.0f;
    bool hasAxis = false;
    bool transparent = true;
};

struct FSX_AceElement {
    float x = 0.0f, y = 0.0f;
    std::string visibilityExpr;

    // Image
    std::string imageName;
    float axisX = 0.0f, axisY = 0.0f;
    bool hasAxis = false;
    bool transparent = true;

    // Optional mask image
    std::string maskName;
    float maskAxisX = 0.0f, maskAxisY = 0.0f;

    // Shift
    bool hasShift = false;
    float shiftScaleX = 0.0f, shiftScaleY = 0.0f;
    float shiftMin = -1e9f, shiftMax = 1e9f;
    std::string shiftExpr;
    std::vector<FSX_AceNonlinPt> shiftTable;

    // Rotation
    bool hasRot = false;
    float rotMin = -1e9f, rotMax = 1e9f;
    std::string rotExpr;
    std::vector<FSX_AceNonlinPt> rotTable;
    float pointsToDeg = 0.0f; // NORTH = 0, EAST = 90, etc.

    // Select
    bool hasSelect = false;
    std::string selectExpr;
    std::vector<FSX_AceSelectCase> cases;

    // GaugeText
    bool hasText = false;
    float textW = 60.0f, textH = 16.0f;
    float fontHeight = 14.0f;
    uint32_t fontColor = 0xFFFFFFFFu;
    int hAlign = 0; // 0 = LEFT, 1 = CENTER, 2 = RIGHT
    std::string fontFace;
    bool bold = false;
    std::string gaugeString;

    // CustomDraw (fs9gps:map / ND / MFD / GPS)
    bool hasCustomDraw = false;
    std::string customDrawName;
    float customW = 180.0f, customH = 180.0f;
    bool layerTerrain = true;
    bool layerFlightPlan = true;
    bool layerAirports = true;
    bool layerTraffic = true;

    std::vector<FSX_AceElement> children;
};

struct FSX_AceGauge {
    std::string name;
    float sizeW = 256.0f, sizeH = 256.0f;
    std::string bgImage;
    bool bgTransparent = true;
    std::vector<FSX_AceElement> elements;
    bool loaded = false;
};

class FsxAceXmlRenderer {
public:
    void release() {
        for (auto& kv : m_texCache) {
            if (kv.second.srv) kv.second.srv->Release();
        }
        m_texCache.clear();
        for (auto& kv : m_textCache) {
            if (kv.second.srv) kv.second.srv->Release();
        }
        m_textCache.clear();
        for (const auto& fp : m_loadedFonts) {
            RemoveFontResourceExA(fp.c_str(), FR_PRIVATE, nullptr);
        }
        m_loadedFonts.clear();
        m_fontsLoaded = false;
        if (m_textDc) { DeleteDC(m_textDc); m_textDc = nullptr; }
        if (m_vs) { m_vs->Release(); m_vs = nullptr; }
        if (m_ps) { m_ps->Release(); m_ps = nullptr; }
        if (m_layout) { m_layout->Release(); m_layout = nullptr; }
        if (m_vb) { m_vb->Release(); m_vb = nullptr; }
        if (m_samp) { m_samp->Release(); m_samp = nullptr; }
        if (m_whiteSrv) { m_whiteSrv->Release(); m_whiteSrv = nullptr; }
        m_gauges.clear();
    }

    void setCabDir(const char* dir) { m_cabDir = dir ? dir : ""; }

    void loadFsxFonts(const char* fsxRoot) {
        if (m_fontsLoaded || !fsxRoot || !fsxRoot[0]) return;
        m_fontsLoaded = true;
        char pattern[MAX_PATH] = {};
        _snprintf_s(pattern, sizeof(pattern), _TRUNCATE, "%s\\Fonts\\*", fsxRoot);
        WIN32_FIND_DATAA fd = {};
        HANDLE h = FindFirstFileA(pattern, &fd);
        if (h == INVALID_HANDLE_VALUE) return;
        do {
            if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
            std::string nm = fd.cFileName;
            std::string nl = fsx_ace_detail::to_lower(nm);
            if (nl.size() >= 4 && (nl.compare(nl.size() - 4, 4, ".ttf") == 0 ||
                                   nl.compare(nl.size() - 4, 4, ".ttc") == 0 ||
                                   nl.compare(nl.size() - 4, 4, ".fon") == 0)) {
                char full[MAX_PATH] = {};
                _snprintf_s(full, sizeof(full), _TRUNCATE, "%s\\Fonts\\%s", fsxRoot, fd.cFileName);
                if (AddFontResourceExA(full, FR_PRIVATE, nullptr) > 0) {
                    m_loadedFonts.emplace_back(full);
                }
            }
        } while (FindNextFileA(h, &fd));
        FindClose(h);
    }

    bool loadGauge(const char* xmlFilename, FSX_AceGauge& out) {
        if (m_cabDir.empty() || !xmlFilename) return false;
        std::string path = m_cabDir + "\\" + xmlFilename;
        FILE* f = nullptr;
        if (fopen_s(&f, path.c_str(), "rb") != 0 || !f) return false;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || sz > 2 * 1024 * 1024) { fclose(f); return false; }
        std::vector<char> buf(static_cast<size_t>(sz) + 1, 0);
        fread(buf.data(), 1, static_cast<size_t>(sz), f);
        fclose(f);

        fsx_ace_detail::XmlNode root;
        if (!fsx_ace_detail::parse_xml(buf.data(), static_cast<size_t>(sz), root)) return false;
        const auto* gNode = root.find("SimGauge.Gauge");
        if (!gNode) gNode = &root;

        out = FSX_AceGauge{};
        out.name = xmlFilename;
        if (const auto* szN = gNode->find("Size")) fsx_ace_detail::parse_pair(szN->text, out.sizeW, out.sizeH);
        if (const auto* imN = gNode->find("Image")) {
            out.bgImage = imN->attr("Name");
            if (const auto* tr = imN->find("Transparent")) out.bgTransparent = (_stricmp(tr->text.c_str(), "True") == 0);
        }
        for (const auto& ch : gNode->children) {
            if (_stricmp(ch.tag.c_str(), "Element") == 0) {
                FSX_AceElement el;
                parseElement(ch, el);
                out.elements.push_back(std::move(el));
            }
        }
        out.loaded = true;
        return true;
    }

    const FSX_AceGauge* getOrLoadGauge(const char* xmlFilename) {
        std::string key = fsx_ace_detail::to_lower(xmlFilename ? xmlFilename : "");
        auto it = m_gauges.find(key);
        if (it != m_gauges.end()) return it->second.loaded ? &it->second : nullptr;
        FSX_AceGauge g;
        bool ok = loadGauge(xmlFilename, g);
        auto res = m_gauges.emplace(key, std::move(g));
        return ok ? &res.first->second : nullptr;
    }

    void renderGauge(ID3D11Device* dev, ID3D11DeviceContext* ctx,
                     const FSX_AceGauge& g, const FSX_AceTelemetry& tel,
                     float dstX, float dstY, float dstW, float dstH,
                     float rtW, float rtH) {
        if (!dev || !ctx || !g.loaded || g.sizeW <= 0.0f || g.sizeH <= 0.0f) return;
        ensureResources(dev);
        if (!m_vs || !m_ps || !m_layout || !m_vb || !m_samp || !m_whiteSrv) return;

        m_rtW = rtW; m_rtH = rtH;
        m_curDstX = dstX; m_curDstY = dstY;
        m_curScaleX = dstW / g.sizeW;
        m_curScaleY = dstH / g.sizeH;

        ctx->IASetInputLayout(m_layout);
        ctx->VSSetShader(m_vs, nullptr, 0);
        ctx->PSSetShader(m_ps, nullptr, 0);
        ctx->PSSetSamplers(0, 1, &m_samp);
        ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

        if (!g.bgImage.empty()) {
            const FSX_AceTex* tx = getTex(dev, ctx, g.bgImage);
            if (tx && tx->srv) {
                drawQuad(ctx, tx->srv, nullptr, 0.0f, 0.0f, static_cast<float>(tx->w), static_cast<float>(tx->h),
                         0.0f, 0.0f, 0.0f, g.bgTransparent, 0xFFFFFFFFu,
                         0.0f, 0.0f, 1.0f, 1.0f);
            }
        }
        for (const auto& el : g.elements) {
            renderElement(dev, ctx, el, tel, 0.0f, 0.0f);
        }
    }

private:
    struct AceVert {
        float x, y;
        float u, v;
        float mu, mv;
        float r, g, b, a;
        float flags; // bit0: transparent black key, bit1: use mask
    };

    std::string m_cabDir;
    std::unordered_map<std::string, FSX_AceTex> m_texCache;
    std::unordered_map<std::string, FSX_AceTex> m_textCache;
    std::unordered_map<std::string, FSX_AceGauge> m_gauges;
    std::vector<std::string> m_loadedFonts;
    bool m_fontsLoaded = false;
    HDC m_textDc = nullptr;
    ID3D11VertexShader* m_vs = nullptr;
    ID3D11PixelShader* m_ps = nullptr;
    ID3D11InputLayout* m_layout = nullptr;
    ID3D11Buffer* m_vb = nullptr;
    ID3D11SamplerState* m_samp = nullptr;
    ID3D11ShaderResourceView* m_whiteSrv = nullptr;
    float m_rtW = 1024.0f, m_rtH = 1024.0f;
    float m_curDstX = 0.0f, m_curDstY = 0.0f;
    float m_curScaleX = 1.0f, m_curScaleY = 1.0f;

    void parseElement(const fsx_ace_detail::XmlNode& n, FSX_AceElement& out) {
        if (const auto* fp = n.find("FloatPosition")) fsx_ace_detail::parse_pair(fp->text, out.x, out.y);
        if (const auto* vis = n.find("Visibility")) out.visibilityExpr = vis->text;
        if (const auto* im = n.find("Image")) {
            out.imageName = im->attr("Name");
            if (const auto* ax = im->find("Axis")) { out.hasAxis = fsx_ace_detail::parse_pair(ax->text, out.axisX, out.axisY); }
            if (const auto* tr = im->find("Transparent")) out.transparent = (_stricmp(tr->text.c_str(), "True") == 0);
        }
        if (const auto* mk = n.find("MaskImage")) {
            out.maskName = mk->attr("Name");
            if (const auto* ax = mk->find("Axis")) fsx_ace_detail::parse_pair(ax->text, out.maskAxisX, out.maskAxisY);
        }
        if (const auto* sh = n.find("Shift")) {
            out.hasShift = true;
            if (const auto* sc = sh->find("Scale")) fsx_ace_detail::parse_pair(sc->text, out.shiftScaleX, out.shiftScaleY);
            if (const auto* ex = sh->find("Expression")) {
                if (const auto* mn = ex->find("Minimum")) out.shiftMin = strtof(mn->text.c_str(), nullptr);
                if (const auto* mx = ex->find("Maximum")) out.shiftMax = strtof(mx->text.c_str(), nullptr);
                if (const auto* sr = ex->find("Script")) out.shiftExpr = sr->text;
            }
            if (const auto* nt = sh->find("NonlinearityTable")) {
                for (const auto& e : nt->children) {
                    if (_stricmp(e.tag.c_str(), "NonlinearityEntry") == 0) {
                        FSX_AceNonlinPt pt;
                        if (const auto* ev = e.find("ExpressionResult")) pt.val = strtof(ev->text.c_str(), nullptr);
                        if (const auto* fp2 = e.find("FloatPosition")) fsx_ace_detail::parse_pair(fp2->text, pt.px, pt.py);
                        out.shiftTable.push_back(pt);
                    }
                }
            }
        }
        if (const auto* rt = n.find("Rotation")) {
            out.hasRot = true;
            if (const auto* pt = rt->find("PointsTo")) {
                std::string ptl = fsx_ace_detail::to_lower(pt->text);
                if (ptl == "east") out.pointsToDeg = 90.0f;
                else if (ptl == "south") out.pointsToDeg = 180.0f;
                else if (ptl == "west") out.pointsToDeg = 270.0f;
            }
            if (const auto* ex = rt->find("Expression")) {
                if (const auto* mn = ex->find("Minimum")) out.rotMin = strtof(mn->text.c_str(), nullptr);
                if (const auto* mx = ex->find("Maximum")) out.rotMax = strtof(mx->text.c_str(), nullptr);
                if (const auto* sr = ex->find("Script")) out.rotExpr = sr->text;
            }
            if (const auto* nt = rt->find("NonlinearityTable")) {
                for (const auto& e : nt->children) {
                    if (_stricmp(e.tag.c_str(), "NonlinearityEntry") == 0) {
                        FSX_AceNonlinPt pt;
                        if (const auto* ev = e.find("ExpressionResult")) pt.val = strtof(ev->text.c_str(), nullptr);
                        if (const auto* dp = e.find("DegreesPointsTo")) { pt.deg = strtof(dp->text.c_str(), nullptr); pt.hasDeg = true; }
                        if (const auto* fp2 = e.find("FloatPosition")) fsx_ace_detail::parse_pair(fp2->text, pt.px, pt.py);
                        out.rotTable.push_back(pt);
                    }
                }
            }
        }
        if (const auto* sl = n.find("Select")) {
            out.hasSelect = true;
            if (const auto* ex = sl->find("Expression")) {
                if (const auto* sr = ex->find("Script")) out.selectExpr = sr->text;
            }
            for (const auto& c : sl->children) {
                if (_stricmp(c.tag.c_str(), "Case") == 0) {
                    FSX_AceSelectCase sc;
                    if (const auto* ev = c.find("ExpressionResult")) sc.resultVal = strtod(ev->text.c_str(), nullptr);
                    if (const auto* im = c.find("Image")) {
                        sc.imageName = im->attr("Name");
                        if (const auto* ax = im->find("Axis")) sc.hasAxis = fsx_ace_detail::parse_pair(ax->text, sc.axisX, sc.axisY);
                        if (const auto* tr = im->find("Transparent")) sc.transparent = (_stricmp(tr->text.c_str(), "True") == 0);
                    }
                    out.cases.push_back(std::move(sc));
                }
            }
        }
        if (const auto* gt = n.find("GaugeText")) {
            out.hasText = true;
            if (const auto* sz = gt->find("Size")) fsx_ace_detail::parse_pair(sz->text, out.textW, out.textH);
            if (const auto* fh = gt->find("FontHeight")) out.fontHeight = strtof(fh->text.c_str(), nullptr);
            if (const auto* fc = gt->find("FontColor")) out.fontColor = fsx_ace_detail::parse_hex_color(fc->text);
            if (const auto* ha = gt->find("HorizontalAlign")) {
                std::string hal = fsx_ace_detail::to_lower(ha->text);
                out.hAlign = (hal == "center") ? 1 : (hal == "right" ? 2 : 0);
            }
            if (const auto* ff = gt->find("FontFace")) out.fontFace = fsx_ace_detail::trim(ff->text);
            if (const auto* bd = gt->find("Bold")) out.bold = (_stricmp(bd->text.c_str(), "True") == 0);
            if (const auto* gs = gt->find("GaugeString")) out.gaugeString = gs->text;
        }
        if (const auto* cd = n.find("CustomDraw")) {
            out.hasCustomDraw = true;
            out.customDrawName = fsx_ace_detail::to_lower(cd->attr("Name"));
            if (const auto* sz = cd->find("Size")) fsx_ace_detail::parse_pair(sz->text, out.customW, out.customH);
            if (const auto* lt = cd->find("LayerTerrain")) out.layerTerrain = (lt->text.find('0') == std::string::npos);
            if (const auto* lf = cd->find("LayerFlightPlan")) out.layerFlightPlan = (lf->text.find('0') == std::string::npos);
            if (const auto* la = cd->find("LayerAirports")) out.layerAirports = (la->text.find('0') == std::string::npos);
            if (const auto* tr = cd->find("LayerTraffic")) out.layerTraffic = (tr->text.find('0') == std::string::npos);
        }
        for (const auto& ch : n.children) {
            if (_stricmp(ch.tag.c_str(), "Element") == 0) {
                FSX_AceElement ce;
                parseElement(ch, ce);
                out.children.push_back(std::move(ce));
            }
        }
    }

    void renderElement(ID3D11Device* dev, ID3D11DeviceContext* ctx,
                       const FSX_AceElement& el, const FSX_AceTelemetry& tel,
                       float parentX, float parentY) {
        if (!el.visibilityExpr.empty()) {
            if (fsx_ace_detail::eval_rpn(el.visibilityExpr, tel) == 0.0) return;
        }
        float gx = parentX + el.x;
        float gy = parentY + el.y;
        float sx = 0.0f, sy = 0.0f;
        if (el.hasShift && !el.shiftExpr.empty()) {
            float v = static_cast<float>(fsx_ace_detail::eval_rpn(el.shiftExpr, tel));
            if (v < el.shiftMin) v = el.shiftMin;
            if (v > el.shiftMax) v = el.shiftMax;
            if (!el.shiftTable.empty()) {
                auto tbl = el.shiftTable;
                std::sort(tbl.begin(), tbl.end(), [](const auto& a, const auto& b) { return a.val < b.val; });
                if (v <= tbl.front().val) { sx = tbl.front().px; sy = tbl.front().py; }
                else if (v >= tbl.back().val) { sx = tbl.back().px; sy = tbl.back().py; }
                else {
                    for (size_t i = 0; i + 1 < tbl.size(); ++i) {
                        if (v >= tbl[i].val && v <= tbl[i + 1].val) {
                            float dv = tbl[i + 1].val - tbl[i].val;
                            float t = (fabsf(dv) > 1e-6f) ? (v - tbl[i].val) / dv : 0.0f;
                            sx = tbl[i].px + t * (tbl[i + 1].px - tbl[i].px);
                            sy = tbl[i].py + t * (tbl[i + 1].py - tbl[i].py);
                            break;
                        }
                    }
                }
            } else {
                sx = v * el.shiftScaleX;
                sy = v * el.shiftScaleY;
            }
        }
        float rotRad = 0.0f;
        if (el.hasRot && !el.rotExpr.empty()) {
            float v = static_cast<float>(fsx_ace_detail::eval_rpn(el.rotExpr, tel));
            if (v < el.rotMin) v = el.rotMin;
            if (v > el.rotMax) v = el.rotMax;
            if (!el.rotTable.empty()) {
                auto tbl = el.rotTable;
                std::sort(tbl.begin(), tbl.end(), [](const auto& a, const auto& b) { return a.val < b.val; });
                float deg = el.pointsToDeg;
                auto ptDeg = [&](const FSX_AceNonlinPt& p) { return p.hasDeg ? p.deg : (atan2f(p.px, -p.py) * 57.2957795f); };
                if (v <= tbl.front().val) deg = ptDeg(tbl.front());
                else if (v >= tbl.back().val) deg = ptDeg(tbl.back());
                else {
                    for (size_t i = 0; i + 1 < tbl.size(); ++i) {
                        if (v >= tbl[i].val && v <= tbl[i + 1].val) {
                            float dv = tbl[i + 1].val - tbl[i].val;
                            float t = (fabsf(dv) > 1e-6f) ? (v - tbl[i].val) / dv : 0.0f;
                            float d0 = ptDeg(tbl[i]), d1 = ptDeg(tbl[i + 1]);
                            deg = d0 + t * (d1 - d0);
                            break;
                        }
                    }
                }
                rotRad = (deg - el.pointsToDeg) * (3.14159265f / 180.0f);
            } else {
                rotRad = v;
            }
        }

        // Resolve image (static or <Select>)
        std::string drawImg = el.imageName;
        float ax = el.axisX, ay = el.axisY;
        bool hasAx = el.hasAxis;
        bool transp = el.transparent;
        if (el.hasSelect && !el.cases.empty()) {
            double sv = fsx_ace_detail::eval_rpn(el.selectExpr, tel);
            for (const auto& c : el.cases) {
                if (fabs(sv - c.resultVal) < 0.5) {
                    drawImg = c.imageName;
                    if (c.hasAxis) { ax = c.axisX; ay = c.axisY; hasAx = true; }
                    transp = c.transparent;
                    break;
                }
            }
        }
        if (!drawImg.empty()) {
            const FSX_AceTex* tx = getTex(dev, ctx, drawImg);
            if (tx && tx->srv) {
                const FSX_AceTex* mk = el.maskName.empty() ? nullptr : getTex(dev, ctx, el.maskName);
                float dx = gx + sx - (hasAx ? ax : 0.0f);
                float dy = gy + sy - (hasAx ? ay : 0.0f);
                float pivX = gx + sx;
                float pivY = gy + sy;
                if (mk && mk->srv) {
                    // FSX MaskImage top-left sits at FloatPosition (gx, gy); strip's Axis anchors at mask center (gx + maskAxis)
                    float mx0 = gx;
                    float my0 = gy;
                    float mx1 = mx0 + static_cast<float>(mk->w);
                    float my1 = my0 + static_cast<float>(mk->h);
                    float anchorX = gx + el.maskAxisX;
                    float anchorY = gy + el.maskAxisY;
                    float mDx = anchorX + sx - (hasAx ? ax : 0.0f);
                    float mDy = anchorY + sy - (hasAx ? ay : 0.0f);
                    drawQuad(ctx, tx->srv, mk->srv, mDx, mDy, static_cast<float>(tx->w), static_cast<float>(tx->h),
                             anchorX + sx, anchorY + sy, rotRad, transp, 0xFFFFFFFFu,
                             mx0, my0, mx1, my1);
                } else {
                    drawQuad(ctx, tx->srv, nullptr, dx, dy, static_cast<float>(tx->w), static_cast<float>(tx->h),
                             pivX, pivY, rotRad, transp, 0xFFFFFFFFu,
                             0.0f, 0.0f, 1.0f, 1.0f);
                }
            }
        }
        if (el.hasText && !el.gaugeString.empty()) {
            std::string str = fsx_ace_detail::format_gauge_string(el.gaugeString, tel);
            if (!str.empty()) drawText(dev, ctx, gx, gy, el.textW, el.textH, el.fontHeight, el.fontFace, el.bold, el.fontColor, el.hAlign, str);
        }
        if (el.hasCustomDraw) {
            drawFs9GpsMap(ctx, gx, gy, el.customW, el.customH, tel,
                          el.layerTerrain, el.layerFlightPlan, el.layerAirports, el.layerTraffic);
        }
        for (const auto& ch : el.children) {
            renderElement(dev, ctx, ch, tel, gx + sx, gy + sy);
        }
    }

    void drawQuad(ID3D11DeviceContext* ctx, ID3D11ShaderResourceView* srv, ID3D11ShaderResourceView* maskSrv,
                  float x, float y, float w, float h, float pivX, float pivY, float rotRad,
                  bool blackKey, uint32_t color, float mx0, float my0, float mx1, float my1) {
        auto toNdcX = [&](float px) { return ((m_curDstX + px * m_curScaleX) / m_rtW) * 2.0f - 1.0f; };
        auto toNdcY = [&](float py) { return 1.0f - ((m_curDstY + py * m_curScaleY) / m_rtH) * 2.0f; };
        float cs = cosf(rotRad), sn = sinf(rotRad);
        auto rot = [&](float px, float py, float& ox, float& oy) {
            float dx = px - pivX, dy = py - pivY;
            ox = pivX + dx * cs - dy * sn;
            oy = pivY + dx * sn + dy * cs;
        };
        float p0x, p0y, p1x, p1y, p2x, p2y, p3x, p3y;
        rot(x, y, p0x, p0y);
        rot(x + w, y, p1x, p1y);
        rot(x + w, y + h, p2x, p2y);
        rot(x, y + h, p3x, p3y);

        float mw = (mx1 - mx0); if (fabsf(mw) < 1e-3f) mw = 1.0f;
        float mh = (my1 - my0); if (fabsf(mh) < 1e-3f) mh = 1.0f;
        float r = ((color >> 16) & 0xFF) / 255.0f;
        float g = ((color >> 8) & 0xFF) / 255.0f;
        float b = (color & 0xFF) / 255.0f;
        float a = ((color >> 24) & 0xFF) / 255.0f;
        float flags = (blackKey ? 1.0f : 0.0f) + (maskSrv ? 2.0f : 0.0f);

        AceVert v[6] = {
            {toNdcX(p0x), toNdcY(p0y), 0, 0, (p0x - mx0) / mw, (p0y - my0) / mh, r, g, b, a, flags},
            {toNdcX(p1x), toNdcY(p1y), 1, 0, (p1x - mx0) / mw, (p1y - my0) / mh, r, g, b, a, flags},
            {toNdcX(p2x), toNdcY(p2y), 1, 1, (p2x - mx0) / mw, (p2y - my0) / mh, r, g, b, a, flags},
            {toNdcX(p0x), toNdcY(p0y), 0, 0, (p0x - mx0) / mw, (p0y - my0) / mh, r, g, b, a, flags},
            {toNdcX(p2x), toNdcY(p2y), 1, 1, (p2x - mx0) / mw, (p2y - my0) / mh, r, g, b, a, flags},
            {toNdcX(p3x), toNdcY(p3y), 0, 1, (p3x - mx0) / mw, (p3y - my0) / mh, r, g, b, a, flags},
        };
        D3D11_MAPPED_SUBRESOURCE m = {};
        if (SUCCEEDED(ctx->Map(m_vb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            memcpy(m.pData, v, sizeof(v));
            ctx->Unmap(m_vb, 0);
            UINT stride = sizeof(AceVert), off = 0;
            ID3D11ShaderResourceView* srvs[2] = {srv, maskSrv ? maskSrv : m_whiteSrv};
            ctx->PSSetShaderResources(0, 2, srvs);
            ctx->IASetVertexBuffers(0, 1, &m_vb, &stride, &off);
            ctx->Draw(6, 0);
        }
    }

    void drawSolidLine(ID3D11DeviceContext* ctx, float x0, float y0, float x1, float y1, float thick, uint32_t color) {
        float dx = x1 - x0, dy = y1 - y0;
        float len = sqrtf(dx * dx + dy * dy);
        if (len < 0.25f) return;
        float rot = atan2f(dy, dx);
        drawQuad(ctx, m_whiteSrv, nullptr, x0, y0 - thick * 0.5f, len, thick, x0, y0, rot, false, color, 0, 0, 1, 1);
    }

    // Native vector rendering for <CustomDraw Name="fs9gps:map"> / ND / MFD / GPS displays.
    void drawFs9GpsMap(ID3D11DeviceContext* ctx, float x, float y, float w, float h,
                       const FSX_AceTelemetry& tel,
                       bool layerTerrain, bool layerFlightPlan, bool layerAirports, bool layerTraffic) {
        if (!m_whiteSrv || w < 16.0f || h < 16.0f) return;
        // Dark radar/map background
        drawQuad(ctx, m_whiteSrv, nullptr, x, y, w, h, x, y, 0.0f, false, 0xFF060B12u, 0, 0, 1, 1);
        float cx = x + w * 0.5f;
        float cy = y + h * 0.58f;
        float R = (std::min)(w, h) * 0.42f;

        // Subtle terrain elevation contour patches (heading-up rotation)
        float hdgRad = static_cast<float>(tel.headingDeg) * 0.01745329f;
        if (layerTerrain) {
            for (int i = 0; i < 6; ++i) {
                float ang = static_cast<float>(i) * 1.047f - hdgRad + 0.35f;
                float dist = R * (0.35f + 0.10f * static_cast<float>(i % 3));
                float px = cx + sinf(ang) * dist;
                float py = cy - cosf(ang) * dist;
                float sz = R * (0.14f + 0.04f * static_cast<float>(i % 2));
                uint32_t col = (i % 3 == 0) ? 0x664D3E1Cu : 0x5522552Au;
                drawQuad(ctx, m_whiteSrv, nullptr, px - sz * 0.5f, py - sz * 0.4f, sz, sz * 0.8f, px, py, -hdgRad, false, col, 0, 0, 1, 1);
            }
        }

        // Range rings + compass ticks
        for (int ring = 1; ring <= 2; ++ring) {
            float rr = R * (static_cast<float>(ring) * 0.5f);
            constexpr int kSegs = 28;
            for (int s = 0; s < kSegs; ++s) {
                float a0 = static_cast<float>(s) * (6.2831853f / kSegs);
                float a1 = static_cast<float>(s + 1) * (6.2831853f / kSegs);
                drawSolidLine(ctx, cx + cosf(a0) * rr, cy + sinf(a0) * rr,
                              cx + cosf(a1) * rr, cy + sinf(a1) * rr, 1.0f, 0x99607080u);
            }
        }
        for (int t = 0; t < 12; ++t) {
            float a = static_cast<float>(t) * (6.2831853f / 12.0f) - hdgRad;
            drawSolidLine(ctx, cx + sinf(a) * (R * 0.90f), cy - cosf(a) * (R * 0.90f),
                          cx + sinf(a) * R, cy - cosf(a) * R, 1.4f, 0xFFD0E0E8u);
        }

        // Heading bug line
        float bugA = (static_cast<float>(tel.headingBugDeg) - static_cast<float>(tel.headingDeg)) * 0.01745329f;
        drawSolidLine(ctx, cx, cy, cx + sinf(bugA) * R, cy - cosf(bugA) * R, 1.5f, 0xFF40E0FFu);

        // Flight-plan magenta route leg (OBS1 / active track)
        if (layerFlightPlan) {
            float crsA = (static_cast<float>(tel.obs1Deg) - static_cast<float>(tel.headingDeg)) * 0.01745329f;
            float rx0 = cx - sinf(crsA) * (R * 0.55f);
            float ry0 = cy + cosf(crsA) * (R * 0.55f);
            float rx1 = cx + sinf(crsA) * (R * 0.95f);
            float ry1 = cy - cosf(crsA) * (R * 0.95f);
            drawSolidLine(ctx, rx0, ry0, rx1, ry1, 2.2f, 0xFFFF38E8u);
            // Active waypoint star/diamond
            float wx = cx + sinf(crsA) * (R * 0.72f);
            float wy = cy - cosf(crsA) * (R * 0.72f);
            drawQuad(ctx, m_whiteSrv, nullptr, wx - 4.0f, wy - 4.0f, 8.0f, 8.0f, wx, wy, 0.7854f, false, 0xFFFF38E8u, 0, 0, 1, 1);
        }

        // Reference airport symbol & runway vector
        if (layerAirports) {
            float dmeScale = (std::min)(1.0f, static_cast<float>(tel.nav1DmeNm) / 25.0f);
            float apA = (static_cast<float>(tel.obs1Deg) - static_cast<float>(tel.headingDeg)) * 0.01745329f;
            float ax = cx + sinf(apA) * (R * 0.60f * dmeScale);
            float ay = cy - cosf(apA) * (R * 0.60f * dmeScale);
            drawQuad(ctx, m_whiteSrv, nullptr, ax - 3.5f, ay - 3.5f, 7.0f, 7.0f, ax, ay, 0.0f, false, 0xFF40D8FFu, 0, 0, 1, 1);
            drawSolidLine(ctx, ax - 6.0f, ay, ax + 6.0f, ay, 1.5f, 0xFFFFFFFFu);
        }

        // TCAS traffic diamonds (2 crisp proximate blips)
        if (layerTraffic) {
            float tA1 = 0.62f - hdgRad * 0.25f;
            float tx1 = cx + sinf(tA1) * (R * 0.48f), ty1 = cy - cosf(tA1) * (R * 0.48f);
            drawQuad(ctx, m_whiteSrv, nullptr, tx1 - 3.5f, ty1 - 3.5f, 7.0f, 7.0f, tx1, ty1, 0.7854f, false, 0xFFFFFFFFu, 0, 0, 1, 1);
            float tA2 = -1.15f - hdgRad * 0.25f;
            float tx2 = cx + sinf(tA2) * (R * 0.70f), ty2 = cy - cosf(tA2) * (R * 0.70f);
            drawQuad(ctx, m_whiteSrv, nullptr, tx2 - 4.0f, ty2 - 4.0f, 8.0f, 8.0f, tx2, ty2, 0.7854f, false, 0xFFFFB020u, 0, 0, 1, 1);
        }

        // Own-aircraft triangle symbol
        drawSolidLine(ctx, cx, cy - 8.0f, cx - 6.0f, cy + 7.0f, 1.8f, 0xFFFFFFFFu);
        drawSolidLine(ctx, cx, cy - 8.0f, cx + 6.0f, cy + 7.0f, 1.8f, 0xFFFFFFFFu);
        drawSolidLine(ctx, cx - 6.0f, cy + 7.0f, cx + 6.0f, cy + 7.0f, 1.5f, 0xFFFFFFFFu);
    }

    void drawText(ID3D11Device* dev, ID3D11DeviceContext* ctx, float x, float y, float boxW, float boxH,
                  float fontH, const std::string& fontFace, bool bold, uint32_t color, int hAlign, const std::string& text) {
        if (text.empty() || !m_whiteSrv) return;
        const int bw = (std::max)(8, (std::min)(512, static_cast<int>(std::ceil(boxW > 1.0f ? boxW : 60.0f))));
        const int bh = (std::max)(8, (std::min)(128, static_cast<int>(std::ceil(boxH > 1.0f ? boxH : fontH))));
        const int fh = (std::max)(6, (std::min)(64, static_cast<int>(std::floor(fontH > 4.0f ? fontH : 12.0f))));

        // Render via Windows GDI with privately loaded original FSX fonts (quartz.ttf, glassga.ttf, arialnb.ttf, LCD.TTF, ...)
        const char* face = fontFace.empty() ? "Arial" : fontFace.c_str();
        // Match FSX logical font names to exact installed/private TTF faces
        if (_stricmp(face, "Quartz") == 0) face = "Quartz";
        else if (_stricmp(face, "Glass Gauge") == 0) face = "Glass Gauge";
        else if (_stricmp(face, "Arial Narrow") == 0) face = "Arial Narrow";

        char keyBuf[384] = {};
        _snprintf_s(keyBuf, sizeof(keyBuf), _TRUNCATE, "%s|%d|%d|%d|%d|%d|%s",
                    face, bold ? 1 : 0, fh, bw, bh, hAlign, text.c_str());
        std::string key(keyBuf);
        auto it = m_textCache.find(key);
        FSX_AceTex* txPtr = nullptr;
        if (it != m_textCache.end()) {
            txPtr = &it->second;
        } else {
            if (m_textCache.size() >= 512) {
                for (auto& kv : m_textCache) { if (kv.second.srv) kv.second.srv->Release(); }
                m_textCache.clear();
            }
            if (!m_textDc) m_textDc = CreateCompatibleDC(nullptr);
            if (m_textDc) {
                // Supersample 2x for crisp anti-aliased rendering inside D3D11 mipmapped quads
                const int sw = bw * 2, sh = bh * 2;
                BITMAPINFO bmi = {};
                bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
                bmi.bmiHeader.biWidth = sw;
                bmi.bmiHeader.biHeight = -sh; // top-down
                bmi.bmiHeader.biPlanes = 1;
                bmi.bmiHeader.biBitCount = 32;
                bmi.bmiHeader.biCompression = BI_RGB;
                void* bits = nullptr;
                HBITMAP dib = CreateDIBSection(m_textDc, &bmi, DIB_RGB_COLORS, &bits, nullptr, 0);
                if (dib && bits) {
                    HGDIOBJ oldBmp = SelectObject(m_textDc, dib);
                    memset(bits, 0, static_cast<size_t>(sw) * sh * 4);
                    SetBkMode(m_textDc, TRANSPARENT);
                    SetTextColor(m_textDc, RGB(255, 255, 255));

                    int drawH = fh * 2;
                    HFONT font = CreateFontA(-drawH, 0, 0, 0, bold ? FW_BOLD : FW_NORMAL,
                                             FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                             OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                                             ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_DONTCARE, face);
                    HGDIOBJ oldFont = SelectObject(m_textDc, font);
                    RECT calcRc = {0, 0, 0, 0};
                    DrawTextA(m_textDc, text.c_str(), -1, &calcRc, DT_CALCRECT | DT_NOPREFIX | DT_SINGLELINE);
                    const int textW = calcRc.right - calcRc.left;
                    const int textH = calcRc.bottom - calcRc.top;
                    // Auto-fit font size down if string exceeds its <Size> box (prevents MCP/PFD clipping!)
                    float scale = 1.0f;
                    if (textW > sw - 2 && textW > 0) scale = (std::min)(scale, static_cast<float>(sw - 2) / static_cast<float>(textW));
                    if (textH > sh && textH > 0)     scale = (std::min)(scale, static_cast<float>(sh) / static_cast<float>(textH));
                    if (scale < 0.99f) {
                        SelectObject(m_textDc, oldFont);
                        DeleteObject(font);
                        int fitH = (std::max)(8, static_cast<int>(std::floor(drawH * scale)));
                        font = CreateFontA(-fitH, 0, 0, 0, bold ? FW_BOLD : FW_NORMAL,
                                           FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                           OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                                           ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_DONTCARE, face);
                        oldFont = SelectObject(m_textDc, font);
                    }
                    RECT rc = {0, 0, sw, sh};
                    UINT fmt = DT_NOPREFIX | DT_SINGLELINE | DT_VCENTER;
                    fmt |= (hAlign == 1) ? DT_CENTER : ((hAlign == 2) ? DT_RIGHT : DT_LEFT);
                    DrawTextA(m_textDc, text.c_str(), -1, &rc, fmt);
                    GdiFlush();

                    // Convert white-on-black DIB into white RGB + luminance alpha
                    uint8_t* px = static_cast<uint8_t*>(bits);
                    const size_t total = static_cast<size_t>(sw) * sh;
                    for (size_t p = 0; p < total; ++p) {
                        uint8_t a = px[p * 4 + 1]; // green channel = luminance
                        px[p * 4 + 0] = 255;
                        px[p * 4 + 1] = 255;
                        px[p * 4 + 2] = 255;
                        px[p * 4 + 3] = a;
                    }

                    FSX_AceTex nt;
                    D3D11_TEXTURE2D_DESC td = {};
                    td.Width = static_cast<UINT>(sw); td.Height = static_cast<UINT>(sh);
                    td.MipLevels = 0; td.ArraySize = 1;
                    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
                    td.SampleDesc.Count = 1;
                    td.Usage = D3D11_USAGE_DEFAULT;
                    td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
                    td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
                    ID3D11Texture2D* tex = nullptr;
                    if (SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
                        ctx->UpdateSubresource(tex, 0, nullptr, bits, static_cast<UINT>(sw * 4), 0);
                        if (SUCCEEDED(dev->CreateShaderResourceView(tex, nullptr, &nt.srv))) {
                            ctx->GenerateMips(nt.srv);
                            nt.w = bw; nt.h = bh;
                        }
                        tex->Release();
                    }
                    SelectObject(m_textDc, oldFont);
                    DeleteObject(font);
                    SelectObject(m_textDc, oldBmp);
                    DeleteObject(dib);
                    auto res = m_textCache.emplace(key, nt);
                    txPtr = &res.first->second;
                } else if (dib) {
                    DeleteObject(dib);
                }
            }
        }
        if (txPtr && txPtr->srv) {
            drawQuad(ctx, txPtr->srv, nullptr, x, y, static_cast<float>(bw), static_cast<float>(bh),
                     0, 0, 0, false, color, 0, 0, 1, 1);
            return;
        }
        // Fallback 5x7 bitmap glyphs if GDI unavailable
        float pixH = (fontH > 4.0f ? fontH : 12.0f) / 7.0f;
        float pixW = pixH * 0.9f;
        float charAdv = pixW * 6.0f;
        float totalW = static_cast<float>(text.size()) * charAdv;
        float sx = x;
        if (hAlign == 1) sx = x + (boxW - totalW) * 0.5f;
        else if (hAlign == 2) sx = x + (boxW - totalW);
        float sy = y + (boxH - pixH * 7.0f) * 0.5f;

        for (size_t ci = 0; ci < text.size(); ++ci) {
            const uint8_t* rows = fsx_ace_detail::glyph5x7(text[ci]);
            float cx = sx + ci * charAdv;
            for (int r = 0; r < 7; ++r) {
                uint8_t bits = rows[r];
                for (int c = 0; c < 5; ++c) {
                    if (bits & (1u << (4 - c))) {
                        drawQuad(ctx, m_whiteSrv, nullptr, cx + c * pixW, sy + r * pixH, pixW + 0.1f, pixH + 0.1f,
                                 0, 0, 0, false, color, 0, 0, 1, 1);
                    }
                }
            }
        }
    }

    const FSX_AceTex* getTex(ID3D11Device* dev, ID3D11DeviceContext* ctx, const std::string& name) {
        if (name.empty() || m_cabDir.empty()) return nullptr;
        std::string key = fsx_ace_detail::to_lower(name);
        auto it = m_texCache.find(key);
        if (it != m_texCache.end()) return it->second.srv ? &it->second : nullptr;

        FSX_AceTex tx = loadBmp(dev, ctx, m_cabDir + "\\" + name);
        auto res = m_texCache.emplace(key, tx);
        return tx.srv ? &res.first->second : nullptr;
    }

    static FSX_AceTex loadBmp(ID3D11Device* dev, ID3D11DeviceContext* ctx, const std::string& path) {
        FSX_AceTex out;
        FILE* f = nullptr;
        if (fopen_s(&f, path.c_str(), "rb") != 0 || !f) return out;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz < 54) { fclose(f); return out; }
        std::vector<uint8_t> d(static_cast<size_t>(sz));
        fread(d.data(), 1, d.size(), f);
        fclose(f);
        if (d[0] != 'B' || d[1] != 'M') return out;
        uint32_t offBits = 0, biSize = 0, biComp = 0;
        int32_t bw = 0, bh = 0;
        uint16_t bpp = 0;
        memcpy(&offBits, &d[10], 4);
        memcpy(&biSize, &d[14], 4);
        memcpy(&bw, &d[18], 4);
        memcpy(&bh, &d[22], 4);
        memcpy(&bpp, &d[28], 2);
        memcpy(&biComp, &d[30], 4);
        int w = bw > 0 ? bw : -bw;
        int h = bh > 0 ? bh : -bh;
        if (biComp != 0 || (bpp != 8 && bpp != 24 && bpp != 32) || w <= 0 || h <= 0 || w > 4096 || h > 4096) return out;
        size_t rowStride = ((static_cast<size_t>(w) * (bpp / 8u)) + 3u) & ~size_t(3);
        if (offBits + rowStride * h > d.size()) return out;

        std::vector<uint8_t> rgba(static_cast<size_t>(w) * h * 4, 255);
        size_t palOff = 14u + biSize;
        for (int y = 0; y < h; ++y) {
            int sy = (bh > 0) ? (h - 1 - y) : y;
            const uint8_t* src = &d[offBits + static_cast<size_t>(sy) * rowStride];
            uint8_t* dst = &rgba[static_cast<size_t>(y) * w * 4];
            for (int x = 0; x < w; ++x) {
                if (bpp == 8) {
                    size_t po = palOff + static_cast<size_t>(src[x]) * 4u;
                    if (po + 4 <= offBits) {
                        dst[x * 4 + 0] = d[po + 2];
                        dst[x * 4 + 1] = d[po + 1];
                        dst[x * 4 + 2] = d[po + 0];
                        dst[x * 4 + 3] = 255;
                    }
                } else if (bpp == 24) {
                    dst[x * 4 + 0] = src[x * 3 + 2];
                    dst[x * 4 + 1] = src[x * 3 + 1];
                    dst[x * 4 + 2] = src[x * 3 + 0];
                    dst[x * 4 + 3] = 255;
                } else {
                    dst[x * 4 + 0] = src[x * 4 + 2];
                    dst[x * 4 + 1] = src[x * 4 + 1];
                    dst[x * 4 + 2] = src[x * 4 + 0];
                    dst[x * 4 + 3] = src[x * 4 + 3] ? src[x * 4 + 3] : 255;
                }
            }
        }
        // Generate full mipmap chain for clean anti-aliased scaling (stops PFD pitch ladder shimmering)
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = static_cast<UINT>(w); td.Height = static_cast<UINT>(h);
        td.MipLevels = 0; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
        td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        ID3D11Texture2D* tex = nullptr;
        if (SUCCEEDED(dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
            if (ctx) ctx->UpdateSubresource(tex, 0, nullptr, rgba.data(), static_cast<UINT>(w * 4), 0);
            if (SUCCEEDED(dev->CreateShaderResourceView(tex, nullptr, &out.srv))) {
                if (ctx) ctx->GenerateMips(out.srv);
                out.w = w; out.h = h;
            }
            tex->Release();
        }
        return out;
    }

    void ensureResources(ID3D11Device* dev) {
        if (m_vs) return;
        const char* hlsl = R"(
Texture2D g_tex : register(t0);
Texture2D g_mask : register(t1);
SamplerState g_samp : register(s0);
struct VS_IN { float2 pos : POSITION; float2 uv : TEXCOORD0; float2 muv : TEXCOORD1; float4 col : COLOR; float flags : TEXCOORD2; };
struct PS_IN { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; float2 muv : TEXCOORD1; float4 col : COLOR; float flags : TEXCOORD2; };
PS_IN VS_Ace(VS_IN i) { PS_IN o; o.pos = float4(i.pos, 0.0f, 1.0f); o.uv = i.uv; o.muv = i.muv; o.col = i.col; o.flags = i.flags; return o; }
float4 PS_Ace(PS_IN i) : SV_TARGET {
    float4 c = g_tex.Sample(g_samp, i.uv) * i.col;
    int fl = (int)(i.flags + 0.5f);
    if ((fl & 1) != 0 && c.r < 0.015f && c.g < 0.015f && c.b < 0.015f) discard;
    if ((fl & 2) != 0) {
        if (i.muv.x < 0.0f || i.muv.x > 1.0f || i.muv.y < 0.0f || i.muv.y > 1.0f) discard;
        float4 m = g_mask.Sample(g_samp, i.muv);
        // FSX MaskImage uses RGB(1,1,1) (~0.00392) for visible pixels and RGB(0,0,0) for masked pixels
        if (m.r < 0.002f && m.g < 0.002f && m.b < 0.002f) discard;
    }
    return c;
}
)";
        ID3DBlob* vsb = nullptr, *psb = nullptr, *err = nullptr;
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "acexml.hlsl", nullptr, nullptr, "VS_Ace", "vs_4_0", 0, 0, &vsb, &err))) {
            dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &m_vs);
            const D3D11_INPUT_ELEMENT_DESC desc[] = {
                {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  8, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"TEXCOORD", 1, DXGI_FORMAT_R32G32_FLOAT,       0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"TEXCOORD", 2, DXGI_FORMAT_R32_FLOAT,          0, 40, D3D11_INPUT_PER_VERTEX_DATA, 0},
            };
            dev->CreateInputLayout(desc, 5, vsb->GetBufferPointer(), vsb->GetBufferSize(), &m_layout);
            vsb->Release();
        }
        if (err) { err->Release(); err = nullptr; }
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "acexml.hlsl", nullptr, nullptr, "PS_Ace", "ps_4_0", 0, 0, &psb, &err))) {
            dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &m_ps);
            psb->Release();
        }
        if (err) err->Release();

        D3D11_BUFFER_DESC vbd = {};
        vbd.ByteWidth = 6 * sizeof(AceVert);
        vbd.Usage = D3D11_USAGE_DYNAMIC;
        vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        dev->CreateBuffer(&vbd, nullptr, &m_vb);

        D3D11_SAMPLER_DESC sd = {};
        sd.Filter = D3D11_FILTER_ANISOTROPIC;
        sd.MaxAnisotropy = 8;
        sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.MaxLOD = D3D11_FLOAT32_MAX;
        dev->CreateSamplerState(&sd, &m_samp);

        uint32_t px = 0xFFFFFFFFu;
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = 1; td.Height = 1; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_IMMUTABLE; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA init = {&px, 4, 0};
        ID3D11Texture2D* tex = nullptr;
        if (SUCCEEDED(dev->CreateTexture2D(&td, &init, &tex)) && tex) {
            dev->CreateShaderResourceView(tex, nullptr, &m_whiteSrv);
            tex->Release();
        }
    }
};
