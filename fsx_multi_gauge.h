// Multi-Gauge 32-bit Bridge & XML .CAB Discovery/Renderer for Open-FSX
#pragma once

#include "fsx_gauge_bridge.h"
#include "fsx_gauge_render.h"
#include <windows.h>
#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <memory>
#include <set>
#include <string>
#include <vector>

struct FSX_PanelGaugeEntry {
    std::string section;   // e.g. "window00", "vcockpit01"
    std::string module;    // e.g. "Bendix_King_Radio", "G1000"
    std::string gaugeName; // e.g. "pfd_c172"
    std::string resolvedPath;
    bool isCab = false;
    bool isPe32 = false;
    float x = 0, y = 0, w = 128, h = 128;
    float panelW = 1024, panelH = 768;
};

struct FSX_ActiveGaugeSession {
    std::string module;
    std::string dllPath;
    std::unique_ptr<FsxGaugeRenderSession> session;
    float x = 24, y = 24, w = 160, h = 160;
};

struct FSX_CabGaugeInfo {
    std::string module;
    std::string cabPath;
    std::vector<std::string> xmlEntries;
};

// Reads Microsoft Cabinet (MSCF) header to enumerate embedded .xml gauges directly (no external unzip).
inline bool fsx_scan_cab_xml_entries(const char* cabPath, std::vector<std::string>& outXmls) {
    outXmls.clear();
    if (!cabPath || !*cabPath) return false;
    FILE* f = nullptr;
    if (fopen_s(&f, cabPath, "rb") != 0 || !f) return false;
    uint8_t hdr[36] = {};
    if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr) || memcmp(hdr, "MSCF", 4) != 0) {
        fclose(f);
        return false;
    }
    uint32_t coffFiles = 0;
    uint16_t cFiles = 0;
    memcpy(&coffFiles, &hdr[16], 4);
    memcpy(&cFiles,    &hdr[28], 2);
    if (fseek(f, static_cast<long>(coffFiles), SEEK_SET) != 0) {
        fclose(f);
        return false;
    }
    for (uint16_t i = 0; i < cFiles && i < 256; ++i) {
        uint8_t fh[16] = {};
        if (fread(fh, 1, sizeof(fh), f) != sizeof(fh)) break;
        char nameBuf[256] = {};
        size_t ni = 0;
        int ch = 0;
        while ((ch = fgetc(f)) != EOF && ch != 0) {
            if (ni + 1 < sizeof(nameBuf)) nameBuf[ni++] = static_cast<char>(ch);
        }
        nameBuf[ni] = '\0';
        if (ni > 4 && _stricmp(nameBuf + ni - 4, ".xml") == 0) {
            outXmls.emplace_back(nameBuf);
        }
    }
    fclose(f);
    return !outXmls.empty();
}

inline std::vector<FSX_PanelGaugeEntry> fsx_parse_panel_cfg(const char* fsxRoot, const char* acFolder,
                                                            std::vector<FSX_CabGaugeInfo>& outCabs) {
    std::vector<FSX_PanelGaugeEntry> entries;
    outCabs.clear();
    if (!fsxRoot || !acFolder) return entries;
    char panelCfg[MAX_PATH] = {};
    _snprintf_s(panelCfg, sizeof(panelCfg), _TRUNCATE,
                "%s\\SimObjects\\Airplanes\\%s\\panel\\panel.cfg", fsxRoot, acFolder);
    FILE* pf = nullptr;
    if (fopen_s(&pf, panelCfg, "r") != 0 || !pf) return entries;

    char line[512] = {}, section[64] = {};
    float curW = 1024.0f, curH = 768.0f;
    std::set<std::string> seenCabs;

    while (fgets(line, sizeof(line), pf)) {
        if (char* sc = strchr(line, ';')) *sc = '\0';
        if (char* sl = strstr(line, "//")) *sl = '\0';
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (char* nl = strpbrk(p, "\r\n")) *nl = '\0';
        if (!*p) continue;
        if (*p == '[') {
            char* rb = strchr(p, ']');
            if (rb) {
                *rb = '\0';
                _snprintf_s(section, sizeof(section), _TRUNCATE, "%s", p + 1);
                for (char* c = section; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
                curW = 1024.0f; curH = 768.0f;
            }
            continue;
        }
        bool isWin = (strncmp(section, "window", 6) == 0);
        bool isVc  = (strncmp(section, "vcockpit", 8) == 0);
        if (!isWin && !isVc) continue;

        if (_strnicmp(p, "size_mm=", 8) == 0) {
            float w = 0, h = 0;
            if (sscanf_s(p + 8, "%f , %f", &w, &h) == 2 && w > 64.0f && h > 64.0f) {
                curW = w; curH = h;
            }
            continue;
        }
        if (_strnicmp(p, "gauge", 5) == 0) {
            char* eq = strchr(p, '=');
            char* bang = eq ? strchr(eq + 1, '!') : nullptr;
            if (!eq || !bang) continue;
            std::string mod(eq + 1, static_cast<size_t>(bang - (eq + 1)));
            while (!mod.empty() && (mod.front() == ' ' || mod.front() == '\t')) mod.erase(mod.begin());
            while (!mod.empty() && (mod.back() == ' ' || mod.back() == '\t')) mod.pop_back();
            char* comma = strchr(bang + 1, ',');
            std::string gname = comma ? std::string(bang + 1, static_cast<size_t>(comma - (bang + 1)))
                                      : std::string(bang + 1);
            while (!gname.empty() && (gname.front() == ' ' || gname.front() == '\t')) gname.erase(gname.begin());
            while (!gname.empty() && (gname.back() == ' ' || gname.back() == '\t')) gname.pop_back();

            FSX_PanelGaugeEntry e;
            e.section = section;
            e.module = mod;
            e.gaugeName = gname;
            e.panelW = curW;
            e.panelH = curH;
            if (comma) {
                float gx = 0, gy = 0, gw = 128, gh = 128;
                int nf = sscanf_s(comma + 1, "%f , %f , %f , %f", &gx, &gy, &gw, &gh);
                if (nf >= 2) { e.x = gx; e.y = gy; }
                if (nf >= 4 && gw > 8.0f && gh > 8.0f) { e.w = gw; e.h = gh; }
            }

            // Locate .dll / .gau or .cab
            const char* peExts[] = {".dll", ".gau"};
            for (const char* ext : peExts) {
                char cands[2][MAX_PATH];
                _snprintf_s(cands[0], MAX_PATH, _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\panel\\%s%s",
                            fsxRoot, acFolder, mod.c_str(), ext);
                _snprintf_s(cands[1], MAX_PATH, _TRUNCATE, "%s\\Gauges\\%s%s",
                            fsxRoot, mod.c_str(), ext);
                for (int ci = 0; ci < 2; ++ci) {
                    if (GetFileAttributesA(cands[ci]) != INVALID_FILE_ATTRIBUTES) {
                        e.resolvedPath = cands[ci];
                        e.isPe32 = true;
                        break;
                    }
                }
                if (e.isPe32) break;
            }
            if (!e.isPe32) {
                char cabCands[2][MAX_PATH];
                _snprintf_s(cabCands[0], MAX_PATH, _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\panel\\%s.cab",
                            fsxRoot, acFolder, mod.c_str());
                _snprintf_s(cabCands[1], MAX_PATH, _TRUNCATE, "%s\\Gauges\\%s.cab",
                            fsxRoot, mod.c_str());
                for (int ci = 0; ci < 2; ++ci) {
                    if (GetFileAttributesA(cabCands[ci]) != INVALID_FILE_ATTRIBUTES) {
                        e.resolvedPath = cabCands[ci];
                        e.isCab = true;
                        std::string lowMod = mod;
                        for (char& ch : lowMod) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
                        if (seenCabs.insert(lowMod).second) {
                            FSX_CabGaugeInfo ciInfo;
                            ciInfo.module = mod;
                            ciInfo.cabPath = cabCands[ci];
                            fsx_scan_cab_xml_entries(cabCands[ci], ciInfo.xmlEntries);
                            outCabs.push_back(std::move(ciInfo));
                        }
                        break;
                    }
                }
            }
            entries.push_back(std::move(e));
        }
    }
    fclose(pf);
    return entries;
}

class FsxMultiGaugeHost {
public:
    static constexpr size_t kMaxSessions = 4;

    void stopAll() {
        for (auto& s : m_sessions) {
            if (s.session) s.session->stop();
        }
        m_sessions.clear();
        m_cabs.clear();
        m_totalXmlCount = 0;
    }

    void loadForAircraft(const char* gaugeHost32Exe, const char* fsxRoot, const char* acFolder) {
        stopAll();
        if (!gaugeHost32Exe || !*gaugeHost32Exe || !fsxRoot || !acFolder) return;
        auto entries = fsx_parse_panel_cfg(fsxRoot, acFolder, m_cabs);
        for (const auto& c : m_cabs) m_totalXmlCount += static_cast<int>(c.xmlEntries.size());

        std::set<std::string> triedMods;
        size_t attempts = 0;
        for (const auto& e : entries) {
            if (m_sessions.size() >= kMaxSessions || attempts >= kMaxSessions) break;
            if (!e.isPe32 || e.resolvedPath.empty()) continue;
            if (e.section != "window00" && e.section != "vcockpit01") continue;
            std::string lowMod = e.module;
            for (char& ch : lowMod) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
            // Mark tried BEFORE spawning so failing modules are never retried for every gauge entry.
            if (!triedMods.insert(lowMod).second) continue;

            ++attempts;
            auto sess = std::make_unique<FsxGaugeRenderSession>();
            // Single-spawn: avoid separate fsx_probe_gauge32 + start double-spawn overhead.
            if (sess->start(gaugeHost32Exe, e.resolvedPath.c_str(), 128, 128, 1200, true) &&
                sess->arch() == "x86" && sess->hasGaugeEntry()) {
                FSX_ActiveGaugeSession active;
                active.module = e.module;
                active.dllPath = e.resolvedPath;
                active.session = std::move(sess);
                float sx = 1280.0f / (e.panelW > 1.0f ? e.panelW : 1024.0f);
                float sy = 720.0f / (e.panelH > 1.0f ? e.panelH : 768.0f);
                active.x = 20.0f + static_cast<float>(m_sessions.size()) * 138.0f;
                active.y = 20.0f;
                active.w = (std::min)(128.0f, (std::max)(80.0f, e.w * sx));
                active.h = (std::min)(128.0f, (std::max)(80.0f, e.h * sy));
                m_sessions.push_back(std::move(active));
            }
        }
    }

    void updateAll(double normValue) {
        for (auto& s : m_sessions) {
            if (s.session && s.session->ready()) s.session->update(normValue);
        }
    }

    void renderAll(int(__cdecl* pBlit)(float, float, float, float, const void*, int, int),
                   int(__cdecl* pRect)(float, float, float, float, float, float, float, float),
                   int(__cdecl* pText)(float, float, const char*, float, float, float, float, float)) const {
        if (pBlit) {
            for (const auto& s : m_sessions) {
                if (s.session && s.session->ready()) {
                    pBlit(s.x, s.y, s.w, s.h, s.session->pixels(),
                          s.session->width(), s.session->height());
                }
            }
        }
        if (pRect && pText && (!m_sessions.empty() || !m_cabs.empty())) {
            char status[160];
            _snprintf_s(status, sizeof(status), _TRUNCATE,
                        "GAUGE BRIDGE: %zu x86 DLL session(s) | %zu XML .CAB (%d XML gauges)",
                        m_sessions.size(), m_cabs.size(), m_totalXmlCount);
            float bw = static_cast<float>(strlen(status)) * 7.2f + 18.0f;
            pRect(16.0f, 16.0f, bw, 22.0f, 0.06f, 0.08f, 0.12f, 0.86f);
            pText(24.0f, 20.0f, status, 12.0f, 0.45f, 0.95f, 0.65f, 1.0f);
        }
    }

    size_t sessionCount() const { return m_sessions.size(); }
    size_t cabCount() const { return m_cabs.size(); }
    int totalXmlCount() const { return m_totalXmlCount; }

private:
    std::vector<FSX_ActiveGaugeSession> m_sessions;
    std::vector<FSX_CabGaugeInfo> m_cabs;
    int m_totalXmlCount = 0;
};
