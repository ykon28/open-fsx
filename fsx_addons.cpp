// Add-on compatibility layer:
//  * DLL.xml module loading, matching the FSX schema (Launch.Addon blocks).
//  * PE bitness gating: legacy add-on modules ship as 32-bit images, so an x64
//    host refuses them explicitly rather than surfacing a raw loader error.
//  * Scenery.cfg area/layer parser.
//  * panel.cfg gauge inventory (simulator vs external .gau/.dll files).
#include "fsx_addons.h"

#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

namespace {

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return std::string();
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

std::string tag_text(const std::string& block, const char* tag) {
    const std::string open = std::string("<") + tag + ">";
    const std::string close = std::string("</") + tag + ">";
    size_t a = block.find(open);
    if (a == std::string::npos) return std::string();
    a += open.size();
    size_t b = block.find(close, a);
    if (b == std::string::npos) return std::string();
    return trim(block.substr(a, b - a));
}

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
    return s;
}

bool file_exists(const std::string& p) {
    const DWORD a = GetFileAttributesA(p.c_str());
    return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
}

std::string dir_name(const std::string& p) {
    size_t i = p.find_last_of("\\/");
    return (i == std::string::npos) ? std::string() : p.substr(0, i + 1);
}

std::string join(const std::string& dir, const std::string& name) {
    if (dir.empty()) return name;
    if (dir.back() == '\\' || dir.back() == '/') return dir + name;
    return dir + "\\" + name;
}

std::string exe_dir() {
    char buf[MAX_PATH] = {};
    GetModuleFileNameA(nullptr, buf, MAX_PATH);
    return dir_name(buf);
}

struct LoadedModule {
    HMODULE handle = nullptr;
    std::string stopName;
    std::string name;
};
std::vector<LoadedModule> g_loaded;

} // namespace

bool fsx_pe_is_x64(const char* path, bool* isX64, std::string* arch) {
    if (isX64) *isX64 = false;
    FILE* f = nullptr;
    if (fopen_s(&f, path, "rb") != 0 || !f) return false;
    unsigned char dos[64] = {};
    if (fread(dos, 1, sizeof(dos), f) != sizeof(dos) || dos[0] != 'M' || dos[1] != 'Z') {
        fclose(f);
        return false;
    }
    const long e_lfanew = *reinterpret_cast<long*>(dos + 0x3C);
    if (fseek(f, e_lfanew, SEEK_SET) != 0) { fclose(f); return false; }
    unsigned char pe[6] = {};
    if (fread(pe, 1, sizeof(pe), f) != sizeof(pe) || pe[0] != 'P' || pe[1] != 'E') {
        fclose(f);
        return false;
    }
    fclose(f);
    const unsigned short machine = static_cast<unsigned short>(pe[4] | (pe[5] << 8));
    const bool x64 = (machine == 0x8664);
    if (isX64) *isX64 = x64;
    if (arch) {
        switch (machine) {
        case 0x8664: *arch = "x64";    break;
        case 0x014c: *arch = "x86";    break;
        case 0x01c0: *arch = "arm";    break;
        case 0xaa64: *arch = "arm64";  break;
        default:     *arch = "unknown"; break;
        }
    }
    return true;
}

bool fsx_load_dll_xml(const char* xmlPath, const char* fsxRoot,
                      FsxAddonReport& out, bool actuallyLoad) {
    out = FsxAddonReport();
    FILE* f = nullptr;
    if (fopen_s(&f, xmlPath, "rb") != 0 || !f) {
        out.log.push_back(std::string("cannot open ") + xmlPath);
        return false;
    }
    std::string text;
    char buf[4096];
    size_t n = 0;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) text.append(buf, n);
    fclose(f);

    const std::string openTag = "<Launch.Addon>";
    const std::string closeTag = "</Launch.Addon>";
    size_t pos = 0;
    while (true) {
        size_t a = text.find(openTag, pos);
        if (a == std::string::npos) break;
        a += openTag.size();
        size_t b = text.find(closeTag, a);
        if (b == std::string::npos) break;
        const std::string block = text.substr(a, b - a);
        pos = b + closeTag.size();

        FsxAddonModule m;
        m.name = tag_text(block, "Name");
        m.path = tag_text(block, "Path");
        m.startName = tag_text(block, "DllStartName");
        m.stopName = tag_text(block, "DllStopName");
        m.disabled = (lower(tag_text(block, "Disabled")) == "true");
        m.manualLoad = (lower(tag_text(block, "ManualLoad")) == "true");
        ++out.parsed;

        if (m.path.empty()) {
            out.failed++;
            out.log.push_back((m.name.empty() ? std::string("(unnamed)") : m.name) + ": empty <Path>");
            out.modules.push_back(m);
            continue;
        }

        // Resolve: absolute, then alongside dll.xml, then exe dir, then FSX root, then cwd.
        std::string resolved = m.path;
        if (!(resolved.size() > 1 && resolved[1] == ':')) {
            const std::string xmlDir = dir_name(xmlPath);
            const std::string appDir = exe_dir();
            const char* candidates[] = { xmlDir.c_str(), appDir.c_str(),
                                         fsxRoot ? fsxRoot : "", "" };
            for (const char* dir : candidates) {
                const std::string cand = join(dir, m.path);
                if (file_exists(cand)) { resolved = cand; break; }
            }
        }

        bool x64 = false;
        std::string arch;
        if (!fsx_pe_is_x64(resolved.c_str(), &x64, &arch)) {
            m.x64 = false;
            out.failed++;
            out.log.push_back(m.name + ": not a PE image (" + resolved + ")");
            out.modules.push_back(m);
            continue;
        }
        m.x64 = x64;
#if defined(_WIN64)
        const bool hostArchOk = x64;
#else
        const bool hostArchOk = (arch == "x86");
#endif
        if (!hostArchOk) {
            ++out.skipped32;
            out.log.push_back(m.name + ": mismatched arch (" + arch + "), needs matching host");
            out.modules.push_back(m);
            continue;
        }
        if (m.disabled) {
            out.log.push_back(m.name + ": disabled in dll.xml");
            out.modules.push_back(m);
            continue;
        }
        if (!actuallyLoad) {
            ++out.loaded;
            out.log.push_back(m.name + ": would load " + resolved);
            out.modules.push_back(m);
            continue;
        }

        HMODULE mod = LoadLibraryA(resolved.c_str());
        if (!mod) {
            out.failed++;
            out.log.push_back(m.name + ": LoadLibrary failed (" + std::to_string(GetLastError()) + ")");
            out.modules.push_back(m);
            continue;
        }
        if (!m.startName.empty()) {
            auto start = reinterpret_cast<void(__cdecl*)()>(
                reinterpret_cast<void*>(GetProcAddress(mod, m.startName.c_str())));
            if (start) { start(); ++out.started; }
            else out.log.push_back(m.name + ": missing " + m.startName);
        }
        g_loaded.push_back({mod, m.stopName, m.name});
        ++out.loaded;
        out.log.push_back(m.name + ": loaded " + resolved);
        out.modules.push_back(m);
    }
    return true;
}

int fsx_unload_addons() {
    int stopped = 0;
    for (auto it = g_loaded.rbegin(); it != g_loaded.rend(); ++it) {
        if (it->handle && !it->stopName.empty()) {
            auto stop = reinterpret_cast<void(__cdecl*)()>(
                reinterpret_cast<void*>(GetProcAddress(it->handle, it->stopName.c_str())));
            if (stop) { stop(); ++stopped; }
        }
        if (it->handle) FreeLibrary(it->handle);
    }
    g_loaded.clear();
    return stopped;
}

bool fsx_scan_panel_gauges(const char* panelCfgPath, const char* gaugesDir,
                           FsxGaugeReport& out) {
    out = FsxGaugeReport();
    FILE* f = nullptr;
    if (fopen_s(&f, panelCfgPath, "rb") != 0 || !f) {
        out.log.push_back(std::string("cannot open ") + panelCfgPath);
        return false;
    }
    char line[1024];
    while (fgets(line, sizeof(line), f)) {
        std::string s = trim(line);
        if (s.compare(0, 5, "gauge") != 0) continue;
        size_t eq = s.find('=');
        if (eq == std::string::npos) continue;
        const std::string value = trim(s.substr(eq + 1));
        if (value.empty()) continue;
        ++out.total;

        const size_t bang = value.find('!');
        if (bang == std::string::npos) {
            ++out.simulatorGauges;
            continue;
        }
        std::string provider = value.substr(0, bang);
        const std::string low = lower(provider);
        const bool external = (low.size() > 4 &&
                               (low.rfind(".gau") == low.size() - 4 ||
                                low.rfind(".dll") == low.size() - 4));
        if (!external) {
            ++out.simulatorGauges;
            continue;
        }
        ++out.externalGauges;

        std::string file = provider;
        const size_t slash = file.find_last_of("\\/");
        if (slash != std::string::npos) file = file.substr(slash + 1);

        std::string resolved;
        const char* dirs[] = { gaugesDir ? gaugesDir : "", dir_name(panelCfgPath).c_str(), "" };
        for (const char* dir : dirs) {
            const std::string cand = join(dir, file);
            if (file_exists(cand)) { resolved = cand; break; }
        }
        if (resolved.empty()) {
            ++out.missingFiles;
            out.log.push_back(file + ": file not found");
            continue;
        }
        bool x64 = false;
        std::string arch;
        if (!fsx_pe_is_x64(resolved.c_str(), &x64, &arch)) {
            ++out.missingFiles;
            out.log.push_back(file + ": not a PE image");
            continue;
        }
        if (x64) ++out.x64Files; else ++out.x86Files;
        out.log.push_back(file + ": " + arch + (x64 ? " (loadable)" : " (needs 32-bit surrogate)"));
    }
    fclose(f);
    return true;
}

bool fsx_scan_scenery_cfg(const char* cfgPath, FsxSceneryReport& out) {
    out = FsxSceneryReport();
    FILE* f = nullptr;
    if (fopen_s(&f, cfgPath, "rb") != 0 || !f) {
        out.log.push_back(std::string("cannot open ") + cfgPath);
        return false;
    }
    char line[1024];
    FsxSceneryLayer cur;
    bool inArea = false;
    bool haveArea = false;
    while (fgets(line, sizeof(line), f)) {
        std::string s = trim(line);
        if (s.empty() || s[0] == ';') continue;
        if (s[0] == '[') {
            if (haveArea) out.layers.push_back(cur);
            cur = FsxSceneryLayer();
            haveArea = (s.compare(0, 6, "[Area.") == 0);
            inArea = haveArea;
            continue;
        }
        if (!inArea) continue;
        const size_t eq = s.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = s.substr(0, eq);
        const std::string val = trim(s.substr(eq + 1));
        if (key == "Title") cur.title = val;
        else if (key == "Local") cur.local = val;
        else if (key == "Layer") cur.layer = atoi(val.c_str());
        else if (key == "Active") cur.active = (lower(val) == "true");
        else if (key == "Required") cur.required = (lower(val) == "true");
    }
    if (haveArea) out.layers.push_back(cur);
    fclose(f);

    out.total = static_cast<int>(out.layers.size());
    std::sort(out.layers.begin(), out.layers.end(),
              [](const FsxSceneryLayer& a, const FsxSceneryLayer& b) { return a.layer < b.layer; });
    for (const FsxSceneryLayer& l : out.layers) {
        if (l.active) ++out.active;
        const bool underBase = (lower(l.local).compare(0, 8, "scenery\\") == 0);
        if (!l.required && !underBase && l.active) ++out.addonAreas;
    }
    return true;
}
