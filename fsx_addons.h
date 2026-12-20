// Add-on compatibility (DLL.xml modules, PE bitness gate, Scenery.cfg, panel.cfg gauges).
#pragma once

#include <string>
#include <vector>

struct FsxAddonModule {
    std::string name;
    std::string path;
    std::string startName;
    std::string stopName;
    bool disabled = false;
    bool manualLoad = false;
    bool x64 = false;
};

struct FsxAddonReport {
    int parsed = 0;
    int loaded = 0;
    int started = 0;
    int skipped32 = 0;
    int failed = 0;
    std::vector<FsxAddonModule> modules;
    std::vector<std::string> log;
};

struct FsxGaugeReport {
    int total = 0;
    int simulatorGauges = 0;
    int externalGauges = 0;
    int x64Files = 0;
    int x86Files = 0;
    int missingFiles = 0;
    std::vector<std::string> log;
};

// Reads a PE image's Machine field. Returns false when the file is not a PE.
bool fsx_pe_is_x64(const char* path, bool* isX64, std::string* arch);

// Parses an FSX dll.xml and (optionally) loads its 64-bit modules.
bool fsx_load_dll_xml(const char* xmlPath, const char* fsxRoot,
                      FsxAddonReport& out, bool actuallyLoad);

// Calls each module's DllStopName, unloads in reverse order, returns the number
// of stop callbacks that ran.
int fsx_unload_addons();

// Scenery library layering (Scenery.cfg): draw order for base + add-on areas.
struct FsxSceneryLayer {
    int layer = 0;
    std::string title;
    std::string local;
    bool active = false;
    bool required = false;
};

struct FsxSceneryReport {
    int total = 0;
    int active = 0;
    int addonAreas = 0;   // active, non-required areas: added scenery
    std::vector<FsxSceneryLayer> layers;
    std::vector<std::string> log;
};

bool fsx_scan_scenery_cfg(const char* cfgPath, FsxSceneryReport& out);

// Parses panel.cfg gaugeNN= entries and classifies simulator vs external gauges.
bool fsx_scan_panel_gauges(const char* panelCfgPath, const char* gaugesDir,
                           FsxGaugeReport& out);
