// 32-bit gauge surrogate bridge (x64 side).
#pragma once

#include <string>

struct GaugeBridgeResult {
    bool ok = false;          // the surrogate loaded the module
    bool loaded = false;
    bool hasGaugeEntry = false;
    int  exportCount = 0;
    std::string arch;
    std::string entryName;
    std::string message;
};

// Spawns surrogateExe, hands it modulePath through shared memory, and returns
// what the 32-bit process observed about that image.
bool fsx_probe_gauge32(const char* surrogateExe, const char* modulePath,
                       GaugeBridgeResult& out, int timeoutMs = 8000);
