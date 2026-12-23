// Unit test for the DLL.xml loader and PE bitness gate.
#include "../fsx_addons.h"

#include <windows.h>
#include <stdio.h>
#include <string>

#ifndef ADDON_DLL_XML_FIXTURE
#define ADDON_DLL_XML_FIXTURE "tests/fixtures/dll.xml"
#endif

static bool check(bool cond, const char* msg) {
    if (!cond) {
        fprintf(stderr, "[FAIL] %s\n", msg);
        return false;
    }
    return true;
}

int main() {
    char exeDir[MAX_PATH] = {};
    GetModuleFileNameA(nullptr, exeDir, MAX_PATH);
    if (char* slash = strrchr(exeDir, '\\')) *(slash + 1) = '\0';

    const std::string probe64 = std::string(exeDir) + "addon_probe.dll";
    bool isX64 = false;
    std::string arch;
    if (!check(fsx_pe_is_x64(probe64.c_str(), &isX64, &arch), "PE read addon_probe.dll")) return 1;
#if defined(_WIN64)
    if (!check(isX64 && arch == "x64", "addon_probe.dll detected as x64")) return 1;
#else
    if (!check(!isX64 && arch == "x86", "addon_probe.dll detected as x86")) return 1;
#endif

    // Also verify the 32-bit gauge probe is cleanly gated as x86 when present.
    const std::string probe32 = std::string(exeDir) + "gauge32_probe.dll";
    if (GetFileAttributesA(probe32.c_str()) != INVALID_FILE_ATTRIBUTES) {
        isX64 = true;
        arch.clear();
        if (!check(fsx_pe_is_x64(probe32.c_str(), &isX64, &arch), "PE read gauge32_probe.dll")) return 1;
        if (!check(!isX64 && arch == "x86", "gauge32_probe.dll gated as x86")) return 1;
    }

    FsxAddonReport rep;
    if (!check(fsx_load_dll_xml(ADDON_DLL_XML_FIXTURE, nullptr, rep, true), "fsx_load_dll_xml")) return 1;
    if (!check(rep.parsed == 2, "parsed == 2")) return 1;
    if (!check(rep.loaded == 1, "loaded == 1")) return 1;
    if (!check(rep.started == 1, "started == 1")) return 1;
    if (!check(rep.failed == 1, "failed == 1 (invalid entry rejected)")) return 1;

    HMODULE hProbe = GetModuleHandleA("addon_probe.dll");
    using ProbeCountFn = int(__cdecl*)(void);
    auto pStarts = hProbe ? reinterpret_cast<ProbeCountFn>(reinterpret_cast<void*>(GetProcAddress(hProbe, "ProbeStarts"))) : nullptr;
    if (!check(pStarts && pStarts() == 1, "DllStart invoked once")) return 1;

    int stopped = fsx_unload_addons();
    if (!check(stopped == 1, "fsx_unload_addons stopped 1 module")) return 1;

    printf("[PASS] addons_test: parsed=%d loaded=%d started=%d failed=%d stopped=%d\n",
           rep.parsed, rep.loaded, rep.started, rep.failed, stopped);
    return 0;
}
