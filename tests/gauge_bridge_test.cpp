// End-to-end test for the 64-bit -> 32-bit legacy gauge surrogate bridge.
// Spawns gauge_host32.exe to inspect and render both:
//   1. gauge32_probe.dll (GaugeRender ABI)
//   2. legacy_gauge.dll  (ImportTable/Linkage + PANELS + PANEL_SERVICE_PRE_DRAW)
#include "../fsx_gauge_bridge.h"
#include "../fsx_gauge_render.h"

#include <windows.h>
#include <stdio.h>
#include <string>

static bool check(bool cond, const char* msg) {
    if (!cond) {
        fprintf(stderr, "[FAIL] %s\n", msg);
        return false;
    }
    return true;
}

static bool waitForAck(FsxGaugeRenderSession& s, long targetSeq, int timeoutMs = 4000) {
    int waited = 0;
    while (waited < timeoutMs && s.seq() < targetSeq) {
        Sleep(10);
        waited += 10;
    }
    return s.seq() >= targetSeq;
}

int main() {
    char exeDir[MAX_PATH] = {};
    GetModuleFileNameA(nullptr, exeDir, MAX_PATH);
    if (char* slash = strrchr(exeDir, '\\')) *(slash + 1) = '\0';

    const std::string host32 = std::string(exeDir) + "gauge_host32.exe";
    const std::string probe32 = std::string(exeDir) + "gauge32_probe.dll";
    const std::string legacy32 = std::string(exeDir) + "legacy_gauge.dll";

    // 1. Inspect probe32 via fsx_probe_gauge32
    GaugeBridgeResult res;
    if (!check(fsx_probe_gauge32(host32.c_str(), probe32.c_str(), res), "fsx_probe_gauge32(gauge32_probe.dll)")) return 1;
    if (!check(res.arch == "x86", "probe arch == x86")) return 1;
    if (!check(res.exportCount >= 2, "probe exportCount >= 2")) return 1;
    if (!check(res.hasGaugeEntry && res.entryName == "GaugeTable", "probe entry == GaugeTable")) return 1;

    // 2. Render two frames with gauge32_probe.dll (GaugeRender ABI)
    {
        FsxGaugeRenderSession s;
        if (!check(s.start(host32.c_str(), probe32.c_str(), 128, 128), "start GaugeRender session")) return 1;
        if (!check(s.ready() && s.hasRenderEntry(), "GaugeRender session ready")) return 1;

        s.update(0.2);
        if (!check(waitForAck(s, 1), "GaugeRender ack 1")) return 1;
        const unsigned long long cA = s.checksum();

        s.update(0.8);
        if (!check(waitForAck(s, 2), "GaugeRender ack 2")) return 1;
        const unsigned long long cB = s.checksum();

        if (!check(cA != 0 && cB != 0 && cA != cB, "GaugeRender pixels change with value")) return 1;
        printf("[PASS] gauge_bridge(GaugeRender): arch=%s exports=%d crcA=%016llx crcB=%016llx\n",
               res.arch.c_str(), res.exportCount, cA, cB);
        s.stop();
    }

    // 3. Render two frames with legacy_gauge.dll (ImportTable + Linkage + PANELS + PRE_DRAW)
    {
        FsxGaugeRenderSession s;
        if (!check(s.start(host32.c_str(), legacy32.c_str(), 128, 128, 8000, true), "start legacy_gauge session")) return 1;
        if (!check(s.ready() && s.hasGaugeEntry() && s.entryName() == "Linkage", "legacy Linkage detected")) return 1;

        s.update(0.25);
        if (!check(waitForAck(s, 1), "legacy ack 1")) return 1;
        const unsigned long long cA = s.checksum();

        s.update(0.75);
        if (!check(waitForAck(s, 2), "legacy ack 2")) return 1;
        const unsigned long long cB = s.checksum();

        if (!check(cA != 0 && cB != 0 && cA != cB, "legacy PRE_DRAW pixels change between frames")) return 1;
        printf("[PASS] gauge_bridge(Legacy):      entry=%s msg=\"%s\" crcA=%016llx crcB=%016llx\n",
               s.entryName().c_str(), s.message().c_str(), cA, cB);
        s.stop();
    }

    return 0;
}
