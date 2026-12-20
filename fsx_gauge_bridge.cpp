// 64-bit side of the 32-bit gauge surrogate bridge.
//
// Legacy gauges are PE32 images, so the x64 host cannot load them in-process.
// The probe starts a short rendering session, reads what the 32-bit process
// observed about the image, then stops it.
#include "fsx_gauge_bridge.h"

#include "fsx_gauge_render.h"

#include <windows.h>

bool fsx_probe_gauge32(const char* surrogateExe, const char* modulePath,
                       GaugeBridgeResult& out, int timeoutMs) {
    out = GaugeBridgeResult();
    if (!surrogateExe || !modulePath) return false;

    FsxGaugeRenderSession session;
    // A tiny canvas is enough: the probe only inspects the module.
    const bool ok = session.start(surrogateExe, modulePath, 64, 64, timeoutMs);
    out.arch = session.arch();
    out.exportCount = session.exportCount();
    out.hasGaugeEntry = session.hasGaugeEntry();
    out.entryName = session.entryName();
    out.message = session.message();
    out.loaded = ok;
    out.ok = ok;
    session.stop();
    return out.ok;
}
