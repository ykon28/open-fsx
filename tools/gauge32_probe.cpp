// 32-bit fixture gauge implementing the clean-room GaugeRender ABI.
// Draws a dial into the shared canvas so the host can composite real pixels
// produced by a 32-bit module.
#include <windows.h>
#include <math.h>

struct GaugeCanvas32 {
    int width;
    int height;
    int strideBytes;
    unsigned int* pixels;   // 0xAARRGGBB
};

namespace {

void fillRect(GaugeCanvas32* c, int x0, int y0, int x1, int y1, unsigned int argb) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > c->width) x1 = c->width;
    if (y1 > c->height) y1 = c->height;
    for (int y = y0; y < y1; ++y) {
        unsigned int* row = c->pixels + (y * c->width);
        for (int x = x0; x < x1; ++x) row[x] = argb;
    }
}

} // namespace

extern "C" __declspec(dllexport) void __cdecl GaugeTable(void) {}

extern "C" __declspec(dllexport) void __cdecl GaugeRender(GaugeCanvas32* canvas, double value) {
    if (!canvas || !canvas->pixels) return;
    fillRect(canvas, 0, 0, canvas->width, canvas->height, 0xFF0A1220u);

    const int cx = canvas->width / 2;
    const int cy = canvas->height / 2;
    int r = (canvas->width < canvas->height ? canvas->width : canvas->height) / 2 - 14;
    if (r < 10) r = 10;

    for (int y = -r; y <= r; ++y) {
        for (int x = -r; x <= r; ++x) {
            const int d2 = x * x + y * y;
            const int px = cx + x, py = cy + y;
            if (px < 0 || py < 0 || px >= canvas->width || py >= canvas->height) continue;
            if (d2 <= r * r && d2 > (r - 4) * (r - 4)) {
                canvas->pixels[py * canvas->width + px] = 0xFF9FB6C8u;
            } else if (d2 <= (r - 4) * (r - 4)) {
                canvas->pixels[py * canvas->width + px] = 0xFF18202Bu;
            }
        }
    }
    for (int i = 0; i < 12; ++i) {
        const double a = (i * 30.0) * 3.14159265358979323846 / 180.0;
        const int len = (i % 3 == 0) ? 10 : 5;
        for (int t = r - 6; t > r - 6 - len; --t) {
            const int x = cx + static_cast<int>(cos(a) * t);
            const int y = cy + static_cast<int>(sin(a) * t);
            fillRect(canvas, x - 1, y - 1, x + 2, y + 2, 0xFFCFE0EEu);
        }
    }
    double v = (value < 0.0) ? 0.0 : (value > 1.0 ? 1.0 : value);
    const double ang = (-120.0 + 240.0 * v) * 3.14159265358979323846 / 180.0;
    for (int t = 0; t < r - 12; ++t) {
        const int x = cx + static_cast<int>(cos(ang) * t);
        const int y = cy + static_cast<int>(sin(ang) * t);
        fillRect(canvas, x - 1, y - 1, x + 2, y + 2, 0xFFFF7040u);
    }
    fillRect(canvas, cx - 5, cy - 5, cx + 5, cy + 5, 0xFFE8E8E8u);

    const int barW = static_cast<int>((canvas->width - 24) * v);
    fillRect(canvas, 12, canvas->height - 16, 12 + barW, canvas->height - 8, 0xFF40FF80u);
}

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
