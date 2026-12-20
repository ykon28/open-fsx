// 32-bit legacy gauge fixture.
//
// Written against the SDK gauges.h ABI: it exports ImportTable and Linkage
// exactly like a shipping gauge, and draws in PANEL_SERVICE_PRE_DRAW with GDI
// into the HDC the host binds to the element.
#include <windows.h>
#include <math.h>

#include "gauges.h"

namespace {

int g_frames = 0;

void FSAPI ModuleInit(void) {}
void FSAPI ModuleDeinit(void) {}

} // namespace

GAUGESIMPORT ImportTable = {
    { 0x0000000F, (PPANELS)NULL },
    { 0x00000000, NULL }
};

static void FSAPI GaugeCallback(PGAUGEHDR pgauge, SINT32 service_id, UINT32 extra_data) {
    (void)extra_data;
    if (service_id != PANEL_SERVICE_PRE_DRAW) return;
    if (!pgauge || !pgauge->elements_list || !pgauge->elements_list[0]) return;

    PELEMENT_HEADER first = pgauge->elements_list[0];
    if (!first) return;
    auto* img = reinterpret_cast<ELEMENT_STATIC_IMAGE*>(first);
    if (!img->hdc || !img->image_data.final) return;

    HDC hdc = img->hdc;
    const int w = static_cast<int>(img->image_data.final->dim.x);
    const int h = static_cast<int>(img->image_data.final->dim.y);
    if (w <= 0 || h <= 0) return;

    SelectObject(hdc, GetStockObject(BLACK_BRUSH));
    SelectObject(hdc, GetStockObject(WHITE_PEN));
    Rectangle(hdc, 0, 0, w, h);

    SelectObject(hdc, GetStockObject(WHITE_PEN));
    SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Ellipse(hdc, 6, 6, w - 6, h - 6);

    const int cx = w / 2, cy = h / 2;
    const int r = (w < h ? w : h) / 2 - 12;
    for (int i = 0; i < 12; ++i) {
        const double a = (i * 30.0) * 3.14159265358979323846 / 180.0;
        const int x0 = cx + static_cast<int>(cos(a) * (r - 8));
        const int y0 = cy + static_cast<int>(sin(a) * (r - 8));
        const int x1 = cx + static_cast<int>(cos(a) * r);
        const int y1 = cy + static_cast<int>(sin(a) * r);
        MoveToEx(hdc, x0, y0, nullptr);
        LineTo(hdc, x1, y1);
    }

    const double phase = (g_frames++ % 120) / 120.0;
    const double ang = (-120.0 + 240.0 * phase) * 3.14159265358979323846 / 180.0;
    HPEN needle = CreatePen(PS_SOLID, 3, RGB(255, 120, 40));
    HGDIOBJ oldPen = SelectObject(hdc, needle);
    MoveToEx(hdc, cx, cy, nullptr);
    LineTo(hdc, cx + static_cast<int>(cos(ang) * (r - 14)),
               cy + static_cast<int>(sin(ang) * (r - 14)));
    SelectObject(hdc, oldPen);
    DeleteObject(needle);

    HBRUSH bar = CreateSolidBrush(RGB(60, 230, 120));
    RECT rc = { 12, h - 16, 12 + static_cast<int>((w - 24) * phase), h - 8 };
    FillRect(hdc, &rc, bar);
    DeleteObject(bar);
}

static GAUGEHDR g_gauge = {};
static ELEMENT_STATIC_IMAGE g_image = {};
static PELEMENT_HEADER g_elements[] = { &g_image.header, nullptr };

extern "C" __declspec(dllexport) GAUGESLINKAGE Linkage = {
    0x00000013,
    ModuleInit,
    ModuleDeinit,
    0,
    0,
    0x00000013,
    { &g_gauge, 0 }
};

BOOL APIENTRY DllMain(HMODULE, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) {
        ZeroMemory(&g_image, sizeof(g_image));
        g_image.element_type = ELEMENT_TYPE_STATIC_IMAGE;
        g_elements[0] = &g_image.header;
        g_elements[1] = nullptr;

        ZeroMemory(&g_gauge, sizeof(g_gauge));
        g_gauge.gauge_header_version = 0x00001000;
        g_gauge.gauge_name = const_cast<char*>("Legacy Gauge");
        g_gauge.elements_list = g_elements;
        g_gauge.gauge_callback = GaugeCallback;
        g_gauge.size_x_mm = 100;
        g_gauge.size_y_mm = 100;
    }
    return TRUE;
}
