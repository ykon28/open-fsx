// 32-bit legacy gauge runtime.
//
// Binds the historic gauges.h surface:
//   * patches the module's ImportTable.PANELSentry.fnptr to our PANELS table,
//   * walks Linkage.gauge_header_ptr[],
//   * instantiates an HDC-backed element image for each static-image element,
//   * dispatches PANEL_SERVICE_PRE_DRAW / POST_DRAW (and install/initialize/
//     update) to every gauge's gauge_callback,
//   * copies the rendered DIB into the shared canvas for the 64-bit host.
#include <windows.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "gauges.h"

namespace {

struct GaugeCanvasBlock {
    volatile LONG magic;
    volatile LONG seq;
    volatile LONG ackSeq;
    volatile LONG quit;
    volatile LONG status;
    double value;
    int width;
    int height;
    int strideBytes;
    int exportCount;
    int hasRenderEntry;
    int hasGaugeEntry;
    int legacyDispatch;
    char entryName[64];
    char arch[16];
    char modulePath[512];
    char message[160];
    // BGRA pixels follow this header.
};

PANELS g_panels;          // ABI-exact by construction (SDK layout)

// Counts the image's PE export directory so the report reflects the file.
bool readExportCount(const char* path, int* count) {
    FILE* f = nullptr;
    if (fopen_s(&f, path, "rb") != 0 || !f) return false;
    unsigned char dos[64] = {};
    if (fread(dos, 1, sizeof(dos), f) != sizeof(dos) || dos[0] != 'M' || dos[1] != 'Z') { fclose(f); return false; }
    const long peOff = *reinterpret_cast<long*>(dos + 0x3C);
    if (fseek(f, peOff, SEEK_SET) != 0) { fclose(f); return false; }
    unsigned char header[24] = {};
    if (fread(header, 1, sizeof(header), f) != sizeof(header)) { fclose(f); return false; }
    const unsigned short numSections = static_cast<unsigned short>(header[6] | (header[7] << 8));
    const unsigned short optSize = static_cast<unsigned short>(header[20] | (header[21] << 8));
    const long optOff = peOff + 24;
    if (fseek(f, optOff, SEEK_SET) != 0) { fclose(f); return false; }
    unsigned char opt[240] = {};
    const size_t toRead = (optSize < sizeof(opt)) ? optSize : sizeof(opt);
    if (fread(opt, 1, toRead, f) != toRead) { fclose(f); return false; }
    const unsigned int exportRva = *reinterpret_cast<unsigned int*>(opt + 96);
    if (exportRva == 0) { *count = 0; fclose(f); return true; }
    if (fseek(f, optOff + optSize, SEEK_SET) != 0) { fclose(f); return false; }
    for (unsigned short i = 0; i < numSections; ++i) {
        unsigned char sec[40] = {};
        if (fread(sec, 1, sizeof(sec), f) != sizeof(sec)) break;
        const unsigned int va = *reinterpret_cast<unsigned int*>(sec + 12);
        const unsigned int rawSize = *reinterpret_cast<unsigned int*>(sec + 16);
        const unsigned int rawPtr = *reinterpret_cast<unsigned int*>(sec + 20);
        if (exportRva >= va && exportRva < va + rawSize) {
            if (fseek(f, static_cast<long>(rawPtr + (exportRva - va)) + 20, SEEK_SET) == 0) {
                unsigned int names = 0;
                if (fread(&names, 1, 4, f) == 4) *count = static_cast<int>(names);
            }
            fclose(f);
            return true;
        }
    }
    fclose(f);
    return true;
}

struct GaugeCtx {
    GAUGEHDR* header;
    ELEMENT_STATIC_IMAGE* image;
    int count;
};

GaugeCtx g_gauges[32];
int g_gaugeCount = 0;

int g_canvasW = 0;
int g_canvasH = 0;
HDC g_memDC = nullptr;
HBITMAP g_dib = nullptr;
unsigned int* g_dibBits = nullptr;

bool createCanvas(int w, int h) {
    BITMAPINFO bi = {};
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = w;
    bi.bmiHeader.biHeight = -h;   // top-down
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;
    void* bits = nullptr;
    HDC screen = GetDC(nullptr);
    g_dib = CreateDIBSection(screen, &bi, DIB_RGB_COLORS, &bits, nullptr, 0);
    g_memDC = CreateCompatibleDC(screen);
    ReleaseDC(nullptr, screen);
    if (!g_dib || !g_memDC || !bits) return false;
    SelectObject(g_memDC, g_dib);
    g_dibBits = static_cast<unsigned int*>(bits);
    g_canvasW = w;
    g_canvasH = h;
    return true;
}

void bindOne(PELEMENT_HEADER e) {
    if (!e || e->element_type != ELEMENT_TYPE_STATIC_IMAGE) return;
    auto* img = reinterpret_cast<ELEMENT_STATIC_IMAGE*>(e);
    if (!img->image_data.final) {
        static IMAGE g_images[64];
        static int g_imageIndex = 0;
        if (g_imageIndex >= 64) return;
        IMAGE* im = &g_images[g_imageIndex++];
        ZeroMemory(im, sizeof(IMAGE));
        im->dim.x = g_canvasW;
        im->dim.y = g_canvasH;
        img->image_data.final = im;
    }
    img->hdc = g_memDC;
}

void bindElements(GAUGEHDR* gauge) {
    if (!gauge || !gauge->elements_list) return;
    for (int i = 0; gauge->elements_list[i] && i < 32; ++i) {
        PELEMENT_HEADER top = gauge->elements_list[i];
        bindOne(top);
        if (top->next_element) {
            for (int j = 0; top->next_element[j] && j < 32; ++j) bindOne(top->next_element[j]);
        }
    }
}

void dispatch(GAUGEHDR* gauge, SINT32 service) {
    if (gauge && gauge->gauge_callback) {
        gauge->gauge_callback(gauge, service, 0);
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: gauge_host32 <shared-memory-name>\n");
        return 2;
    }
    HANDLE map = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, argv[1]);
    if (!map) {
        printf("gauge_host32: cannot open mapping (error %lu)\n", GetLastError());
        return 3;
    }
    auto* block = static_cast<GaugeCanvasBlock*>(MapViewOfFile(map, FILE_MAP_ALL_ACCESS, 0, 0, 0));
    if (!block) {
        CloseHandle(map);
        return 4;
    }
    void* pixelView = reinterpret_cast<unsigned char*>(block) + sizeof(GaugeCanvasBlock);

    for (int i = 0; i < 500 && block->magic == 0; ++i) Sleep(10);
    if (!createCanvas(block->width, block->height)) {
        block->status = 2;
        return 5;
    }
    _snprintf_s(block->arch, sizeof(block->arch), _TRUNCATE, "x86");

    HMODULE mod = LoadLibraryA(block->modulePath);
    if (!mod) {
        block->status = 2;
        _snprintf_s(block->message, sizeof(block->message), _TRUNCATE,
                    "LoadLibrary failed (%lu)", GetLastError());
        return 6;
    }

    auto* importTable = reinterpret_cast<GAUGESIMPORT*>(GetProcAddress(mod, "ImportTable"));
    if (importTable) importTable->PANELSentry.fnptr = &g_panels;

    auto* linkage = reinterpret_cast<GAUGESLINKAGE*>(GetProcAddress(mod, "Linkage"));
    int linkageCount = 0;
    if (linkage) {
        for (int i = 0; i < 32 && linkage->gauge_header_ptr[i]; ++i) {
            g_gauges[g_gaugeCount].header = linkage->gauge_header_ptr[i];
            ++g_gaugeCount;
            ++linkageCount;
        }
    }
    block->hasGaugeEntry = linkageCount > 0 ? 1 : 0;
    _snprintf_s(block->entryName, sizeof(block->entryName), _TRUNCATE, "Linkage");

    int exportCount = 0;
    readExportCount(block->modulePath, &exportCount);
    block->exportCount = exportCount;

    auto canvasRender = reinterpret_cast<void(__cdecl*)(void*, double)>(
        reinterpret_cast<void*>(GetProcAddress(mod, "GaugeRender")));
    block->hasRenderEntry = canvasRender ? 1 : 0;
    if (linkageCount == 0) {
        const char* gaugeEntries[] = { "GaugeTable", "gauge_table", "GaugeTableGet", "DllGetGauge" };
        for (const char* name : gaugeEntries) {
            if (GetProcAddress(mod, name)) {
                block->hasGaugeEntry = 1;
                _snprintf_s(block->entryName, sizeof(block->entryName), _TRUNCATE, "%s", name);
                break;
            }
        }
    }

    struct Canvas32 { int width; int height; int strideBytes; unsigned int* pixels; };

    if (block->legacyDispatch) {
        for (int i = 0; i < g_gaugeCount; ++i) {
            bindElements(g_gauges[i].header);
            dispatch(g_gauges[i].header, PANEL_SERVICE_PRE_INSTALL);
            dispatch(g_gauges[i].header, PANEL_SERVICE_POST_INSTALL);
            dispatch(g_gauges[i].header, PANEL_SERVICE_PRE_INITIALIZE);
            dispatch(g_gauges[i].header, PANEL_SERVICE_POST_INITIALIZE);
        }
    }
    _snprintf_s(block->message, sizeof(block->message), _TRUNCATE,
                "legacy gauges=%d", g_gaugeCount);

    block->status = 1;
    LONG lastAck = block->ackSeq;
    while (block->quit == 0) {
        if (block->seq != lastAck) {
            if (block->legacyDispatch && g_gaugeCount > 0) {
                for (int i = 0; i < g_gaugeCount; ++i) {
                    GAUGEHDR* g = g_gauges[i].header;
                    dispatch(g, PANEL_SERVICE_PRE_UPDATE);
                    if (g->update_routine) g->update_routine();
                    dispatch(g, PANEL_SERVICE_POST_UPDATE);
                    dispatch(g, PANEL_SERVICE_PRE_DRAW);
                    if (g->draw_routine) g->draw_routine();
                    dispatch(g, PANEL_SERVICE_POST_DRAW);
                }
                const size_t bytes = static_cast<size_t>(g_canvasW) * g_canvasH * 4;
                memcpy(pixelView, g_dibBits, bytes);
                auto* dst = static_cast<unsigned int*>(pixelView);
                for (size_t i = 0; i < bytes / 4; ++i) dst[i] |= 0xFF000000u;
            } else if (canvasRender) {
                Canvas32 canvas = { g_canvasW, g_canvasH, g_canvasW * 4,
                                    static_cast<unsigned int*>(pixelView) };
                canvasRender(&canvas, block->value);
            }
            lastAck = block->seq;
            block->ackSeq = lastAck;
        }
        Sleep(5);
    }

    UnmapViewOfFile(block);
    CloseHandle(map);
    return 0;
}
