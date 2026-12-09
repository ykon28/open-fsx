// Clean-room implementation of util.dll ordinal exports
#include "../fsx_shared_types.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static constexpr double kMetersPerDegLonEq = 111319.44444444444;
static constexpr double kInv2Pow32         = 2.3283064365386963e-10;
static constexpr double kLat48ToDeg        = 2.0951091487837895e-15;
static constexpr double kLon48ToDeg        = 1.951563910473908e-17;

extern "C" {

int __cdecl FSX_QueryInterface(void* obj, const GUID* iid_expected, const GUID* iid_actual, void** out) {
    if (!out) return E_POINTER;
    *out = nullptr;
    if (!obj || !iid_expected || !iid_actual) return E_INVALIDARG;
    if (memcmp(iid_expected, iid_actual, sizeof(GUID)) == 0) {
        *out = obj;
        return S_OK;
    }
    return E_NOINTERFACE;
}

int __cdecl FSX_ShowFormattedAlert(uint32_t flags, uint32_t p2, uint32_t p3,
                                   void* p4, void* p5, void* p6, uint32_t p7, char* p8) {
    (void)p2; (void)p3; (void)p4; (void)p5; (void)p6; (void)p7;
    if (p8 && *p8) {
        fprintf(stderr, "[FSX Alert flags=0x%x] %s\n", flags, p8);
    }
    return 0;
}

void __cdecl FSX_LatLonAlt_ToDegrees(const LATLONALT* lla, double* out_deg) {
    if (!lla || !out_deg) return;
    const int64_t f0 = (int64_t)((uint64_t)lla->alt & 0xffffffffffff0000ULL);
    const int64_t f1 = (int64_t)((uint64_t)lla->lat & 0xffffffffffff0000ULL);
    const int64_t f2 = (int64_t)((uint64_t)lla->lon & 0xffffffffffff0000ULL);
    out_deg[0] = (double)f0 * kLat48ToDeg;
    out_deg[1] = (double)f1 * kLon48ToDeg;
    out_deg[2] = (double)f2 * kInv2Pow32;
}

void __cdecl FSX_LatLonAlt_ToMetersOffset(const LATLONALT* a, const LATLONALT* b, XYZF64* out_meters) {
    if (!a || !b || !out_meters) return;
    double degA[3] = {0};
    FSX_LatLonAlt_ToDegrees(a, degA);
    const double latRad = degA[0] * (3.14159265358979323846 / 180.0);

    const int64_t dLon = (int64_t)((uint64_t)(a->lat - b->lat) & 0xffffffffffff0000ULL);
    const int64_t dAlt = (int64_t)((uint64_t)(a->lon - b->lon) & 0xffffffffffff0000ULL);
    const int64_t dLat = (int64_t)((uint64_t)(a->alt - b->alt) & 0xffffffffffff0000ULL);

    out_meters->x = (double)dLon * kLon48ToDeg * cos(latRad) * kMetersPerDegLonEq;
    out_meters->y = (double)dAlt * kInv2Pow32;
    out_meters->z = (double)dLat * kInv2Pow32;
}

void __cdecl FSX_MetersToLatLonAlt(const XYZF64* meters, LATLONALT* out_lla) {
    if (!meters || !out_lla) return;
    const double degLat = meters->z / 111130.55555555556;
    const double degLon = meters->x / kMetersPerDegLonEq;
    out_lla->alt = (int64_t)(degLat / kLat48ToDeg) & ~0xFFFFLL;
    out_lla->lat = (int64_t)(degLon / kLon48ToDeg) & ~0xFFFFLL;
    out_lla->lon = (int64_t)(meters->y / kInv2Pow32) & ~0xFFFFLL;
}

void __cdecl FSX_LatLonAlt_AddMetersOffset(const XYZF64* offset_m, const LATLONALT* base_lla, LATLONALT* out_lla) {
    if (!offset_m || !base_lla || !out_lla) return;
    double deg[3] = {0};
    FSX_LatLonAlt_ToDegrees(base_lla, deg);
    const double latRad = deg[0] * (3.14159265358979323846 / 180.0);
    const double cosLat = cos(latRad);
    const double dLatDeg = offset_m->z / 111130.55555555556;
    const double dLonDeg = (fabs(cosLat) > 1e-9) ? (offset_m->x / (kMetersPerDegLonEq * cosLat)) : 0.0;

    out_lla->alt = (int64_t)((deg[0] + dLatDeg) / kLat48ToDeg) & ~0xFFFFLL;
    out_lla->lat = (int64_t)((deg[1] + dLonDeg) / kLon48ToDeg) & ~0xFFFFLL;
    out_lla->lon = (int64_t)((deg[2] + offset_m->y) / kInv2Pow32) & ~0xFFFFLL;
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

int __cdecl FSX_ParseGUID(const char* str, UUID* out_guid) {
    if (!str || !out_guid) return 0;
    if (*str == '{') ++str;

    uint32_t d1 = 0;
    uint16_t d2 = 0, d3 = 0;
    uint8_t d4[8] = {0};

    // Parse 8-4-4-4-12 hex digits
    for (int i = 0; i < 8; ++i) {
        int v = hex_val(*str++);
        if (v < 0) return 0;
        d1 = (d1 << 4) | (uint32_t)v;
    }
    if (*str++ != '-') return 0;

    for (int i = 0; i < 4; ++i) {
        int v = hex_val(*str++);
        if (v < 0) return 0;
        d2 = (uint16_t)((d2 << 4) | v);
    }
    if (*str++ != '-') return 0;

    for (int i = 0; i < 4; ++i) {
        int v = hex_val(*str++);
        if (v < 0) return 0;
        d3 = (uint16_t)((d3 << 4) | v);
    }
    if (*str++ != '-') return 0;

    for (int i = 0; i < 2; ++i) {
        int hi = hex_val(*str++), lo = hex_val(*str++);
        if (hi < 0 || lo < 0) return 0;
        d4[i] = (uint8_t)((hi << 4) | lo);
    }
    if (*str++ != '-') return 0;

    for (int i = 2; i < 8; ++i) {
        int hi = hex_val(*str++), lo = hex_val(*str++);
        if (hi < 0 || lo < 0) return 0;
        d4[i] = (uint8_t)((hi << 4) | lo);
    }

    out_guid->Data1 = d1;
    out_guid->Data2 = d2;
    out_guid->Data3 = d3;
    memcpy(out_guid->Data4, d4, 8);
    return 1;
}

} // extern "C"
