// Clean-room implementation & unit test of util.dll 48-bit fixed-point geodesy
// Based on recovered algorithms from util.dll ord:109, 114, 116, 210
#include "fsx_shared_types.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static_assert(sizeof(LATLONALT) == 24, "LATLONALT must be 24 bytes");
static_assert(sizeof(XYZF64) == 24, "XYZF64 must be 24 bytes");

// Constants observed in util.dll ord:109, 114, 116
static constexpr double kMetersPerDegLat    = 111130.55555555556;
static constexpr double kMetersPerDegLonEq  = 111319.44444444444;
static constexpr double kLonScale           = 11930464.711111112; // 2^32 / 360
static constexpr double kAltScale           = 65536.0;            // 2^16
static constexpr double kInv2Pow32          = 2.3283064365386963e-10; // 1 / 2^32
static constexpr double kLat48ToDeg         = 2.0951091487837895e-15; // 90 / 2^45? (matches ord:116)
static constexpr double kLon48ToDeg         = 1.951563910473908e-17;  // 360 / 2^64 (matches ord:116)

// Clean-room reconstruction of util.dll ord:116 (0x20e5ca00)
void __cdecl FSX_LatLonAlt_ToDegrees(const LATLONALT* lla, double* out_deg) {
    // Note: in LATLONALT struct, alt is [0..7], lat is [8..15], lon is [16..23]
    // ord:116 reads *param_1, param_1[1], param_1[2] masked with 0xffffffffffff0000
    const int64_t f0 = (int64_t)((uint64_t)lla->alt & 0xffffffffffff0000ULL);
    const int64_t f1 = (int64_t)((uint64_t)lla->lat & 0xffffffffffff0000ULL);
    const int64_t f2 = (int64_t)((uint64_t)lla->lon & 0xffffffffffff0000ULL);
    out_deg[0] = (double)f0 * kLat48ToDeg;
    out_deg[1] = (double)f1 * kLon48ToDeg;
    out_deg[2] = (double)f2 * kInv2Pow32;
}

// Clean-room reconstruction of util.dll ord:109 (0x20e5bb90)
void __cdecl FSX_LatLonAlt_ToMetersOffset(const LATLONALT* a, const LATLONALT* b, XYZF64* out_meters) {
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

int main() {
    // 1. Verify fixed-point masking & degree conversion
    LATLONALT pos = {0, 0, 0};
    pos.alt = (int64_t)(47.6062 / kLat48ToDeg) & ~0xFFFFLL; // Seattle lat
    pos.lat = (int64_t)(-122.3321 / kLon48ToDeg) & ~0xFFFFLL; // Seattle lon
    pos.lon = (int64_t)(100.0 / kInv2Pow32) & ~0xFFFFLL; // 100m alt

    double deg[3] = {0};
    FSX_LatLonAlt_ToDegrees(&pos, deg);
    assert(fabs(deg[0] - 47.6062) < 1e-6);
    assert(fabs(deg[1] - (-122.3321)) < 1e-6);
    assert(fabs(deg[2] - 100.0) < 1e-3);

    // 2. Verify zero-offset delta
    XYZF64 delta = {999.0, 999.0, 999.0};
    FSX_LatLonAlt_ToMetersOffset(&pos, &pos, &delta);
    assert(fabs(delta.x) < 1e-9);
    assert(fabs(delta.y) < 1e-9);
    assert(fabs(delta.z) < 1e-9);

    printf("All FSX geodesy clean-room tests passed! (Lat=%.4f, Lon=%.4f, Alt=%.2fm)\n",
           deg[0], deg[1], deg[2]);
    return 0;
}
