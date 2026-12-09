#pragma once
#include <stdint.h>
#include <stddef.h>
#include <windows.h>

#if defined(_M_IX86) || defined(__i386__)
#define FSX_CDECL   __cdecl
#define FSX_STDCALL __stdcall
#else
#define FSX_CDECL
#define FSX_STDCALL
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// FSX Core Geodesic & Math Types (from util.dll / g3d.dll / sim1.dll)
// ============================================================================

// 48-bit fixed-point Latitude / Longitude / Altitude (24 bytes)
// Observed in util.dll ord:109, ord:114, ord:116, ord:117:
//   - Stored as 3 x 64-bit values with low 16 bits masked (& 0xffffffffffff0000)
//   - Lat scale: 111130.55555555556 m/deg; Lon scale: 11930464.711111112 * 65536
typedef struct LATLONALT {
    int64_t alt;   // 48-bit fixed-point altitude (meters * 2^32 in high 48 bits)
    int64_t lat;   // 48-bit fixed-point latitude
    int64_t lon;   // 48-bit fixed-point longitude
} LATLONALT;

typedef struct XYZF64 {
    double x;
    double y;
    double z;
} XYZF64;

typedef struct _llaf64 {
    double lat;
    double lon;
    double alt;
} LLAF64;

// ============================================================================
// API.DLL Recovered Ordinals (28+ callers across FSX suite)
// ============================================================================

typedef struct FSX_HostCallbacks {
    void* cb0;
    void* cb1;
    void* cb2;
    void* cb3;
} FSX_HostCallbacks;

uint32_t FSX_CDECL FSX_IsSteamCoExistence(void);
int FSX_CDECL FSX_API_SetHostCallbacks(const FSX_HostCallbacks* cb);
int FSX_CDECL FSX_MemInit(void);
void FSX_CDECL FSX_MemShutdown(void);
int FSX_CDECL FSX_MemAlloc(int flags, SIZE_T size, void** out_ptr, int zero_init);
int FSX_CDECL FSX_MemFree(void** ptr);
int FSX_CDECL FSX_MemMove(void* dst, const void* src, size_t size);
LPSTR FSX_CDECL FSX_StrNCopyMBCS(LPSTR dst, const char* src, int max_bytes);
int FSX_CDECL FSX_SafeStrLen(const char* s);
void FSX_CDECL FSX_StrICmpMBCS(const unsigned char* a, const unsigned char* b);
void** FSX_CDECL GetApplication(void);

// ============================================================================
// UTIL.DLL Recovered Ordinals
// ============================================================================

int FSX_CDECL FSX_QueryInterface(void* obj, const GUID* iid_expected, const GUID* iid_actual, void** out);
int FSX_CDECL FSX_ShowFormattedAlert(uint32_t flags, uint32_t p2, uint32_t p3,
                                     void* p4, void* p5, void* p6, uint32_t p7, char* p8);
void FSX_CDECL FSX_LatLonAlt_ToMetersOffset(const LATLONALT* a, const LATLONALT* b, XYZF64* out_meters);
void FSX_CDECL FSX_MetersToLatLonAlt(const XYZF64* meters, LATLONALT* out_lla);
void FSX_CDECL FSX_LatLonAlt_ToDegrees(const LATLONALT* lla, double* out_deg);
void FSX_CDECL FSX_LatLonAlt_AddMetersOffset(const XYZF64* offset_m, const LATLONALT* base_lla, LATLONALT* out_lla);
int FSX_CDECL FSX_ParseGUID(const char* str, UUID* out_guid);

// ============================================================================
// MAIN.DLL Recovered Ordinals
// ============================================================================

bool FSX_CDECL FSX_IsSimulationActive(void);
void** FSX_CDECL FSX_GetSimTimeStruct(void);
int FSX_CDECL FSX_GetSimTimeVar(int var_id, int unit_id, double* out_val);
uint32_t FSX_CDECL FSX_GetSimTickState(void);

#ifdef __cplusplus
}
#endif
