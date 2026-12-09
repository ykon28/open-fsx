#include "../fsx_shared_types.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

template <typename Fn>
static Fn resolve_ordinal(HMODULE mod, WORD ord) {
    FARPROC proc = GetProcAddress(mod, MAKEINTRESOURCEA(ord));
    assert(proc != nullptr && "Missing expected ordinal export");
    return reinterpret_cast<Fn>(reinterpret_cast<void*>(proc));
}

static void test_util_dll() {
    HMODULE hUtil = LoadLibraryA("util.dll");
    assert(hUtil != nullptr);

    using ToDegFn    = void(__cdecl*)(const LATLONALT*, double*);
    using ToMetersFn = void(__cdecl*)(const LATLONALT*, const LATLONALT*, XYZF64*);
    using MetersToLlaFn = void(__cdecl*)(const XYZF64*, LATLONALT*);
    using AddOffsetFn = void(__cdecl*)(const XYZF64*, const LATLONALT*, LATLONALT*);
    using ParseGuidFn = int(__cdecl*)(const char*, UUID*);
    using QiFn        = int(__cdecl*)(void*, const GUID*, const GUID*, void**);

    auto pToDeg      = resolve_ordinal<ToDegFn>(hUtil, 116);
    auto pToMeters   = resolve_ordinal<ToMetersFn>(hUtil, 109);
    auto pMetersToLla = resolve_ordinal<MetersToLlaFn>(hUtil, 114);
    auto pAddOffset  = resolve_ordinal<AddOffsetFn>(hUtil, 117);
    auto pParseGuid  = resolve_ordinal<ParseGuidFn>(hUtil, 210);
    auto pQI         = resolve_ordinal<QiFn>(hUtil, 1);

    // Geodesy round-trip
    XYZF64 origin_m = {0.0, 250.0, 0.0};
    LATLONALT base_lla = {};
    pMetersToLla(&origin_m, &base_lla);

    XYZF64 delta_m = {500.0, 50.0, 1000.0};
    LATLONALT moved_lla = {};
    pAddOffset(&delta_m, &base_lla, &moved_lla);

    double deg[3] = {};
    pToDeg(&moved_lla, deg);
    assert(fabs(deg[2] - 300.0) < 1e-3);

    XYZF64 zero_delta = {1.0, 1.0, 1.0};
    pToMeters(&moved_lla, &moved_lla, &zero_delta);
    assert(fabs(zero_delta.x) < 1e-9);
    assert(fabs(zero_delta.y) < 1e-9);
    assert(fabs(zero_delta.z) < 1e-9);

    // GUID parsing
    UUID g1 = {}, g2 = {};
    assert(pParseGuid("{12345678-1234-5678-9ABC-DEF012345678}", &g1) == 1);
    assert(pParseGuid("12345678-1234-5678-9abc-def012345678", &g2) == 1);
    assert(g1.Data1 == 0x12345678 && g1.Data2 == 0x1234 && g1.Data3 == 0x5678);
    assert(memcmp(&g1, &g2, sizeof(UUID)) == 0);
    assert(pParseGuid("not-a-guid", &g1) == 0);

    // QueryInterface helper
    int dummyObj = 42;
    void* outObj = nullptr;
    assert(pQI(&dummyObj, &g1, &g2, &outObj) == S_OK && outObj == &dummyObj);

    FreeLibrary(hUtil);
    printf("[PASS] util.dll ordinal verification\n");
}

static void test_api_dll() {
    HMODULE hApi = LoadLibraryA("API.dll");
    assert(hApi != nullptr);

    using MemInitFn     = int(__cdecl*)(void);
    using MemShutdownFn = void(__cdecl*)(void);
    using MemAllocFn    = int(__cdecl*)(int, SIZE_T, void**, int);
    using MemFreeFn     = int(__cdecl*)(void**);
    using MemMoveFn     = int(__cdecl*)(void*, const void*, size_t);
    using StrNCopyFn    = LPSTR(__cdecl*)(LPSTR, const char*, int);
    using SafeStrLenFn  = int(__cdecl*)(const char*);
    using GetAppFn      = void**(__cdecl*)(void);

    auto pMemInit     = resolve_ordinal<MemInitFn>(hApi, 104);
    auto pMemShutdown = resolve_ordinal<MemShutdownFn>(hApi, 105);
    auto pMemAlloc    = resolve_ordinal<MemAllocFn>(hApi, 107);
    auto pMemFree     = resolve_ordinal<MemFreeFn>(hApi, 109);
    auto pMemMove     = resolve_ordinal<MemMoveFn>(hApi, 111);
    auto pStrNCopy    = resolve_ordinal<StrNCopyFn>(hApi, 158);
    auto pSafeStrLen  = resolve_ordinal<SafeStrLenFn>(hApi, 160);
    auto pGetApp      = reinterpret_cast<GetAppFn>(reinterpret_cast<void*>(GetProcAddress(hApi, "GetApplication")));
    assert(pGetApp != nullptr);

    assert(pMemInit() == 1);
    void* buf = nullptr;
    assert(pMemAlloc(0, 64, &buf, 1) == 1 && buf != nullptr);
    const char* msg = "FSX_SHIM";
    assert(pMemMove(buf, msg, 9) == 1);
    assert(strcmp(static_cast<const char*>(buf), "FSX_SHIM") == 0);
    assert(pMemFree(&buf) == 1 && buf == nullptr);
    pMemShutdown();

    char outStr[8] = {};
    pStrNCopy(outStr, "ABCDEFGHIJ", sizeof(outStr));
    assert(pSafeStrLen(outStr) == 7);
    assert(pSafeStrLen(nullptr) == 0);
    assert(pGetApp() != nullptr);

    FreeLibrary(hApi);
    printf("[PASS] API.dll ordinal verification\n");
}

static void test_simscheduler_dll() {
    HMODULE hSched = LoadLibraryA("simscheduler.dll");
    assert(hSched != nullptr);

    using InitFn       = int(__cdecl*)(void);
    using DeinitFn     = void(__cdecl*)(void);
    using GetSchedFn   = void*(__cdecl*)(void);
    using SetCbFn      = void(__cdecl*)(void*);
    using SetSimObjFn  = void(__cdecl*)(int*);
    using GetDtFn      = double(__cdecl*)(void);
    using GetEffRateFn = int32_t(__cdecl*)(void);
    using SetRateFn    = void(__cdecl*)(int32_t);
    using GetRateFn    = int32_t(__cdecl*)(void);

    auto pInit       = resolve_ordinal<InitFn>(hSched, 1);
    auto pDeinit     = resolve_ordinal<DeinitFn>(hSched, 2);
    auto pGetSched   = resolve_ordinal<GetSchedFn>(hSched, 3);
    auto pSetCb      = resolve_ordinal<SetCbFn>(hSched, 4);
    auto pSetSimObj  = resolve_ordinal<SetSimObjFn>(hSched, 5);
    auto pGetDt      = resolve_ordinal<GetDtFn>(hSched, 6);
    auto pGetEffRate = resolve_ordinal<GetEffRateFn>(hSched, 7);
    auto pSetRate    = resolve_ordinal<SetRateFn>(hSched, 8);
    auto pGetRate    = resolve_ordinal<GetRateFn>(hSched, 9);

    assert(pInit() == 1);
    assert(pGetSched() != nullptr);
    int fakeObj = 7;
    pSetCb(reinterpret_cast<void*>(0x1234));
    pSetSimObj(&fakeObj);
    assert(pGetDt() > 0.0);

    pSetRate(25);
    assert(pGetRate() == 25);
    assert(pGetEffRate() == 25);

    pSetRate(120);
    assert(pGetRate() == 120);
    assert(pGetEffRate() == 60); // Clamped to maxRate (60)

    pDeinit();
    FreeLibrary(hSched);
    printf("[PASS] simscheduler.dll ordinal verification\n");
}

int main() {
    test_util_dll();
    test_api_dll();
    test_simscheduler_dll();
    printf("All FSX ordinal DLL shim tests passed!\n");
    return 0;
}
