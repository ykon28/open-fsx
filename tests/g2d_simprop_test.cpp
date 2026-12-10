#include <windows.h>
#include <assert.h>
#include <stdlib.h>
#ifdef _MSC_VER
#include <crtdbg.h>
#endif
#include <stdint.h>
#include <stdio.h>
#include <string.h>

template <typename Fn>
static Fn resolve_ord(HMODULE mod, WORD ord) {
    FARPROC proc = GetProcAddress(mod, MAKEINTRESOURCEA(ord));
    assert(proc != nullptr);
    return reinterpret_cast<Fn>(reinterpret_cast<void*>(proc));
}

static void test_g2d_d3d11() {
    HMODULE hG2d = LoadLibraryA("g2d.dll");
    assert(hG2d != nullptr);

    using InitFn     = void(__cdecl*)(void);
    using DeinitFn   = void(__cdecl*)(void);
    using IsD3D10Fn  = uint32_t(__cdecl*)(void);
    using GetDevFn   = void*(__cdecl*)(void);
    using Draw2DFn   = int(__cdecl*)(uint32_t, uint32_t, uint32_t, uint32_t);
    using Init2DFn   = void(__cdecl*)(void);

    auto pInit     = resolve_ord<InitFn>(hG2d, 1);
    auto pDeinit   = resolve_ord<DeinitFn>(hG2d, 2);
    auto pIsD3D10  = resolve_ord<IsD3D10Fn>(hG2d, 3);
    auto pGetDev   = resolve_ord<GetDevFn>(hG2d, 4);
    auto pDraw2D   = resolve_ord<Draw2DFn>(hG2d, 8);
    auto pInit2D   = resolve_ord<Init2DFn>(hG2d, 12);
    auto pDrawGps  = resolve_ord<int(__cdecl*)(const void*)>(hG2d, 24);
    assert(pDrawGps != nullptr);

    pInit();
    assert(pIsD3D10() == 1);
    void* dev = pGetDev();
    assert(dev != nullptr);

    // Verify CGraphicsDevice vtable slot 4 (+0x10) returns 0 (initialized)
    using StatusFn = int(__stdcall*)(void*);
    void** vtable = *reinterpret_cast<void***>(dev);
    auto pStatus = reinterpret_cast<StatusFn>(vtable[4]);
    assert(pStatus(dev) == 0);

    pInit2D();
    assert(pDraw2D(0, 0, 100, 100) == 0);

    using HitGpsFn = int(__cdecl*)(int, int, int, int*, int*);
    auto pHitGps = resolve_ord<HitGpsFn>(hG2d, 25);
    assert(resolve_ord<void*>(hG2d, 24) != nullptr);
    int gAct = -1, gIdx = -1;
    assert(pHitGps(0, 0, 0, &gAct, &gIdx) == 0);

    pDeinit();
    assert(pGetDev() == nullptr);
    assert(pIsD3D10() == 0);

    FreeLibrary(hG2d);
    printf("[PASS] g2d.dll D3D11 backend & CGraphicsDevice vtable verification\n");
}

static void test_simprop_spb_xml() {
    HMODULE hSimProp = LoadLibraryA("simprop.dll");
    assert(hSimProp != nullptr);

    using ModInitFn  = int(__cdecl*)(HMODULE);
    using CreateFn   = int(__cdecl*)(void**);
    using SetBoolFn  = int(__cdecl*)(void*, const char*, int);
    using GetBoolFn  = int(__cdecl*)(void*, const char*, int*);
    using SetLongFn  = int(__cdecl*)(void*, const char*, int32_t);
    using GetLongFn  = int(__cdecl*)(void*, const char*, int32_t*);
    using SetTextFn  = int(__cdecl*)(void*, const char*, const char*);
    using GetTextFn  = int(__cdecl*)(void*, const char*, char*, uint32_t);
    using WriteFn    = int(__cdecl*)(void*, const char*, uint32_t, void*);
    using ReadFn     = int(__cdecl*)(const char*, void*, void*, uint32_t, int, uint32_t, void**);

    auto pModInit = resolve_ord<ModInitFn>(hSimProp, 15);
    auto pCreate  = resolve_ord<CreateFn>(hSimProp, 32);
    auto pSetBool = resolve_ord<SetBoolFn>(hSimProp, 57);
    auto pGetBool = resolve_ord<GetBoolFn>(hSimProp, 33);
    auto pSetLong = resolve_ord<SetLongFn>(hSimProp, 69);
    auto pGetLong = resolve_ord<GetLongFn>(hSimProp, 47);
    auto pSetText = resolve_ord<SetTextFn>(hSimProp, 71);
    auto pGetText = resolve_ord<GetTextFn>(hSimProp, 50);
    auto pWrite   = resolve_ord<WriteFn>(hSimProp, 8);
    auto pRead    = resolve_ord<ReadFn>(hSimProp, 52);

    assert(pModInit(hSimProp) >= 0);

    void* set = nullptr;
    assert(pCreate(&set) == 0 && set != nullptr);
    assert(pSetBool(set, "D3D10", 1) == 0);
    assert(pSetLong(set, "MaxRate", 60) == 0);
    assert(pSetText(set, "Title", "FSX_CleanRoom") == 0);

    // 1. Round-trip binary .spb (0xEBAC magic via flags & 0x200)
    const char* spbPath = "test_config.spb";
    assert(pWrite(set, spbPath, 0x200, nullptr) == 0);

    void* loadedSpb = nullptr;
    assert(pRead(spbPath, nullptr, nullptr, 0, 0, 0, &loadedSpb) == 0 && loadedSpb != nullptr);
    int bVal = 0;
    int32_t lVal = 0;
    char tBuf[64] = {};
    assert(pGetBool(loadedSpb, "D3D10", &bVal) == 0 && bVal == 1);
    assert(pGetLong(loadedSpb, "MaxRate", &lVal) == 0 && lVal == 60);
    assert(pGetText(loadedSpb, "Title", tBuf, sizeof(tBuf)) == 0 && strcmp(tBuf, "FSX_CleanRoom") == 0);

    // 2. Round-trip XML (flags == 0)
    const char* xmlPath = "test_config.xml";
    assert(pWrite(set, xmlPath, 0, nullptr) == 0);

    void* loadedXml = nullptr;
    assert(pRead(xmlPath, nullptr, nullptr, 0, 0, 0, &loadedXml) == 0 && loadedXml != nullptr);
    bVal = 0; lVal = 0; tBuf[0] = '\0';
    assert(pGetBool(loadedXml, "D3D10", &bVal) == 0 && bVal == 1);
    assert(pGetLong(loadedXml, "MaxRate", &lVal) == 0 && lVal == 60);
    assert(pGetText(loadedXml, "Title", tBuf, sizeof(tBuf)) == 0 && strcmp(tBuf, "FSX_CleanRoom") == 0);

    // 3. Validate against real SimPropCompiler.exe .spb output (sample_simprop.spb)
    const char* prodSpbPath = "C:\\tmp\\FSX\\tests\\fixtures\\sample_simprop.spb";
    void* prodSpb = nullptr;
    if (GetFileAttributesA(prodSpbPath) != INVALID_FILE_ATTRIBUTES) {
        assert(pRead(prodSpbPath, nullptr, nullptr, 0, 0, 0, &prodSpb) == 0 && prodSpb != nullptr);
        int32_t symCount = 0;
        assert(pGetLong(prodSpb, "#spb_symbol_count", &symCount) == 0 && symCount == 6);
        assert(pGetText(prodSpb, "sym:2", tBuf, sizeof(tBuf)) == 0 && strcmp(tBuf, "AceXML") == 0);
        assert(pGetText(prodSpb, "sym:4", tBuf, sizeof(tBuf)) == 0 && strcmp(tBuf, "Test") == 0);
        assert(pGetText(prodSpb, "sym:5", tBuf, sizeof(tBuf)) == 0 && strcmp(tBuf, "sample_simprop.spb") == 0);
        printf("[PASS] Real SimPropCompiler.exe .spb schema validation (symCount=%d)\n", symCount);
    }

    DeleteFileA(spbPath);
    DeleteFileA(xmlPath);
    FreeLibrary(hSimProp);
    printf("[PASS] simprop.dll .spb (0xEBAC) & XML parser verification\n");
}

int main() {
#ifdef _MSC_VER
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
    _CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
#endif
    test_g2d_d3d11();
    test_simprop_spb_xml();
    printf("All Phase 7 g2d + simprop tests passed!\n");
    return 0;
}
