// Unit test verifying clean-room visualfx.dll ordinals 1..7 and particle lifecycle.
#include <windows.h>
#include <stdio.h>

struct VFXState {
    double x, y, z;
    double size;
    double alpha;
    int    type;
    float  r, g, b;
};

static bool check(bool cond, const char* msg) {
    if (!cond) {
        fprintf(stderr, "[FAIL] %s\n", msg);
        return false;
    }
    return true;
}

int main() {
    HMODULE hVfx = LoadLibraryA("visualfx.dll");
    if (!check(hVfx != nullptr, "LoadLibrary(visualfx.dll)")) return 1;

    using InitFn   = int(__cdecl*)(int);
    using DeinitFn = void(__cdecl*)(void);
    using SpawnFn  = int(__cdecl*)(int, double, double, double, double, double, double, double, double, double);
    using EmitFn   = int(__cdecl*)(int, double, double, double, double, double, double, int, double, double, double, double);
    using TickFn   = int(__cdecl*)(double);
    using CountFn  = int(__cdecl*)(void);
    using GetFn    = int(__cdecl*)(int, VFXState*);

    auto pInit   = reinterpret_cast<InitFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(1))));
    auto pDeinit = reinterpret_cast<DeinitFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(2))));
    auto pSpawn  = reinterpret_cast<SpawnFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(3))));
    auto pEmit   = reinterpret_cast<EmitFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(4))));
    auto pTick   = reinterpret_cast<TickFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(5))));
    auto pCount  = reinterpret_cast<CountFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(6))));
    auto pGet    = reinterpret_cast<GetFn>(reinterpret_cast<void*>(GetProcAddress(hVfx, MAKEINTRESOURCEA(7))));

    if (!check(pInit && pDeinit && pSpawn && pEmit && pTick && pCount && pGet, "All 7 ordinals resolved")) return 1;

    if (!check(pInit(256) == 0, "VFX_Init")) return 1;
    if (!check(pSpawn(0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.5, 4.0) == 0, "VFX_Spawn smoke")) return 1;
    if (!check(pEmit(1, 5.0, 0.0, 0.0, 1.0, 0.5, 0.0, 10, 1.5, 1.0, 0.4, 2.0) == 10, "VFX_Emit dust burst")) return 1;
    if (!check(pCount() == 11, "VFX_Count == 11")) return 1;

    pTick(0.25);
    VFXState s = {};
    if (!check(pGet(0, &s) == 0, "VFX_Get(0)")) return 1;
    if (!check(s.y > 1.0 && s.size > 0.5 && s.alpha > 0.0, "Smoke rises, grows, and fades in")) return 1;

    // Advance past all particle lifetimes and verify cleanup.
    for (int i = 0; i < 10; ++i) pTick(0.4);
    if (!check(pCount() == 0, "All particles retired after lifetime")) return 1;

    pDeinit();
    FreeLibrary(hVfx);
    printf("[PASS] visualfx_test: smokeY=%.2f smokeSize=%.2f alpha=%.2f\n", s.y, s.size, s.alpha);
    return 0;
}
