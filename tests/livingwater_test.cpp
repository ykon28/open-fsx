// Unit test verifying clean-room livingwater.dll ordinals 1..12 and wave physics.
#include <windows.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static bool check(bool cond, const char* msg) {
    if (!cond) {
        fprintf(stderr, "[FAIL] %s\n", msg);
        return false;
    }
    return true;
}

int main() {
    HMODULE hLw = LoadLibraryA("livingwater.dll");
    if (!check(hLw != nullptr, "LoadLibrary(livingwater.dll)")) return 1;

    using InitFn      = int(__cdecl*)(double, double);
    using DeinitFn    = void(__cdecl*)(void);
    using SetWindFn   = int(__cdecl*)(double, double);
    using UpdateFn    = int(__cdecl*)(double);
    using GetStateFn  = int(__cdecl*)(double*, double*, double*, double*);
    using HeightFn    = int(__cdecl*)(double, double, double*);
    using NormalFn    = int(__cdecl*)(double, double, double*, double*, double*);
    using FoamFn      = int(__cdecl*)(double, double, double*);
    using SetQualFn   = int(__cdecl*)(int);
    using SetLevelFn  = int(__cdecl*)(double);
    using PeriodFn    = double(__cdecl*)(void);
    using VersionFn   = uint32_t(__cdecl*)(void);

    auto pInit   = reinterpret_cast<InitFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(1))));
    auto pDeinit = reinterpret_cast<DeinitFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(2))));
    auto pWind   = reinterpret_cast<SetWindFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(3))));
    auto pUpdate = reinterpret_cast<UpdateFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(4))));
    auto pState  = reinterpret_cast<GetStateFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(5))));
    auto pHeight = reinterpret_cast<HeightFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(6))));
    auto pNormal = reinterpret_cast<NormalFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(7))));
    auto pFoam   = reinterpret_cast<FoamFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(8))));
    auto pQual   = reinterpret_cast<SetQualFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(9))));
    auto pLevel  = reinterpret_cast<SetLevelFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(10))));
    auto pPeriod = reinterpret_cast<PeriodFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(11))));
    auto pVer    = reinterpret_cast<VersionFn>(reinterpret_cast<void*>(GetProcAddress(hLw, MAKEINTRESOURCEA(12))));

    if (!check(pInit && pDeinit && pWind && pUpdate && pState && pHeight &&
               pNormal && pFoam && pQual && pLevel && pPeriod && pVer,
               "All 12 ordinals resolved")) {
        FreeLibrary(hLw);
        return 1;
    }

    if (!check(pVer() == 0x00010000u, "LW_GetVersion == 0x00010000")) return 1;
    if (!check(pInit(270.0, 5.0) == 0, "LW_Init calm")) return 1;
    pQual(2);
    pLevel(0.0);

    double hsCalm = 0, perCalm = 0, foamCalm = 0, dirCalm = 0;
    pState(&hsCalm, &perCalm, &foamCalm, &dirCalm);

    pWind(270.0, 28.0);
    double hsGale = 0, perGale = 0, foamGale = 0, dirGale = 0;
    pState(&hsGale, &perGale, &foamGale, &dirGale);

    if (!check(hsGale > hsCalm, "Wave height grows with wind")) return 1;
    if (!check(foamGale > foamCalm, "Foam coverage grows with wind")) return 1;
    if (!check(perGale > perCalm && fabs(perGale - pPeriod()) < 1e-9, "Wave period matches LW_GetPeriod")) return 1;

    double hA = 0, hB = 0;
    pHeight(0.0, 0.0, &hA);
    pHeight(27.5, 19.0, &hB);
    if (!check(fabs(hA - hB) > 1e-3, "Wave field varies spatially")) return 1;

    pUpdate(0.5);
    double hA2 = 0;
    pHeight(0.0, 0.0, &hA2);
    if (!check(fabs(hA2 - hA) > 1e-3, "Wave field advances over time")) return 1;

    double nx = 0, ny = 0, nz = 0;
    pNormal(12.0, 8.0, &nx, &ny, &nz);
    const double nLen = sqrt(nx * nx + ny * ny + nz * nz);
    if (!check(fabs(nLen - 1.0) < 1e-6 && ny > 0.0, "Surface normal is unit length and upward")) return 1;

    double fLocal = 0;
    if (!check(pFoam(12.0, 8.0, &fLocal) == 0 && fLocal >= 0.0 && fLocal <= 1.0, "Local foam in [0,1]")) return 1;

    pDeinit();
    FreeLibrary(hLw);
    printf("[PASS] livingwater_test: calmHs=%.2fm galeHs=%.2fm foam=%.2f period=%.2fs\n",
           hsCalm, hsGale, foamGale, perGale);
    return 0;
}
