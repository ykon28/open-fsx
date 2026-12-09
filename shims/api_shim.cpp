// Clean-room implementation of API.DLL ordinal exports + simscheduler & world/sim/panels bridge
#include "../fsx_shared_types.h"
#include <mbstring.h>
#include <stdio.h>
#include <string.h>

namespace {

HANDLE g_fsxHeap = nullptr;
LONG g_heapRefCount = 0;
FSX_HostCallbacks g_hostCallbacks = {};

using SchedInitFn    = int(__cdecl*)(void);
using SchedDeinitFn  = void(__cdecl*)(void);
using SchedSetCbFn   = void(__cdecl*)(void*);
using SchedSetRateFn = void(__cdecl*)(int32_t);
using SchedStepFn    = uint64_t(__cdecl*)(double);

struct FSX_AircraftState {
    double latDeg, lonDeg, altMeters;
    double airspeedKts, headingDeg, pitchDeg, bankDeg, verticalSpeedFpm, rpm;
};

struct FSX_Atmosphere {
    double temperatureC, pressureHpa, windDirDeg, windSpeedKts, visibilityMeters;
};

using VoidFn        = void(__cdecl*)(void);
using IntVoidFn     = int(__cdecl*)(void);
using SimStepFn     = int(__cdecl*)(double);
using SimGetStateFn = int(__cdecl*)(FSX_AircraftState*);
using TerrGetElevFn = int(__cdecl*)(double, double, double*);
using WxAtAltFn     = int(__cdecl*)(double, FSX_Atmosphere*);

HMODULE        g_hSched        = nullptr;
SchedInitFn    g_pSchedInit    = nullptr;
SchedDeinitFn  g_pSchedDeinit  = nullptr;
SchedSetCbFn   g_pSchedSetCb   = nullptr;
SchedSetRateFn g_pSchedSetRate = nullptr;
SchedStepFn    g_pSchedStep    = nullptr;
uint64_t       g_apiTickCount  = 0;

// Optional Stage 3/4 subsystem handles
HMODULE       g_hSim1       = nullptr;
HMODULE       g_hTerrain    = nullptr;
HMODULE       g_hWeather    = nullptr;
IntVoidFn     g_pSimInit    = nullptr;
VoidFn        g_pSimDeinit  = nullptr;
SimStepFn     g_pSimStep    = nullptr;
SimGetStateFn g_pSimState   = nullptr;
VoidFn        g_pTerrInit   = nullptr;
VoidFn        g_pTerrDeinit = nullptr;
TerrGetElevFn g_pTerrElev   = nullptr;
VoidFn        g_pWxInit     = nullptr;
VoidFn        g_pWxDeinit   = nullptr;
WxAtAltFn     g_pWxAtAlt    = nullptr;

void __cdecl OnSchedulerTick(double dt, uint64_t tickIndex) {
    g_apiTickCount = tickIndex;
    if (g_pSimStep && g_pSimState) {
        g_pSimStep(dt);
        FSX_AircraftState st = {};
        if (g_pSimState(&st) == 0) {
            if (g_pTerrElev) {
                double ground = 0.0;
                g_pTerrElev(st.latDeg, st.lonDeg, &ground);
            }
            if (g_pWxAtAlt) {
                FSX_Atmosphere atmo = {};
                g_pWxAtAlt(st.altMeters, &atmo);
            }
        }
    }
}

void init_optional_subsystems() {
    if (!g_hTerrain) {
        g_hTerrain = LoadLibraryA("terrain.dll");
        if (g_hTerrain) {
            g_pTerrInit   = reinterpret_cast<VoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerrain, MAKEINTRESOURCEA(1))));
            g_pTerrDeinit = reinterpret_cast<VoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerrain, MAKEINTRESOURCEA(2))));
            g_pTerrElev   = reinterpret_cast<TerrGetElevFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerrain, MAKEINTRESOURCEA(10))));
            if (g_pTerrInit) g_pTerrInit();
        }
    }
    if (!g_hWeather) {
        g_hWeather = LoadLibraryA("weather.dll");
        if (g_hWeather) {
            g_pWxInit   = reinterpret_cast<VoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hWeather, MAKEINTRESOURCEA(1))));
            g_pWxDeinit = reinterpret_cast<VoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hWeather, MAKEINTRESOURCEA(2))));
            g_pWxAtAlt  = reinterpret_cast<WxAtAltFn>(reinterpret_cast<void*>(GetProcAddress(g_hWeather, MAKEINTRESOURCEA(39))));
            if (g_pWxInit) g_pWxInit();
        }
    }
    if (!g_hSim1) {
        g_hSim1 = LoadLibraryA("sim1.dll");
        if (g_hSim1) {
            g_pSimInit   = reinterpret_cast<IntVoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hSim1, MAKEINTRESOURCEA(1))));
            g_pSimDeinit = reinterpret_cast<VoidFn>(reinterpret_cast<void*>(GetProcAddress(g_hSim1, MAKEINTRESOURCEA(2))));
            g_pSimStep   = reinterpret_cast<SimStepFn>(reinterpret_cast<void*>(GetProcAddress(g_hSim1, MAKEINTRESOURCEA(3))));
            g_pSimState  = reinterpret_cast<SimGetStateFn>(reinterpret_cast<void*>(GetProcAddress(g_hSim1, MAKEINTRESOURCEA(4))));
            if (g_pSimInit) g_pSimInit();
        }
    }
}

void shutdown_optional_subsystems() {
    if (g_pSimDeinit) g_pSimDeinit();
    if (g_hSim1) { FreeLibrary(g_hSim1); g_hSim1 = nullptr; }
    g_pSimInit = nullptr; g_pSimDeinit = nullptr; g_pSimStep = nullptr; g_pSimState = nullptr;

    if (g_pWxDeinit) g_pWxDeinit();
    if (g_hWeather) { FreeLibrary(g_hWeather); g_hWeather = nullptr; }
    g_pWxInit = nullptr; g_pWxDeinit = nullptr; g_pWxAtAlt = nullptr;

    if (g_pTerrDeinit) g_pTerrDeinit();
    if (g_hTerrain) { FreeLibrary(g_hTerrain); g_hTerrain = nullptr; }
    g_pTerrInit = nullptr; g_pTerrDeinit = nullptr; g_pTerrElev = nullptr;
}

bool init_scheduler_bridge() {
    if (g_hSched) return true;
    g_hSched = LoadLibraryA("simscheduler.dll");
    if (!g_hSched) return false;

    g_pSchedInit    = reinterpret_cast<SchedInitFn>(reinterpret_cast<void*>(GetProcAddress(g_hSched, MAKEINTRESOURCEA(1))));
    g_pSchedDeinit  = reinterpret_cast<SchedDeinitFn>(reinterpret_cast<void*>(GetProcAddress(g_hSched, MAKEINTRESOURCEA(2))));
    g_pSchedSetCb   = reinterpret_cast<SchedSetCbFn>(reinterpret_cast<void*>(GetProcAddress(g_hSched, MAKEINTRESOURCEA(4))));
    g_pSchedSetRate = reinterpret_cast<SchedSetRateFn>(reinterpret_cast<void*>(GetProcAddress(g_hSched, MAKEINTRESOURCEA(8))));
    g_pSchedStep    = reinterpret_cast<SchedStepFn>(reinterpret_cast<void*>(GetProcAddress(g_hSched, MAKEINTRESOURCEA(10))));

    if (!g_pSchedInit || !g_pSchedStep) return false;
    g_pSchedInit();
    if (g_pSchedSetRate) g_pSchedSetRate(30);
    if (g_pSchedSetCb)   g_pSchedSetCb(reinterpret_cast<void*>(&OnSchedulerTick));
    return true;
}

typedef DWORD (__cdecl *ErrorCallbackFn)(UINT msgId, const char* detail, const char* title,
                                         UINT mbFlags, UINT helpId, HINSTANCE langInst);

// Matches fsx_host_stub.cpp IApplication 4-slot vtable ABI
struct CleanApplication {
    virtual int __stdcall Init(HINSTANCE hInstance, int nCmdShow, int flag1,
                               ErrorCallbackFn errCb, void* cmdLineOrParam) {
        (void)hInstance; (void)nCmdShow; (void)flag1; (void)errCb;
        FSX_MemInit();
        const char* cmd = static_cast<const char*>(cmdLineOrParam);
        if (cmd && strstr(cmd, "--vertical-slice") != nullptr) {
            init_optional_subsystems();
        }
        return init_scheduler_bridge() ? 1 : 0;
    }

    virtual void* __stdcall StepTick() {
        uint64_t n = g_pSchedStep ? g_pSchedStep(0.0) : 0;
        return reinterpret_cast<void*>(static_cast<uintptr_t>(n));
    }

    virtual void* __stdcall Shutdown() {
        if (g_pSchedDeinit) g_pSchedDeinit();
        if (g_hSched) {
            FreeLibrary(g_hSched);
            g_hSched = nullptr;
        }
        g_pSchedInit = nullptr;
        g_pSchedDeinit = nullptr;
        g_pSchedSetCb = nullptr;
        g_pSchedSetRate = nullptr;
        g_pSchedStep = nullptr;
        shutdown_optional_subsystems();
        FSX_MemShutdown();
        return nullptr;
    }

    virtual HWND __stdcall GetMainWnd(int index) {
        (void)index;
        return nullptr;
    }
};

CleanApplication g_app;

} // namespace

extern "C" {

uint32_t __cdecl FSX_IsSteamCoExistence(void) {
    HKEY hKey = nullptr;
    const char* subkey = "Software\\Microsoft\\Microsoft Games\\Flight Simulator - Steam Edition";
    if (RegOpenKeyExA(HKEY_CURRENT_USER, subkey, 0, KEY_READ, &hKey) != ERROR_SUCCESS) {
        return 0;
    }
    DWORD val = 0;
    DWORD sz = sizeof(val);
    DWORD type = 0;
    LONG rc = RegQueryValueExA(hKey, "Co-Existence", nullptr, &type, reinterpret_cast<LPBYTE>(&val), &sz);
    RegCloseKey(hKey);
    return (rc == ERROR_SUCCESS && type == REG_DWORD) ? val : 0;
}

int __cdecl FSX_API_SetHostCallbacks(const FSX_HostCallbacks* cb) {
    if (!cb) return 0;
    g_hostCallbacks = *cb;
    return 1;
}

int __cdecl FSX_MemInit(void) {
    if (InterlockedIncrement(&g_heapRefCount) == 1) {
        g_fsxHeap = HeapCreate(0, 8 * 1024 * 1024, 0);
        if (!g_fsxHeap) {
            InterlockedDecrement(&g_heapRefCount);
            return 0;
        }
        ULONG lfh = 2;
        HeapSetInformation(g_fsxHeap, HeapCompatibilityInformation, &lfh, sizeof(lfh));
    }
    return g_fsxHeap != nullptr ? 1 : 0;
}

void __cdecl FSX_MemShutdown(void) {
    if (g_heapRefCount > 0 && InterlockedDecrement(&g_heapRefCount) == 0) {
        if (g_fsxHeap) {
            HeapDestroy(g_fsxHeap);
            g_fsxHeap = nullptr;
        }
    }
}

int __cdecl FSX_MemAlloc(int flags, SIZE_T size, void** out_ptr, int zero_init) {
    (void)flags;
    if (!out_ptr) return 0;
    if (!g_fsxHeap) FSX_MemInit();
    DWORD heapFlags = zero_init ? HEAP_ZERO_MEMORY : 0;
    void* p = HeapAlloc(g_fsxHeap ? g_fsxHeap : GetProcessHeap(), heapFlags, size);
    *out_ptr = p;
    return p != nullptr ? 1 : 0;
}

int __cdecl FSX_MemFree(void** ptr) {
    if (!ptr || !*ptr) return 0;
    BOOL ok = HeapFree(g_fsxHeap ? g_fsxHeap : GetProcessHeap(), 0, *ptr);
    *ptr = nullptr;
    return ok ? 1 : 0;
}

int __cdecl FSX_MemMove(void* dst, const void* src, size_t size) {
    if (!dst || !src) return 0;
    memmove(dst, src, size);
    return 1;
}

LPSTR __cdecl FSX_StrNCopyMBCS(LPSTR dst, const char* src, int max_bytes) {
    if (!dst || max_bytes <= 0) return dst;
    if (!src) {
        dst[0] = '\0';
        return dst;
    }
    _mbsnbcpy_s(reinterpret_cast<unsigned char*>(dst), (size_t)max_bytes,
                reinterpret_cast<const unsigned char*>(src), (size_t)(max_bytes - 1));
    dst[max_bytes - 1] = '\0';
    return dst;
}

int __cdecl FSX_SafeStrLen(const char* s) {
    return s ? (int)strlen(s) : 0;
}

void __cdecl FSX_StrICmpMBCS(const unsigned char* a, const unsigned char* b) {
    if (a && b) {
        (void)_mbsicmp(a, b);
    }
}

void** __cdecl GetApplication(void) {
    return reinterpret_cast<void**>(&g_app);
}

} // extern "C"
