// Clean-room implementation of simscheduler.dll ordinal exports
#include <stdint.h>

namespace {

using TickCallbackFn = void(__cdecl*)(double dt, uint64_t tickIndex);

struct CSimSchedulerState {
    void*    callback      = nullptr;
    int*     simObject     = nullptr;
    double   deltaTime     = 1.0 / 60.0;
    int32_t  maxRate       = 60;
    int32_t  targetRate    = 30;
    uint64_t tickCount     = 0;
    bool     initialized   = false;
};

CSimSchedulerState g_scheduler;

} // namespace

extern "C" {

int __cdecl SimScheduler_Init(void) {
    g_scheduler.initialized = true;
    g_scheduler.tickCount = 0;
    return 1;
}

void __cdecl SimScheduler_Deinit(void) {
    g_scheduler.initialized = false;
    g_scheduler.callback = nullptr;
    g_scheduler.simObject = nullptr;
}

void* __cdecl SimScheduler_GetScheduler(void) {
    return &g_scheduler;
}

void __cdecl SimScheduler_SetCallback(void* cb) {
    g_scheduler.callback = cb;
}

void __cdecl SimScheduler_SetSimObject(int* obj) {
    g_scheduler.simObject = obj;
}

double __cdecl SimScheduler_GetDeltaTime(void) {
    return g_scheduler.deltaTime;
}

int32_t __cdecl SimScheduler_GetEffectiveRate(void) {
    return (g_scheduler.targetRate < g_scheduler.maxRate)
               ? g_scheduler.targetRate
               : g_scheduler.maxRate;
}

void __cdecl SimScheduler_SetTargetRate(int32_t rate) {
    g_scheduler.targetRate = (rate > 0) ? rate : 1;
}

int32_t __cdecl SimScheduler_GetTargetRate(void) {
    return g_scheduler.targetRate;
}

uint64_t __cdecl SimScheduler_Step(double dtOverride) {
    if (!g_scheduler.initialized) return 0;
    const int32_t effRate = SimScheduler_GetEffectiveRate();
    const double dt = (dtOverride > 0.0) ? dtOverride : (1.0 / static_cast<double>(effRate));
    g_scheduler.deltaTime = dt;
    ++g_scheduler.tickCount;
    if (g_scheduler.callback) {
        reinterpret_cast<TickCallbackFn>(g_scheduler.callback)(dt, g_scheduler.tickCount);
    }
    return g_scheduler.tickCount;
}

} // extern "C"
