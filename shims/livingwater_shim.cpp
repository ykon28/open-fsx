// Clean-room livingwater.dll: wind-driven sea state and directional wave field.
// Publishes ordinal-only exports 1..12 matching retail livingwater.dll.
#include <math.h>
#include <stdint.h>

namespace {

const double kPi = 3.14159265358979323846;

struct WaveComponent {
    double wavelengthM;
    double amplitudeM;
    double dirRad;
    double omega;
};

struct SeaState {
    double windDirRad;
    double windKts;
    double significantHeightM;
    double periodSec;
    double foam;          // 0..1 whitecap coverage
    double waterLevelM;   // sea surface datum
    double timeSec;
    int    quality;
};

SeaState g_sea = { 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 2 };
bool     g_init = false;
WaveComponent g_waves[3] = {};

void recomputeSea() {
    const double windMs = g_sea.windKts * 0.514444;
    double hs = 0.021 * windMs * windMs;
    if (hs > 12.0) hs = 12.0;
    g_sea.significantHeightM = hs;
    g_sea.periodSec = 1.8 + 0.42 * windMs;
    if (g_sea.periodSec > 16.0) g_sea.periodSec = 16.0;
    g_sea.foam = (hs > 1.2) ? ((hs - 1.2) / 3.5) : 0.0;
    if (g_sea.foam > 1.0) g_sea.foam = 1.0;

    // Three directional components: long swell downwind, two shorter cross-sea.
    const double baseDir = g_sea.windDirRad;
    const double amp = hs * 0.5;
    g_waves[0] = { 110.0, amp * 0.55, baseDir,        0.0 };
    g_waves[1] = {  58.0, amp * 0.30, baseDir + 0.55, 0.0 };
    g_waves[2] = {  27.0, amp * 0.15, baseDir - 0.70, 0.0 };
    for (int i = 0; i < 3; ++i) {
        const double k = (2.0 * kPi) / g_waves[i].wavelengthM;
        g_waves[i].omega = sqrt(9.81 * k);
    }
}

double heightAt(double x, double z, double t) {
    double h = 0.0;
    for (int i = 0; i < 3; ++i) {
        const double k = (2.0 * kPi) / g_waves[i].wavelengthM;
        const double phase = k * (x * sin(g_waves[i].dirRad) + z * cos(g_waves[i].dirRad))
                           - g_waves[i].omega * t;
        h += g_waves[i].amplitudeM * sin(phase);
    }
    return g_sea.waterLevelM + h;
}

} // namespace

extern "C" {

// Ordinal 1
int __cdecl LW_Init(double windDirDeg, double windKts) {
    g_sea = SeaState();
    g_sea.windDirRad = windDirDeg * (kPi / 180.0);
    g_sea.windKts = (windKts < 0.0) ? 0.0 : windKts;
    g_sea.quality = 2;
    recomputeSea();
    g_init = true;
    return 0;
}

// Ordinal 2
void __cdecl LW_Deinit(void) {
    g_init = false;
}

// Ordinal 3
int __cdecl LW_SetWind(double windDirDeg, double windKts) {
    g_sea.windDirRad = windDirDeg * (kPi / 180.0);
    g_sea.windKts = (windKts < 0.0) ? 0.0 : windKts;
    recomputeSea();
    return 0;
}

// Ordinal 4
int __cdecl LW_Update(double dt) {
    if (!(dt > 0.0)) return -1;
    if (dt > 0.5) dt = 0.5;
    g_sea.timeSec += dt;
    return 0;
}

// Ordinal 5
int __cdecl LW_GetSeaState(double* outHeightM, double* outPeriodS,
                           double* outFoam, double* outDirRad) {
    if (outHeightM) *outHeightM = g_sea.significantHeightM;
    if (outPeriodS) *outPeriodS = g_sea.periodSec;
    if (outFoam)    *outFoam = g_sea.foam;
    if (outDirRad)  *outDirRad = g_sea.windDirRad;
    return 0;
}

// Ordinal 6
int __cdecl LW_SampleHeight(double x, double z, double* outMeters) {
    if (!g_init || !outMeters) return -1;
    *outMeters = heightAt(x, z, g_sea.timeSec);
    return 0;
}

// Ordinal 7
int __cdecl LW_SampleNormal(double x, double z, double* nx, double* ny, double* nz) {
    if (!g_init) return -1;
    const double d = 2.0;
    const double hL = heightAt(x - d, z, g_sea.timeSec);
    const double hR = heightAt(x + d, z, g_sea.timeSec);
    const double hD = heightAt(x, z - d, g_sea.timeSec);
    const double hU = heightAt(x, z + d, g_sea.timeSec);
    double vx = -(hR - hL) / (2.0 * d);
    double vz = -(hU - hD) / (2.0 * d);
    const double len = sqrt(vx * vx + 1.0 + vz * vz);
    if (nx) *nx = vx / len;
    if (ny) *ny = 1.0 / len;
    if (nz) *nz = vz / len;
    return 0;
}

// Ordinal 8
int __cdecl LW_SampleFoam(double x, double z, double* outFoam) {
    if (!g_init || !outFoam) return -1;
    const double h = heightAt(x, z, g_sea.timeSec) - g_sea.waterLevelM;
    const double crest = (g_sea.significantHeightM > 0.01)
                       ? (h / g_sea.significantHeightM) : 0.0;
    double f = g_sea.foam * (0.35 + 0.65 * (crest > 0.0 ? crest : 0.0));
    if (f > 1.0) f = 1.0;
    *outFoam = f;
    return 0;
}

// Ordinal 9
int __cdecl LW_SetQuality(int quality) {
    g_sea.quality = (quality < 0) ? 0 : ((quality > 2) ? 2 : quality);
    return 0;
}

// Ordinal 10
int __cdecl LW_SetWaterLevel(double meters) {
    g_sea.waterLevelM = meters;
    return 0;
}

// Ordinal 11
double __cdecl LW_GetPeriod(void) { return g_sea.periodSec; }

// Ordinal 12
uint32_t __cdecl LW_GetVersion(void) { return 0x00010000u; }

} // extern "C"
