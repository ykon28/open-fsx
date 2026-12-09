// Clean-room weather.dll implementation (ISA atmosphere + METAR parser)
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace {

struct FSX_Atmosphere {
    double temperatureC;
    double pressureHpa;
    double windDirDeg;
    double windSpeedKts;
    double visibilityMeters;
};

struct FSX_SkyState {
    double sunDirX, sunDirY, sunDirZ;
    double visibilityMeters;
    double cloudCoverage;
    double windDirDeg;
    double windSpeedKts;
    double timeOfDayHours;
};

FSX_Atmosphere g_seaLevel = {15.0, 1013.2, 0.0, 0.0, 24000.0}; // Matches weather.dll Ordinal 4 constants
double         g_cloudCoverage = 0.35;
double         g_timeOfDayHours = 15.0;
bool           g_weatherInitialized = false;

} // namespace

extern "C" {

void __cdecl Weather_Init(void) {
    g_seaLevel = {15.0, 1013.2, 0.0, 0.0, 16093.4};
    g_weatherInitialized = true;
}

void __cdecl Weather_Deinit(void) {
    g_weatherInitialized = false;
}

// Ordinal 4: Default ISA sea-level atmosphere (15.0 C, 1013.2 hPa)
int __cdecl Weather_GetDefaultAtmosphere(FSX_Atmosphere* outAtmo) {
    if (!outAtmo) return -1;
    *outAtmo = {15.0, 1013.2, 0.0, 0.0, 16093.4};
    return 0;
}

// Ordinal 35: Minimal METAR wind & altimeter parser (e.g. "KSEA 18012KT Q1015")
int __cdecl Weather_ParseMetar(const char* metar) {
    if (!g_weatherInitialized || !metar) return -1;

    // Parse wind token ending in KT (DDDssKT)
    const char* kt = strstr(metar, "KT");
    if (kt && (kt - metar) >= 5) {
        char dirBuf[4] = {kt[-5], kt[-4], kt[-3], '\0'};
        char spdBuf[3] = {kt[-2], kt[-1], '\0'};
        g_seaLevel.windDirDeg = static_cast<double>(atoi(dirBuf));
        g_seaLevel.windSpeedKts = static_cast<double>(atoi(spdBuf));
    }

    // Parse QNH (Qpppp)
    const char* q = strstr(metar, " Q");
    if (q && q[2] >= '0' && q[2] <= '9') {
        g_seaLevel.pressureHpa = static_cast<double>(atoi(q + 2));
    }
    if (strstr(metar, "OVC")) g_cloudCoverage = 0.90;
    else if (strstr(metar, "BKN")) g_cloudCoverage = 0.65;
    else if (strstr(metar, "SCT")) g_cloudCoverage = 0.40;
    else if (strstr(metar, "FEW")) g_cloudCoverage = 0.20;
    else if (strstr(metar, "CLR") || strstr(metar, "SKC")) g_cloudCoverage = 0.05;
    return 0;
}

int __cdecl Weather_SetTimeOfDay(double hours) {
    while (hours < 0.0) hours += 24.0;
    while (hours >= 24.0) hours -= 24.0;
    g_timeOfDayHours = hours;
    return 0;
}

int __cdecl Weather_GetSkyState(FSX_SkyState* outSky) {
    if (!outSky) return -1;
    // Sun arc from 06:00 (East) -> 12:00 (high South) -> 18:00 (West)
    const double kPi = 3.14159265358979323846;
    double dayAngle = (g_timeOfDayHours - 6.0) / 12.0 * kPi;
    double elev = sin(dayAngle) * (52.0 * kPi / 180.0);
    double azim = (g_timeOfDayHours - 12.0) / 12.0 * kPi; // 0 at noon (South = -Z), -pi/2 East (+X), +pi/2 West (-X)
    double cosE = cos(elev);
    outSky->sunDirX = -sin(azim) * cosE;
    outSky->sunDirY =  sin(elev);
    outSky->sunDirZ = -cos(azim) * cosE;
    outSky->visibilityMeters = g_seaLevel.visibilityMeters;
    outSky->cloudCoverage    = g_cloudCoverage;
    outSky->windDirDeg       = g_seaLevel.windDirDeg;
    outSky->windSpeedKts     = g_seaLevel.windSpeedKts;
    outSky->timeOfDayHours   = g_timeOfDayHours;
    return 0;
}

// Ordinal 39: Query ISA-adjusted atmosphere at altitude (meters MSL)
int __cdecl Weather_GetAtmosphereAtAlt(double altMeters, FSX_Atmosphere* outAtmo) {
    if (!g_weatherInitialized || !outAtmo) return -1;
    const double clampedAlt = (altMeters < 0.0) ? 0.0 : (altMeters > 11000.0 ? 11000.0 : altMeters);
    const double tempC = g_seaLevel.temperatureC - 0.0065 * clampedAlt;
    const double tempRatio = (tempC + 273.15) / (g_seaLevel.temperatureC + 273.15);
    const double pressHpa = g_seaLevel.pressureHpa * pow(tempRatio, 5.25588);

    *outAtmo = g_seaLevel;
    outAtmo->temperatureC = tempC;
    outAtmo->pressureHpa = pressHpa;
    return 0;
}

} // extern "C"
