// Clean-room weather.dll implementation (ISA atmosphere + METAR parser)
#include <windows.h>
#include <wininet.h>
#include <math.h>
#include <stdio.h>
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
    double cloudBaseM;
    double cloudTopM;
    int    precipType;      // 0 = None, 1 = Rain, 2 = Snow
    double precipIntensity; // 0..1
    double turbulence;      // 0..1
};

FSX_Atmosphere g_seaLevel = {15.0, 1013.2, 0.0, 0.0, 24000.0}; // Matches weather.dll Ordinal 4 constants
double         g_cloudCoverage = 0.35;
double         g_cloudBaseM = 1500.0;
double         g_cloudTopM  = 2600.0;
int            g_precipType = 0;
double         g_precipIntensity = 0.0;
double         g_turbulence = 0.05;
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

    // Parse wind token ending in KT (DDDssKT or DDDssGggKT)
    const char* kt = strstr(metar, "KT");
    if (kt && (kt - metar) >= 5) {
        if ((kt - metar) >= 8 && kt[-3] == 'G') {
            char dirBuf[4] = {kt[-8], kt[-7], kt[-6], '\0'};
            char spdBuf[3] = {kt[-5], kt[-4], '\0'};
            char gstBuf[3] = {kt[-2], kt[-1], '\0'};
            g_seaLevel.windDirDeg = static_cast<double>(atoi(dirBuf));
            double spd = static_cast<double>(atoi(spdBuf));
            double gst = static_cast<double>(atoi(gstBuf));
            g_seaLevel.windSpeedKts = spd;
            g_turbulence = (gst > spd) ? ((gst - spd) / 25.0) : 0.1;
            if (g_turbulence > 1.0) g_turbulence = 1.0;
        } else {
            char dirBuf[4] = {kt[-5], kt[-4], kt[-3], '\0'};
            char spdBuf[3] = {kt[-2], kt[-1], '\0'};
            g_seaLevel.windDirDeg = static_cast<double>(atoi(dirBuf));
            g_seaLevel.windSpeedKts = static_cast<double>(atoi(spdBuf));
        }
    }

    // Parse visibility (SM or 9999)
    if (strstr(metar, " 9999")) {
        g_seaLevel.visibilityMeters = 24000.0;
    } else if (const char* sm = strstr(metar, "SM")) {
        const char* p = sm;
        while (p > metar && ((p[-1] >= '0' && p[-1] <= '9') || p[-1] == '.')) --p;
        double miles = atof(p);
        if (miles > 0.0) g_seaLevel.visibilityMeters = miles * 1609.34;
    }

    // Parse QNH (Qpppp) or US altimeter (Axxxx inHg * 100)
    const char* q = strstr(metar, " Q");
    if (q && q[2] >= '0' && q[2] <= '9') {
        g_seaLevel.pressureHpa = static_cast<double>(atoi(q + 2));
    } else if (const char* al = strstr(metar, " A")) {
        if (al[2] >= '2' && al[2] <= '3' && al[3] >= '0' && al[3] <= '9') {
            double inHg = static_cast<double>(atoi(al + 2)) / 100.0;
            if (inHg > 26.0 && inHg < 33.0) g_seaLevel.pressureHpa = inHg * 33.8639;
        }
    }

    // Parse cloud coverage & height (e.g. FEW025, SCT040, BKN020, OVC012)
    auto parseCloudAlt = [&](const char* tok) {
        if (tok && tok[3] >= '0' && tok[3] <= '9' && tok[4] >= '0' && tok[4] <= '9' && tok[5] >= '0' && tok[5] <= '9') {
            double fltFt = static_cast<double>((tok[3] - '0') * 100 + (tok[4] - '0') * 10 + (tok[5] - '0')) * 100.0;
            g_cloudBaseM = fltFt * 0.3048;
            if (g_cloudBaseM < 350.0) g_cloudBaseM = 350.0;
            g_cloudTopM = g_cloudBaseM + 1100.0;
        }
    };
    if (const char* t = strstr(metar, "OVC")) { g_cloudCoverage = 0.90; parseCloudAlt(t); }
    else if (const char* t2 = strstr(metar, "BKN")) { g_cloudCoverage = 0.65; parseCloudAlt(t2); }
    else if (const char* t3 = strstr(metar, "SCT")) { g_cloudCoverage = 0.40; parseCloudAlt(t3); }
    else if (const char* t4 = strstr(metar, "FEW")) { g_cloudCoverage = 0.20; parseCloudAlt(t4); }
    else if (strstr(metar, "CLR") || strstr(metar, "SKC")) { g_cloudCoverage = 0.04; }

    // Parse precipitation
    g_precipType = 0; g_precipIntensity = 0.0;
    if (strstr(metar, "SN")) {
        g_precipType = 2;
        g_precipIntensity = strstr(metar, "+SN") ? 0.95 : (strstr(metar, "-SN") ? 0.40 : 0.70);
    } else if (strstr(metar, "RA") || strstr(metar, "TS")) {
        g_precipType = 1;
        g_precipIntensity = strstr(metar, "+RA") || strstr(metar, "TS") ? 0.95 : (strstr(metar, "-RA") ? 0.40 : 0.70);
        if (strstr(metar, "TS") && g_turbulence < 0.65) g_turbulence = 0.65;
    }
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
    outSky->cloudBaseM       = g_cloudBaseM;
    outSky->cloudTopM        = g_cloudTopM;
    outSky->precipType       = g_precipType;
    outSky->precipIntensity  = g_precipIntensity;
    outSky->turbulence       = g_turbulence;
    return 0;
}

int __cdecl Weather_SetPreset(int presetIdx) {
    // Exact 10 original FSX weather themes (order matches FSX Weather dialog; values from Weather\themes\*.WTB)
    switch (((presetIdx % 10) + 10) % 10) {
    case 0: // Clear Skies (clears all weather)
        g_seaLevel = {15.0, 1013.2, 0.0, 0.0, 32186.9};
        g_cloudCoverage = 0.00; g_cloudBaseM = 1800.0; g_cloudTopM = 2400.0;
        g_precipType = 0; g_precipIntensity = 0.0; g_turbulence = 0.0;
        break;
    case 1: // Building Storms (bldstorm.WTB: 5/5kt@228, upper 16/28kt@235, 32.2km vis, 1300-3300m + cirrus 9000-9250m)
        g_seaLevel = {26.0, 1009.0, 228.0, 5.0, 32186.9};
        g_cloudCoverage = 0.62; g_cloudBaseM = 1300.0; g_cloudTopM = 3300.0;
        g_precipType = 0; g_precipIntensity = 0.0; g_turbulence = 0.22;
        break;
    case 2: // Cold Fronts (cfronts.WTB: 10kt@301, 80km vis, 1000-2000m + cirrus 10000-10541m)
        g_seaLevel = {14.0, 1006.0, 301.0, 10.0, 32186.9};
        g_cloudCoverage = 0.56; g_cloudBaseM = 1000.0; g_cloudTopM = 2000.0;
        g_precipType = 0; g_precipIntensity = 0.0; g_turbulence = 0.20;
        break;
    case 3: // Fair Weather (fair.WTB: calm, unlimited vis, 1750-2050m cumulus humilis + cirrus 12000-12250m)
        g_seaLevel = {15.0, 1013.2, 0.0, 0.0, 32186.9};
        g_cloudCoverage = 0.35; g_cloudBaseM = 1750.0; g_cloudTopM = 2050.0;
        g_precipType = 0; g_precipIntensity = 0.0; g_turbulence = 0.03;
        break;
    case 4: // Fogged In (foggedin.WTB: calm@180, 4828m vis / 400m fog layer, 1010.3 hPa)
        g_seaLevel = {8.0, 1010.3, 180.0, 0.0, 4828.0};
        g_cloudCoverage = 0.90; g_cloudBaseM = 400.0; g_cloudTopM = 2400.0;
        g_precipType = 0; g_precipIntensity = 0.0; g_turbulence = 0.02;
        break;
    case 5: // Gray and Rainy (grayrain.WTB: 5/6kt@247, 16093m vis, 250-750m overcast + light/mod rain)
        g_seaLevel = {11.0, 1004.0, 247.0, 5.0, 16093.4};
        g_cloudCoverage = 0.92; g_cloudBaseM = 250.0; g_cloudTopM = 750.0;
        g_precipType = 1; g_precipIntensity = 0.50; g_turbulence = 0.12;
        break;
    case 6: // Heavy Snows (whiteout.WTB: 12/15kt@46, -6C, 1550m vis, 1000-2829m heavy snow)
        g_seaLevel = {-6.0, 998.0, 46.0, 12.0, 1550.0};
        g_cloudCoverage = 0.96; g_cloudBaseM = 1000.0; g_cloudTopM = 2829.0;
        g_precipType = 2; g_precipIntensity = 0.95; g_turbulence = 0.40;
        break;
    case 7: // Major Thunderstorm (tstorm.WTB: 18/28kt@325, 989.2 hPa, 500-4500m cumulonimbus + heavy rain)
        g_seaLevel = {14.0, 989.2, 325.0, 18.0, 5500.0};
        g_cloudCoverage = 0.95; g_cloudBaseM = 500.0; g_cloudTopM = 4500.0;
        g_precipType = 1; g_precipIntensity = 0.95; g_turbulence = 0.72;
        break;
    case 8: // Stormy Weather (stormy.WTB: 15/18kt@49, 16093m vis, 250-1750m + 2000-3200m + rain)
        g_seaLevel = {10.0, 996.0, 49.0, 15.0, 12000.0};
        g_cloudCoverage = 0.86; g_cloudBaseM = 250.0; g_cloudTopM = 1750.0;
        g_precipType = 1; g_precipIntensity = 0.70; g_turbulence = 0.45;
        break;
    case 9: // Winter Wonderland (wwonder.WTB: 5kt@195, -3C, 32.2km vis, 500-1700m broken + light snow flurries)
    default:
        g_seaLevel = {-3.0, 1012.0, 195.0, 5.0, 32186.9};
        g_cloudCoverage = 0.68; g_cloudBaseM = 500.0; g_cloudTopM = 1700.0;
        g_precipType = 2; g_precipIntensity = 0.35; g_turbulence = 0.08;
        break;
    }
    return 0;
}

// Ordinal 43: Fetch live raw METAR from aviationweather.gov (4s timeout) and apply
int __cdecl Weather_FetchLiveMetar(const char* icao) {
    if (!g_weatherInitialized || !icao || strlen(icao) < 3) return -1;
    char cleanIcao[16] = {};
    size_t oi = 0;
    for (size_t i = 0; icao[i] && oi + 1 < sizeof(cleanIcao); ++i) {
        char c = icao[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
            cleanIcao[oi++] = (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c;
        }
    }
    if (oi < 3) return -1;
    char url[256] = {};
    _snprintf_s(url, sizeof(url), _TRUNCATE, "https://aviationweather.gov/api/data/metar?ids=%s&format=raw", cleanIcao);

    HINTERNET hNet = InternetOpenA("Open-FSX/1.0", INTERNET_OPEN_TYPE_PRECONFIG, nullptr, nullptr, 0);
    if (!hNet) return -1;
    DWORD timeoutMs = 4000;
    InternetSetOptionA(hNet, INTERNET_OPTION_CONNECT_TIMEOUT, &timeoutMs, sizeof(timeoutMs));
    InternetSetOptionA(hNet, INTERNET_OPTION_RECEIVE_TIMEOUT, &timeoutMs, sizeof(timeoutMs));
    HINTERNET hUrl = InternetOpenUrlA(hNet, url, nullptr, 0, INTERNET_FLAG_RELOAD | INTERNET_FLAG_SECURE, 0);
    if (!hUrl) { InternetCloseHandle(hNet); return -1; }
    char buf[512] = {};
    DWORD bytesRead = 0;
    BOOL ok = InternetReadFile(hUrl, buf, sizeof(buf) - 1, &bytesRead);
    InternetCloseHandle(hUrl);
    InternetCloseHandle(hNet);
    if (!ok || bytesRead < 8) return -1;
    buf[bytesRead] = '\0';
    return Weather_ParseMetar(buf);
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
