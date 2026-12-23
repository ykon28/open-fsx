// Clean-room 3D VC Tooltips & Glass Avionics (G1000 PFD + MFD/EICAS) overlay
#pragma once

#include <math.h>
#include <stdio.h>

struct FSX_G2dDrawApi {
    int(__cdecl* drawRect)(float x, float y, float w, float h, float r, float g, float b, float a) = nullptr;
    int(__cdecl* drawLine)(float x0, float y0, float x1, float y1, float width, float r, float g, float b, float a) = nullptr;
    int(__cdecl* drawText)(float px, float py, const char* text, float sizePx, float r, float g, float b, float a) = nullptr;
};

struct FSX_GlassTelemetry {
    float pitchDeg, bankDeg, airspeedKts, altMeters, headingDeg, verticalSpeedFpm;
    float rpm, throttle, flaps, kollsmanHpa, headingBugDeg;
    int   brakesOn, isStalling, masterBat, avionicsOn, gearDown;
    int   com1Khz, nav1Khz, com1StbyKhz, nav1StbyKhz, xpdrCode, adfKhz;
    float obs1Deg, nav1Cdi, nav1DmeNm;
    char  nav1Ident[8];
    int   apMaster, apHdgHold, apNavHold, apAprHold, apAltHold, navGpsMode;
    float apAltTargetFt;
    float fuelLeftGal, fuelRightGal, fuelFlowGph, oilPressPsi, egtDegC, busVolts;
    char  gpsWpt[8];
    float gpsDistNm, gpsBrgDeg, gpsXteNm;
};

inline void fsx_format_vc_tooltip(
    int vcAct, float hitU, float hitV,
    double throttle, double flapsSetting, bool gearDownCmd,
    double mixture, double propPitch, double pitchTrim,
    bool masterBat, bool avionicsOn, int magnetos,
    bool parkBrakeOn, int fuelSelector, int lightMask,
    bool pitotHeat, double spoilers,
    const FSX_GlassTelemetry& tel,
    char* outBuf, size_t outSz)
{
    static const char* kMagNames[4]  = {"OFF", "RIGHT", "LEFT", "BOTH"};
    static const char* kFuelNames[4] = {"OFF", "LEFT", "RIGHT", "BOTH"};
    switch (vcAct) {
    case 1:
        if (hitV > 0.75f) _snprintf_s(outBuf, outSz, _TRUNCATE, "Panel Switches (Bat:%s Avn:%s)", masterBat ? "ON" : "OFF", avionicsOn ? "ON" : "OFF");
        else if (hitU > 0.72f) _snprintf_s(outBuf, outSz, _TRUNCATE, "OBS 1 Knob: %03.0f deg (Wheel/Click)", tel.obs1Deg);
        else _snprintf_s(outBuf, outSz, _TRUNCATE, "Hdg Bug: %03.0f / Baro: %.0f hPa (Wheel/Click)", tel.headingBugDeg, tel.kollsmanHpa);
        break;
    case 2:
        if (hitV < 0.35f) _snprintf_s(outBuf, outSz, _TRUNCATE, "COM1 %.3f / NAV1 %.3f (Click/Wheel)", tel.com1Khz / 1000.0, tel.nav1Khz / 1000.0);
        else if (hitV > 0.65f) _snprintf_s(outBuf, outSz, _TRUNCATE, "Autopilot: %s ALT %.0f ft", tel.apMaster ? "ON" : "OFF", tel.apAltTargetFt);
        else _snprintf_s(outBuf, outSz, _TRUNCATE, "ADF %d kHz / XPDR %04d", tel.adfKhz, tel.xpdrCode);
        break;
    case 100: _snprintf_s(outBuf, outSz, _TRUNCATE, "Throttle: %.0f%% (Click/Wheel)", throttle * 100.0); break;
    case 101: _snprintf_s(outBuf, outSz, _TRUNCATE, "Flaps Handle: %.0f%% (L-Click/Wheel)", flapsSetting * 100.0); break;
    case 102: _snprintf_s(outBuf, outSz, _TRUNCATE, "Landing Gear: %s", gearDownCmd ? "DOWN" : "UP"); break;
    case 103: _snprintf_s(outBuf, outSz, _TRUNCATE, "Mixture Lever: %.0f%% (Click/Wheel)", mixture * 100.0); break;
    case 104: _snprintf_s(outBuf, outSz, _TRUNCATE, "Propeller Lever: %.0f%% (Click/Wheel)", propPitch * 100.0); break;
    case 105: _snprintf_s(outBuf, outSz, _TRUNCATE, "Elevator Trim: %+.2f (Click=0 / Wheel)", pitchTrim); break;
    case 106: _snprintf_s(outBuf, outSz, _TRUNCATE, "Master Battery: %s", masterBat ? "ON" : "OFF"); break;
    case 107: _snprintf_s(outBuf, outSz, _TRUNCATE, "Avionics Master: %s", avionicsOn ? "ON" : "OFF"); break;
    case 108: _snprintf_s(outBuf, outSz, _TRUNCATE, "Magnetos / Starter: %s (L/R-Click)", kMagNames[magnetos & 3]); break;
    case 109: _snprintf_s(outBuf, outSz, _TRUNCATE, "Parking Brake: %s", parkBrakeOn ? "SET" : "RELEASED"); break;
    case 110: _snprintf_s(outBuf, outSz, _TRUNCATE, "Fuel Selector: %s (L/R-Click)", kFuelNames[fuelSelector & 3]); break;
    case 111: _snprintf_s(outBuf, outSz, _TRUNCATE, "Landing / Nav Lights: %s", (lightMask & 4) ? "ON" : "OFF"); break;
    case 112: _snprintf_s(outBuf, outSz, _TRUNCATE, "Pitot Heat: %s", pitotHeat ? "ON" : "OFF"); break;
    case 113: _snprintf_s(outBuf, outSz, _TRUNCATE, "Speedbrake / Spoilers: %.0f%%", spoilers * 100.0); break;
    default: outBuf[0] = '\0'; break;
    }
}

inline void fsx_draw_vc_tooltip(const FSX_G2dDrawApi& api, int mouseX, int mouseY,
                                int winW, int winH, const char* text) {
    if (!api.drawRect || !api.drawText || !text || !text[0]) return;
    float sx = (winW > 0) ? (1280.0f / static_cast<float>(winW)) : 1.0f;
    float sy = (winH > 0) ? (720.0f / static_cast<float>(winH)) : 1.0f;
    float tw = static_cast<float>(strlen(text)) * 7.2f + 16.0f;
    float th = 22.0f;
    float x = static_cast<float>(mouseX) * sx + 14.0f;
    float y = static_cast<float>(mouseY) * sy + 18.0f;
    if (x + tw > 1272.0f) x = 1272.0f - tw;
    if (y + th > 712.0f) y = static_cast<float>(mouseY) * sy - th - 6.0f;
    api.drawRect(x - 1.0f, y - 1.0f, tw + 2.0f, th + 2.0f, 0.85f, 0.78f, 0.32f, 0.90f);
    api.drawRect(x, y, tw, th, 0.08f, 0.09f, 0.12f, 0.92f);
    api.drawText(x + 7.0f, y + 4.0f, text, 13.0f, 1.0f, 0.96f, 0.72f, 1.0f);
}

inline void fsx_draw_glass_avionics(const FSX_G2dDrawApi& api, const FSX_GlassTelemetry& tel) {
    if (!api.drawRect || !api.drawLine || !api.drawText) return;
    const bool powered = (tel.masterBat != 0 && tel.avionicsOn != 0);

    // PFD (left) + MFD/EICAS (right) anchored at bottom-center of 1280x720 virtual canvas
    const float pfdX = 270.0f, pfdY = 470.0f, pfdW = 360.0f, pfdH = 236.0f;
    const float mfdX = 650.0f, mfdY = 470.0f, mfdW = 360.0f, mfdH = 236.0f;

    // Bezel frames
    api.drawRect(pfdX - 4.0f, pfdY - 4.0f, pfdW + 8.0f, pfdH + 8.0f, 0.14f, 0.15f, 0.18f, 0.96f);
    api.drawRect(mfdX - 4.0f, mfdY - 4.0f, mfdW + 8.0f, mfdH + 8.0f, 0.14f, 0.15f, 0.18f, 0.96f);

    if (!powered) {
        api.drawRect(pfdX, pfdY, pfdW, pfdH, 0.03f, 0.03f, 0.04f, 0.98f);
        api.drawRect(mfdX, mfdY, mfdW, mfdH, 0.03f, 0.03f, 0.04f, 0.98f);
        api.drawText(pfdX + 110.0f, pfdY + 108.0f, "PFD AVIONICS OFF", 14.0f, 0.55f, 0.55f, 0.58f, 1.0f);
        api.drawText(mfdX + 110.0f, mfdY + 108.0f, "MFD AVIONICS OFF", 14.0f, 0.55f, 0.55f, 0.58f, 1.0f);
        return;
    }

    // --- 1. PFD (Primary Flight Display) ---
    api.drawRect(pfdX, pfdY, pfdW, pfdH, 0.05f, 0.07f, 0.11f, 0.96f);

    // Attitude indicator region
    const float aiX = pfdX + 68.0f, aiY = pfdY + 26.0f, aiW = 204.0f, aiH = 140.0f;
    const float aiCx = aiX + aiW * 0.5f, aiCy = aiY + aiH * 0.5f;
    float pitchOff = tel.pitchDeg * 2.2f;
    if (pitchOff > 56.0f) pitchOff = 56.0f;
    if (pitchOff < -56.0f) pitchOff = -56.0f;
    float skyH = aiH * 0.5f + pitchOff;
    if (skyH < 4.0f) skyH = 4.0f;
    if (skyH > aiH - 4.0f) skyH = aiH - 4.0f;
    api.drawRect(aiX, aiY, aiW, skyH, 0.12f, 0.42f, 0.78f, 0.95f);
    api.drawRect(aiX, aiY + skyH, aiW, aiH - skyH, 0.45f, 0.28f, 0.12f, 0.95f);

    // Tilted horizon line + pitch ladder
    float br = tel.bankDeg * 0.01745329f;
    float cb = cosf(br), sb = sinf(br);
    float hY = aiY + skyH;
    api.drawLine(aiCx - cb * 82.0f, hY - sb * 82.0f, aiCx + cb * 82.0f, hY + sb * 82.0f, 2.0f, 1.0f, 1.0f, 1.0f, 0.95f);
    for (int pDeg = -20; pDeg <= 20; pDeg += 10) {
        if (pDeg == 0) continue;
        float py = hY - static_cast<float>(pDeg) * 2.2f;
        if (py > aiY + 10.0f && py < aiY + aiH - 10.0f) {
            api.drawLine(aiCx - cb * 22.0f, py - sb * 22.0f, aiCx + cb * 22.0f, py + sb * 22.0f, 1.5f, 1.0f, 1.0f, 1.0f, 0.85f);
        }
    }
    // Fixed yellow aircraft symbol
    api.drawLine(aiCx - 26.0f, aiCy, aiCx - 8.0f, aiCy, 3.0f, 1.0f, 0.85f, 0.1f, 1.0f);
    api.drawLine(aiCx + 8.0f, aiCy, aiCx + 26.0f, aiCy, 3.0f, 1.0f, 0.85f, 0.1f, 1.0f);
    api.drawLine(aiCx - 8.0f, aiCy, aiCx, aiCy + 8.0f, 2.5f, 1.0f, 0.85f, 0.1f, 1.0f);
    api.drawLine(aiCx + 8.0f, aiCy, aiCx, aiCy + 8.0f, 2.5f, 1.0f, 0.85f, 0.1f, 1.0f);

    // FMA Top Bar (Autopilot / Mode Annunciator)
    api.drawRect(pfdX, pfdY, pfdW, 22.0f, 0.08f, 0.10f, 0.14f, 0.98f);
    char fma[64];
    _snprintf_s(fma, sizeof(fma), _TRUNCATE, "%s  %s  %s  %s  AP:%s",
                tel.apMaster ? "AP" : "--",
                tel.apHdgHold ? "HDG" : (tel.apNavHold ? (tel.navGpsMode ? "GPS" : "NAV") : "ROL"),
                tel.apAltHold ? "ALT" : "PIT",
                tel.apAprHold ? "APR" : "",
                tel.masterBat ? "ON" : "OFF");
    api.drawText(pfdX + 10.0f, pfdY + 4.0f, fma, 12.0f,
                 tel.apMaster ? 0.25f : 0.72f, tel.apMaster ? 1.0f : 0.76f, tel.apMaster ? 0.35f : 0.82f, 1.0f);

    // Airspeed Tape (left)
    api.drawRect(pfdX + 4.0f, aiY, 60.0f, aiH, 0.08f, 0.10f, 0.14f, 0.92f);
    api.drawRect(pfdX + 6.0f, aiCy - 12.0f, 56.0f, 24.0f, 0.02f, 0.03f, 0.05f, 1.0f);
    char iasBuf[32];
    _snprintf_s(iasBuf, sizeof(iasBuf), _TRUNCATE, "%3.0f KT", tel.airspeedKts);
    api.drawText(pfdX + 10.0f, aiCy - 7.0f, iasBuf, 13.0f,
                 tel.isStalling ? 1.0f : 1.0f, tel.isStalling ? 0.25f : 1.0f, tel.isStalling ? 0.25f : 1.0f, 1.0f);

    // Altitude & VSI Tape (right)
    float altFt = tel.altMeters * 3.28084f;
    api.drawRect(pfdX + 276.0f, aiY, 80.0f, aiH, 0.08f, 0.10f, 0.14f, 0.92f);
    api.drawRect(pfdX + 278.0f, aiCy - 12.0f, 64.0f, 24.0f, 0.02f, 0.03f, 0.05f, 1.0f);
    char altBuf[32], vsBuf[32];
    _snprintf_s(altBuf, sizeof(altBuf), _TRUNCATE, "%5.0f", altFt);
    api.drawText(pfdX + 282.0f, aiCy - 7.0f, altBuf, 13.0f, 0.95f, 0.98f, 1.0f, 1.0f);
    _snprintf_s(vsBuf, sizeof(vsBuf), _TRUNCATE, "VS %+.0f", tel.verticalSpeedFpm);
    api.drawText(pfdX + 278.0f, aiY + aiH - 18.0f, vsBuf, 11.0f, 0.55f, 0.92f, 0.98f, 1.0f);

    // HSI / Compass Footer
    char hsiBuf[96];
    _snprintf_s(hsiBuf, sizeof(hsiBuf), _TRUNCATE, "HDG %03.0f   BUG %03.0f   CRS %03.0f   SRC:%s   BARO %.0f",
                tel.headingDeg, tel.headingBugDeg, tel.obs1Deg,
                tel.navGpsMode ? "GPS" : "NAV1", tel.kollsmanHpa);
    api.drawText(pfdX + 10.0f, pfdY + pfdH - 54.0f, hsiBuf, 12.0f, 0.35f, 0.92f, 1.0f, 1.0f);
    // CDI Bar
    float cdiCx = pfdX + pfdW * 0.5f;
    float cdiY  = pfdY + pfdH - 22.0f;
    api.drawLine(cdiCx - 65.0f, cdiY, cdiCx + 65.0f, cdiY, 2.0f, 0.45f, 0.50f, 0.58f, 0.9f);
    float cdiOff = tel.nav1Cdi * 55.0f;
    if (cdiOff < -58.0f) cdiOff = -58.0f;
    if (cdiOff >  58.0f) cdiOff =  58.0f;
    api.drawRect(cdiCx + cdiOff - 3.0f, cdiY - 8.0f, 6.0f, 16.0f,
                 tel.navGpsMode ? 0.95f : 0.25f, tel.navGpsMode ? 0.35f : 0.95f, 0.95f, 1.0f);

    // --- 2. MFD / EICAS (Engine & Navigation Display) ---
    api.drawRect(mfdX, mfdY, mfdW, mfdH, 0.05f, 0.07f, 0.11f, 0.96f);
    api.drawRect(mfdX, mfdY, mfdW, 22.0f, 0.08f, 0.10f, 0.14f, 0.98f);
    api.drawText(mfdX + 10.0f, mfdY + 4.0f, "MFD / EICAS   [Shift+G: Toggle]", 12.0f, 0.45f, 0.90f, 1.0f, 1.0f);

    // Engine gauges bars
    char eng1[96], eng2[96], fuelBuf[96], radio1Str[96], radio2Str[96], gpsBuf[96];
    float rpmFrac = tel.rpm / 2700.0f;
    if (rpmFrac < 0.0f) rpmFrac = 0.0f; else if (rpmFrac > 1.0f) rpmFrac = 1.0f;
    api.drawRect(mfdX + 12.0f, mfdY + 34.0f, 150.0f, 12.0f, 0.16f, 0.18f, 0.22f, 0.95f);
    api.drawRect(mfdX + 12.0f, mfdY + 34.0f, 150.0f * rpmFrac, 12.0f, 0.20f, 0.88f, 0.35f, 0.95f);
    _snprintf_s(eng1, sizeof(eng1), _TRUNCATE, "RPM %4.0f   THR %3.0f%%", tel.rpm, tel.throttle * 100.0f);
    api.drawText(mfdX + 172.0f, mfdY + 33.0f, eng1, 12.0f, 0.92f, 0.96f, 1.0f, 1.0f);

    _snprintf_s(eng2, sizeof(eng2), _TRUNCATE, "OIL %3.0f PSI   EGT %3.0f C   BUS %.1f V",
                tel.oilPressPsi, tel.egtDegC, tel.busVolts);
    api.drawText(mfdX + 12.0f, mfdY + 56.0f, eng2, 12.0f, 0.85f, 0.90f, 0.95f, 1.0f);

    _snprintf_s(fuelBuf, sizeof(fuelBuf), _TRUNCATE, "FUEL L:%.1f  R:%.1f GAL   FF:%.1f GPH   FLP:%.0f%%",
                tel.fuelLeftGal, tel.fuelRightGal, tel.fuelFlowGph, tel.flaps * 100.0f);
    api.drawText(mfdX + 12.0f, mfdY + 80.0f, fuelBuf, 12.0f, 0.85f, 0.95f, 0.80f, 1.0f);

    api.drawLine(mfdX + 10.0f, mfdY + 104.0f, mfdX + mfdW - 10.0f, mfdY + 104.0f, 1.0f, 0.28f, 0.34f, 0.42f, 0.9f);

    _snprintf_s(radio1Str, sizeof(radio1Str), _TRUNCATE, "COM1 %7.3f  (STBY %7.3f)   XPDR %04d",
                tel.com1Khz / 1000.0, tel.com1StbyKhz / 1000.0, tel.xpdrCode);
    api.drawText(mfdX + 12.0f, mfdY + 116.0f, radio1Str, 12.0f, 0.40f, 0.95f, 0.60f, 1.0f);

    _snprintf_s(radio2Str, sizeof(radio2Str), _TRUNCATE, "NAV1 %7.3f  %s  DME %.1f NM   ADF %d",
                tel.nav1Khz / 1000.0, tel.nav1Ident[0] ? tel.nav1Ident : "----", tel.nav1DmeNm, tel.adfKhz);
    api.drawText(mfdX + 12.0f, mfdY + 140.0f, radio2Str, 12.0f, 0.40f, 0.95f, 0.95f, 1.0f);

    _snprintf_s(gpsBuf, sizeof(gpsBuf), _TRUNCATE, "GPS WPT: %-5s  DIST %.1f NM  BRG %03.0f  XTE %+.2f",
                tel.gpsWpt[0] ? tel.gpsWpt : "NONE", tel.gpsDistNm, tel.gpsBrgDeg, tel.gpsXteNm);
    api.drawText(mfdX + 12.0f, mfdY + 168.0f, gpsBuf, 12.0f, 0.95f, 0.45f, 0.95f, 1.0f);

    _snprintf_s(gpsBuf, sizeof(gpsBuf), _TRUNCATE, "GEAR: %s   BRK: %s   AP TARGET: %.0f FT",
                tel.gearDown ? "DOWN" : "UP", tel.brakesOn ? "PARK" : "OFF", tel.apAltTargetFt);
    api.drawText(mfdX + 12.0f, mfdY + 196.0f, gpsBuf, 12.0f, 0.80f, 0.85f, 0.92f, 1.0f);
}
