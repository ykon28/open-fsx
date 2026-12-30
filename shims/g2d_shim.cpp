// Clean-room g2d.dll D3D11 backend: CGraphicsDevice + SwapChain + 2D Vector Flight HUD
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <dxgi.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <vector>
#include "fsx_gauge_res.h"
#include "../fsx_frame_stats.h"
#include "../src/rendering/fsx_streamline.h"
#include "../src/rendering/fsx_hbaoplus.h"

static openfsx::rendering::FsxStreamline g_streamline;
static openfsx::rendering::FsxHbaoPlus   g_hbao;
static openfsx::rendering::FsxStreamline::CameraMatrices g_dlaaCam = {};

namespace {

struct HudVertex {
    float x, y;
    float r, g, b, a;
};

struct PanelTexVertex {
    float x, y;
    float u, v;
    float r, g, b, a;
};

struct FSX_CockpitGaugeState {
    float pitchDeg;
    float bankDeg;
    float airspeedKts;
    float altMeters;
    float headingDeg;
    float verticalSpeedFpm;
    float rpm;
    float throttle;
    float flaps;
    float aileron;
    float elevator;
    float rudder;
    float kollsmanHpa;
    float headingBugDeg;
    float sunY;
    int   brakesOn;
    int   isStalling;
    int   masterBat;
    int   avionicsOn;
    int   panelLightsOn;
    int   com1Khz;
    int   nav1Khz;
    int   xpdrCode;
    float obs1Deg, nav1Cdi, nav1Gs, nav1DmeNm;
    int   nav1ToFrom, nav1HasGs, nav1HasDme;
    float adfBearingDeg;
    int   adfKhz, adfValid;
    char  nav1Ident[8];
    char  adfIdent[8];
    int   com1StbyKhz, nav1StbyKhz;
    int   apMaster, apHdgHold, apNavHold, apAprHold, apAltHold, navGpsMode;
    float apAltTargetFt;
};

struct FSX_GpsMapSymbol {
    float   xNm, zNm;
    uint8_t kind;
    char    ident[8];
};

struct FSX_GpsNearestAirport {
    char  ident[8];
    float distNm;
    float brgDeg;
};

struct FSX_GpsMapState {
    double acLatDeg, acLonDeg;
    float  headingDeg, airspeedKts, rangeNm;
    int    navGpsMode;
    int    apMaster, apHdgHold, apNavHold, apAprHold, apAltHold;
    float  apAltTargetFt;
    char   activeWptIdent[8];
    float  activeWptDistNm, activeWptBrgDeg, activeWptDtkDeg, activeWptXteNm;
    int    routeCount, activeLegIdx, symbolCount;
    float  routeXNm[16], routeZNm[16];
    char   routeIdent[16][8];
    FSX_GpsMapSymbol symbols[64];
    int    pageMode;
    int    trackUp;
    int    nearestCount;
    FSX_GpsNearestAirport nearest[6];
};

struct FSX_AtcDisplayState {
    char stationTitle[48];
    char lastAtcMsg[128];
    char lastPilotMsg[128];
    char options[6][64];
    int  optionCount;
    int  aiTrafficCount;
    char taxiInfo[64];
};

struct FSX_LauncherState {
    char aircraftTitle[64];
    char aircraftFolder[32];
    char airportIcao[16];
    char weatherName[32];
    char todLabel[24];
    int  shadowsOn;
    int  approachLightsOn;
    int  hudOn;
};

const char* kHudHlsl = R"(
struct VS_IN {
    float2 pos : POSITION;
    float4 col : COLOR;
};
struct PS_IN {
    float4 pos : SV_POSITION;
    float4 col : COLOR;
};
PS_IN VS_Hud(VS_IN input) {
    PS_IN output;
    output.pos = float4(input.pos, 0.0f, 1.0f);
    output.col = input.col;
    return output;
}
float4 PS_Hud(PS_IN input) : SV_TARGET {
    return input.col;
}
)";

const char* kPanelTexHlsl = R"(
Texture2D g_tex : register(t0);
SamplerState g_samp : register(s0);
struct VS_IN {
    float2 pos : POSITION;
    float2 uv  : TEXCOORD0;
    float4 col : COLOR;
};
struct PS_IN {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
    float4 col : COLOR;
};
PS_IN VS_PanelTex(VS_IN input) {
    PS_IN o;
    o.pos = float4(input.pos, 0.0f, 1.0f);
    o.uv = input.uv;
    o.col = input.col;
    return o;
}
float4 PS_PanelTex(PS_IN input) : SV_TARGET {
    float4 tex = g_tex.Sample(g_samp, input.uv);
    return float4(tex.rgb * input.col.rgb, tex.a * input.col.a);
}
)";

const char* kTextHlsl = R"(
Texture2D g_font : register(t0);
SamplerState g_fs : register(s0);
struct VSI { float2 pos : POSITION; float2 uv : TEXCOORD0; float4 col : COLOR; };
struct PSI { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; float4 col : COLOR; };
PSI VS_Text(VSI i) { PSI o; o.pos = float4(i.pos, 0.0f, 1.0f); o.uv = i.uv; o.col = i.col; return o; }
float4 PS_Text(PSI i) : SV_TARGET {
    float4 t = g_font.Sample(g_fs, i.uv);
    // Glyph coverage lives in the RGB luminance; tint by the vertex colour.
    float a = saturate(dot(t.rgb, float3(0.3333f, 0.3333f, 0.3333f)) * 1.5f);
    // Premultiplied so the ONE/INV_SRC_ALPHA blend composites correctly.
    return float4(i.col.rgb * i.col.a * a, i.col.a * a);
}
)";

// Fullscreen Karis-weighted MSAA 4x HDR resolve + 6-mip Jimenez bloom + composite
const char* kSgssaaHlsl = R"(
cbuffer PostCB : register(b0) {
    float2 gSrcTexel;     // 1/srcW, 1/srcH
    float  gThreshold;    // Bloom prefilter threshold
    float  gSoftKnee;     // Soft knee [0..1]
    float  gFilterRadius; // Tent spread
    float  gMaxRadiance;  // Clamp firefly spikes
    uint   gIsFirstPass;  // 1 on resolvedHDR -> mip0
    float  gBloomStrength;
};

Texture2DMS<float4, 4> g_msaaTex    : register(t0);
Texture2D<float4>      g_srcTex     : register(t1);
Texture2D<float3>      g_bloomTex   : register(t2);
SamplerState           g_linClamp   : register(s0);

struct PS_RESOLVE_IN {
    float4 pos : SV_POSITION;
    float2 uv  : TEXCOORD0;
};

PS_RESOLVE_IN VS_Resolve(uint vid : SV_VertexID) {
    PS_RESOLVE_IN o;
    float2 uv = float2((vid << 1) & 2, vid & 2);
    o.uv  = uv;
    o.pos = float4(uv * float2(2.0f, -2.0f) + float2(-1.0f, 1.0f), 0.0f, 1.0f);
    return o;
}

float PeakChannel(float3 c) { return max(c.r, max(c.g, c.b)); }
// Equal 0.25 MSAA 4x weights for normal [0..1] edges/lines/alpha; Karis suppression only for HDR spikes > 1.0
float KarisWeight(float3 c) { return 1.0f / (1.0f + max(0.0f, PeakChannel(c) - 1.0f)); }

// 1. Peak-channel Karis-weighted MSAA 4x HDR resolve (suppresses R/G/B aviation light fireflies)
float4 PS_Resolve(PS_RESOLVE_IN i) : SV_TARGET {
    int2 coord = int2(i.pos.xy);
    float3 sumC = float3(0.0f, 0.0f, 0.0f);
    float  sumW = 0.0f;
    [unroll]
    for (uint s = 0; s < 4; ++s) {
        float3 c = max(g_msaaTex.Load(coord, s).rgb, 0.0f);
        float w  = KarisWeight(c);
        sumC += c * w;
        sumW += w;
    }
    return float4(sumC / max(sumW, 1e-5f), 1.0f);
}

float3 Prefilter(float3 c) {
    c = min(max(c, 0.0f), gMaxRadiance);
    float br   = PeakChannel(c);
    float knee = gThreshold * gSoftKnee + 1e-5f;
    float soft = clamp(br - gThreshold + knee, 0.0f, 2.0f * knee);
    soft = (soft * soft) / (4.0f * knee);
    float mult = max(soft, br - gThreshold) / max(br, 1e-5f);
    return c * mult;
}

float3 SampleTap(float2 uv) {
    float3 c = g_srcTex.SampleLevel(g_linClamp, uv, 0).rgb;
    return (gIsFirstPass != 0) ? Prefilter(c) : max(c, 0.0f);
}

// 2. 13-tap Karis-prefiltered Jimenez downsample
float4 PS_BloomDown(PS_RESOLVE_IN input) : SV_TARGET {
    float2 uv = input.uv;
    float dx = gSrcTexel.x, dy = gSrcTexel.y;
    float3 a = SampleTap(uv + float2(-2.0f * dx, -2.0f * dy));
    float3 b = SampleTap(uv + float2( 0.0f,      -2.0f * dy));
    float3 c = SampleTap(uv + float2( 2.0f * dx, -2.0f * dy));
    float3 d = SampleTap(uv + float2(-2.0f * dx,  0.0f));
    float3 e = SampleTap(uv);
    float3 f = SampleTap(uv + float2( 2.0f * dx,  0.0f));
    float3 g = SampleTap(uv + float2(-2.0f * dx,  2.0f * dy));
    float3 h = SampleTap(uv + float2( 0.0f,       2.0f * dy));
    float3 ii = SampleTap(uv + float2( 2.0f * dx,  2.0f * dy));
    float3 j = SampleTap(uv + float2(-dx, -dy));
    float3 k = SampleTap(uv + float2( dx, -dy));
    float3 l = SampleTap(uv + float2(-dx,  dy));
    float3 m = SampleTap(uv + float2( dx,  dy));

    float3 g0 = (j + k + l + m) * 0.25f;
    float3 g1 = (a + b + d + e) * 0.25f;
    float3 g2 = (b + c + e + f) * 0.25f;
    float3 g3 = (d + e + g + h) * 0.25f;
    float3 g4 = (e + f + h + ii) * 0.25f;

    float3 res;
    if (gIsFirstPass != 0) {
        float w0 = 0.500f * KarisWeight(g0);
        float w1 = 0.125f * KarisWeight(g1);
        float w2 = 0.125f * KarisWeight(g2);
        float w3 = 0.125f * KarisWeight(g3);
        float w4 = 0.125f * KarisWeight(g4);
        res = (g0 * w0 + g1 * w1 + g2 * w2 + g3 * w3 + g4 * w4) / max(w0 + w1 + w2 + w3 + w4, 1e-5f);
    } else {
        res = g0 * 0.500f + (g1 + g2 + g3 + g4) * 0.125f;
    }
    return float4(max(res, 0.0f), 1.0f);
}

// 3. 9-tap 3x3 tent upsample (additive blend onto mip[i-1])
float4 PS_BloomUp(PS_RESOLVE_IN input) : SV_TARGET {
    float2 uv = input.uv;
    float dx = gSrcTexel.x * gFilterRadius;
    float dy = gSrcTexel.y * gFilterRadius;
    float3 s = float3(0.0f, 0.0f, 0.0f);
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2(-dx, -dy), 0).rgb * 1.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2(0.0f, -dy), 0).rgb * 2.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2( dx, -dy), 0).rgb * 1.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2(-dx, 0.0f), 0).rgb * 2.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv,                     0).rgb * 4.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2( dx, 0.0f), 0).rgb * 2.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2(-dx,  dy), 0).rgb * 1.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2(0.0f,  dy), 0).rgb * 2.0f;
    s += g_srcTex.SampleLevel(g_linClamp, uv + float2( dx,  dy), 0).rgb * 1.0f;
    return float4(s * (1.0f / 16.0f), 1.0f);
}

// 4. Final HDR + Bloom composite with subtle highlight roll-off & 1-LSB IGN dithering
float4 PS_Composite(PS_RESOLVE_IN input) : SV_TARGET {
    float3 hdr = g_srcTex.SampleLevel(g_linClamp, input.uv, 0).rgb;
    float3 bloom = g_bloomTex.SampleLevel(g_linClamp, input.uv, 0).rgb;
    float3 col = hdr + bloom * gBloomStrength;
    // Gentle highlight compression preserves crisp daytime skies/clouds while softening bright HDR lights
    float maxC = PeakChannel(col);
    if (maxC > 0.92f) {
        float rolled = 0.92f + (maxC - 0.92f) / (1.0f + (maxC - 0.92f) * 1.25f);
        col *= (rolled / maxC);
    }
    float ign = frac(52.9829189f * frac(dot(input.pos.xy, float2(0.06711056f, 0.00583715f))));
    col = saturate(col + (ign - 0.5f) / 255.0f);
    return float4(col, 1.0f);
}
)";

constexpr UINT kMaxHudVertices = 16384;
constexpr UINT kMaxPanelTriVertices = 24576;
constexpr UINT kTextMaxVerts = 8192;

void push_line(std::vector<HudVertex>& v, float x0, float y0, float x1, float y1,
               float r, float g, float b, float a) {
    if (v.size() + 2 > kMaxHudVertices) return;
    v.push_back({x0, y0, r, g, b, a});
    v.push_back({x1, y1, r, g, b, a});
}

void push_tri(std::vector<HudVertex>& t, float x0, float y0, float x1, float y1, float x2, float y2,
              float r, float g, float b, float a) {
    if (t.size() + 3 > kMaxPanelTriVertices) return;
    t.push_back({x0, y0, r, g, b, a});
    t.push_back({x1, y1, r, g, b, a});
    t.push_back({x2, y2, r, g, b, a});
}

void push_quad(std::vector<HudVertex>& t, float x0, float y0, float x1, float y1,
               float r, float g, float b, float a) {
    push_tri(t, x0, y0, x1, y0, x1, y1, r, g, b, a);
    push_tri(t, x0, y0, x1, y1, x0, y1, r, g, b, a);
}

// 14-segment + simple stroke glyphs for panel labels & radio readouts
void push_panel_char(std::vector<HudVertex>& v, char ch, float cx, float cy, float w, float h,
                     float r, float g, float b, float a) {
    if (ch >= '0' && ch <= '9') {
        static const uint8_t kSegs[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
        uint8_t mask = kSegs[ch - '0'];
        float x0 = cx, x1 = cx + w;
        float y0 = cy, ym = cy + h * 0.5f, y1 = cy + h;
        if (mask & 0x01) push_line(v, x0, y1, x1, y1, r, g, b, a);
        if (mask & 0x02) push_line(v, x1, ym, x1, y1, r, g, b, a);
        if (mask & 0x04) push_line(v, x1, y0, x1, ym, r, g, b, a);
        if (mask & 0x08) push_line(v, x0, y0, x1, y0, r, g, b, a);
        if (mask & 0x10) push_line(v, x0, y0, x0, ym, r, g, b, a);
        if (mask & 0x20) push_line(v, x0, ym, x0, y1, r, g, b, a);
        if (mask & 0x40) push_line(v, x0, ym, x1, ym, r, g, b, a);
        return;
    }
    float x0 = cx, xm = cx + w * 0.5f, x1 = cx + w;
    float y0 = cy, ym = cy + h * 0.5f, y1 = cy + h;
    switch (ch) {
    case '-': push_line(v, x0, ym, x1, ym, r, g, b, a); break;
    case '+': push_line(v, x0, ym, x1, ym, r, g, b, a); push_line(v, xm, y0 + h * 0.15f, xm, y1 - h * 0.15f, r, g, b, a); break;
    case '.': push_line(v, xm, y0, xm + w * 0.15f, y0 + h * 0.10f, r, g, b, a); break;
    case ':': push_line(v, xm, y0 + h * 0.25f, xm, y0 + h * 0.35f, r, g, b, a); push_line(v, xm, y0 + h * 0.65f, xm, y0 + h * 0.75f, r, g, b, a); break;
    case 'N': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y0, r, g, b, a); push_line(v, x1, y0, x1, y1, r, g, b, a); break;
    case 'E': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x0, ym, x1 * 0.99f, ym, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); break;
    case 'S': push_line(v, x1, y1, x0, y1, r, g, b, a); push_line(v, x0, y1, x0, ym, r, g, b, a); push_line(v, x0, ym, x1, ym, r, g, b, a); push_line(v, x1, ym, x1, y0, r, g, b, a); push_line(v, x1, y0, x0, y0, r, g, b, a); break;
    case 'W': push_line(v, x0, y1, x0 + w * 0.25f, y0, r, g, b, a); push_line(v, x0 + w * 0.25f, y0, xm, ym, r, g, b, a); push_line(v, xm, ym, x0 + w * 0.75f, y0, r, g, b, a); push_line(v, x0 + w * 0.75f, y0, x1, y1, r, g, b, a); break;
    case 'A': push_line(v, x0, y0, xm, y1, r, g, b, a); push_line(v, xm, y1, x1, y0, r, g, b, a); push_line(v, x0 + w * 0.2f, ym, x1 - w * 0.2f, ym, r, g, b, a); break;
    case 'B': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x1, y1, x1, y0, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); push_line(v, x0, ym, x1, ym, r, g, b, a); break;
    case 'C': push_line(v, x1, y1, x0, y1, r, g, b, a); push_line(v, x0, y1, x0, y0, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); break;
    case 'D': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1 - w * 0.2f, y1, r, g, b, a); push_line(v, x1 - w * 0.2f, y1, x1, ym, r, g, b, a); push_line(v, x1, ym, x1 - w * 0.2f, y0, r, g, b, a); push_line(v, x1 - w * 0.2f, y0, x0, y0, r, g, b, a); break;
    case 'F': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x0, ym, x1, ym, r, g, b, a); break;
    case 'G': push_line(v, x1, y1, x0, y1, r, g, b, a); push_line(v, x0, y1, x0, y0, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); push_line(v, x1, y0, x1, ym, r, g, b, a); push_line(v, xm, ym, x1, ym, r, g, b, a); break;
    case 'H': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x1, y0, x1, y1, r, g, b, a); push_line(v, x0, ym, x1, ym, r, g, b, a); break;
    case 'I': push_line(v, xm, y0, xm, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); break;
    case 'K': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x1, y1, x0, ym, r, g, b, a); push_line(v, x0, ym, x1, y0, r, g, b, a); break;
    case 'L': push_line(v, x0, y1, x0, y0, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); break;
    case 'M': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, xm, ym, r, g, b, a); push_line(v, xm, ym, x1, y1, r, g, b, a); push_line(v, x1, y1, x1, y0, r, g, b, a); break;
    case 'O': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x1, y1, x1, y0, r, g, b, a); push_line(v, x1, y0, x0, y0, r, g, b, a); break;
    case 'P': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x1, y1, x1, ym, r, g, b, a); push_line(v, x1, ym, x0, ym, r, g, b, a); break;
    case 'R': push_line(v, x0, y0, x0, y1, r, g, b, a); push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, x1, y1, x1, ym, r, g, b, a); push_line(v, x1, ym, x0, ym, r, g, b, a); push_line(v, x0, ym, x1, y0, r, g, b, a); break;
    case 'T': push_line(v, x0, y1, x1, y1, r, g, b, a); push_line(v, xm, y0, xm, y1, r, g, b, a); break;
    case 'U': push_line(v, x0, y1, x0, y0, r, g, b, a); push_line(v, x0, y0, x1, y0, r, g, b, a); push_line(v, x1, y0, x1, y1, r, g, b, a); break;
    case 'V': push_line(v, x0, y1, xm, y0, r, g, b, a); push_line(v, xm, y0, x1, y1, r, g, b, a); break;
    case 'X': push_line(v, x0, y0, x1, y1, r, g, b, a); push_line(v, x0, y1, x1, y0, r, g, b, a); break;
    case 'Y': push_line(v, x0, y1, xm, ym, r, g, b, a); push_line(v, x1, y1, xm, ym, r, g, b, a); push_line(v, xm, ym, xm, y0, r, g, b, a); break;
    default: break;
    }
}

void push_panel_str(std::vector<HudVertex>& v, const char* s, float x, float y, float w, float h,
                    float r, float g, float b, float a) {
    float dx = w * 1.40f;
    for (int i = 0; s[i] != '\0'; ++i) {
        push_panel_char(v, s[i], x + i * dx, y, w, h, r, g, b, a);
    }
}

ID3D11ShaderResourceView* load_bmp_colorkey_srv(ID3D11Device* dev, const char* path) {
    if (!dev || !path) return nullptr;
    FILE* f = fopen(path, "rb");
    if (!f) return nullptr;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 54) { fclose(f); return nullptr; }
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    fread(buf.data(), 1, buf.size(), f);
    fclose(f);
    if (buf[0] != 'B' || buf[1] != 'M') return nullptr;

    uint32_t dataOff = 0, dibSz = 0;
    int32_t w = 0, h = 0;
    uint16_t bpp = 0;
    uint32_t comp = 0;
    memcpy(&dataOff, &buf[10], 4);
    memcpy(&dibSz, &buf[14], 4);
    memcpy(&w, &buf[18], 4);
    memcpy(&h, &buf[22], 4);
    memcpy(&bpp, &buf[28], 2);
    memcpy(&comp, &buf[30], 4);
    if (w <= 0 || h == 0 || comp != 0 || dataOff >= buf.size()) return nullptr;
    bool topDown = (h < 0);
    uint32_t absH = static_cast<uint32_t>(topDown ? -h : h);
    uint32_t absW = static_cast<uint32_t>(w);

    std::vector<uint8_t> rgba(static_cast<size_t>(absW) * absH * 4, 0);
    if (bpp == 8) {
        uint32_t palOff = 14 + dibSz;
        uint32_t stride = (absW + 3u) & ~3u;
        for (uint32_t y = 0; y < absH; ++y) {
            uint32_t srcY = topDown ? y : (absH - 1u - y);
            size_t rowOff = dataOff + static_cast<size_t>(srcY) * stride;
            if (rowOff + absW > buf.size()) continue;
            for (uint32_t x = 0; x < absW; ++x) {
                uint8_t idx = buf[rowOff + x];
                size_t pOff = palOff + static_cast<size_t>(idx) * 4u;
                uint8_t b = (pOff + 3 <= buf.size()) ? buf[pOff + 0] : 0;
                uint8_t g = (pOff + 3 <= buf.size()) ? buf[pOff + 1] : 0;
                uint8_t r = (pOff + 3 <= buf.size()) ? buf[pOff + 2] : 0;
                size_t dst = (static_cast<size_t>(y) * absW + x) * 4u;
                rgba[dst + 0] = r;
                rgba[dst + 1] = g;
                rgba[dst + 2] = b;
                rgba[dst + 3] = (r <= 2 && g <= 2 && b <= 2) ? 0 : 255;
            }
        }
    } else if (bpp == 24 || bpp == 32) {
        uint32_t bytesPerPx = bpp / 8u;
        uint32_t stride = (absW * bytesPerPx + 3u) & ~3u;
        for (uint32_t y = 0; y < absH; ++y) {
            uint32_t srcY = topDown ? y : (absH - 1u - y);
            size_t rowOff = dataOff + static_cast<size_t>(srcY) * stride;
            if (rowOff + absW * bytesPerPx > buf.size()) continue;
            for (uint32_t x = 0; x < absW; ++x) {
                size_t sOff = rowOff + static_cast<size_t>(x) * bytesPerPx;
                uint8_t b = buf[sOff + 0];
                uint8_t g = buf[sOff + 1];
                uint8_t r = buf[sOff + 2];
                size_t dst = (static_cast<size_t>(y) * absW + x) * 4u;
                rgba[dst + 0] = r;
                rgba[dst + 1] = g;
                rgba[dst + 2] = b;
                rgba[dst + 3] = (r <= 2 && g <= 2 && b <= 2) ? 0 : 255;
            }
        }
    } else {
        return nullptr;
    }

    D3D11_TEXTURE2D_DESC td = {};
    td.Width = absW;
    td.Height = absH;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_IMMUTABLE;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA sd = {rgba.data(), absW * 4u, 0};
    ID3D11Texture2D* tex = nullptr;
    if (FAILED(dev->CreateTexture2D(&td, &sd, &tex)) || !tex) return nullptr;
    ID3D11ShaderResourceView* srv = nullptr;
    dev->CreateShaderResourceView(tex, nullptr, &srv);
    tex->Release();
    return srv;
}

void push_rot_line(std::vector<HudVertex>& v, float x0, float y0, float x1, float y1,
                   float sinA, float cosA, float aspect,
                   float r, float g, float b, float a) {
    // Rotate in square space then scale X by 1/aspect for undistorted NDC
    float rx0 = (x0 * cosA - y0 * sinA) / aspect;
    float ry0 = (x0 * sinA + y0 * cosA);
    float rx1 = (x1 * cosA - y1 * sinA) / aspect;
    float ry1 = (x1 * sinA + y1 * cosA);
    push_line(v, rx0, ry0, rx1, ry1, r, g, b, a);
}

// 7-segment vector digit (0..9) + '-' for crisp HUD readouts
void push_char(std::vector<HudVertex>& v, char ch, float cx, float cy, float w, float h,
               float r, float g, float b, float a) {
    static const uint8_t kSegs[10] = {
        0x3F, // 0: a b c d e f
        0x06, // 1: b c
        0x5B, // 2: a b d e g
        0x4F, // 3: a b c d g
        0x66, // 4: b c f g
        0x6D, // 5: a c d f g
        0x7D, // 6: a c d e f g
        0x07, // 7: a b c
        0x7F, // 8: a b c d e f g
        0x6F  // 9: a b c d f g
    };
    if (ch == '-') {
        push_line(v, cx, cy + h * 0.5f, cx + w, cy + h * 0.5f, r, g, b, a);
        return;
    }
    if (ch < '0' || ch > '9') return;
    uint8_t mask = kSegs[ch - '0'];
    float x0 = cx, x1 = cx + w;
    float y0 = cy, ym = cy + h * 0.5f, y1 = cy + h;
    if (mask & 0x01) push_line(v, x0, y1, x1, y1, r, g, b, a); // a (top)
    if (mask & 0x02) push_line(v, x1, ym, x1, y1, r, g, b, a); // b (top-right)
    if (mask & 0x04) push_line(v, x1, y0, x1, ym, r, g, b, a); // c (bot-right)
    if (mask & 0x08) push_line(v, x0, y0, x1, y0, r, g, b, a); // d (bottom)
    if (mask & 0x10) push_line(v, x0, y0, x0, ym, r, g, b, a); // e (bot-left)
    if (mask & 0x20) push_line(v, x0, ym, x0, y1, r, g, b, a); // f (top-left)
    if (mask & 0x40) push_line(v, x0, ym, x1, ym, r, g, b, a); // g (middle)
}

void push_number(std::vector<HudVertex>& v, int val, float x, float y, float w, float h,
                 float r, float g, float b, float a) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", val);
    float dx = w * 1.45f;
    for (int i = 0; buf[i] != '\0'; ++i) {
        push_char(v, buf[i], x + i * dx, y, w, h, r, g, b, a);
    }
}

class CGraphicsDeviceD3D11 {
public:
    virtual void __stdcall Slot0() {}
    virtual void __stdcall Slot1() {}
    virtual int  __stdcall Slot2_BackendQuery() { return m_initialized ? 1 : 0; }
    virtual void __stdcall Slot3() {}
    virtual int  __stdcall Slot4_GetStatus() { return m_initialized ? 0 : -1; }
    virtual void __stdcall Slot5() {}
    virtual void __stdcall Slot6() {}
    virtual void __stdcall Slot7() {}
    virtual void __stdcall Slot8() {}
    virtual void __stdcall Slot9() {}
    virtual void __stdcall Slot10() {}
    virtual void __stdcall Slot11() {}
    virtual void __stdcall Slot12() {}
    virtual void __stdcall Slot13() {}
    virtual void __stdcall Slot14() {}

    // Slot 15 (+0x3c): Shutdown()
    virtual void __stdcall Shutdown() {
        releaseResolveResources();
        releaseFontResources();
        releasePanelResources();
        releaseHudResources();
        releaseRenderTargets();
        if (m_swapChain) { m_swapChain->Release(); m_swapChain = nullptr; }
        if (m_context) {
            m_context->ClearState();
            m_context->Release();
            m_context = nullptr;
        }
        if (m_device) { m_device->Release(); m_device = nullptr; }
        if (m_dxgiFactory) { m_dxgiFactory->Release(); m_dxgiFactory = nullptr; }
        m_hwnd = nullptr;
        m_initialized = false;
    }

    // Slot 16 (+0x40): Init()
    virtual int __stdcall Init() {
        if (m_initialized) return 0;

        HRESULT hr = CreateDXGIFactory1(__uuidof(IDXGIFactory1), reinterpret_cast<void**>(&m_dxgiFactory));
        if (FAILED(hr)) m_dxgiFactory = nullptr;

        const D3D_FEATURE_LEVEL levels[] = {
            D3D_FEATURE_LEVEL_11_0,
            D3D_FEATURE_LEVEL_10_1,
            D3D_FEATURE_LEVEL_10_0
        };

        hr = D3D11CreateDevice(
            nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
            levels, ARRAYSIZE(levels), D3D11_SDK_VERSION,
            &m_device, &m_featureLevel, &m_context);

        if (FAILED(hr)) {
            hr = D3D11CreateDevice(
                nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0,
                levels, ARRAYSIZE(levels), D3D11_SDK_VERSION,
                &m_device, &m_featureLevel, &m_context);
        }

        if (FAILED(hr) || !m_device || !m_context) {
            Shutdown();
            return -1;
        }

        m_initialized = true;
        return 0;
    }

    // Slot 17 (+0x44): Present hook
    virtual void __stdcall Slot17_PresentHook() { Present(0); }

    // Slot 18 (+0x48): Scalar deleting destructor
    virtual void __stdcall Destroy(uint32_t flags) {
        Shutdown();
        if (flags & 1) delete this;
    }

    virtual void __stdcall Slot19_Reset() {}
    virtual ~CGraphicsDeviceD3D11() { Shutdown(); }

    int AttachWindow(HWND hwnd, uint32_t width, uint32_t height) {
        if (!m_initialized && Init() != 0) return -1;
        if (!hwnd || !m_dxgiFactory || !m_device) return -1;
        if (width == 0) width = 1280;
        if (height == 0) height = 720;

        releaseRenderTargets();
        if (m_swapChain) { m_swapChain->Release(); m_swapChain = nullptr; }

        DXGI_SWAP_CHAIN_DESC scDesc = {};
        scDesc.BufferCount = 1;
        scDesc.BufferDesc.Width = width;
        scDesc.BufferDesc.Height = height;
        scDesc.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        scDesc.BufferDesc.RefreshRate.Numerator = 60;
        scDesc.BufferDesc.RefreshRate.Denominator = 1;
        scDesc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        scDesc.OutputWindow = hwnd;
        scDesc.SampleDesc.Count = 1;
        scDesc.Windowed = TRUE;
        scDesc.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

        HRESULT hr = m_dxgiFactory->CreateSwapChain(m_device, &scDesc, &m_swapChain);
        if (FAILED(hr) || !m_swapChain) return -1;

        m_hwnd = hwnd;
        return createRenderTargets(width, height);
    }

    int Resize(uint32_t width, uint32_t height) {
        if (!m_swapChain || width == 0 || height == 0) return -1;
        m_dlaaFrameIdx = 0; // Reset DLAA temporal history on resolution/fullscreen change
        releaseRenderTargets();
        if (FAILED(m_swapChain->ResizeBuffers(0, width, height, DXGI_FORMAT_UNKNOWN, 0))) return -1;
        return createRenderTargets(width, height);
    }

    int BeginFrame(float r, float g, float b, float a) {
        if (!m_context || !m_rtv) return -1;
        const float color[4] = {r, g, b, a};
        ID3D11RenderTargetView* targetRtv = m_ssaaRtv ? m_ssaaRtv : m_rtv;
        m_context->OMSetRenderTargets(1, &targetRtv, m_dsv);
        m_context->ClearRenderTargetView(targetRtv, color);
        if (m_dsv) {
            // Clear to 0.0f for Reverse-Z infinite depth buffer (far = 0.0, near = 1.0)
        m_context->ClearDepthStencilView(m_dsv, D3D11_CLEAR_DEPTH, 0.0f, 0);
        }
        D3D11_VIEWPORT vp = {0.0f, 0.0f, static_cast<float>(m_width), static_cast<float>(m_height), 0.0f, 1.0f};
        m_context->RSSetViewports(1, &vp);
        return 0;
    }

    int DrawHUD(float pitchDeg, float bankDeg, float iasKts, float altMeters, float headingDeg, float vsiFpm) {
        if (!m_initialized || !m_context || !m_rtv) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;

        std::vector<HudVertex> v;
        v.reserve(512);

        if (!m_gauges.loaded && m_device) {
            char fsxRoot[MAX_PATH] = {};
            DWORD rn = GetEnvironmentVariableA("FSX_ROOT", fsxRoot, sizeof(fsxRoot));
            if (rn == 0 || rn >= sizeof(fsxRoot)) {
                _snprintf_s(fsxRoot, sizeof(fsxRoot), _TRUNCATE, "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX");
            }
            m_gauges.load(m_device, fsxRoot);
        }

        const float aspect = (m_height > 0) ? (static_cast<float>(m_width) / static_cast<float>(m_height)) : (16.0f / 9.0f);
        const float hr = 0.15f, hg = 0.98f, hb = 0.35f, ha = 0.92f; // Classic HUD green
        const float ar = 1.00f, ag = 0.85f, ab = 0.25f, aa = 0.95f; // Amber bore-sight

        // 1. Artificial Horizon & Pitch Ladder (centered, rotated by -bankDeg)
        const float bankRad = -bankDeg * (3.14159265f / 180.0f);
        const float sinB = sinf(bankRad), cosB = cosf(bankRad);
        const float pitchShift = -pitchDeg * 0.018f;

        // Horizon bar (0 deg)
        push_rot_line(v, -0.35f, pitchShift, -0.08f, pitchShift, sinB, cosB, aspect, hr, hg, hb, ha);
        push_rot_line(v,  0.08f, pitchShift,  0.35f, pitchShift, sinB, cosB, aspect, hr, hg, hb, ha);

        // +/-5, +/-10 deg pitch rungs
        for (int deg = -10; deg <= 10; deg += 5) {
            if (deg == 0) continue;
            float py = pitchShift + deg * 0.018f;
            if (py > 0.48f || py < -0.48f) continue;
            float halfW = (deg % 10 == 0) ? 0.16f : 0.10f;
            push_rot_line(v, -halfW, py, -0.05f, py, sinB, cosB, aspect, hr, hg, hb, 0.75f);
            push_rot_line(v,  0.05f, py,  halfW, py, sinB, cosB, aspect, hr, hg, hb, 0.75f);
        }

        // 2. Fixed Aircraft Waterline / Bore-sight
        push_line(v, -0.06f / aspect, 0.0f, -0.02f / aspect, 0.0f, ar, ag, ab, aa);
        push_line(v, -0.02f / aspect, 0.0f,  0.0f, -0.02f,          ar, ag, ab, aa);
        push_line(v,  0.0f, -0.02f,          0.02f / aspect, 0.0f,  ar, ag, ab, aa);
        push_line(v,  0.02f / aspect, 0.0f,  0.06f / aspect, 0.0f,  ar, ag, ab, aa);

        // 3. Left Airspeed Tape & Digital Readout (knots)
        push_line(v, -0.58f, -0.35f, -0.58f, 0.35f, hr, hg, hb, ha);
        for (int t = -3; t <= 3; ++t) {
            float ty = t * 0.10f;
            push_line(v, -0.58f, ty, -0.55f, ty, hr, hg, hb, 0.7f);
        }
        push_line(v, -0.76f, -0.045f, -0.59f, -0.045f, hr, hg, hb, ha);
        push_line(v, -0.59f, -0.045f, -0.59f,  0.045f, hr, hg, hb, ha);
        push_line(v, -0.59f,  0.045f, -0.76f,  0.045f, hr, hg, hb, ha);
        push_line(v, -0.76f,  0.045f, -0.76f, -0.045f, hr, hg, hb, ha);
        push_number(v, static_cast<int>(iasKts + 0.5f), -0.74f, -0.025f, 0.022f, 0.050f, hr, hg, hb, ha);

        // 4. Right Altitude Tape & Digital Readout (meters) + VSI bar
        push_line(v, 0.58f, -0.35f, 0.58f, 0.35f, hr, hg, hb, ha);
        for (int t = -3; t <= 3; ++t) {
            float ty = t * 0.10f;
            push_line(v, 0.55f, ty, 0.58f, ty, hr, hg, hb, 0.7f);
        }
        push_line(v, 0.59f, -0.045f, 0.79f, -0.045f, hr, hg, hb, ha);
        push_line(v, 0.79f, -0.045f, 0.79f,  0.045f, hr, hg, hb, ha);
        push_line(v, 0.79f,  0.045f, 0.59f,  0.045f, hr, hg, hb, ha);
        push_line(v, 0.59f,  0.045f, 0.59f, -0.045f, hr, hg, hb, ha);
        push_number(v, static_cast<int>(altMeters + 0.5f), 0.61f, -0.025f, 0.022f, 0.050f, hr, hg, hb, ha);

        float vsiNorm = vsiFpm / 2000.0f;
        if (vsiNorm > 0.3f) vsiNorm = 0.3f;
        if (vsiNorm < -0.3f) vsiNorm = -0.3f;
        push_line(v, 0.82f, 0.0f, 0.82f, vsiNorm, ar, ag, ab, aa);

        // 5. Top Heading Compass Tape & Digital Readout
        push_line(v, -0.30f, 0.72f, 0.30f, 0.72f, hr, hg, hb, ha);
        push_line(v,  0.0f,  0.72f, 0.0f,  0.68f, ar, ag, ab, aa);
        push_line(v, -0.09f, 0.76f, 0.09f, 0.76f, hr, hg, hb, ha);
        push_line(v,  0.09f, 0.76f, 0.09f, 0.85f, hr, hg, hb, ha);
        push_line(v,  0.09f, 0.85f,-0.09f, 0.85f, hr, hg, hb, ha);
        push_line(v, -0.09f, 0.85f,-0.09f, 0.76f, hr, hg, hb, ha);
        int hdgInt = (static_cast<int>(headingDeg + 0.5f) % 360 + 360) % 360;
        push_number(v, hdgInt, -0.06f, 0.78f, 0.022f, 0.050f, hr, hg, hb, ha);

        D3D11_MAPPED_SUBRESOURCE mapped = {};
        if (FAILED(m_context->Map(m_hudVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) return -1;
        memcpy(mapped.pData, v.data(), v.size() * sizeof(HudVertex));
        m_context->Unmap(m_hudVb, 0);

        UINT stride = sizeof(HudVertex);
        UINT offset = 0;
        const float blendFactor[4] = {0, 0, 0, 0};
        m_context->IASetInputLayout(m_hudLayout);
        m_context->IASetVertexBuffers(0, 1, &m_hudVb, &stride, &offset);
        m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);
        m_context->Draw(static_cast<UINT>(v.size()), 0);
        m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        return 0;
    }

    int Present(uint32_t syncInterval) {
        if (!m_swapChain) return -1;
        if (m_ssaaSrv && m_rtv) {
            if (!m_resolveReady) initResolveResources();
            if (m_resolveReady) {
                struct PostCB {
                    float texelX, texelY;
                    float threshold, softKnee;
                    float filterRadius, maxRadiance;
                    uint32_t isFirstPass;
                    float bloomStrength;
                };
                auto setVp = [&](uint32_t w, uint32_t h) {
                    D3D11_VIEWPORT vp = {0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h), 0.0f, 1.0f};
                    m_context->RSSetViewports(1, &vp);
                };
                m_context->IASetInputLayout(nullptr);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->RSSetState(nullptr); // Ensure CW fullscreen triangle is never culled by leftover g3d state
                m_context->OMSetDepthStencilState(m_hudDs, 0);
                m_context->VSSetShader(m_resolveVs, nullptr, 0);
                m_context->PSSetSamplers(0, 1, &m_resolveSamp);
                m_context->PSSetConstantBuffers(0, 1, &m_resolveCb);
                ID3D11ShaderResourceView* nullSrvs[3] = {nullptr, nullptr, nullptr};

                if (m_hdrResolvedRtv && m_hdrResolvedSrv && m_bloomDownPs && m_bloomUpPs && m_compositePs && m_bloomRtv[0]) {
                    // 1. Karis-weighted MSAA 4x HDR resolve -> m_hdrResolvedTex
                    setVp(m_width, m_height);
                    m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                    m_context->OMSetRenderTargets(1, &m_hdrResolvedRtv, nullptr);
                    m_context->PSSetShader(m_resolvePs, nullptr, 0);
                    m_context->PSSetShaderResources(0, 1, &m_ssaaSrv);
                    m_context->Draw(3, 0);
                    m_context->PSSetShaderResources(0, 1, nullSrvs);

                    // 1b. Optional NVIDIA Streamline DLAA (1:1 native resolution, Preset K)
                    ID3D11ShaderResourceView* activeHdrSrv = m_hdrResolvedSrv;
                    if (g_streamline.isDlaaActive() && m_dlaaOutTex && m_dlaaOutSrv && m_dlaaMvecTex && m_dlaaDepthTex) {
                        if (m_dlaaPrepPs && m_dlaaPrepCb && m_depthMsSrv && m_dlaaDepthRtv && m_dlaaMvecRtv) {
                            struct PrepCB {
                                float clipToPrevClip[16];
                                float invW, invH, hasCam, pad;
                            } pcb = {};
                            if (g_dlaaCam.valid) {
                                memcpy(pcb.clipToPrevClip, g_dlaaCam.clipToPrevClip, sizeof(pcb.clipToPrevClip));
                                pcb.hasCam = 1.0f;
                            } else {
                                pcb.clipToPrevClip[0] = pcb.clipToPrevClip[5] = pcb.clipToPrevClip[10] = pcb.clipToPrevClip[15] = 1.0f;
                            }
                            pcb.invW = 1.0f / static_cast<float>(m_width > 0 ? m_width : 1);
                            pcb.invH = 1.0f / static_cast<float>(m_height > 0 ? m_height : 1);
                            m_context->UpdateSubresource(m_dlaaPrepCb, 0, nullptr, &pcb, 0, 0);
                            ID3D11RenderTargetView* mrts[2] = { m_dlaaDepthRtv, m_dlaaMvecRtv };
                            m_context->OMSetRenderTargets(2, mrts, nullptr);
                            m_context->PSSetShader(m_dlaaPrepPs, nullptr, 0);
                            m_context->PSSetConstantBuffers(0, 1, &m_dlaaPrepCb);
                            m_context->PSSetShaderResources(0, 1, &m_depthMsSrv);
                            m_context->Draw(3, 0);
                            m_context->PSSetShaderResources(0, 1, nullSrvs);
                            m_context->OMSetRenderTargets(1, &m_rtv, nullptr);
                        } else {
                            if (m_dlaaMvecRtv) { const float z[4] = {0,0,0,0}; m_context->ClearRenderTargetView(m_dlaaMvecRtv, z); }
                            if (m_dlaaDepthRtv) { const float z[4] = {0,0,0,0}; m_context->ClearRenderTargetView(m_dlaaDepthRtv, z); }
                        }
                        if (g_hbao.isEnabled() && g_hbao.isAvailable() && m_dlaaDepthSrv && g_dlaaCam.valid) {
                            bool isCockpit = (g_dlaaCam.viewToClip[14] < 0.2f);
                            g_hbao.renderForDlaa(m_context, m_dlaaDepthSrv, m_hdrResolvedRtv, g_dlaaCam.viewToClip, isCockpit);
                        }
                        if (g_streamline.evaluateDlaa(m_context, m_hdrResolvedTex, m_dlaaOutTex,
                                                      m_dlaaDepthTex, m_dlaaMvecTex,
                                                      m_width, m_height, m_dlaaFrameIdx++, m_dlaaFrameIdx == 1, &g_dlaaCam)) {
                            activeHdrSrv = m_dlaaOutSrv;
                        }
                        // Restore fullscreen post-pass state after Streamline/NGX evaluate
                        m_context->IASetInputLayout(nullptr);
                        m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                        m_context->RSSetState(nullptr);
                        m_context->OMSetDepthStencilState(m_hudDs, 0);
                        m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                        m_context->VSSetShader(m_resolveVs, nullptr, 0);
                        m_context->PSSetSamplers(0, 1, &m_resolveSamp);
                        m_context->PSSetConstantBuffers(0, 1, &m_resolveCb);
                    } else if (g_hbao.isEnabled() && g_hbao.isAvailable() && m_depthMsSrv && g_dlaaCam.valid) {
                        // MSAA 4x path: HBAO+ consumes native Texture2DMS depth directly
                        bool isCockpit = (g_dlaaCam.viewToClip[14] < 0.2f);
                        g_hbao.renderForMsaa(m_context, m_depthMsSrv, m_hdrResolvedRtv, g_dlaaCam.viewToClip, isCockpit);
                        m_context->IASetInputLayout(nullptr);
                        m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                        m_context->RSSetState(nullptr);
                        m_context->OMSetDepthStencilState(m_hudDs, 0);
                        m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                        m_context->VSSetShader(m_resolveVs, nullptr, 0);
                        m_context->PSSetSamplers(0, 1, &m_resolveSamp);
                        m_context->PSSetConstantBuffers(0, 1, &m_resolveCb);
                    }

                    // 2. 6-mip Karis-prefiltered Jimenez downsample pyramid (R11G11B10_FLOAT)
                    m_context->PSSetShader(m_bloomDownPs, nullptr, 0);
                    for (int m = 0; m < kBloomMips; ++m) {
                        if (!m_bloomRtv[m]) break;
                        uint32_t srcW = (m == 0) ? m_width : m_bloomW[m - 1];
                        uint32_t srcH = (m == 0) ? m_height : m_bloomH[m - 1];
                        ID3D11ShaderResourceView* srcSrv = (m == 0) ? activeHdrSrv : m_bloomSrv[m - 1];
                        PostCB cb = {1.0f / static_cast<float>(srcW), 1.0f / static_cast<float>(srcH),
                                     0.88f, 0.50f, 1.15f, 24.0f, (m == 0) ? 1u : 0u, 0.08f};
                        m_context->UpdateSubresource(m_resolveCb, 0, nullptr, &cb, 0, 0);
                        setVp(m_bloomW[m], m_bloomH[m]);
                        m_context->OMSetRenderTargets(1, &m_bloomRtv[m], nullptr);
                        m_context->PSSetShaderResources(1, 1, &srcSrv);
                        m_context->Draw(3, 0);
                        m_context->PSSetShaderResources(1, 1, nullSrvs);
                    }

                    // 3. 9-tap tent upsample (additive blend onto mip[m-1])
                    m_context->PSSetShader(m_bloomUpPs, nullptr, 0);
                    if (m_bloomAddBlend) m_context->OMSetBlendState(m_bloomAddBlend, nullptr, 0xffffffff);
                    for (int m = kBloomMips - 1; m > 0; --m) {
                        if (!m_bloomSrv[m] || !m_bloomRtv[m - 1]) continue;
                        PostCB cb = {1.0f / static_cast<float>(m_bloomW[m]), 1.0f / static_cast<float>(m_bloomH[m]),
                                     0.88f, 0.50f, 1.15f, 24.0f, 0u, 0.08f};
                        m_context->UpdateSubresource(m_resolveCb, 0, nullptr, &cb, 0, 0);
                        setVp(m_bloomW[m - 1], m_bloomH[m - 1]);
                        m_context->OMSetRenderTargets(1, &m_bloomRtv[m - 1], nullptr);
                        m_context->PSSetShaderResources(1, 1, &m_bloomSrv[m]);
                        m_context->Draw(3, 0);
                        m_context->PSSetShaderResources(1, 1, nullSrvs);
                    }
                    m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);

                    // 4. Final HDR + Bloom composite -> backbuffer
                    PostCB cbFinal = {1.0f / static_cast<float>(m_width), 1.0f / static_cast<float>(m_height),
                                      0.88f, 0.50f, 1.15f, 24.0f, 0u, 0.08f};
                    m_context->UpdateSubresource(m_resolveCb, 0, nullptr, &cbFinal, 0, 0);
                    setVp(m_width, m_height);
                    m_context->OMSetRenderTargets(1, &m_rtv, nullptr);
                    m_context->PSSetShader(m_compositePs, nullptr, 0);
                    m_context->PSSetShaderResources(1, 1, &activeHdrSrv);
                    m_context->PSSetShaderResources(2, 1, &m_bloomSrv[0]);
                    m_context->Draw(3, 0);
                    m_context->PSSetShaderResources(0, 3, nullSrvs);
                } else {
                    // Fallback direct Karis resolve
                    static bool s_loggedBloomFallback = false;
                    if (!s_loggedBloomFallback) {
                        s_loggedBloomFallback = true;
                        fprintf(stderr,
                                "[G2D] WARNING: HDR Bloom fallback active! hdrResolvedRtv=%p hdrResolvedSrv=%p bloomDownPs=%p bloomUpPs=%p compositePs=%p bloomRtv0=%p\n",
                                m_hdrResolvedRtv, m_hdrResolvedSrv, m_bloomDownPs, m_bloomUpPs, m_compositePs, m_bloomRtv[0]);
                        fflush(stderr);
                    }
                    setVp(m_width, m_height);
                    m_context->OMSetRenderTargets(1, &m_rtv, nullptr);
                    m_context->PSSetShader(m_resolvePs, nullptr, 0);
                    m_context->PSSetShaderResources(0, 1, &m_ssaaSrv);
                    m_context->Draw(3, 0);
                    m_context->PSSetShaderResources(0, 1, nullSrvs);
                }
            }
        }
        // Capture the composited back buffer before Present() discards it.
        if (m_captureRequested) {
            m_statsValid = (CaptureFrameStats(&m_frameStats) == 0);
            m_captureRequested = false;
        }
        if (m_bmpPath[0] != '\0') {
            SaveFrameBMP(m_bmpPath);
            m_bmpPath[0] = '\0';
        }
        return SUCCEEDED(m_swapChain->Present(syncInterval, 0)) ? 0 : -1;
    }

    // Copy the composited render target into a tightly packed top-down RGBA8
    // buffer. Shared by statistics capture and BMP dumping so both read exactly
    // the same pixels.
    bool ReadBackPixels(std::vector<uint8_t>& rgba, uint32_t& outW, uint32_t& outH) {
        if (!m_context || !m_device || !m_rtv) return false;
        ID3D11Resource* res = nullptr;
        m_rtv->GetResource(&res);
        if (!res) return false;

        ID3D11Texture2D* tex = nullptr;
        HRESULT hr = res->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&tex));
        res->Release();
        if (FAILED(hr) || !tex) return false;

        D3D11_TEXTURE2D_DESC desc = {};
        tex->GetDesc(&desc);
        if (desc.Width == 0 || desc.Height == 0) { tex->Release(); return false; }

        D3D11_TEXTURE2D_DESC sd = desc;
        sd.Usage              = D3D11_USAGE_STAGING;
        sd.BindFlags          = 0;
        sd.CPUAccessFlags     = D3D11_CPU_ACCESS_READ;
        sd.MiscFlags          = 0;
        sd.SampleDesc.Count   = 1;
        sd.SampleDesc.Quality = 0;

        ID3D11Texture2D* staging = nullptr;
        hr = m_device->CreateTexture2D(&sd, nullptr, &staging);
        if (FAILED(hr) || !staging) { tex->Release(); return false; }

        m_context->CopyResource(staging, tex);
        tex->Release();

        D3D11_MAPPED_SUBRESOURCE mapped = {};
        hr = m_context->Map(staging, 0, D3D11_MAP_READ, 0, &mapped);
        if (FAILED(hr)) { staging->Release(); return false; }

        const bool bgr = (desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM ||
                          desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB);
        const uint32_t w = desc.Width, h = desc.Height;
        rgba.resize(size_t(w) * size_t(h) * 4u);
        for (uint32_t y = 0; y < h; ++y) {
            const uint8_t* src = static_cast<const uint8_t*>(mapped.pData) + size_t(y) * mapped.RowPitch;
            uint8_t* dst = rgba.data() + size_t(y) * size_t(w) * 4u;
            if (!bgr) {
                memcpy(dst, src, size_t(w) * 4u);
            } else {
                for (uint32_t x = 0; x < w; ++x) {
                    dst[x * 4 + 0] = src[x * 4 + 2];
                    dst[x * 4 + 1] = src[x * 4 + 1];
                    dst[x * 4 + 2] = src[x * 4 + 0];
                    dst[x * 4 + 3] = src[x * 4 + 3];
                }
            }
        }
        m_context->Unmap(staging, 0);
        staging->Release();
        outW = w;
        outH = h;
        return true;
    }

    int CaptureFrameStats(FSX_FrameStats* out) {
        if (!out) return -1;
        std::vector<uint8_t> px;
        uint32_t w = 0, h = 0;
        if (!ReadBackPixels(px, w, h)) return -1;

        const uint32_t stepX = (w > 600) ? (w / 600) : 1;
        const uint32_t stepY = (h > 400) ? (h / 400) : 1;

        std::vector<uint8_t> seen(32768, 0); // 5:5:5 quantized color buckets
        uint64_t sumR = 0, sumG = 0, sumB = 0, samples = 0, nonBlack = 0;
        uint64_t skyR = 0, skyG = 0, skyB = 0, skyN = 0;
        uint64_t gndR = 0, gndG = 0, gndB = 0, gndN = 0;
        uint32_t distinct = 0;
        uint64_t hash = 1469598103934665603ULL; // FNV-1a offset basis
        const uint32_t skyEnd = h / 5;
        const uint32_t gndStart = (h * 3) / 5;

        for (uint32_t y = 0; y < h; y += stepY) {
            const uint8_t* row = px.data() + size_t(y) * size_t(w) * 4u;
            for (uint32_t x = 0; x < w; x += stepX) {
                const uint8_t* p = row + size_t(x) * 4u;
                const uint8_t r = p[0], g = p[1], b = p[2];

                sumR += r; sumG += g; sumB += b; ++samples;
                if (r > 8 || g > 8 || b > 8) ++nonBlack;
                if (y < skyEnd)         { skyR += r; skyG += g; skyB += b; ++skyN; }
                else if (y >= gndStart) { gndR += r; gndG += g; gndB += b; ++gndN; }

                const uint32_t bucket = ((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3);
                if (!seen[bucket]) { seen[bucket] = 1; ++distinct; }

                hash ^= r; hash *= 1099511628211ULL;
                hash ^= g; hash *= 1099511628211ULL;
                hash ^= b; hash *= 1099511628211ULL;
            }
        }

        if (samples == 0) return -1;
        out->width            = w;
        out->height           = h;
        out->sampledPixels    = static_cast<uint32_t>(samples);
        out->distinctColors   = distinct;
        out->meanR            = static_cast<float>(double(sumR) / double(samples) / 255.0);
        out->meanG            = static_cast<float>(double(sumG) / double(samples) / 255.0);
        out->meanB            = static_cast<float>(double(sumB) / double(samples) / 255.0);
        out->skyR             = skyN ? static_cast<float>(double(skyR) / double(skyN) / 255.0) : 0.0f;
        out->skyG             = skyN ? static_cast<float>(double(skyG) / double(skyN) / 255.0) : 0.0f;
        out->skyB             = skyN ? static_cast<float>(double(skyB) / double(skyN) / 255.0) : 0.0f;
        out->groundR          = gndN ? static_cast<float>(double(gndR) / double(gndN) / 255.0) : 0.0f;
        out->groundG          = gndN ? static_cast<float>(double(gndG) / double(gndN) / 255.0) : 0.0f;
        out->groundB          = gndN ? static_cast<float>(double(gndB) / double(gndN) / 255.0) : 0.0f;
        out->nonBlackFraction = static_cast<float>(double(nonBlack) / double(samples));
        out->checksum         = hash;
        return 0;
    }

    int SaveFrameBMP(const char* path) {
        if (!path || !path[0]) return -1;
        std::vector<uint8_t> px;
        uint32_t w = 0, h = 0;
        if (!ReadBackPixels(px, w, h)) return -1;

        FILE* f = nullptr;
        if (fopen_s(&f, path, "wb") != 0 || !f) return -1;

        const uint32_t rowBytes = w * 3u;
        const uint32_t pad = (4u - (rowBytes & 3u)) & 3u;
        const uint32_t imageSize = (rowBytes + pad) * h;
        const uint32_t fileSize = 14u + 40u + imageSize;

        auto put32 = [](uint8_t* d, uint32_t v) {
            d[0] = uint8_t(v & 0xff); d[1] = uint8_t((v >> 8) & 0xff);
            d[2] = uint8_t((v >> 16) & 0xff); d[3] = uint8_t((v >> 24) & 0xff);
        };
        uint8_t header[54] = {'B', 'M'};
        put32(header + 2, fileSize);
        put32(header + 10, 54u);            // pixel data offset
        put32(header + 14, 40u);            // DIB header size
        put32(header + 18, w);
        put32(header + 22, h);
        header[26] = 1;                     // planes
        header[28] = 24;                    // bits per pixel
        put32(header + 34, imageSize);
        fwrite(header, 1, sizeof(header), f);

        std::vector<uint8_t> row(size_t(rowBytes) + pad, 0);
        for (int32_t y = static_cast<int32_t>(h) - 1; y >= 0; --y) {
            const uint8_t* src = px.data() + size_t(y) * size_t(w) * 4u;
            for (uint32_t x = 0; x < w; ++x) {
                row[x * 3 + 0] = src[x * 4 + 2];
                row[x * 3 + 1] = src[x * 4 + 1];
                row[x * 3 + 2] = src[x * 4 + 0];
            }
            fwrite(row.data(), 1, row.size(), f);
        }
        fclose(f);
        return 0;
    }

    int RequestFrameCapture() { m_captureRequested = true; m_statsValid = false; return 0; }
    int RequestFrameBMP(const char* path) {
        if (!path || !path[0]) return -1;
        strncpy_s(m_bmpPath, sizeof(m_bmpPath), path, _TRUNCATE);
        return 0;
    }
    int GetFrameStats(FSX_FrameStats* out) const {
        if (!out || !m_statsValid) return -1;
        *out = m_frameStats;
        return 0;
    }

    // Composite a CPU-side top-down BGRA8 canvas (e.g. from the 32-bit gauge
    // surrogate) at pixel rect (x, y, w, h) onto the active render target.
    int initFontResources() {
        if (m_fontReady) return 0;
        const int kCols = 16, kRows = 8, kCellW = 32, kCellH = 40;
        const int atlasW = kCols * kCellW, atlasH = kRows * kCellH;

        HDC screen = CreateCompatibleDC(nullptr);
        if (!screen) return -1;
        BITMAPINFO bi = {};
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = atlasW;
        bi.bmiHeader.biHeight = -atlasH;
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 32;
        bi.bmiHeader.biCompression = BI_RGB;
        void* bits = nullptr;
        HBITMAP bmp = CreateDIBSection(screen, &bi, DIB_RGB_COLORS, &bits, nullptr, 0);
        if (!bmp || !bits) { DeleteDC(screen); return -1; }
        HGDIOBJ oldBmp = SelectObject(screen, bmp);
        memset(bits, 0, static_cast<size_t>(atlasW) * atlasH * 4);

        const char* faceName = "Consolas";
        char fontPath[MAX_PATH] = {};
        bool haveFsxFont = false;
        DWORD rn = GetEnvironmentVariableA("FSX_ROOT", fontPath, sizeof(fontPath));
        if (rn > 0 && rn < sizeof(fontPath)) {
            char fullFont[MAX_PATH] = {};
            _snprintf_s(fullFont, sizeof(fullFont), _TRUNCATE, "%s\\fonts\\trebucbd.ttf", fontPath);
            haveFsxFont = AddFontResourceExA(fullFont, FR_PRIVATE, 0) > 0;
        }
        if (haveFsxFont) faceName = "Trebuchet MS";
        HFONT font = CreateFontA(-28, 0, 0, 0, haveFsxFont ? FW_SEMIBOLD : FW_NORMAL, FALSE, FALSE, FALSE,
                                 DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                                 ANTIALIASED_QUALITY, FIXED_PITCH | FF_MODERN, faceName);
        HGDIOBJ oldFont = SelectObject(screen, font);
        SetBkMode(screen, TRANSPARENT);
        SetTextColor(screen, RGB(255, 255, 255));
        for (int i = 0; i < 95; ++i) {
            const int col = i % kCols, row = i / kCols;
            const char ch = static_cast<char>(32 + i);
            TextOutA(screen, col * kCellW + 2, row * kCellH + 3, &ch, 1);
        }
        SIZE sz = {};
        GetTextExtentPoint32A(screen, "M", 1, &sz);
        m_fontAdvancePx = (sz.cx > 0) ? static_cast<float>(sz.cx) : 16.0f;
        m_fontPxHeight = 28.0f;
        m_fontCellW = kCellW;
        m_fontCellH = kCellH;
        m_fontAtlasW = atlasW;
        m_fontAtlasH = atlasH;

        uint8_t* px = static_cast<uint8_t*>(bits);
        for (int i = 0; i < atlasW * atlasH; ++i) px[i * 4 + 3] = 255;

        D3D11_TEXTURE2D_DESC td = {};
        td.Width = atlasW; td.Height = atlasH; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_IMMUTABLE;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA init = {bits, static_cast<UINT>(atlasW * 4), 0};
        ID3D11Texture2D* tex = nullptr;
        HRESULT hr = m_device->CreateTexture2D(&td, &init, &tex);
        if (SUCCEEDED(hr) && tex) {
            D3D11_SHADER_RESOURCE_VIEW_DESC sd = {};
            sd.Format = td.Format;
            sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            sd.Texture2D.MipLevels = 1;
            hr = m_device->CreateShaderResourceView(tex, &sd, &m_fontSrv);
            tex->Release();
        }
        SelectObject(screen, oldFont);
        SelectObject(screen, oldBmp);
        DeleteObject(font);
        DeleteObject(bmp);
        DeleteDC(screen);
        if (FAILED(hr) || !m_fontSrv) return -1;

        D3D11_BUFFER_DESC vbd = {};
        vbd.ByteWidth = kTextMaxVerts * sizeof(PanelTexVertex);
        vbd.Usage = D3D11_USAGE_DYNAMIC;
        vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (FAILED(m_device->CreateBuffer(&vbd, nullptr, &m_textVb))) return -1;

        D3D11_SAMPLER_DESC smp = {};
        smp.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
        smp.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        smp.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        smp.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        smp.ComparisonFunc = D3D11_COMPARISON_ALWAYS;
        smp.MaxLOD = D3D11_FLOAT32_MAX;
        if (FAILED(m_device->CreateSamplerState(&smp, &m_textSamp))) return -1;

        D3D11_BLEND_DESC tbd = {};
        tbd.RenderTarget[0].BlendEnable = TRUE;
        tbd.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
        tbd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        tbd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        tbd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        tbd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
        tbd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        tbd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        if (FAILED(m_device->CreateBlendState(&tbd, &m_textBlend))) return -1;

        ID3DBlob* vsb = nullptr; ID3DBlob* psb = nullptr; ID3DBlob* errb = nullptr;
        if (FAILED(D3DCompile(kTextHlsl, strlen(kTextHlsl), "fsx_text.hlsl", nullptr, nullptr,
                              "VS_Text", "vs_4_0", 0, 0, &vsb, &errb))) {
            if (errb) errb->Release();
            return -1;
        }
        if (errb) { errb->Release(); errb = nullptr; }
        if (FAILED(D3DCompile(kTextHlsl, strlen(kTextHlsl), "fsx_text.hlsl", nullptr, nullptr,
                              "PS_Text", "ps_4_0", 0, 0, &psb, &errb))) {
            if (errb) errb->Release();
            vsb->Release();
            return -1;
        }
        if (errb) { errb->Release(); errb = nullptr; }
        HRESULT thr = m_device->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &m_textVs);
        if (SUCCEEDED(thr)) thr = m_device->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &m_textPs);
        const D3D11_INPUT_ELEMENT_DESC tdesc[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  8, D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0},
        };
        if (SUCCEEDED(thr)) {
            thr = m_device->CreateInputLayout(tdesc, 3, vsb->GetBufferPointer(), vsb->GetBufferSize(), &m_textLayout);
        }
        vsb->Release(); psb->Release();
        if (FAILED(thr) || !m_textVs || !m_textPs || !m_textLayout) return -1;
        m_fontReady = true;
        return 0;
    }

    void releaseFontResources() {
        m_fontReady = false;
        if (m_overlayVb)  { m_overlayVb->Release();  m_overlayVb = nullptr; }
        if (m_textVb)     { m_textVb->Release();     m_textVb = nullptr; }
        if (m_fontSrv)    { m_fontSrv->Release();    m_fontSrv = nullptr; }
        if (m_textSamp)   { m_textSamp->Release();   m_textSamp = nullptr; }
        if (m_textBlend)  { m_textBlend->Release();  m_textBlend = nullptr; }
        if (m_textVs)     { m_textVs->Release();     m_textVs = nullptr; }
        if (m_textPs)     { m_textPs->Release();     m_textPs = nullptr; }
        if (m_textLayout) { m_textLayout->Release(); m_textLayout = nullptr; }
    }

    int DrawOverlayText(float px, float py, const char* text, float sizePx,
                        float r, float g, float b, float a) {
        if (!m_initialized || !m_context || !text || !text[0]) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_fontReady && initFontResources() != 0) return -1;
        if (m_width == 0 || m_height == 0) return -1;
        if (sizePx < 4.0f) sizePx = 4.0f;
        if (sizePx > 160.0f) sizePx = 160.0f;

        const float scale = sizePx / m_fontPxHeight;
        const float adv = m_fontAdvancePx * scale;
        auto toNdcX = [&](float x) { return (x / static_cast<float>(m_width)) * 2.0f - 1.0f; };
        auto toNdcY = [&](float y) { return 1.0f - (y / static_cast<float>(m_height)) * 2.0f; };

        std::vector<PanelTexVertex> verts;
        verts.reserve(strlen(text) * 6);
        float cx = px;
        for (const char* c = text; *c; ++c) {
            const unsigned ch = static_cast<unsigned char>(*c);
            if (ch < 32 || ch > 126) { cx += adv; continue; }
            const int idx = static_cast<int>(ch) - 32;
            const int col = idx % 16, row = idx / 16;
            const float u0 = (col * m_fontCellW + 2.0f) / m_fontAtlasW;
            const float v0 = (row * m_fontCellH + 3.0f) / m_fontAtlasH;
            const float u1 = (col * m_fontCellW + 2.0f + m_fontAdvancePx) / m_fontAtlasW;
            const float v1 = (row * m_fontCellH + 3.0f + m_fontPxHeight) / m_fontAtlasH;
            const float x0 = toNdcX(cx), x1 = toNdcX(cx + adv);
            const float y0 = toNdcY(py), y1 = toNdcY(py + sizePx);
            verts.push_back({x0, y0, u0, v0, r, g, b, a});
            verts.push_back({x1, y0, u1, v0, r, g, b, a});
            verts.push_back({x1, y1, u1, v1, r, g, b, a});
            verts.push_back({x0, y0, u0, v0, r, g, b, a});
            verts.push_back({x1, y1, u1, v1, r, g, b, a});
            verts.push_back({x0, y1, u0, v1, r, g, b, a});
            cx += adv;
        }
        if (verts.empty()) return 0;
        if (verts.size() > kTextMaxVerts) verts.resize(kTextMaxVerts);

        D3D11_MAPPED_SUBRESOURCE map = {};
        if (FAILED(m_context->Map(m_textVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &map))) return -1;
        memcpy(map.pData, verts.data(), verts.size() * sizeof(PanelTexVertex));
        m_context->Unmap(m_textVb, 0);

        const float blendFactor[4] = {0, 0, 0, 0};
        UINT stride = sizeof(PanelTexVertex), offset = 0;
        if (m_panelRs) m_context->RSSetState(m_panelRs);
        m_context->IASetInputLayout(m_textLayout);
        m_context->IASetVertexBuffers(0, 1, &m_textVb, &stride, &offset);
        m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_textBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_textVs, nullptr, 0);
        m_context->PSSetShader(m_textPs, nullptr, 0);
        m_context->PSSetShaderResources(0, 1, &m_fontSrv);
        m_context->PSSetSamplers(0, 1, &m_textSamp);
        m_context->Draw(static_cast<UINT>(verts.size()), 0);
        m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        return 0;
    }

    float MeasureOverlayText(const char* text, float sizePx) {
        if (!text || !text[0]) return 0.0f;
        if (!m_fontReady && m_initialized && initFontResources() != 0) return 0.0f;
        const float scale = sizePx / m_fontPxHeight;
        return static_cast<float>(strlen(text)) * m_fontAdvancePx * scale;
    }

    int drawOverlayPrims(const std::vector<HudVertex>& verts) {
        if (verts.empty() || !m_context) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        const size_t maxVerts = 16384;
        if (!m_overlayVb) {
            D3D11_BUFFER_DESC bd = {};
            bd.ByteWidth = static_cast<UINT>(maxVerts * sizeof(HudVertex));
            bd.Usage = D3D11_USAGE_DYNAMIC;
            bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            if (FAILED(m_device->CreateBuffer(&bd, nullptr, &m_overlayVb))) return -1;
        }
        const size_t n = (verts.size() < maxVerts) ? verts.size() : maxVerts;
        D3D11_MAPPED_SUBRESOURCE map = {};
        if (FAILED(m_context->Map(m_overlayVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &map))) return -1;
        memcpy(map.pData, verts.data(), n * sizeof(HudVertex));
        m_context->Unmap(m_overlayVb, 0);

        const float blendFactor[4] = {0, 0, 0, 0};
        UINT stride = sizeof(HudVertex), offset = 0;
        m_context->IASetInputLayout(m_hudLayout);
        m_context->IASetVertexBuffers(0, 1, &m_overlayVb, &stride, &offset);
        m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);
        m_context->Draw(static_cast<UINT>(n), 0);
        m_context->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        return 0;
    }

    int DrawLine2D(float x0, float y0, float x1, float y1, float width,
                   float r, float g, float b, float a) {
        if (!m_initialized || m_width == 0) return -1;
        const float dx = x1 - x0, dy = y1 - y0;
        const float len = sqrtf(dx * dx + dy * dy);
        if (len < 0.01f) return 0;
        const float nx = -dy / len * (width * 0.5f);
        const float ny = dx / len * (width * 0.5f);
        auto px = [&](float x) { return (x / static_cast<float>(m_width)) * 2.0f - 1.0f; };
        auto py = [&](float y) { return 1.0f - (y / static_cast<float>(m_height)) * 2.0f; };
        std::vector<HudVertex> v;
        v.reserve(12);
        HudVertex a0 = {px(x0 - nx), py(y0 - ny), r, g, b, a};
        HudVertex a1 = {px(x1 - nx), py(y1 - ny), r, g, b, a};
        HudVertex a2 = {px(x1 + nx), py(y1 + ny), r, g, b, a};
        HudVertex a3 = {px(x0 + nx), py(y0 + ny), r, g, b, a};
        v.push_back(a0); v.push_back(a1); v.push_back(a2);
        v.push_back(a0); v.push_back(a2); v.push_back(a3);
        v.push_back(a0); v.push_back(a2); v.push_back(a1);
        v.push_back(a0); v.push_back(a3); v.push_back(a2);
        return drawOverlayPrims(v);
    }

    int DrawRect2D(float x, float y, float w, float h,
                   float r, float g, float b, float a) {
        if (!m_initialized || m_width == 0) return -1;
        auto px = [&](float v) { return (v / static_cast<float>(m_width)) * 2.0f - 1.0f; };
        auto py = [&](float v) { return 1.0f - (v / static_cast<float>(m_height)) * 2.0f; };
        std::vector<HudVertex> v;
        v.reserve(12);
        const float x0 = px(x), x1 = px(x + w), y0 = py(y), y1 = py(y + h);
        HudVertex a0 = {x0, y0, r, g, b, a};
        HudVertex a1 = {x1, y0, r, g, b, a};
        HudVertex a2 = {x1, y1, r, g, b, a};
        HudVertex a3 = {x0, y1, r, g, b, a};
        v.push_back(a0); v.push_back(a1); v.push_back(a2);
        v.push_back(a0); v.push_back(a2); v.push_back(a3);
        v.push_back(a0); v.push_back(a2); v.push_back(a1);
        v.push_back(a0); v.push_back(a3); v.push_back(a2);
        return drawOverlayPrims(v);
    }

    int BlitBGRA(float x, float y, float w, float h, const void* px, int sw, int sh) {
        if (!m_initialized || !m_device || !m_context || !m_rtv || !px || sw <= 0 || sh <= 0) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (!m_panelTexVb || !m_panelTexVs || !m_panelTexPs || m_width == 0 || m_height == 0) return -1;

        D3D11_TEXTURE2D_DESC td = {};
        td.Width = static_cast<UINT>(sw);
        td.Height = static_cast<UINT>(sh);
        td.MipLevels = 1;
        td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_IMMUTABLE;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;

        D3D11_SUBRESOURCE_DATA init = {};
        init.pSysMem = px;
        init.SysMemPitch = static_cast<UINT>(sw) * 4u;

        ID3D11Texture2D* tex = nullptr;
        if (FAILED(m_device->CreateTexture2D(&td, &init, &tex)) || !tex) return -1;
        ID3D11ShaderResourceView* srv = nullptr;
        HRESULT hr = m_device->CreateShaderResourceView(tex, nullptr, &srv);
        tex->Release();
        if (FAILED(hr) || !srv) return -1;

        const float x0 = (x / static_cast<float>(m_width)) * 2.0f - 1.0f;
        const float x1 = ((x + w) / static_cast<float>(m_width)) * 2.0f - 1.0f;
        const float y0 = 1.0f - (y / static_cast<float>(m_height)) * 2.0f;
        const float y1 = 1.0f - ((y + h) / static_cast<float>(m_height)) * 2.0f;
        PanelTexVertex q[6] = {
            {x0, y0, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            {x1, y0, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            {x1, y1, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            {x0, y0, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            {x1, y1, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            {x0, y1, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
        };
        D3D11_MAPPED_SUBRESOURCE mapped = {};
        if (SUCCEEDED(m_context->Map(m_panelTexVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
            memcpy(mapped.pData, q, sizeof(q));
            m_context->Unmap(m_panelTexVb, 0);
            UINT stride = sizeof(PanelTexVertex), offset = 0;
            const float blendFactor[4] = {0, 0, 0, 0};
            if (m_panelRs) m_context->RSSetState(m_panelRs);
            m_context->IASetInputLayout(m_panelTexLayout);
            m_context->IASetVertexBuffers(0, 1, &m_panelTexVb, &stride, &offset);
            m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            m_context->OMSetDepthStencilState(m_hudDs, 0);
            m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
            m_context->VSSetShader(m_panelTexVs, nullptr, 0);
            m_context->PSSetShader(m_panelTexPs, nullptr, 0);
            m_context->PSSetShaderResources(0, 1, &srv);
            m_context->PSSetSamplers(0, 1, &m_panelSamp);
            m_context->Draw(6, 0);
            ID3D11ShaderResourceView* nullSrv = nullptr;
            m_context->PSSetShaderResources(0, 1, &nullSrv);
            m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        }
        srv->Release();
        return 0;
    }

    ID3D11Device*        GetD3D11Device() const { return m_device; }
    ID3D11DeviceContext* GetD3D11Context() const { return m_context; }

    int LoadCockpitPanel(const char* dayBmpPath, const char* nightBmpPath) {
        if (!m_initialized || !m_device) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (m_panelDaySrv)   { m_panelDaySrv->Release();   m_panelDaySrv = nullptr; }
        if (m_panelNightSrv) { m_panelNightSrv->Release(); m_panelNightSrv = nullptr; }
        if (dayBmpPath && dayBmpPath[0])     m_panelDaySrv   = load_bmp_colorkey_srv(m_device, dayBmpPath);
        if (nightBmpPath && nightBmpPath[0]) m_panelNightSrv = load_bmp_colorkey_srv(m_device, nightBmpPath);
        return (m_panelDaySrv || m_panelNightSrv) ? 0 : -1;
    }

    int MapClientToPanel(int clientX, int clientY, float* outX640, float* outY480) const {
        if (m_width == 0 || m_height == 0) return 0;
        const float aspect = static_cast<float>(m_width) / static_cast<float>(m_height);
        float panelHalfW = (4.0f / 3.0f) / aspect;
        if (panelHalfW > 1.0f) panelHalfW = 1.0f;
        float ndcX = (static_cast<float>(clientX) / static_cast<float>(m_width)) * 2.0f - 1.0f;
        float ndcY = 1.0f - (static_cast<float>(clientY) / static_cast<float>(m_height)) * 2.0f;
        float px = ((ndcX + panelHalfW) / (2.0f * panelHalfW)) * 640.0f;
        float py = ((1.0f - ndcY) * 0.5f) * 480.0f;
        if (outX640) *outX640 = px;
        if (outY480) *outY480 = py;
        return (px >= 0.0f && px <= 640.0f && py >= 0.0f && py <= 480.0f) ? 1 : 0;
    }

    static void push_glyph(std::vector<HudVertex>& v, char ch, float x, float y, float w, float h, float r, float g, float b, float a) {
        auto seg = [&](float x0, float y0, float x1, float y1) {
            push_line(v, x + x0 * w, y + y0 * h, x + x1 * w, y + y1 * h, r, g, b, a);
        };
        if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
        switch (ch) {
            case '0': seg(0,0,0,1); seg(0,1,1,1); seg(1,1,1,0); seg(1,0,0,0); break;
            case '1': seg(0.6f,0,0.6f,1); seg(0.3f,0.8f,0.6f,1); break;
            case '2': seg(0,1,1,1); seg(1,1,1,0.5f); seg(1,0.5f,0,0.5f); seg(0,0.5f,0,0); seg(0,0,1,0); break;
            case '3': seg(0,1,1,1); seg(1,1,1,0); seg(0,0.5f,1,0.5f); seg(0,0,1,0); break;
            case '4': seg(0,1,0,0.5f); seg(0,0.5f,1,0.5f); seg(1,1,1,0); break;
            case '5': seg(1,1,0,1); seg(0,1,0,0.5f); seg(0,0.5f,1,0.5f); seg(1,0.5f,1,0); seg(1,0,0,0); break;
            case '6': seg(1,1,0,1); seg(0,1,0,0); seg(0,0,1,0); seg(1,0,1,0.5f); seg(1,0.5f,0,0.5f); break;
            case '7': seg(0,1,1,1); seg(1,1,1,0); break;
            case '8': seg(0,0,0,1); seg(0,1,1,1); seg(1,1,1,0); seg(1,0,0,0); seg(0,0.5f,1,0.5f); break;
            case '9': seg(1,0,1,1); seg(1,1,0,1); seg(0,1,0,0.5f); seg(0,0.5f,1,0.5f); seg(0,0,1,0); break;
            case 'A': seg(0,0,0.5f,1); seg(0.5f,1,1,0); seg(0.2f,0.4f,0.8f,0.4f); break;
            case 'B': seg(0,0,0,1); seg(0,1,0.8f,1); seg(0.8f,1,0.8f,0.5f); seg(0,0.5f,0.8f,0.5f); seg(0.8f,0.5f,0.8f,0); seg(0,0,0.8f,0); break;
            case 'C': seg(1,1,0,1); seg(0,1,0,0); seg(0,0,1,0); break;
            case 'D': seg(0,0,0,1); seg(0,1,0.75f,0.85f); seg(0.75f,0.85f,0.75f,0.15f); seg(0.75f,0.15f,0,0); break;
            case 'E': seg(1,1,0,1); seg(0,1,0,0); seg(0,0,1,0); seg(0,0.5f,0.75f,0.5f); break;
            case 'F': seg(1,1,0,1); seg(0,1,0,0); seg(0,0.5f,0.75f,0.5f); break;
            case 'G': seg(1,1,0,1); seg(0,1,0,0); seg(0,0,1,0); seg(1,0,1,0.45f); seg(0.5f,0.45f,1,0.45f); break;
            case 'H': seg(0,0,0,1); seg(1,0,1,1); seg(0,0.5f,1,0.5f); break;
            case 'I': seg(0.5f,0,0.5f,1); seg(0.2f,1,0.8f,1); seg(0.2f,0,0.8f,0); break;
            case 'J': seg(1,1,1,0); seg(1,0,0.2f,0); seg(0.2f,0,0,0.3f); break;
            case 'K': seg(0,0,0,1); seg(1,1,0,0.5f); seg(0,0.5f,1,0); break;
            case 'L': seg(0,1,0,0); seg(0,0,1,0); break;
            case 'M': seg(0,0,0,1); seg(0,1,0.5f,0.4f); seg(0.5f,0.4f,1,1); seg(1,1,1,0); break;
            case 'N': seg(0,0,0,1); seg(0,1,1,0); seg(1,0,1,1); break;
            case 'O': seg(0,0,0,1); seg(0,1,1,1); seg(1,1,1,0); seg(1,0,0,0); break;
            case 'P': seg(0,0,0,1); seg(0,1,0.9f,1); seg(0.9f,1,0.9f,0.5f); seg(0.9f,0.5f,0,0.5f); break;
            case 'Q': seg(0,0,0,1); seg(0,1,1,1); seg(1,1,1,0); seg(1,0,0,0); seg(0.6f,0.3f,1,0); break;
            case 'R': seg(0,0,0,1); seg(0,1,0.9f,1); seg(0.9f,1,0.9f,0.5f); seg(0.9f,0.5f,0,0.5f); seg(0.4f,0.5f,1,0); break;
            case 'S': seg(1,1,0,1); seg(0,1,0,0.5f); seg(0,0.5f,1,0.5f); seg(1,0.5f,1,0); seg(1,0,0,0); break;
            case 'T': seg(0,1,1,1); seg(0.5f,1,0.5f,0); break;
            case 'U': seg(0,1,0,0); seg(0,0,1,0); seg(1,0,1,1); break;
            case 'V': seg(0,1,0.5f,0); seg(0.5f,0,1,1); break;
            case 'W': seg(0,1,0.25f,0); seg(0.25f,0,0.5f,0.6f); seg(0.5f,0.6f,0.75f,0); seg(0.75f,0,1,1); break;
            case 'X': seg(0,0,1,1); seg(0,1,1,0); break;
            case 'Y': seg(0,1,0.5f,0.5f); seg(1,1,0.5f,0.5f); seg(0.5f,0.5f,0.5f,0); break;
            case 'Z': seg(0,1,1,1); seg(1,1,0,0); seg(0,0,1,0); break;
            case '-': seg(0.1f,0.5f,0.9f,0.5f); break;
            case '+': seg(0.1f,0.5f,0.9f,0.5f); seg(0.5f,0.2f,0.5f,0.8f); break;
            case '.': seg(0.4f,0.05f,0.6f,0.05f); break;
            case ':': seg(0.45f,0.7f,0.55f,0.7f); seg(0.45f,0.25f,0.55f,0.25f); break;
            case '/': seg(0,0,1,1); break;
            case '>': seg(0.2f,0.8f,0.8f,0.5f); seg(0.8f,0.5f,0.2f,0.2f); break;
            case '<': seg(0.8f,0.8f,0.2f,0.5f); seg(0.2f,0.5f,0.8f,0.2f); break;
            case '(': seg(0.7f,1,0.3f,0.7f); seg(0.3f,0.7f,0.3f,0.3f); seg(0.3f,0.3f,0.7f,0); break;
            case ')': seg(0.3f,1,0.7f,0.7f); seg(0.7f,0.7f,0.7f,0.3f); seg(0.7f,0.3f,0.3f,0); break;
            case '!': seg(0.5f,1,0.5f,0.3f); seg(0.5f,0.1f,0.5f,0); break;
            default: break;
        }
    }

    static void push_text(std::vector<HudVertex>& v, const char* txt, float x, float y, float cw, float ch, float r, float g, float b, float a) {
        if (!txt) return;
        float cx = x;
        for (const char* p = txt; *p; ++p) {
            if (*p != ' ') push_glyph(v, *p, cx, y, cw, ch, r, g, b, a);
            cx += cw * 1.45f;
        }
    }

    int DrawGpsMap(const FSX_GpsMapState* gps) {
        if (!m_initialized || !m_context || !gps) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (!m_panelTriVb || !m_hudVb) return -1;

        const float xL = 0.30f, xR = 0.96f, yB = -0.94f, yT = -0.10f;
        std::vector<HudVertex> t, v;
        t.reserve(64);
        v.reserve(1024);
        auto push_quad = [&](float l, float b, float r, float top, float cr, float cg, float cb, float ca) {
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca});
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca}); t.push_back({l, top, cr, cg, cb, ca});
        };
        push_quad(xL, yB, xR, yT, 0.04f, 0.08f, 0.14f, 0.88f);
        push_quad(xL + 0.01f, yT - 0.09f, xR - 0.01f, yT - 0.01f, 0.08f, 0.18f, 0.30f, 0.94f);
        char hdr[64];
        snprintf(hdr, sizeof(hdr), "GPS500 %s %.0fNM %s", gps->activeWptIdent[0] ? gps->activeWptIdent : "VFR",
                 gps->rangeNm, gps->trackUp ? "TRK" : "N-UP");
        push_text(v, hdr, xL + 0.03f, yT - 0.06f, 0.0085f, 0.017f, 0.90f, 0.96f, 1.0f, 1.0f);

        float cx = (xL + xR) * 0.5f, cy = (yB + yT - 0.06f) * 0.5f;
        float sc = 0.28f / (gps->rangeNm > 1.0f ? gps->rangeNm : 25.0f);
        if (gps->pageMode == 0) {
            for (int i = 0; i + 1 < gps->routeCount && i + 1 < 16; ++i) {
                float ax = cx + gps->routeXNm[i] * sc, ay = cy + gps->routeZNm[i] * sc;
                float bx = cx + gps->routeXNm[i + 1] * sc, by = cy + gps->routeZNm[i + 1] * sc;
                v.push_back({ax, ay, 0.95f, 0.25f, 0.95f, 1.0f});
                v.push_back({bx, by, 0.95f, 0.25f, 0.95f, 1.0f});
            }
            for (int s = 0; s < gps->symbolCount && s < 64; ++s) {
                float sx = cx + gps->symbols[s].xNm * sc, sy = cy + gps->symbols[s].zNm * sc;
                if (sx > xL + 0.03f && sx < xR - 0.03f && sy > yB + 0.12f && sy < yT - 0.10f) {
                    push_text(v, gps->symbols[s].ident, sx + 0.01f, sy, 0.0065f, 0.013f, 0.4f, 0.9f, 0.95f, 1.0f);
                }
            }
            push_text(v, "+", cx - 0.01f, cy - 0.01f, 0.010f, 0.020f, 1.0f, 1.0f, 1.0f, 1.0f);
        } else if (gps->pageMode == 1) {
            for (int i = 0; i < gps->routeCount && i < 8; ++i) {
                push_text(v, gps->routeIdent[i], xL + 0.05f, yT - 0.18f - i * 0.07f, 0.0085f, 0.017f, 0.9f, 0.95f, 0.9f, 1.0f);
            }
        } else {
            for (int i = 0; i < gps->nearestCount && i < 6; ++i) {
                char line[48];
                snprintf(line, sizeof(line), "%s  %.1fNM  %03.0f", gps->nearest[i].ident, gps->nearest[i].distNm, gps->nearest[i].brgDeg);
                push_text(v, line, xL + 0.05f, yT - 0.18f - i * 0.08f, 0.008f, 0.016f, 0.85f, 0.95f, 1.0f, 1.0f);
            }
        }
        const char* btns[6] = {"D->", "FPL", "NRST", "TRK", "-", "+"};
        for (int b = 0; b < 6; ++b) {
            float bl = xL + 0.02f + b * 0.105f;
            push_quad(bl, yB + 0.015f, bl + 0.095f, yB + 0.085f, 0.12f, 0.22f, 0.36f, 0.94f);
            push_text(v, btns[b], bl + 0.015f, yB + 0.038f, 0.0075f, 0.015f, 0.96f, 0.96f, 0.98f, 1.0f);
        }

        UINT strideHud = sizeof(HudVertex), offset = 0;
        const float blendFactor[4] = {0, 0, 0, 0};
        m_context->IASetInputLayout(m_hudLayout);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);
        if (!t.empty()) {
            D3D11_MAPPED_SUBRESOURCE mt = {};
            if (SUCCEEDED(m_context->Map(m_panelTriVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mt))) {
                UINT tn = static_cast<UINT>(t.size()); if (tn > 128) tn = 128;
                memcpy(mt.pData, t.data(), tn * sizeof(HudVertex));
                m_context->Unmap(m_panelTriVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_panelTriVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->Draw(tn, 0);
            }
        }
        if (!v.empty()) {
            D3D11_MAPPED_SUBRESOURCE mv = {};
            if (SUCCEEDED(m_context->Map(m_hudVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv))) {
                UINT n = static_cast<UINT>(v.size()); if (n > kMaxHudVertices) n = kMaxHudVertices;
                memcpy(mv.pData, v.data(), n * sizeof(HudVertex));
                m_context->Unmap(m_hudVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_hudVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                m_context->Draw(n, 0);
            }
        }
        m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        return 0;
    }

    int HitTestGps(int clientX, int clientY, int pageMode, int* outAction, int* outItemIdx) const {
        (void)pageMode;
        if (m_width == 0 || m_height == 0) return 0;
        float ndcX = (2.0f * static_cast<float>(clientX) / static_cast<float>(m_width)) - 1.0f;
        float ndcY = 1.0f - (2.0f * static_cast<float>(clientY) / static_cast<float>(m_height));
        const float xL = 0.30f, xR = 0.96f, yB = -0.94f, yT = -0.10f;
        if (ndcX < xL || ndcX > xR || ndcY < yB || ndcY > yT) return 0;
        int act = 0;
        if (ndcY >= yB + 0.015f && ndcY <= yB + 0.085f) {
            for (int b = 0; b < 6; ++b) {
                float bl = xL + 0.02f + b * 0.105f;
                if (ndcX >= bl && ndcX <= bl + 0.095f) act = b + 1;
            }
        }
        if (outAction) *outAction = act;
        if (outItemIdx) *outItemIdx = 0;
        return 1;
    }

    int DrawAtcWindow(const FSX_AtcDisplayState* atc) {
        if (!m_initialized || !m_context || !atc) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (!m_panelTriVb || !m_hudVb) return -1;

        const float xL = -0.96f, xR = -0.18f, yB = 0.18f, yT = 0.94f;
        std::vector<HudVertex> t, v;
        t.reserve(24);
        v.reserve(1024);
        auto push_quad = [&](float l, float b, float r, float top, float cr, float cg, float cb, float ca) {
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca});
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca}); t.push_back({l, top, cr, cg, cb, ca});
        };
        push_quad(xL, yB, xR, yT, 0.05f, 0.08f, 0.12f, 0.86f);
        push_quad(xL + 0.01f, yT - 0.09f, xR - 0.01f, yT - 0.01f, 0.10f, 0.24f, 0.38f, 0.94f);
        char hdr[64];
        snprintf(hdr, sizeof(hdr), "ATC - %s (AI:%d)", atc->stationTitle, atc->aiTrafficCount);
        push_text(v, hdr, xL + 0.03f, yT - 0.06f, 0.0085f, 0.017f, 0.95f, 0.98f, 1.0f, 1.0f);
        if (atc->lastAtcMsg[0]) push_text(v, atc->lastAtcMsg, xL + 0.03f, yT - 0.17f, 0.0075f, 0.015f, 0.95f, 0.90f, 0.45f, 1.0f);
        if (atc->lastPilotMsg[0]) push_text(v, atc->lastPilotMsg, xL + 0.03f, yT - 0.25f, 0.0075f, 0.015f, 0.65f, 0.95f, 0.70f, 1.0f);
        if (atc->taxiInfo[0]) push_text(v, atc->taxiInfo, xL + 0.03f, yT - 0.33f, 0.0075f, 0.015f, 0.60f, 0.85f, 1.0f, 1.0f);
        for (int i = 0; i < atc->optionCount && i < 4; ++i) {
            char opt[72];
            snprintf(opt, sizeof(opt), "%d - %s", i + 1, atc->options[i]);
            push_text(v, opt, xL + 0.03f, yB + 0.34f - i * 0.054f, 0.008f, 0.015f, 0.92f, 0.96f, 1.0f, 1.0f);
        }

        UINT strideHud = sizeof(HudVertex), offset = 0;
        const float blendFactor[4] = {0, 0, 0, 0};
        m_context->IASetInputLayout(m_hudLayout);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);
        if (!t.empty()) {
            D3D11_MAPPED_SUBRESOURCE mt = {};
            if (SUCCEEDED(m_context->Map(m_panelTriVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mt))) {
                memcpy(mt.pData, t.data(), t.size() * sizeof(HudVertex));
                m_context->Unmap(m_panelTriVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_panelTriVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->Draw(static_cast<UINT>(t.size()), 0);
            }
        }
        if (!v.empty()) {
            D3D11_MAPPED_SUBRESOURCE mv = {};
            if (SUCCEEDED(m_context->Map(m_hudVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv))) {
                UINT n = static_cast<UINT>(v.size()); if (n > kMaxHudVertices) n = kMaxHudVertices;
                memcpy(mv.pData, v.data(), n * sizeof(HudVertex));
                m_context->Unmap(m_hudVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_hudVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                m_context->Draw(n, 0);
            }
        }
        m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        return 0;
    }

    int DrawFlightSetup(const FSX_LauncherState* ui) {
        if (!m_initialized || !m_context || !ui) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (!m_panelTriVb || !m_hudVb) return -1;
        const float xL = -0.58f, xR = 0.58f, yB = -0.68f, yT = 0.68f;
        std::vector<HudVertex> t, v;
        t.reserve(64);
        v.reserve(1024);
        auto push_quad = [&](float l, float b, float r, float top, float cr, float cg, float cb, float ca) {
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca});
            t.push_back({l, b, cr, cg, cb, ca}); t.push_back({r, top, cr, cg, cb, ca}); t.push_back({l, top, cr, cg, cb, ca});
        };
        push_quad(xL, yB, xR, yT, 0.05f, 0.09f, 0.16f, 0.92f);
        push_text(v, "FREE FLIGHT SETUP (F2)", xL + 0.04f, yT - 0.08f, 0.010f, 0.020f, 0.96f, 0.98f, 1.0f, 1.0f);
        push_text(v, ui->aircraftTitle[0] ? ui->aircraftTitle : ui->aircraftFolder, xL + 0.04f, yT - 0.24f, 0.009f, 0.018f, 0.92f, 0.96f, 1.0f, 1.0f);
        push_text(v, ui->airportIcao, xL + 0.04f, yT - 0.40f, 0.009f, 0.018f, 0.92f, 0.96f, 1.0f, 1.0f);
        push_text(v, ui->weatherName, xL + 0.04f, yT - 0.56f, 0.009f, 0.018f, 0.92f, 0.96f, 1.0f, 1.0f);
        push_text(v, ui->todLabel, xL + 0.04f, yT - 0.72f, 0.009f, 0.018f, 0.92f, 0.96f, 1.0f, 1.0f);
        push_quad(xR - 0.36f, yB + 0.04f, xR - 0.04f, yB + 0.15f, 0.16f, 0.52f, 0.24f, 0.98f);
        push_text(v, "FLY NOW!", xR - 0.275f, yB + 0.082f, 0.012f, 0.024f, 1.0f, 1.0f, 1.0f, 1.0f);

        UINT strideHud = sizeof(HudVertex), offset = 0;
        const float blendFactor[4] = {0, 0, 0, 0};
        m_context->IASetInputLayout(m_hudLayout);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);
        if (!t.empty()) {
            D3D11_MAPPED_SUBRESOURCE mt = {};
            if (SUCCEEDED(m_context->Map(m_panelTriVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mt))) {
                UINT tn = static_cast<UINT>(t.size()); if (tn > 128) tn = 128;
                memcpy(mt.pData, t.data(), tn * sizeof(HudVertex));
                m_context->Unmap(m_panelTriVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_panelTriVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->Draw(tn, 0);
            }
        }
        if (!v.empty()) {
            D3D11_MAPPED_SUBRESOURCE mv = {};
            if (SUCCEEDED(m_context->Map(m_hudVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv))) {
                UINT n = static_cast<UINT>(v.size()); if (n > kMaxHudVertices) n = kMaxHudVertices;
                memcpy(mv.pData, v.data(), n * sizeof(HudVertex));
                m_context->Unmap(m_hudVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_hudVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                m_context->Draw(n, 0);
            }
        }
        m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        return 0;
    }

    int HitTestFlightSetup(int clientX, int clientY, int* outAction) const {
        if (m_width == 0 || m_height == 0) return 0;
        float ndcX = (2.0f * static_cast<float>(clientX) / static_cast<float>(m_width)) - 1.0f;
        float ndcY = 1.0f - (2.0f * static_cast<float>(clientY) / static_cast<float>(m_height));
        const float xL = -0.58f, xR = 0.58f, yB = -0.68f, yT = 0.68f;
        if (ndcX < xL || ndcX > xR || ndcY < yB || ndcY > yT) return 0;
        int act = 0;
        if (ndcY >= yB + 0.04f && ndcY <= yB + 0.15f && ndcX >= xR - 0.36f && ndcX <= xR - 0.04f) act = 12;
        if (outAction) *outAction = act;
        return 1;
    }

    int DrawCockpitPanel(const FSX_CockpitGaugeState* st) {
        if (!m_initialized || !m_context || !m_rtv || !st) return -1;
        if (!m_hudReady && initHudResources() != 0) return -1;
        if (!m_panelReady && initPanelResources() != 0) return -1;
        if (m_panelRs) m_context->RSSetState(m_panelRs);

        if (!m_gauges.loaded && m_device) {
            char fsxRoot[MAX_PATH] = {};
            DWORD rn = GetEnvironmentVariableA("FSX_ROOT", fsxRoot, sizeof(fsxRoot));
            if (rn == 0 || rn >= sizeof(fsxRoot)) {
                _snprintf_s(fsxRoot, sizeof(fsxRoot), _TRUNCATE, "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX");
            }
            m_gauges.load(m_device, fsxRoot);
        }

        const float aspect = (m_height > 0) ? (static_cast<float>(m_width) / static_cast<float>(m_height)) : (16.0f / 9.0f);
        float panelHalfW = (4.0f / 3.0f) / aspect;
        if (panelHalfW > 1.0f) panelHalfW = 1.0f;
        auto toX = [&](float px640) -> float { return -panelHalfW + (px640 / 640.0f) * (2.0f * panelHalfW); };
        auto toY = [&](float py480) -> float { return 1.0f - (py480 / 480.0f) * 2.0f; };
        auto toDX = [&](float dx640) -> float { return (dx640 / 640.0f) * (2.0f * panelHalfW); };
        auto toDY = [&](float dy480) -> float { return (dy480 / 480.0f) * 2.0f; };

        const float blendFactor[4] = {0, 0, 0, 0};
        UINT strideHud = sizeof(HudVertex);
        UINT offset = 0;

        // 0. Draw side trim below glare-shield if viewport is wider than 4:3
        std::vector<HudVertex> t;
        std::vector<HudVertex> v;
        t.reserve(4096);
        v.reserve(4096);

        bool nightMode = (st->panelLightsOn != 0) || (st->sunY < 0.05f);
        float bgLum = nightMode ? (st->panelLightsOn ? 0.55f : 0.25f) : (0.55f + 0.45f * (st->sunY > 0.0f ? (st->sunY < 1.0f ? st->sunY : 1.0f) : 0.0f));
        float litR = st->panelLightsOn ? 1.00f : 0.95f;
        float litG = st->panelLightsOn ? 0.82f : 0.95f;
        float litB = st->panelLightsOn ? 0.58f : 0.95f;

        if (panelHalfW < 0.999f) {
            float trimR = 0.06f * bgLum, trimG = 0.07f * bgLum, trimB = 0.08f * bgLum;
            push_quad(t, -1.0f, -1.0f, -panelHalfW, toY(152.0f), trimR, trimG, trimB, 1.0f);
            push_quad(t,  panelHalfW, -1.0f, 1.0f, toY(152.0f), trimR, trimG, trimB, 1.0f);
        }

        // 1. Draw real Cessna 172 2D Panel Background BMP (with black windshield cutout A=0)
        ID3D11ShaderResourceView* bgSrv = (st->panelLightsOn && m_panelNightSrv) ? m_panelNightSrv : m_panelDaySrv;
        if (bgSrv && m_panelTexVb) {
            PanelTexVertex q[6] = {
                {-panelHalfW,  1.0f, 0.0f, 0.0f, bgLum, bgLum, bgLum, 1.0f},
                { panelHalfW,  1.0f, 1.0f, 0.0f, bgLum, bgLum, bgLum, 1.0f},
                { panelHalfW, -1.0f, 1.0f, 1.0f, bgLum, bgLum, bgLum, 1.0f},
                {-panelHalfW,  1.0f, 0.0f, 0.0f, bgLum, bgLum, bgLum, 1.0f},
                { panelHalfW, -1.0f, 1.0f, 1.0f, bgLum, bgLum, bgLum, 1.0f},
                {-panelHalfW, -1.0f, 0.0f, 1.0f, bgLum, bgLum, bgLum, 1.0f},
            };
            D3D11_MAPPED_SUBRESOURCE mTex = {};
            if (SUCCEEDED(m_context->Map(m_panelTexVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mTex))) {
                memcpy(mTex.pData, q, sizeof(q));
                m_context->Unmap(m_panelTexVb, 0);
                UINT texStride = sizeof(PanelTexVertex);
                m_context->IASetInputLayout(m_panelTexLayout);
                m_context->IASetVertexBuffers(0, 1, &m_panelTexVb, &texStride, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->OMSetDepthStencilState(m_hudDs, 0);
                m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
                m_context->VSSetShader(m_panelTexVs, nullptr, 0);
                m_context->PSSetShader(m_panelTexPs, nullptr, 0);
                m_context->PSSetShaderResources(0, 1, &bgSrv);
                m_context->PSSetSamplers(0, 1, &m_panelSamp);
                m_context->Draw(6, 0);
                ID3D11ShaderResourceView* nullSrv = nullptr;
                m_context->PSSetShaderResources(0, 1, &nullSrv);
            }
        }

        // Helper lambdas for textured FSX gauge bitmaps & rotated needles in 640x480 space
        const float kPi = 3.14159265f;
        auto drawRotTexQuad = [&](const FSXGaugeTex& tex, float cx640, float cy480, float w640, float h480,
                                  float pivU, float pivV, float rotDeg, float r, float g, float b, float a) {
            if (!tex.srv || !m_panelTexVb) return;
            float rad = rotDeg * (kPi / 180.0f);
            float cs = cosf(rad), sn = sinf(rad);
            float x0 = -pivU * w640, x1 = (1.0f - pivU) * w640;
            float y0 = -pivV * h480, y1 = (1.0f - pivV) * h480;
            auto rotX = [&](float lx, float ly) -> float { return toX(cx640 + lx * cs - ly * sn); };
            auto rotY = [&](float lx, float ly) -> float { return toY(cy480 + lx * sn + ly * cs); };
            PanelTexVertex q[6] = {
                {rotX(x0, y0), rotY(x0, y0), 0.0f, 0.0f, r, g, b, a},
                {rotX(x1, y0), rotY(x1, y0), 1.0f, 0.0f, r, g, b, a},
                {rotX(x1, y1), rotY(x1, y1), 1.0f, 1.0f, r, g, b, a},
                {rotX(x0, y0), rotY(x0, y0), 0.0f, 0.0f, r, g, b, a},
                {rotX(x1, y1), rotY(x1, y1), 1.0f, 1.0f, r, g, b, a},
                {rotX(x0, y1), rotY(x0, y1), 0.0f, 1.0f, r, g, b, a},
            };
            D3D11_MAPPED_SUBRESOURCE mTex = {};
            if (SUCCEEDED(m_context->Map(m_panelTexVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mTex))) {
                memcpy(mTex.pData, q, sizeof(q));
                m_context->Unmap(m_panelTexVb, 0);
                UINT texStride = sizeof(PanelTexVertex);
                m_context->IASetInputLayout(m_panelTexLayout);
                m_context->IASetVertexBuffers(0, 1, &m_panelTexVb, &texStride, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->OMSetDepthStencilState(m_hudDs, 0);
                m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
                m_context->VSSetShader(m_panelTexVs, nullptr, 0);
                m_context->PSSetShader(m_panelTexPs, nullptr, 0);
                m_context->PSSetShaderResources(0, 1, &tex.srv);
                m_context->PSSetSamplers(0, 1, &m_panelSamp);
                m_context->Draw(6, 0);
                ID3D11ShaderResourceView* nullSrv = nullptr;
                m_context->PSSetShaderResources(0, 1, &nullSrv);
            }
        };
        auto drawTexQuad = [&](const FSXGaugeTex& tex, float x640, float y480, float w640, float h480,
                               float r, float g, float b, float a) {
            drawRotTexQuad(tex, x640 + w640 * 0.5f, y480 + h480 * 0.5f, w640, h480, 0.5f, 0.5f, 0.0f, r, g, b, a);
        };
        auto drawGaugeNeedle = [&](const FSXGaugeTex& needle, const FSXGaugeTex& dial,
                                   float cx, float cy, float dialW, float deg) {
            if (!needle.srv || dial.w <= 0) return;
            float sc = dialW / static_cast<float>(dial.w);
            float nw = static_cast<float>(needle.w) * sc;
            float nh = static_cast<float>(needle.h) * sc;
            drawRotTexQuad(needle, cx, cy, nw, nh, 0.22f, 0.50f, deg - 90.0f, litR, litG, litB, 1.0f);
        };

        // Helper lambdas for circular steam gauges in 640x480 space
        auto pushCircle = [&](float cx, float cy, float rad, float r, float g, float b, float a, int segs = 28) {
            float xC = toX(cx), yC = toY(cy);
            for (int i = 0; i < segs; ++i) {
                float a0 = (static_cast<float>(i) / segs) * 2.0f * kPi;
                float a1 = (static_cast<float>(i + 1) / segs) * 2.0f * kPi;
                push_tri(t, xC, yC,
                         toX(cx + cosf(a0) * rad), toY(cy + sinf(a0) * rad),
                         toX(cx + cosf(a1) * rad), toY(cy + sinf(a1) * rad),
                         r, g, b, a);
            }
        };
        auto pushArc = [&](float cx, float cy, float rIn, float rOut, float deg0, float deg1,
                           float r, float g, float b, float a, int segs = 16) {
            // 0 deg = 12 o'clock (up), clockwise positive
            for (int i = 0; i < segs; ++i) {
                float d0 = deg0 + (deg1 - deg0) * (static_cast<float>(i) / segs);
                float d1 = deg0 + (deg1 - deg0) * (static_cast<float>(i + 1) / segs);
                float ang0 = d0 * (kPi / 180.0f), ang1 = d1 * (kPi / 180.0f);
                float s0 = sinf(ang0), c0 = -cosf(ang0); // panel Y is down
                float s1 = sinf(ang1), c1 = -cosf(ang1);
                float x0i = toX(cx + s0 * rIn),  y0i = toY(cy + c0 * rIn);
                float x0o = toX(cx + s0 * rOut), y0o = toY(cy + c0 * rOut);
                float x1o = toX(cx + s1 * rOut), y1o = toY(cy + c1 * rOut);
                float x1i = toX(cx + s1 * rIn),  y1i = toY(cy + c1 * rIn);
                push_tri(t, x0i, y0i, x0o, y0o, x1o, y1o, r, g, b, a);
                push_tri(t, x0i, y0i, x1o, y1o, x1i, y1i, r, g, b, a);
            }
        };
        auto pushDialBezel = [&](float cx, float cy, float rad) {
            pushCircle(cx, cy, rad + 1.5f, 0.14f, 0.15f, 0.17f, 1.0f, 32);
            pushCircle(cx, cy, rad - 2.0f, 0.05f, 0.05f, 0.06f, 1.0f, 32);
        };
        auto pushNeedle = [&](float cx, float cy, float deg, float len, float tailLen, float halfW,
                              float r, float g, float b, float a) {
            float rad = deg * (kPi / 180.0f);
            float sx = sinf(rad), sy = -cosf(rad);
            float px = -sy, py = sx;
            float tipX = toX(cx + sx * len), tipY = toY(cy + sy * len);
            float lX = toX(cx - sx * tailLen + px * halfW), lY = toY(cy - sy * tailLen + py * halfW);
            float rX = toX(cx - sx * tailLen - px * halfW), rY = toY(cy - sy * tailLen - py * halfW);
            push_tri(t, tipX, tipY, lX, lY, rX, rY, r, g, b, a);
            pushCircle(cx, cy, halfW * 1.6f, 0.18f, 0.18f, 0.20f, 1.0f, 12);
        };
        auto pushRadialTick = [&](float cx, float cy, float deg, float r0, float r1,
                                  float r, float g, float b, float a) {
            float rad = deg * (kPi / 180.0f);
            float sx = sinf(rad), sy = -cosf(rad);
            push_line(v, toX(cx + sx * r0), toY(cy + sy * r0), toX(cx + sx * r1), toY(cy + sy * r1), r, g, b, a);
        };
        auto pushGaugeText = [&](const char* txt, float cx640, float cy480, float w640, float h480,
                                 float r, float g, float b, float a) {
            push_panel_str(v, txt, toX(cx640), toY(cy480 + h480), toDX(w640), toDY(h480), r, g, b, a);
        };

        // -----------------------------------------------------------------
        // 2. SIX-PACK STEAM GAUGES (Exact C172 panel.cfg coordinates)
        // -----------------------------------------------------------------

        // (A) AIRSPEED INDICATOR (185,167, 78,78) -> center (224, 206)
        {
            float cx = 224.0f, cy = 206.0f, rad = 37.0f;
            auto iasToDeg = [](float kts) -> float {
                if (kts <= 0.0f) return 0.0f;
                if (kts < 40.0f) return kts * 0.75f; // 0..30 deg
                float d = 30.0f + (kts - 40.0f) * (290.0f / 160.0f); // 40..200 kts -> 30..320 deg
                return (d > 335.0f) ? 335.0f : d;
            };
            if (m_gauges.airspeedDial.srv && m_gauges.airspeedNeedle.srv) {
                drawTexQuad(m_gauges.airspeedDial, 185.0f, 167.0f, 78.0f, 78.0f, litR, litG, litB, 1.0f);
                drawGaugeNeedle(m_gauges.airspeedNeedle, m_gauges.airspeedDial, cx, cy, 78.0f, iasToDeg(st->airspeedKts));
            } else {
                pushDialBezel(cx, cy, rad);
                pushArc(cx, cy, rad - 7.5f, rad - 5.0f, iasToDeg(40), iasToDeg(85),  0.90f, 0.92f, 0.95f, 0.9f, 10);
                pushArc(cx, cy, rad - 5.0f, rad - 2.5f, iasToDeg(45), iasToDeg(128), 0.18f, 0.78f, 0.28f, 0.9f, 16);
                pushArc(cx, cy, rad - 5.0f, rad - 2.5f, iasToDeg(128),iasToDeg(163), 0.95f, 0.82f, 0.15f, 0.9f, 10);
                pushArc(cx, cy, rad - 7.0f, rad - 2.5f, iasToDeg(163),iasToDeg(166), 0.95f, 0.18f, 0.15f, 1.0f, 4);
                for (int kts = 40; kts <= 200; kts += 10) {
                    bool maj = (kts % 20 == 0);
                    pushRadialTick(cx, cy, iasToDeg(static_cast<float>(kts)), rad - (maj ? 10.0f : 6.0f), rad - 2.5f, litR, litG, litB, 0.95f);
                }
                pushGaugeText("KTS", cx - 7.0f, cy + 12.0f, 3.2f, 5.0f, litR, litG, litB, 0.85f);
                pushNeedle(cx, cy, iasToDeg(st->airspeedKts), rad - 6.0f, 8.0f, 1.8f, 0.98f, 0.98f, 0.98f, 1.0f);
            }
        }

        // (B) ATTITUDE INDICATOR (266,167, 78,78) -> center (305, 206)
        {
            float cx = 305.0f, cy = 206.0f, rad = 37.0f;
            float bankRad = -st->bankDeg * (kPi / 180.0f);
            float cosB = cosf(bankRad), sinB = sinf(bankRad);
            float pitchPx = st->pitchDeg * 0.85f;
            if (pitchPx > 18.0f) pitchPx = 18.0f;
            if (pitchPx < -18.0f) pitchPx = -18.0f;
            const FSXGaugeTex& attBezel = m_gauges.bellAttBezel.srv ? m_gauges.bellAttBezel : m_gauges.attitudeBezel;
            const FSXGaugeTex& attCard  = m_gauges.bellAttCard.srv  ? m_gauges.bellAttCard  : m_gauges.attitudeCard;
            if (attBezel.srv && attCard.srv && m_panelTexVs && m_panelTexPs && m_panelTexLayout && m_panelSamp) {
                const float rWin = 33.5f;
                const float cardSpan = 80.0f;
                float bankRot = st->bankDeg * (kPi / 180.0f);
                float csB = cosf(bankRot), snB = sinf(bankRot);
                std::vector<PanelTexVertex> fan;
                fan.reserve(32 * 3);
                auto uvAt = [&](float dx, float dy, float& outU, float& outV) {
                    float lx =  dx * csB + dy * snB;
                    float ly = -dx * snB + dy * csB - pitchPx * 0.75f;
                    outU = 0.5f + lx / cardSpan;
                    outV = 0.5f + ly / cardSpan;
                };
                float uc, vc;
                uvAt(0.0f, 0.0f, uc, vc);
                for (int i = 0; i < 32; ++i) {
                    float a0 = (static_cast<float>(i) / 32.0f) * 2.0f * kPi;
                    float a1 = (static_cast<float>(i + 1) / 32.0f) * 2.0f * kPi;
                    float dx0 = cosf(a0) * rWin, dy0 = sinf(a0) * rWin;
                    float dx1 = cosf(a1) * rWin, dy1 = sinf(a1) * rWin;
                    float u0, v0, u1, v1;
                    uvAt(dx0, dy0, u0, v0);
                    uvAt(dx1, dy1, u1, v1);
                    fan.push_back({toX(cx), toY(cy), uc, vc, litR, litG, litB, 1.0f});
                    fan.push_back({toX(cx + dx0), toY(cy + dy0), u0, v0, litR, litG, litB, 1.0f});
                    fan.push_back({toX(cx + dx1), toY(cy + dy1), u1, v1, litR, litG, litB, 1.0f});
                }
                D3D11_BUFFER_DESC fbd = {};
                fbd.ByteWidth = static_cast<UINT>(fan.size() * sizeof(PanelTexVertex));
                fbd.Usage = D3D11_USAGE_IMMUTABLE;
                fbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                D3D11_SUBRESOURCE_DATA fsd = { fan.data(), 0, 0 };
                ID3D11Buffer* fanVb = nullptr;
                if (SUCCEEDED(m_device->CreateBuffer(&fbd, &fsd, &fanVb)) && fanVb) {
                    UINT texStride = sizeof(PanelTexVertex);
                    m_context->IASetInputLayout(m_panelTexLayout);
                    m_context->IASetVertexBuffers(0, 1, &fanVb, &texStride, &offset);
                    m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                    m_context->OMSetDepthStencilState(m_hudDs, 0);
                    m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
                    m_context->VSSetShader(m_panelTexVs, nullptr, 0);
                    m_context->PSSetShader(m_panelTexPs, nullptr, 0);
                    m_context->PSSetShaderResources(0, 1, &attCard.srv);
                    m_context->PSSetSamplers(0, 1, &m_panelSamp);
                    m_context->Draw(static_cast<UINT>(fan.size()), 0);
                    ID3D11ShaderResourceView* nullSrv = nullptr;
                    m_context->PSSetShaderResources(0, 1, &nullSrv);
                    fanVb->Release();
                }
                drawTexQuad(attBezel, 266.0f, 167.0f, 78.0f, 78.0f, litR, litG, litB, 1.0f);
                if (m_gauges.bellAttOverlay.srv) {
                    drawRotTexQuad(m_gauges.bellAttOverlay, cx, cy, 78.0f, 78.0f, 0.5f, 0.5f, -st->bankDeg, litR, litG, litB, 1.0f);
                }
                if (m_gauges.attitudePlane.srv) {
                    drawTexQuad(m_gauges.attitudePlane, cx - 18.0f, cy - 6.0f, 36.0f, 21.0f, litR, litG, litB, 1.0f);
                } else {
                    push_line(v, toX(cx - 14), toY(cy), toX(cx - 4), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                    push_line(v, toX(cx - 4),  toY(cy), toX(cx),     toY(cy + 3.5f), 1.0f, 0.65f, 0.10f, 1.0f);
                    push_line(v, toX(cx),      toY(cy + 3.5f), toX(cx + 4), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                    push_line(v, toX(cx + 4),  toY(cy), toX(cx + 14), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                }
            } else {
                pushDialBezel(cx, cy, rad);
                float rIn = rad - 3.0f;
                const int segs = 32;
                for (int i = 0; i < segs; ++i) {
                    float a0 = (static_cast<float>(i) / segs) * 2.0f * kPi;
                    float a1 = (static_cast<float>(i + 1) / segs) * 2.0f * kPi;
                    float lx0 = cosf(a0) * rIn, ly0 = sinf(a0) * rIn;
                    float lx1 = cosf(a1) * rIn, ly1 = sinf(a1) * rIn;
                    float amid = 0.5f * (a0 + a1);
                    float dy = (cosf(amid) * rIn * 0.6f) * sinB + (sinf(amid) * rIn * 0.6f) * cosB;
                    bool isGround = (dy > pitchPx);
                    float sr = isGround ? 0.44f : 0.16f;
                    float sg = isGround ? 0.27f : 0.46f;
                    float sb = isGround ? 0.14f : 0.78f;
                    push_tri(t, toX(cx), toY(cy), toX(cx + lx0), toY(cy + ly0), toX(cx + lx1), toY(cy + ly1), sr, sg, sb, 1.0f);
                }
                float hLen = sqrtf((rIn * rIn > pitchPx * pitchPx) ? (rIn * rIn - pitchPx * pitchPx) : 0.0f);
                if (hLen > 2.0f) {
                    float hx0 = -hLen * cosB - pitchPx * sinB, hy0 = -hLen * sinB + pitchPx * cosB;
                    float hx1 =  hLen * cosB - pitchPx * sinB, hy1 =  hLen * sinB + pitchPx * cosB;
                    push_line(v, toX(cx + hx0), toY(cy + hy0), toX(cx + hx1), toY(cy + hy1), 1.0f, 1.0f, 1.0f, 0.95f);
                }
                for (int p = -10; p <= 10; p += 10) {
                    if (p == 0) continue;
                    float pyOff = pitchPx - p * 0.85f;
                    if (fabsf(pyOff) < rIn - 5.0f) {
                        float w = 10.0f;
                        float px0 = -w * cosB - pyOff * sinB, py0 = -w * sinB + pyOff * cosB;
                        float px1 =  w * cosB - pyOff * sinB, py1 =  w * sinB + pyOff * cosB;
                        push_line(v, toX(cx + px0), toY(cy + py0), toX(cx + px1), toY(cy + py1), 1.0f, 1.0f, 1.0f, 0.85f);
                    }
                }
                static const float kBankTicks[] = {-60, -30, -20, -10, 0, 10, 20, 30, 60};
                for (float bt : kBankTicks) {
                    pushRadialTick(cx, cy, bt, rIn - 4.0f, rIn, 1.0f, 1.0f, 1.0f, 0.9f);
                }
                push_line(v, toX(cx - 16), toY(cy), toX(cx - 5), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                push_line(v, toX(cx - 5),  toY(cy), toX(cx),     toY(cy + 4), 1.0f, 0.65f, 0.10f, 1.0f);
                push_line(v, toX(cx),      toY(cy + 4), toX(cx + 5), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                push_line(v, toX(cx + 5),  toY(cy), toX(cx + 16), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
            }
        }

        // (C) ALTIMETER (346,167, 79,79) -> center (385.5, 206.5)
        {
            float cx = 385.5f, cy = 206.5f, rad = 37.5f;
            float altFt = st->altMeters * 3.28084f + (st->kollsmanHpa - 1013.25f) * 28.0f;
            if (altFt < 0.0f) altFt = 0.0f;
            float deg10k = fmodf(altFt, 100000.0f) / 100000.0f * 360.0f;
            float deg1k  = fmodf(altFt, 10000.0f)  / 10000.0f  * 360.0f;
            float deg100 = fmodf(altFt, 1000.0f)   / 1000.0f   * 360.0f;
            const FSXGaugeTex& altFace = (st->panelLightsOn && m_gauges.altimeterDialNight.srv)
                                             ? m_gauges.altimeterDialNight : m_gauges.altimeterDial;
            if (altFace.srv && m_gauges.altNeedle100.srv) {
                drawTexQuad(altFace, 346.0f, 167.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
                char hpaBuf[16];
                snprintf(hpaBuf, sizeof(hpaBuf), "%d", static_cast<int>(st->kollsmanHpa + 0.5f));
                pushGaugeText(hpaBuf, cx + 11.5f, cy - 3.0f, 2.5f, 4.8f, 0.95f, 0.90f, 0.70f, 1.0f);
                if (m_gauges.altNeedle10k.srv) {
                    float sc = 79.0f / static_cast<float>(altFace.w);
                    drawRotTexQuad(m_gauges.altNeedle10k, cx, cy,
                                   static_cast<float>(m_gauges.altNeedle10k.w) * sc,
                                   static_cast<float>(m_gauges.altNeedle10k.h) * sc,
                                   0.5f, 0.5f, deg10k, litR, litG, litB, 1.0f);
                }
                if (m_gauges.altNeedle1k.srv) {
                    drawGaugeNeedle(m_gauges.altNeedle1k, altFace, cx, cy, 79.0f, deg1k);
                }
                drawGaugeNeedle(m_gauges.altNeedle100, altFace, cx, cy, 79.0f, deg100);
            } else {
                pushDialBezel(cx, cy, rad);
                for (int i = 0; i < 50; ++i) {
                    bool maj = (i % 5 == 0);
                    pushRadialTick(cx, cy, i * 7.2f, rad - (maj ? 9.0f : 5.0f), rad - 2.5f, litR, litG, litB, 0.95f);
                }
                push_quad(t, toX(cx + 10.0f), toY(cy + 5.0f), toX(cx + 29.0f), toY(cy - 5.0f), 0.10f, 0.11f, 0.13f, 1.0f);
                char hpaBuf[16];
                snprintf(hpaBuf, sizeof(hpaBuf), "%d", static_cast<int>(st->kollsmanHpa + 0.5f));
                pushGaugeText(hpaBuf, cx + 11.5f, cy - 3.0f, 2.8f, 5.5f, 0.95f, 0.90f, 0.70f, 1.0f);
                pushCircle(353.0f, 238.0f, 5.5f, 0.22f, 0.23f, 0.26f, 1.0f, 14);
                pushGaugeText("BAR", 348.5f, 236.0f, 2.0f, 3.8f, 0.85f, 0.85f, 0.85f, 0.9f);
                pushGaugeText("ALT", cx - 7.0f, cy + 12.0f, 3.2f, 5.0f, litR, litG, litB, 0.85f);
                pushNeedle(cx, cy, deg10k, rad - 3.0f,  6.0f, 1.0f, 0.80f, 0.85f, 0.90f, 0.9f);
                pushNeedle(cx, cy, deg1k,  rad - 15.0f, 6.0f, 2.8f, 0.96f, 0.96f, 0.96f, 1.0f);
                pushNeedle(cx, cy, deg100, rad - 5.0f,  8.0f, 1.5f, 1.00f, 1.00f, 1.00f, 1.0f);
            }
        }

        // (D) TURN COORDINATOR (185,247, 78,78) -> center (224, 286)
        {
            float cx = 224.0f, cy = 286.0f, rad = 37.0f;
            float tilt = st->bankDeg * 0.7f;
            if (tilt > 25.0f) tilt = 25.0f;
            if (tilt < -25.0f) tilt = -25.0f;
            const FSXGaugeTex& tcFace = (st->panelLightsOn && m_gauges.turnDialNight.srv)
                                            ? m_gauges.turnDialNight : m_gauges.turnDial;
            if (tcFace.srv && m_gauges.turnPlane.srv) {
                drawTexQuad(tcFace, 185.0f, 247.0f, 78.0f, 78.0f, litR, litG, litB, 1.0f);
                float sc = 78.0f / static_cast<float>(tcFace.w);
                drawRotTexQuad(m_gauges.turnPlane, cx, cy - 3.0f,
                               static_cast<float>(m_gauges.turnPlane.w) * sc,
                               static_cast<float>(m_gauges.turnPlane.h) * sc,
                               0.5f, 0.5f, tilt, litR, litG, litB, 1.0f);
                float ballX = cx + st->rudder * 10.0f - st->aileron * 4.0f;
                if (ballX < cx - 12.0f) ballX = cx - 12.0f;
                if (ballX > cx + 12.0f) ballX = cx + 12.0f;
                pushCircle(ballX, cy + 16.5f, 2.8f, 0.08f, 0.08f, 0.10f, 1.0f, 12);
            } else {
                pushDialBezel(cx, cy, rad);
                pushRadialTick(cx, cy, -90.0f, rad - 9.0f, rad - 2.5f, litR, litG, litB, 0.95f);
                pushRadialTick(cx, cy, -70.0f, rad - 9.0f, rad - 2.5f, litR, litG, litB, 0.95f);
                pushRadialTick(cx, cy,  90.0f, rad - 9.0f, rad - 2.5f, litR, litG, litB, 0.95f);
                pushRadialTick(cx, cy,  70.0f, rad - 9.0f, rad - 2.5f, litR, litG, litB, 0.95f);
                float tr = tilt * (kPi / 180.0f);
                float ct = cosf(tr), st_ = sinf(tr);
                push_line(v, toX(cx - 20 * ct), toY(cy - 3 - 20 * st_), toX(cx + 20 * ct), toY(cy - 3 + 20 * st_), 1.0f, 1.0f, 1.0f, 1.0f);
                push_line(v, toX(cx + 5 * st_), toY(cy - 3 - 5 * ct),  toX(cx - 2 * st_), toY(cy - 3 + 2 * ct), 1.0f, 1.0f, 1.0f, 1.0f);
                push_quad(t, toX(cx - 16), toY(cy + 20), toX(cx + 16), toY(cy + 13), 0.78f, 0.82f, 0.85f, 0.9f);
                float ballX = cx + st->rudder * 10.0f - st->aileron * 4.0f;
                if (ballX < cx - 12.0f) ballX = cx - 12.0f;
                if (ballX > cx + 12.0f) ballX = cx + 12.0f;
                pushCircle(ballX, cy + 16.5f, 3.0f, 0.08f, 0.08f, 0.10f, 1.0f, 12);
            }
        }

        // (E) HEADING INDICATOR (264,247, 81,81) -> center (304.5, 287.5)
        {
            float cx = 304.5f, cy = 287.5f, rad = 38.5f;
            const FSXGaugeTex& hdgFace = (st->panelLightsOn && m_gauges.hdgBezelNight.srv)
                                             ? m_gauges.hdgBezelNight : m_gauges.hdgBezel;
            if (hdgFace.srv && m_gauges.hdgCompass.srv) {
                drawTexQuad(hdgFace, 264.0f, 247.0f, 81.0f, 81.0f, litR, litG, litB, 1.0f);
                float sc = 81.0f / static_cast<float>(hdgFace.w);
                float cw = static_cast<float>(m_gauges.hdgCompass.w) * sc;
                float ch = static_cast<float>(m_gauges.hdgCompass.h) * sc;
                drawRotTexQuad(m_gauges.hdgCompass, cx, cy, cw, ch, 0.5f, 0.5f, -st->headingDeg, litR, litG, litB, 1.0f);
                if (m_gauges.hdgBug.srv) {
                    drawRotTexQuad(m_gauges.hdgBug, cx, cy,
                                   static_cast<float>(m_gauges.hdgBug.w) * sc,
                                   static_cast<float>(m_gauges.hdgBug.h) * sc,
                                   0.5f, 0.5f, 0.0f, litR, litG, litB, 1.0f);
                }
                float bugRel = (st->headingBugDeg - st->headingDeg) * (kPi / 180.0f);
                float bx = sinf(bugRel), by = -cosf(bugRel), bpx = -by, bpy = bx;
                push_tri(t, toX(cx + bx * (rad - 9)), toY(cy + by * (rad - 9)),
                         toX(cx + bx * (rad - 3) + bpx * 3.5f), toY(cy + by * (rad - 3) + bpy * 3.5f),
                         toX(cx + bx * (rad - 3) - bpx * 3.5f), toY(cy + by * (rad - 3) - bpy * 3.5f),
                         1.0f, 0.55f, 0.10f, 1.0f);
            } else {
                pushDialBezel(cx, cy, rad);
                for (int deg = 0; deg < 360; deg += 10) {
                    float rel = static_cast<float>(deg) - st->headingDeg;
                    bool maj = (deg % 30 == 0);
                    pushRadialTick(cx, cy, rel, rad - (maj ? 9.5f : 5.5f), rad - 2.5f, litR, litG, litB, 0.95f);
                    if (deg % 90 == 0) {
                        const char* card = (deg == 0) ? "N" : (deg == 90 ? "E" : (deg == 180 ? "S" : "W"));
                        float rCard = rad - 15.0f;
                        float rRad = rel * (kPi / 180.0f);
                        pushGaugeText(card, cx + sinf(rRad) * rCard - 2.2f, cy - cosf(rRad) * rCard - 3.0f, 4.0f, 6.0f,
                                      (deg == 0) ? 1.0f : litR, (deg == 0) ? 0.35f : litG, (deg == 0) ? 0.25f : litB, 1.0f);
                    }
                }
                float bugRel = (st->headingBugDeg - st->headingDeg) * (kPi / 180.0f);
                float bx = sinf(bugRel), by = -cosf(bugRel);
                float bpx = -by, bpy = bx;
                push_tri(t, toX(cx + bx * (rad - 8)), toY(cy + by * (rad - 8)),
                         toX(cx + bx * (rad - 1) + bpx * 4), toY(cy + by * (rad - 1) + bpy * 4),
                         toX(cx + bx * (rad - 1) - bpx * 4), toY(cy + by * (rad - 1) - bpy * 4),
                         1.0f, 0.55f, 0.10f, 1.0f);
                push_tri(t, toX(cx), toY(cy - rad + 7), toX(cx - 3), toY(cy - rad + 1), toX(cx + 3), toY(cy - rad + 1), 1.0f, 0.85f, 0.20f, 1.0f);
                push_line(v, toX(cx - 10), toY(cy), toX(cx + 10), toY(cy), 1.0f, 0.80f, 0.20f, 0.95f);
                push_line(v, toX(cx), toY(cy - 10), toX(cx), toY(cy + 10), 1.0f, 0.80f, 0.20f, 0.95f);
                pushCircle(337.0f, 320.0f, 5.5f, 0.80f, 0.42f, 0.12f, 1.0f, 14);
                pushGaugeText("HDG", 332.5f, 318.0f, 2.0f, 3.8f, 1.0f, 1.0f, 1.0f, 0.95f);
            }
        }

        // (F) VERTICAL SPEED INDICATOR (346,247, 79,79) -> center (385.5, 286.5)
        {
            float cx = 385.5f, cy = 286.5f, rad = 37.5f;
            auto vsiToDeg = [](float fpm) -> float {
                float c = fpm;
                if (c > 2000.0f) c = 2000.0f;
                if (c < -2000.0f) c = -2000.0f;
                return -90.0f + (c / 2000.0f) * 165.0f;
            };
            const FSXGaugeTex& vsiFace = (st->panelLightsOn && m_gauges.vsiDialNight.srv)
                                             ? m_gauges.vsiDialNight : m_gauges.vsiDial;
            if (vsiFace.srv && m_gauges.vsiNeedle.srv) {
                drawTexQuad(vsiFace, 346.0f, 247.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
                drawGaugeNeedle(m_gauges.vsiNeedle, vsiFace, cx, cy, 79.0f, vsiToDeg(st->verticalSpeedFpm));
            } else {
                pushDialBezel(cx, cy, rad);
                for (int fpm = -2000; fpm <= 2000; fpm += 250) {
                    bool maj = (fpm % 500 == 0);
                    pushRadialTick(cx, cy, vsiToDeg(static_cast<float>(fpm)), rad - (maj ? 9.0f : 5.0f), rad - 2.5f, litR, litG, litB, 0.95f);
                }
                pushGaugeText("VSI", cx - 7.0f, cy - 14.0f, 3.2f, 5.0f, litR, litG, litB, 0.85f);
                pushNeedle(cx, cy, vsiToDeg(st->verticalSpeedFpm), rad - 5.0f, 8.0f, 1.6f, 1.0f, 1.0f, 1.0f, 1.0f);
            }
        }

        // (G) TACHOMETER (347,329, 78,78) -> center (386, 368)
        {
            float cx = 386.0f, cy = 368.0f, rad = 37.0f;
            auto rpmToDeg = [](float rpm) -> float {
                float c = rpm;
                if (c < 0.0f) c = 0.0f;
                if (c > 3500.0f) c = 3500.0f;
                return -135.0f + (c / 3500.0f) * 270.0f;
            };
            if (m_gauges.tachDial.srv && m_gauges.tachNeedle.srv) {
                drawTexQuad(m_gauges.tachDial, 347.0f, 329.0f, 78.0f, 78.0f, litR, litG, litB, 1.0f);
                drawGaugeNeedle(m_gauges.tachNeedle, m_gauges.tachDial, cx, cy, 78.0f, rpmToDeg(st->rpm));
            } else {
                pushDialBezel(cx, cy, rad);
                pushArc(cx, cy, rad - 5.5f, rad - 2.5f, rpmToDeg(2100), rpmToDeg(2700), 0.18f, 0.78f, 0.28f, 0.9f, 10);
                pushArc(cx, cy, rad - 7.0f, rad - 2.5f, rpmToDeg(2700), rpmToDeg(2760), 0.95f, 0.18f, 0.15f, 1.0f, 4);
                for (int r = 0; r <= 3500; r += 500) {
                    pushRadialTick(cx, cy, rpmToDeg(static_cast<float>(r)), rad - 9.0f, rad - 2.5f, litR, litG, litB, 0.95f);
                }
                pushGaugeText("RPM", cx - 7.0f, cy + 12.0f, 3.2f, 5.0f, litR, litG, litB, 0.85f);
                pushNeedle(cx, cy, rpmToDeg(st->rpm), rad - 5.0f, 8.0f, 1.6f, 1.0f, 1.0f, 1.0f, 1.0f);
            }
        }

        // (G2) VOR1 (431,167, 79,79), VOR2 (431,247, 79,79), ADF (431,329, 79,79), Clock/Fuel/EGT/Vac/Oil (58x58)
        if (m_gauges.vor1Dial.srv) {
            drawTexQuad(m_gauges.vor1Dial, 431.0f, 167.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
            if (m_gauges.vor1Card.srv)   drawRotTexQuad(m_gauges.vor1Card, 470.5f, 206.5f, 79.0f, 79.0f, 0.5f, 0.5f, -st->obs1Deg, litR, litG, litB, 1.0f);
            if (m_gauges.vor1Needle.srv) drawRotTexQuad(m_gauges.vor1Needle, 470.5f + st->nav1Cdi * 11.0f, 206.5f, 36.0f, 2.5f, 0.5f, 0.5f, 90.0f, litR, litG, litB, 1.0f);
            if (st->nav1HasGs && m_gauges.vor1Needle.srv) {
                drawRotTexQuad(m_gauges.vor1Needle, 470.5f, 206.5f - st->nav1Gs * 11.0f, 36.0f, 2.5f, 0.5f, 0.5f, 0.0f, litR, litG, litB, 1.0f);
            }
            if (st->nav1ToFrom == 1 || st->nav1ToFrom == 2) {
                pushGaugeText(st->nav1ToFrom == 1 ? "TO" : "FR", 478.0f, 202.0f, 2.5f, 4.0f, 0.95f, 0.85f, 0.35f, 0.95f);
            }
        }
        if (m_gauges.vor2Dial.srv) {
            drawTexQuad(m_gauges.vor2Dial, 431.0f, 247.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
            if (m_gauges.vor2Card.srv)   drawTexQuad(m_gauges.vor2Card, 431.0f, 247.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
            if (m_gauges.vor2Needle.srv) drawRotTexQuad(m_gauges.vor2Needle, 470.5f, 286.5f, 36.0f, 2.5f, 0.5f, 0.5f, 90.0f, litR, litG, litB, 1.0f);
        }
        if (m_gauges.adfDial.srv) {
            drawTexQuad(m_gauges.adfDial, 431.0f, 329.0f, 79.0f, 79.0f, litR, litG, litB, 1.0f);
            if (m_gauges.adfCard.srv)   drawRotTexQuad(m_gauges.adfCard, 470.5f, 368.5f, 79.0f, 79.0f, 0.5f, 0.5f, -st->headingDeg, litR, litG, litB, 1.0f);
            float adfRel = st->adfValid ? (st->adfBearingDeg - st->headingDeg) : (st->headingBugDeg - st->headingDeg);
            if (m_gauges.adfNeedle.srv) drawRotTexQuad(m_gauges.adfNeedle, 470.5f, 368.5f, 48.0f, 5.5f, 0.5f, 0.5f, adfRel - 90.0f, litR, litG, litB, 1.0f);
        }
        drawTexQuad(m_gauges.clockDial, 122.0f, 193.0f, 58.0f, 58.0f, litR, litG, litB, 1.0f);
        auto draw2dDualEng = [&](const FSXGaugeTex& dial, const FSXGaugeTex& needle, float x, float y, float angL, float angR) {
            if (dial.srv) {
                drawTexQuad(dial, x, y, 58.0f, 58.0f, litR, litG, litB, 1.0f);
                if (needle.srv) {
                    drawRotTexQuad(needle, x + 12.0f, y + 29.0f, 13.0f, 4.0f, 0.2f, 0.5f, angL, litR, litG, litB, 1.0f);
                    drawRotTexQuad(needle, x + 46.0f, y + 29.0f, 13.0f, 4.0f, 0.2f, 0.5f, angR, litR, litG, litB, 1.0f);
                }
            }
        };
        draw2dDualEng(m_gauges.fuelDial, m_gauges.egtNeedle,  61.0f, 270.0f, -25.0f, 205.0f);
        draw2dDualEng(m_gauges.egtDial,  m_gauges.egtNeedle, 122.0f, 271.0f, -10.0f + (st->rpm / 2700.0f) * 30.0f, 190.0f);
        draw2dDualEng(m_gauges.oilDial,  m_gauges.oilNeedle,  62.0f, 334.0f, -20.0f, 195.0f);
        draw2dDualEng(m_gauges.vacDial,  m_gauges.vacNeedle, 122.0f, 334.0f, -15.0f, 180.0f);

        // (H) WHISKEY COMPASS (499,98, 35,23)
        {
            push_quad(t, toX(499), toY(121), toX(534), toY(98), 0.10f, 0.11f, 0.13f, 0.95f);
            char hdgBuf[16];
            int h = (static_cast<int>(st->headingDeg + 0.5f) % 360 + 360) % 360;
            snprintf(hdgBuf, sizeof(hdgBuf), "%03d", h);
            pushGaugeText(hdgBuf, 506.0f, 104.0f, 4.2f, 9.0f, 0.98f, 0.92f, 0.70f, 1.0f);
        }

        // -----------------------------------------------------------------
        // 3. INTERACTIVE SWITCHES, THROTTLE, FLAPS & BENDIX-KING RADIO STACK
        // -----------------------------------------------------------------

        // Master Battery/Alt (121,425, 40,45)
        {
            push_quad(t, toX(123), toY(468), toX(159), toY(427), 0.12f, 0.12f, 0.14f, 0.95f);
            float ty = st->masterBat ? 433.0f : 448.0f;
            push_quad(t, toX(128), toY(ty + 14), toX(154), toY(ty), st->masterBat ? 0.85f : 0.45f, 0.14f, 0.14f, 1.0f);
            pushGaugeText("BAT", 129.0f, 456.0f, 3.0f, 5.0f, 0.92f, 0.92f, 0.92f, 0.95f);
        }

        // Avionics Switch (288,426, 37,47)
        {
            push_quad(t, toX(290), toY(471), toX(323), toY(428), 0.12f, 0.12f, 0.14f, 0.95f);
            float ty = st->avionicsOn ? 434.0f : 449.0f;
            push_quad(t, toX(295), toY(ty + 14), toX(318), toY(ty), st->avionicsOn ? 0.85f : 0.45f, st->avionicsOn ? 0.85f : 0.45f, 0.88f, 1.0f);
            pushGaugeText("AVN", 295.0f, 457.0f, 3.0f, 5.0f, 0.92f, 0.92f, 0.92f, 0.95f);
        }

        // Panel Lights Switch (342,418, 30,34)
        {
            push_quad(t, toX(343), toY(450), toX(371), toY(419), 0.12f, 0.12f, 0.14f, 0.95f);
            float ty = st->panelLightsOn ? 423.0f : 434.0f;
            push_quad(t, toX(348), toY(ty + 11), toX(366), toY(ty), st->panelLightsOn ? 0.98f : 0.40f, st->panelLightsOn ? 0.72f : 0.40f, 0.22f, 1.0f);
            pushGaugeText("PNL", 346.0f, 441.0f, 2.8f, 4.8f, 0.92f, 0.92f, 0.92f, 0.95f);
        }

        // Throttle Vernier (375,425, 81,55)
        {
            push_quad(t, toX(377), toY(478), toX(454), toY(427), 0.10f, 0.10f, 0.12f, 0.95f);
            float thr = st->throttle;
            if (thr < 0.0f) thr = 0.0f; if (thr > 1.0f) thr = 1.0f;
            push_quad(t, toX(383), toY(458), toX(448), toY(450), 0.22f, 0.22f, 0.25f, 1.0f);
            float knobX = 385.0f + thr * 60.0f;
            push_quad(t, toX(383), toY(458), toX(knobX), toY(450), 0.85f, 0.35f, 0.15f, 1.0f);
            pushCircle(knobX, 454.0f, 6.5f, 0.16f, 0.16f, 0.18f, 1.0f, 14);
            char thrBuf[16];
            snprintf(thrBuf, sizeof(thrBuf), "THR %d", static_cast<int>(thr * 100.0f + 0.5f));
            pushGaugeText(thrBuf, 386.0f, 434.0f, 3.0f, 5.5f, 0.95f, 0.92f, 0.85f, 0.95f);
        }

        // Flaps Lever & Indicator (467,415, 48,64)
        {
            if (m_gauges.flapsBg.srv) {
                drawTexQuad(m_gauges.flapsBg, 467.0f, 415.0f, 48.0f, 64.0f, litR, litG, litB, 1.0f);
            } else {
                push_quad(t, toX(469), toY(477), toX(513), toY(417), 0.10f, 0.10f, 0.12f, 0.95f);
            }
            float flp = st->flaps;
            if (flp < 0.0f) flp = 0.0f; if (flp > 1.0f) flp = 1.0f;
            float barTop = 428.0f + flp * 32.0f;
            push_quad(t, toX(476), toY(barTop + 8.0f), toX(486), toY(barTop), 0.95f, 0.95f, 0.95f, 1.0f);
            char flpBuf[16];
            snprintf(flpBuf, sizeof(flpBuf), "F%d", static_cast<int>(flp * 30.0f + 0.5f));
            pushGaugeText(flpBuf, 490.0f, 442.0f, 3.0f, 5.5f, 0.90f, 0.95f, 0.90f, 0.95f);
        }

        // Annunciator Lamps (517,159, 62,15)
        {
            push_quad(t, toX(517), toY(174), toX(579), toY(159), 0.06f, 0.06f, 0.07f, 0.98f);
            if (st->brakesOn) {
                pushGaugeText("BRK", 520.0f, 163.0f, 2.4f, 6.0f, 1.0f, 0.75f, 0.15f, 1.0f);
            }
            if (st->isStalling) {
                pushGaugeText("STAL", 538.0f, 163.0f, 2.4f, 6.0f, 1.0f, 0.18f, 0.15f, 1.0f);
            }
            if (!st->masterBat) {
                pushGaugeText("BAT", 560.0f, 163.0f, 2.4f, 6.0f, 1.0f, 0.22f, 0.18f, 1.0f);
            }
        }

        // Bendix-King Radio Stack (519,177, 120,234)
        {
            if (m_gauges.bkAudio.srv) {
                drawTexQuad(m_gauges.bkAudio,   519.0f, 177.0f, 120.0f, 24.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkNavCom1, 519.0f, 200.0f, 120.0f, 41.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkNavCom2, 519.0f, 240.0f, 120.0f, 42.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkAdf,     519.0f, 281.0f, 120.0f, 32.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkDme,     519.0f, 313.0f, 120.0f, 30.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkXpndr,   519.0f, 343.0f, 120.0f, 34.0f, litR, litG, litB, 1.0f);
                drawTexQuad(m_gauges.bkAp,      519.0f, 377.0f, 121.0f, 34.0f, litR, litG, litB, 1.0f);
            } else {
                push_quad(t, toX(521), toY(408), toX(636), toY(179), 0.08f, 0.08f, 0.09f, 0.96f);
            }
            bool radioPowered = (st->masterBat != 0) && (st->avionicsOn != 0);
            float lr = radioPowered ? 1.00f : 0.25f;
            float lg = radioPowered ? 0.45f : 0.15f;
            float lb = radioPowered ? 0.12f : 0.10f;
            char cBuf[24], nBuf[24], xBuf[24], aBuf[24];
            snprintf(cBuf, sizeof(cBuf), "%d.%02d", st->com1Khz / 1000, (st->com1Khz % 1000) / 10);
            snprintf(nBuf, sizeof(nBuf), "%d.%02d", st->nav1Khz / 1000, (st->nav1Khz % 1000) / 10);
            snprintf(xBuf, sizeof(xBuf), "%04d", st->xpdrCode);
            snprintf(aBuf, sizeof(aBuf), "%03d", (static_cast<int>(st->headingBugDeg + 0.5f) % 360 + 360) % 360);
            pushGaugeText(cBuf, 531.0f, 207.0f, 3.4f, 6.5f, lr, lg, lb, 1.0f);
            pushGaugeText(nBuf, 531.0f, 247.0f, 3.4f, 6.5f, lr, lg, lb, 1.0f);
            pushGaugeText(xBuf, 558.0f, 351.0f, 3.4f, 6.5f, lr, lg, lb, 1.0f);
            pushGaugeText(aBuf, 566.0f, 385.0f, 3.4f, 6.5f, lr, lg, lb, 1.0f);
        }

        // Upload & draw solid triangle geometry first, then crisp vector lines
        m_context->IASetInputLayout(m_hudLayout);
        m_context->OMSetDepthStencilState(m_hudDs, 0);
        m_context->OMSetBlendState(m_hudBlend, blendFactor, 0xffffffff);
        m_context->VSSetShader(m_hudVs, nullptr, 0);
        m_context->PSSetShader(m_hudPs, nullptr, 0);

        if (!t.empty() && m_panelTriVb) {
            D3D11_MAPPED_SUBRESOURCE mt = {};
            if (SUCCEEDED(m_context->Map(m_panelTriVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mt))) {
                memcpy(mt.pData, t.data(), t.size() * sizeof(HudVertex));
                m_context->Unmap(m_panelTriVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_panelTriVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                m_context->Draw(static_cast<UINT>(t.size()), 0);
            }
        }
        if (!v.empty() && m_hudVb) {
            D3D11_MAPPED_SUBRESOURCE mv = {};
            if (SUCCEEDED(m_context->Map(m_hudVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv))) {
                memcpy(mv.pData, v.data(), v.size() * sizeof(HudVertex));
                m_context->Unmap(m_hudVb, 0);
                m_context->IASetVertexBuffers(0, 1, &m_hudVb, &strideHud, &offset);
                m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                m_context->Draw(static_cast<UINT>(v.size()), 0);
            }
        }
        m_context->OMSetBlendState(nullptr, blendFactor, 0xffffffff);
        return 0;
    }

private:
    int initHudResources() {
        ID3DBlob* vsBlob = nullptr;
        ID3DBlob* psBlob = nullptr;
        ID3DBlob* errBlob = nullptr;
        if (FAILED(D3DCompile(kHudHlsl, strlen(kHudHlsl), "fsx_hud.hlsl", nullptr, nullptr,
                              "VS_Hud", "vs_4_0", 0, 0, &vsBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }

        if (FAILED(D3DCompile(kHudHlsl, strlen(kHudHlsl), "fsx_hud.hlsl", nullptr, nullptr,
                              "PS_Hud", "ps_4_0", 0, 0, &psBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            vsBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }

        HRESULT hr = m_device->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &m_hudVs);
        if (SUCCEEDED(hr)) {
            hr = m_device->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &m_hudPs);
        }
        const D3D11_INPUT_ELEMENT_DESC desc[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 8, D3D11_INPUT_PER_VERTEX_DATA, 0},
        };
        if (SUCCEEDED(hr)) {
            hr = m_device->CreateInputLayout(desc, 2, vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), &m_hudLayout);
        }
        vsBlob->Release();
        psBlob->Release();
        if (FAILED(hr)) return -1;

        D3D11_BUFFER_DESC vbd = {};
        vbd.ByteWidth = kMaxHudVertices * sizeof(HudVertex);
        vbd.Usage = D3D11_USAGE_DYNAMIC;
        vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (FAILED(m_device->CreateBuffer(&vbd, nullptr, &m_hudVb))) return -1;

        D3D11_DEPTH_STENCIL_DESC dsDesc = {};
        dsDesc.DepthEnable = FALSE;
        m_device->CreateDepthStencilState(&dsDesc, &m_hudDs);

        D3D11_BLEND_DESC bd = {};
        bd.RenderTarget[0].BlendEnable = TRUE;
        bd.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
        bd.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
        bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        m_device->CreateBlendState(&bd, &m_hudBlend);

        m_hudReady = true;
        return 0;
    }

    void releaseHudResources() {
        m_hudReady = false;
        if (m_hudBlend)  { m_hudBlend->Release();  m_hudBlend = nullptr; }
        if (m_hudDs)     { m_hudDs->Release();     m_hudDs = nullptr; }
        if (m_hudVb)     { m_hudVb->Release();     m_hudVb = nullptr; }
        if (m_hudLayout) { m_hudLayout->Release(); m_hudLayout = nullptr; }
        if (m_hudPs)     { m_hudPs->Release();     m_hudPs = nullptr; }
        if (m_hudVs)     { m_hudVs->Release();     m_hudVs = nullptr; }
    }

    int initPanelResources() {
        ID3DBlob* vsBlob = nullptr;
        ID3DBlob* psBlob = nullptr;
        ID3DBlob* errBlob = nullptr;
        if (FAILED(D3DCompile(kPanelTexHlsl, strlen(kPanelTexHlsl), "fsx_panel.hlsl", nullptr, nullptr,
                              "VS_PanelTex", "vs_4_0", 0, 0, &vsBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }
        if (FAILED(D3DCompile(kPanelTexHlsl, strlen(kPanelTexHlsl), "fsx_panel.hlsl", nullptr, nullptr,
                              "PS_PanelTex", "ps_4_0", 0, 0, &psBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            vsBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }

        HRESULT hr = m_device->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &m_panelTexVs);
        if (SUCCEEDED(hr)) {
            hr = m_device->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &m_panelTexPs);
        }
        const D3D11_INPUT_ELEMENT_DESC desc[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  8, D3D11_INPUT_PER_VERTEX_DATA, 0},
            {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0},
        };
        if (SUCCEEDED(hr)) {
            hr = m_device->CreateInputLayout(desc, 3, vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), &m_panelTexLayout);
        }
        vsBlob->Release();
        psBlob->Release();
        if (FAILED(hr)) return -1;

        D3D11_BUFFER_DESC qbd = {};
        qbd.ByteWidth = 6 * sizeof(PanelTexVertex);
        qbd.Usage = D3D11_USAGE_DYNAMIC;
        qbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        qbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (FAILED(m_device->CreateBuffer(&qbd, nullptr, &m_panelTexVb))) return -1;

        D3D11_BUFFER_DESC tbd = {};
        tbd.ByteWidth = kMaxPanelTriVertices * sizeof(HudVertex);
        tbd.Usage = D3D11_USAGE_DYNAMIC;
        tbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        tbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (FAILED(m_device->CreateBuffer(&tbd, nullptr, &m_panelTriVb))) return -1;

        D3D11_SAMPLER_DESC sd = {};
        sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        if (FAILED(m_device->CreateSamplerState(&sd, &m_panelSamp))) return -1;

        D3D11_RASTERIZER_DESC rd = {};
        rd.FillMode = D3D11_FILL_SOLID;
        rd.CullMode = D3D11_CULL_NONE;
        rd.DepthClipEnable = TRUE;
        if (FAILED(m_device->CreateRasterizerState(&rd, &m_panelRs))) return -1;

        m_panelReady = true;
        return 0;
    }

    void releasePanelResources() {
        m_panelReady = false;
        m_gauges.release();
        if (m_panelNightSrv)  { m_panelNightSrv->Release();  m_panelNightSrv = nullptr; }
        if (m_panelDaySrv)    { m_panelDaySrv->Release();    m_panelDaySrv = nullptr; }
        if (m_panelSamp)      { m_panelSamp->Release();      m_panelSamp = nullptr; }
        if (m_panelRs)        { m_panelRs->Release();        m_panelRs = nullptr; }
        if (m_panelTriVb)     { m_panelTriVb->Release();     m_panelTriVb = nullptr; }
        if (m_panelTexVb)     { m_panelTexVb->Release();     m_panelTexVb = nullptr; }
        if (m_panelTexLayout) { m_panelTexLayout->Release(); m_panelTexLayout = nullptr; }
        if (m_panelTexPs)     { m_panelTexPs->Release();     m_panelTexPs = nullptr; }
        if (m_panelTexVs)     { m_panelTexVs->Release();     m_panelTexVs = nullptr; }
    }

    int initResolveResources() {
        ID3DBlob* vsBlob = nullptr;
        ID3DBlob* psBlob = nullptr;
        ID3DBlob* errBlob = nullptr;
        if (FAILED(D3DCompile(kSgssaaHlsl, strlen(kSgssaaHlsl), "fsx_sgssaa.hlsl", nullptr, nullptr,
                              "VS_Resolve", "vs_5_0", 0, 0, &vsBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }
        if (FAILED(D3DCompile(kSgssaaHlsl, strlen(kSgssaaHlsl), "fsx_sgssaa.hlsl", nullptr, nullptr,
                              "PS_Resolve", "ps_5_0", 0, 0, &psBlob, &errBlob))) {
            if (errBlob) errBlob->Release();
            vsBlob->Release();
            return -1;
        }
        if (errBlob) { errBlob->Release(); errBlob = nullptr; }

        HRESULT hr = m_device->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &m_resolveVs);
        if (SUCCEEDED(hr)) {
            hr = m_device->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &m_resolvePs);
        }
        vsBlob->Release();
        psBlob->Release();
        if (FAILED(hr)) return -1;

        auto compilePs = [&](const char* entry, ID3D11PixelShader** outPs) {
            ID3DBlob* b = nullptr;
            ID3DBlob* e = nullptr;
            if (SUCCEEDED(D3DCompile(kSgssaaHlsl, strlen(kSgssaaHlsl), "fsx_bloom.hlsl", nullptr, nullptr,
                                     entry, "ps_5_0", 0, 0, &b, &e)) && b) {
                m_device->CreatePixelShader(b->GetBufferPointer(), b->GetBufferSize(), nullptr, outPs);
                b->Release();
            }
            if (e) e->Release();
        };
        compilePs("PS_BloomDown", &m_bloomDownPs);
        compilePs("PS_BloomUp",   &m_bloomUpPs);
        compilePs("PS_Composite", &m_compositePs);

        // Real MSAA->1x depth resolve + camera motion-vector pass for Streamline DLAA
        static const char* kDlaaPrepHlsl = R"(
cbuffer PrepCB : register(b0) {
    row_major float4x4 clipToPrevClip;
    float2 invRes;
    float hasCam;
    float pad;
};
Texture2DMS<float> g_depthMs : register(t0);
struct VS_OUT { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; };
struct PREP_OUT {
    float  depth : SV_TARGET0;
    float2 mvec  : SV_TARGET1;
};
PREP_OUT PS_DlaaPrep(VS_OUT i) {
    PREP_OUT o;
    int2 px = int2(i.pos.xy);
    float d = g_depthMs.Load(px, 0);
    o.depth = d;
    o.mvec = float2(0.0f, 0.0f);
    if (hasCam > 0.5f && d > 1e-6f) {
        float2 uv = (i.pos.xy) * invRes;
        float4 clipPos = float4(uv.x * 2.0f - 1.0f, (1.0f - uv.y) * 2.0f - 1.0f, d, 1.0f);
        float4 prevClip = mul(clipPos, clipToPrevClip);
        if (prevClip.w > 1e-5f) {
            float2 prevUV = float2(prevClip.x / prevClip.w * 0.5f + 0.5f,
                                   0.5f - prevClip.y / prevClip.w * 0.5f);
            float2 mv = prevUV - uv;
            o.mvec = (any(abs(mv) > 0.5f)) ? float2(0.0f, 0.0f) : mv;
        }
    }
    return o;
}
)";
        ID3DBlob* pb = nullptr; ID3DBlob* pe = nullptr;
        if (SUCCEEDED(D3DCompile(kDlaaPrepHlsl, strlen(kDlaaPrepHlsl), "fsx_dlaa_prep.hlsl", nullptr, nullptr,
                                 "PS_DlaaPrep", "ps_5_0", 0, 0, &pb, &pe)) && pb) {
            m_device->CreatePixelShader(pb->GetBufferPointer(), pb->GetBufferSize(), nullptr, &m_dlaaPrepPs);
            pb->Release();
        }
        if (pe) pe->Release();
        D3D11_BUFFER_DESC pcbd = {};
        pcbd.ByteWidth = 80; // float4x4 (64) + float4 (16)
        pcbd.Usage = D3D11_USAGE_DEFAULT;
        pcbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        m_device->CreateBuffer(&pcbd, nullptr, &m_dlaaPrepCb);

        D3D11_BLEND_DESC addBd = {};
        addBd.RenderTarget[0].BlendEnable = TRUE;
        addBd.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
        addBd.RenderTarget[0].DestBlend = D3D11_BLEND_ONE;
        addBd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        addBd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        addBd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ONE;
        addBd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        addBd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        m_device->CreateBlendState(&addBd, &m_bloomAddBlend);

        D3D11_BUFFER_DESC cbd = {};
        cbd.ByteWidth = 32; // PostCB (8 x 4 bytes)
        cbd.Usage = D3D11_USAGE_DEFAULT;
        cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        if (FAILED(m_device->CreateBuffer(&cbd, nullptr, &m_resolveCb))) return -1;

        D3D11_SAMPLER_DESC sd = {};
        sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        if (FAILED(m_device->CreateSamplerState(&sd, &m_resolveSamp))) return -1;

        m_resolveReady = true;
        return 0;
    }

    void releaseResolveResources() {
        m_resolveReady = false;
        if (m_bloomAddBlend) { m_bloomAddBlend->Release(); m_bloomAddBlend = nullptr; }
        if (m_compositePs)   { m_compositePs->Release();   m_compositePs = nullptr; }
        if (m_bloomUpPs)     { m_bloomUpPs->Release();     m_bloomUpPs = nullptr; }
        if (m_bloomDownPs)   { m_bloomDownPs->Release();   m_bloomDownPs = nullptr; }
        if (m_resolveSamp)   { m_resolveSamp->Release();   m_resolveSamp = nullptr; }
        if (m_resolveCb)     { m_resolveCb->Release();     m_resolveCb = nullptr; }
        if (m_dlaaPrepPs)    { m_dlaaPrepPs->Release();    m_dlaaPrepPs = nullptr; }
        if (m_dlaaPrepCb)    { m_dlaaPrepCb->Release();    m_dlaaPrepCb = nullptr; }
        if (m_resolvePs)     { m_resolvePs->Release();     m_resolvePs = nullptr; }
        if (m_resolveVs)     { m_resolveVs->Release();     m_resolveVs = nullptr; }
    }

    void releaseRenderTargets() {
        if (m_context) m_context->OMSetRenderTargets(0, nullptr, nullptr);
        for (int m = 0; m < kBloomMips; ++m) {
            if (m_bloomSrv[m]) { m_bloomSrv[m]->Release(); m_bloomSrv[m] = nullptr; }
            if (m_bloomRtv[m]) { m_bloomRtv[m]->Release(); m_bloomRtv[m] = nullptr; }
            if (m_bloomTex[m]) { m_bloomTex[m]->Release(); m_bloomTex[m] = nullptr; }
            m_bloomW[m] = m_bloomH[m] = 0;
        }
        if (m_hdrResolvedSrv) { m_hdrResolvedSrv->Release(); m_hdrResolvedSrv = nullptr; }
        if (m_hdrResolvedRtv) { m_hdrResolvedRtv->Release(); m_hdrResolvedRtv = nullptr; }
        if (m_hdrResolvedTex) { m_hdrResolvedTex->Release(); m_hdrResolvedTex = nullptr; }
        if (m_dlaaOutSrv) { m_dlaaOutSrv->Release(); m_dlaaOutSrv = nullptr; }
        if (m_dlaaOutTex) { m_dlaaOutTex->Release(); m_dlaaOutTex = nullptr; }
        if (m_dlaaMvecRtv) { m_dlaaMvecRtv->Release(); m_dlaaMvecRtv = nullptr; }
        if (m_dlaaMvecTex) { m_dlaaMvecTex->Release(); m_dlaaMvecTex = nullptr; }
        if (m_dlaaDepthSrv) { m_dlaaDepthSrv->Release(); m_dlaaDepthSrv = nullptr; }
        if (m_dlaaDepthRtv) { m_dlaaDepthRtv->Release(); m_dlaaDepthRtv = nullptr; }
        if (m_dlaaDepthTex) { m_dlaaDepthTex->Release(); m_dlaaDepthTex = nullptr; }
        if (m_depthMsSrv)   { m_depthMsSrv->Release();   m_depthMsSrv = nullptr; }
        if (m_dsv) { m_dsv->Release(); m_dsv = nullptr; }
        if (m_depthTex) { m_depthTex->Release(); m_depthTex = nullptr; }
        if (m_ssaaSrv) { m_ssaaSrv->Release(); m_ssaaSrv = nullptr; }
        if (m_ssaaRtv) { m_ssaaRtv->Release(); m_ssaaRtv = nullptr; }
        if (m_ssaaTex) { m_ssaaTex->Release(); m_ssaaTex = nullptr; }
        if (m_rtv) { m_rtv->Release(); m_rtv = nullptr; }
    }

    int createRenderTargets(uint32_t width, uint32_t height) {
        ID3D11Texture2D* backBuffer = nullptr;
        HRESULT hr = m_swapChain->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&backBuffer));
        if (FAILED(hr) || !backBuffer) return -1;
        hr = m_device->CreateRenderTargetView(backBuffer, nullptr, &m_rtv);
        backBuffer->Release();
        if (FAILED(hr) || !m_rtv) return -1;

        UINT q4 = 0;
        UINT msaaCount = 1;
        DXGI_FORMAT hdrFmt = DXGI_FORMAT_R16G16B16A16_FLOAT;
        if (SUCCEEDED(m_device->CheckMultisampleQualityLevels(hdrFmt, 4, &q4)) && q4 > 0) {
            msaaCount = 4;
        } else {
            hdrFmt = DXGI_FORMAT_R8G8B8A8_UNORM;
            if (SUCCEEDED(m_device->CheckMultisampleQualityLevels(hdrFmt, 4, &q4)) && q4 > 0) {
                msaaCount = 4;
            }
        }

        if (msaaCount == 4) {
            D3D11_TEXTURE2D_DESC ssDesc = {};
            ssDesc.Width = width;
            ssDesc.Height = height;
            ssDesc.MipLevels = 1;
            ssDesc.ArraySize = 1;
            ssDesc.Format = hdrFmt;
            ssDesc.SampleDesc.Count = 4;
            ssDesc.SampleDesc.Quality = 0;
            ssDesc.Usage = D3D11_USAGE_DEFAULT;
            ssDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(m_device->CreateTexture2D(&ssDesc, nullptr, &m_ssaaTex)) && m_ssaaTex) {
                D3D11_RENDER_TARGET_VIEW_DESC rtvDesc = {};
                rtvDesc.Format = hdrFmt;
                rtvDesc.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2DMS;
                m_device->CreateRenderTargetView(m_ssaaTex, &rtvDesc, &m_ssaaRtv);

                D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc = {};
                srvDesc.Format = hdrFmt;
                srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DMS;
                m_device->CreateShaderResourceView(m_ssaaTex, &srvDesc, &m_ssaaSrv);
            }
        }

        // Single-sampled resolved HDR target + 6-mip R11G11B10_FLOAT bloom pyramid
        if (m_ssaaRtv) {
            D3D11_TEXTURE2D_DESC hd = {};
            hd.Width = width;
            hd.Height = height;
            hd.MipLevels = 1;
            hd.ArraySize = 1;
            hd.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
            hd.SampleDesc.Count = 1;
            hd.Usage = D3D11_USAGE_DEFAULT;
            hd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(m_device->CreateTexture2D(&hd, nullptr, &m_hdrResolvedTex)) && m_hdrResolvedTex) {
                m_device->CreateRenderTargetView(m_hdrResolvedTex, nullptr, &m_hdrResolvedRtv);
                m_device->CreateShaderResourceView(m_hdrResolvedTex, nullptr, &m_hdrResolvedSrv);
            }
            // Streamline DLAA output (requires UAV bind flag) & motion-vector target
            D3D11_TEXTURE2D_DESC ddOut = hd;
            ddOut.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_RENDER_TARGET;
            if (SUCCEEDED(m_device->CreateTexture2D(&ddOut, nullptr, &m_dlaaOutTex)) && m_dlaaOutTex) {
                m_device->CreateShaderResourceView(m_dlaaOutTex, nullptr, &m_dlaaOutSrv);
            }
            D3D11_TEXTURE2D_DESC mv = hd;
            mv.Format = DXGI_FORMAT_R16G16_FLOAT;
            mv.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(m_device->CreateTexture2D(&mv, nullptr, &m_dlaaMvecTex)) && m_dlaaMvecTex) {
                m_device->CreateRenderTargetView(m_dlaaMvecTex, nullptr, &m_dlaaMvecRtv);
            }
            // Single-sampled R32_FLOAT depth input for Streamline DLAA SRV binding
            D3D11_TEXTURE2D_DESC dp = hd;
            dp.Format = DXGI_FORMAT_R32_FLOAT;
            dp.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(m_device->CreateTexture2D(&dp, nullptr, &m_dlaaDepthTex)) && m_dlaaDepthTex) {
                m_device->CreateRenderTargetView(m_dlaaDepthTex, nullptr, &m_dlaaDepthRtv);
                m_device->CreateShaderResourceView(m_dlaaDepthTex, nullptr, &m_dlaaDepthSrv);
            }
            uint32_t bw = width / 2;
            uint32_t bh = height / 2;
            for (int m = 0; m < kBloomMips; ++m) {
                if (bw < 2) bw = 2;
                if (bh < 2) bh = 2;
                m_bloomW[m] = bw;
                m_bloomH[m] = bh;
                D3D11_TEXTURE2D_DESC bd = {};
                bd.Width = bw;
                bd.Height = bh;
                bd.MipLevels = 1;
                bd.ArraySize = 1;
                bd.Format = DXGI_FORMAT_R11G11B10_FLOAT;
                bd.SampleDesc.Count = 1;
                bd.Usage = D3D11_USAGE_DEFAULT;
                bd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
                if (SUCCEEDED(m_device->CreateTexture2D(&bd, nullptr, &m_bloomTex[m])) && m_bloomTex[m]) {
                    m_device->CreateRenderTargetView(m_bloomTex[m], nullptr, &m_bloomRtv[m]);
                    m_device->CreateShaderResourceView(m_bloomTex[m], nullptr, &m_bloomSrv[m]);
                }
                bw /= 2;
                bh /= 2;
            }
        }

        D3D11_TEXTURE2D_DESC depthDesc = {};
        depthDesc.Width = width;
        depthDesc.Height = height;
        depthDesc.MipLevels = 1;
        depthDesc.ArraySize = 1;
        depthDesc.Format = DXGI_FORMAT_R32_TYPELESS;
        depthDesc.SampleDesc.Count = m_ssaaRtv ? 4 : 1;
        depthDesc.SampleDesc.Quality = 0;
        depthDesc.Usage = D3D11_USAGE_DEFAULT;
        depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;

        hr = m_device->CreateTexture2D(&depthDesc, nullptr, &m_depthTex);
        if (SUCCEEDED(hr) && m_depthTex) {
            D3D11_DEPTH_STENCIL_VIEW_DESC dsvDesc = {};
            dsvDesc.Format = DXGI_FORMAT_D32_FLOAT;
            dsvDesc.ViewDimension = m_ssaaRtv ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
            m_device->CreateDepthStencilView(m_depthTex, &dsvDesc, &m_dsv);

            D3D11_SHADER_RESOURCE_VIEW_DESC dsrv = {};
            dsrv.Format = DXGI_FORMAT_R32_FLOAT;
            dsrv.ViewDimension = m_ssaaRtv ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
            dsrv.Texture2D.MostDetailedMip = 0;
            dsrv.Texture2D.MipLevels = 1;
            m_device->CreateShaderResourceView(m_depthTex, &dsrv, &m_depthMsSrv);
        }

        m_width = width;
        m_height = height;
        int bloomReady = 0;
        for (int m = 0; m < kBloomMips; ++m) {
            if (m_bloomRtv[m] && m_bloomSrv[m]) ++bloomReady;
        }
        fprintf(stderr,
                "[G2D] RenderTargets %ux%u: hdrFmt=%u m_ssaaRtv=%s SampleDesc.Count=%u m_dsvFmt=DXGI_FORMAT_D32_FLOAT(%u) m_dsvSamples=%u m_hdrResolvedRtv=%s bloomMips=%d/%d\n",
                width, height,
                static_cast<unsigned>(hdrFmt),
                m_ssaaRtv ? "OK" : "NULL",
                m_ssaaRtv ? 4u : 1u,
                static_cast<unsigned>(DXGI_FORMAT_D32_FLOAT),
                m_ssaaRtv ? 4u : 1u,
                m_hdrResolvedRtv ? "OK" : "NULL",
                bloomReady, kBloomMips);
        fflush(stderr);
        return 0;
    }

    IDXGIFactory1*          m_dxgiFactory  = nullptr;
    ID3D11Device*           m_device       = nullptr;
    ID3D11DeviceContext*    m_context      = nullptr;
    IDXGISwapChain*         m_swapChain    = nullptr;
    ID3D11RenderTargetView* m_rtv          = nullptr;
    ID3D11Texture2D*        m_ssaaTex      = nullptr;
    ID3D11RenderTargetView* m_ssaaRtv      = nullptr;
    ID3D11ShaderResourceView* m_ssaaSrv    = nullptr;
    ID3D11Texture2D*        m_depthTex     = nullptr;
    ID3D11DepthStencilView* m_dsv          = nullptr;
    static constexpr int kBloomMips = 6;
    ID3D11Texture2D*        m_hdrResolvedTex = nullptr;
    ID3D11RenderTargetView* m_hdrResolvedRtv = nullptr;
    ID3D11ShaderResourceView* m_hdrResolvedSrv = nullptr;
    ID3D11Texture2D*        m_dlaaOutTex     = nullptr;
    ID3D11ShaderResourceView* m_dlaaOutSrv   = nullptr;
    ID3D11Texture2D*        m_dlaaMvecTex    = nullptr;
    ID3D11RenderTargetView* m_dlaaMvecRtv    = nullptr;
    ID3D11Texture2D*        m_dlaaDepthTex   = nullptr;
    ID3D11RenderTargetView* m_dlaaDepthRtv   = nullptr;
    ID3D11ShaderResourceView* m_dlaaDepthSrv = nullptr;
    ID3D11ShaderResourceView* m_depthMsSrv   = nullptr;
    ID3D11PixelShader*      m_dlaaPrepPs     = nullptr;
    ID3D11Buffer*           m_dlaaPrepCb     = nullptr;
    uint32_t                m_dlaaFrameIdx   = 0;
    ID3D11Texture2D*        m_bloomTex[kBloomMips] = {};
    ID3D11RenderTargetView* m_bloomRtv[kBloomMips] = {};
    ID3D11ShaderResourceView* m_bloomSrv[kBloomMips] = {};
    uint32_t                m_bloomW[kBloomMips] = {};
    uint32_t                m_bloomH[kBloomMips] = {};
    ID3D11PixelShader*      m_bloomDownPs    = nullptr;
    ID3D11PixelShader*      m_bloomUpPs      = nullptr;
    ID3D11PixelShader*      m_compositePs    = nullptr;
    ID3D11BlendState*       m_bloomAddBlend  = nullptr;
    ID3D11VertexShader*     m_resolveVs    = nullptr;
    ID3D11PixelShader*      m_resolvePs    = nullptr;
    ID3D11Buffer*           m_resolveCb    = nullptr;
    ID3D11SamplerState*     m_resolveSamp  = nullptr;
    ID3D11VertexShader*     m_hudVs        = nullptr;
    ID3D11PixelShader*      m_hudPs        = nullptr;
    ID3D11InputLayout*      m_hudLayout    = nullptr;
    ID3D11Buffer*           m_hudVb        = nullptr;
    ID3D11DepthStencilState* m_hudDs       = nullptr;
    ID3D11BlendState*       m_hudBlend     = nullptr;
    ID3D11VertexShader*     m_panelTexVs   = nullptr;
    ID3D11PixelShader*      m_panelTexPs   = nullptr;
    ID3D11InputLayout*      m_panelTexLayout = nullptr;
    ID3D11Buffer*           m_panelTexVb   = nullptr;
    ID3D11Buffer*           m_panelTriVb   = nullptr;
    ID3D11SamplerState*     m_panelSamp    = nullptr;
    ID3D11RasterizerState*  m_panelRs      = nullptr;
    ID3D11ShaderResourceView* m_panelDaySrv = nullptr;
    ID3D11ShaderResourceView* m_panelNightSrv = nullptr;
    FSXGaugeTextureSet        m_gauges;
    HWND                    m_hwnd         = nullptr;
    uint32_t                m_width        = 0;
    uint32_t                m_height       = 0;
    D3D_FEATURE_LEVEL       m_featureLevel = D3D_FEATURE_LEVEL_11_0;
    bool                    m_initialized  = false;
    bool                    m_hudReady     = false;
    bool                    m_panelReady   = false;
    bool                    m_resolveReady = false;
    bool                    m_captureRequested = false;
    bool                    m_statsValid   = false;
    FSX_FrameStats          m_frameStats   = {};
    char                    m_bmpPath[MAX_PATH] = {};
    ID3D11Buffer*           m_overlayVb    = nullptr;
    ID3D11Buffer*           m_textVb       = nullptr;
    ID3D11ShaderResourceView* m_fontSrv    = nullptr;
    ID3D11SamplerState*     m_textSamp     = nullptr;
    ID3D11BlendState*       m_textBlend    = nullptr;
    ID3D11VertexShader*     m_textVs       = nullptr;
    ID3D11PixelShader*      m_textPs       = nullptr;
    ID3D11InputLayout*      m_textLayout   = nullptr;
    bool                    m_fontReady    = false;
    float                   m_fontAdvancePx = 16.0f;
    float                   m_fontPxHeight  = 28.0f;
    int                     m_fontCellW    = 32;
    int                     m_fontCellH    = 40;
    int                     m_fontAtlasW   = 512;
    int                     m_fontAtlasH   = 320;
};

CGraphicsDeviceD3D11* g_device = nullptr;
uint32_t              g_isD3D10PlusActive = 0;
int                   g_2dRendererReady = 0;

} // namespace

extern "C" {

void __cdecl G2D_Init(void) {
    if (!g_device) g_device = new CGraphicsDeviceD3D11();
    g_isD3D10PlusActive = (g_device->Init() == 0) ? 1 : 0;
}

void __cdecl G2D_Deinit(void) {
    g_hbao.shutdown();
    g_streamline.shutdown();
    g_2dRendererReady = 0;
    g_isD3D10PlusActive = 0;
    if (g_device) {
        g_device->Destroy(1);
        g_device = nullptr;
    }
}

uint32_t __cdecl G2D_IsD3D10Active(void) { return g_isD3D10PlusActive; }
void* __cdecl G2D_GetGraphicsDevice(void) { return g_device; }

int __cdecl G2D_2DRendererDraw(uint32_t p1, uint32_t p2, uint32_t p3, uint32_t p4) {
    (void)p1; (void)p2; (void)p3; (void)p4;
    return g_2dRendererReady ? 0 : -1;
}

void __cdecl G2D_2DRendererInit(void) { g_2dRendererReady = 1; }
void __cdecl G2D_2DRendererCreate(void) { g_2dRendererReady = 1; }

int __cdecl G2D_AttachWindow(HWND hwnd, uint32_t width, uint32_t height) {
    if (!g_device) G2D_Init();
    return g_device ? g_device->AttachWindow(hwnd, width, height) : -1;
}

int __cdecl G2D_BeginFrame(float r, float g, float b, float a) {
    return g_device ? g_device->BeginFrame(r, g, b, a) : -1;
}

int __cdecl G2D_Present(uint32_t syncInterval) {
    return g_device ? g_device->Present(syncInterval) : -1;
}

int __cdecl G2D_Resize(uint32_t width, uint32_t height) {
    return g_device ? g_device->Resize(width, height) : -1;
}

void* __cdecl G2D_GetD3D11Device(void) {
    return g_device ? g_device->GetD3D11Device() : nullptr;
}

void* __cdecl G2D_GetD3D11Context(void) {
    return g_device ? g_device->GetD3D11Context() : nullptr;
}

int __cdecl G2D_DrawHUD(float pitchDeg, float bankDeg, float iasKts, float altMeters, float headingDeg, float vsiFpm) {
    return g_device ? g_device->DrawHUD(pitchDeg, bankDeg, iasKts, altMeters, headingDeg, vsiFpm) : -1;
}

int __cdecl G2D_LoadCockpitPanel(const char* dayBmpPath, const char* nightBmpPath) {
    return g_device ? g_device->LoadCockpitPanel(dayBmpPath, nightBmpPath) : -1;
}

int __cdecl G2D_DrawCockpitPanel(const FSX_CockpitGaugeState* state) {
    return g_device ? g_device->DrawCockpitPanel(state) : -1;
}

int __cdecl G2D_MapClientToPanel(int clientX, int clientY, float* outX640, float* outY480) {
    return g_device ? g_device->MapClientToPanel(clientX, clientY, outX640, outY480) : 0;
}

int __cdecl G2D_DrawGpsMap(const FSX_GpsMapState* gps) {
    return g_device ? g_device->DrawGpsMap(gps) : -1;
}

int __cdecl G2D_HitTestGps(int clientX, int clientY, int pageMode, int* outAction, int* outItemIdx) {
    return g_device ? g_device->HitTestGps(clientX, clientY, pageMode, outAction, outItemIdx) : 0;
}

int __cdecl G2D_DrawAtcWindow(const FSX_AtcDisplayState* atc) {
    return g_device ? g_device->DrawAtcWindow(atc) : -1;
}

int __cdecl G2D_DrawFlightSetup(const FSX_LauncherState* ui) {
    return g_device ? g_device->DrawFlightSetup(ui) : -1;
}

int __cdecl G2D_HitTestFlightSetup(int clientX, int clientY, int* outAction) {
    return g_device ? g_device->HitTestFlightSetup(clientX, clientY, outAction) : 0;
}

int __cdecl G2D_RequestFrameCapture(void) {
    return g_device ? g_device->RequestFrameCapture() : -1;
}

int __cdecl G2D_GetFrameStats(FSX_FrameStats* outStats) {
    return g_device ? g_device->GetFrameStats(outStats) : -1;
}

int __cdecl G2D_RequestFrameBMP(const char* path) {
    return g_device ? g_device->RequestFrameBMP(path) : -1;
}

int __cdecl G2D_BlitBGRA(float x, float y, float w, float h, const void* px, int sw, int sh) {
    return g_device ? g_device->BlitBGRA(x, y, w, h, px, sw, sh) : -1;
}

int __cdecl G2D_DrawText(float px, float py, const char* text, float sizePx,
                         float r, float g, float b, float a) {
    return g_device ? g_device->DrawOverlayText(px, py, text, sizePx, r, g, b, a) : -1;
}

float __cdecl G2D_MeasureText(const char* text, float sizePx) {
    return g_device ? g_device->MeasureOverlayText(text, sizePx) : 0.0f;
}

int __cdecl G2D_DrawLine2D(float x0, float y0, float x1, float y1, float width,
                           float r, float g, float b, float a) {
    return g_device ? g_device->DrawLine2D(x0, y0, x1, y1, width, r, g, b, a) : -1;
}

int __cdecl G2D_DrawRect2D(float x, float y, float w, float h,
                           float r, float g, float b, float a) {
    return g_device ? g_device->DrawRect2D(x, y, w, h, r, g, b, a) : -1;
}

int __cdecl G2D_SetAntiAliasingMode(int mode) {
    auto want = (mode == 1) ? openfsx::rendering::AntiAliasingMode::Dlaa
                            : openfsx::rendering::AntiAliasingMode::Msaa4x;
    if (want == openfsx::rendering::AntiAliasingMode::Dlaa && g_device) {
        ID3D11Device* dev = static_cast<ID3D11Device*>(g_device->GetD3D11Device());
        if (dev && !g_streamline.isAvailable()) {
            g_streamline.init(dev, 1280, 720);
        }
        if (g_streamline.isAvailable()) {
            g_streamline.setMode(openfsx::rendering::AntiAliasingMode::Dlaa);
            fprintf(stderr, "[G2D] Anti-Aliasing mode: NVIDIA DLAA (Streamline DLSS Preset K)\n");
            fflush(stderr);
            return 1;
        }
        g_streamline.setMode(openfsx::rendering::AntiAliasingMode::Msaa4x);
        fprintf(stderr, "[G2D] Anti-Aliasing mode: MSAA 4x fallback (%s)\n", g_streamline.statusText());
        fflush(stderr);
        return 0;
    }
    g_streamline.setMode(openfsx::rendering::AntiAliasingMode::Msaa4x);
    fprintf(stderr, "[G2D] Anti-Aliasing mode: MSAA 4x (HDR + Karis)\n");
    fflush(stderr);
    return 0;
}

void __cdecl G2D_SetCameraMatrices(const float* viewToClip16, const float* clipToView16,
                                   const float* clipToPrevClip16, const float* prevClipToClip16,
                                   const float* camPos3, const float* camFwd3,
                                   const float* camRight3, const float* camUp3) {
    if (!viewToClip16 || !clipToView16 || !clipToPrevClip16 || !prevClipToClip16) return;
    memcpy(g_dlaaCam.viewToClip,     viewToClip16,     sizeof(g_dlaaCam.viewToClip));
    memcpy(g_dlaaCam.clipToView,     clipToView16,     sizeof(g_dlaaCam.clipToView));
    memcpy(g_dlaaCam.clipToPrevClip, clipToPrevClip16, sizeof(g_dlaaCam.clipToPrevClip));
    memcpy(g_dlaaCam.prevClipToClip, prevClipToClip16, sizeof(g_dlaaCam.prevClipToClip));
    if (camPos3)   memcpy(g_dlaaCam.camPos,   camPos3,   sizeof(g_dlaaCam.camPos));
    if (camFwd3)   memcpy(g_dlaaCam.camFwd,   camFwd3,   sizeof(g_dlaaCam.camFwd));
    if (camRight3) memcpy(g_dlaaCam.camRight, camRight3, sizeof(g_dlaaCam.camRight));
    if (camUp3)    memcpy(g_dlaaCam.camUp,    camUp3,    sizeof(g_dlaaCam.camUp));
    g_dlaaCam.valid = true;
}

int __cdecl G2D_SetHbaoEnabled(int enabled) {
    if (!enabled) {
        g_hbao.setEnabled(false);
        fprintf(stderr, "[G2D] HBAO+ disabled\n");
        fflush(stderr);
        return 0;
    }
    if (g_device && !g_hbao.isAvailable()) {
        ID3D11Device* dev = static_cast<ID3D11Device*>(g_device->GetD3D11Device());
        g_hbao.init(dev);
    }
    g_hbao.setEnabled(g_hbao.isAvailable());
    fprintf(stderr, "[G2D] HBAO+ %s (%s)\n", g_hbao.isAvailable() ? "ENABLED" : "UNAVAILABLE", g_hbao.statusText());
    fflush(stderr);
    return g_hbao.isAvailable() ? 1 : 0;
}

} // extern "C"
