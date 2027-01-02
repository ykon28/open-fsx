// Clean-room g3d.dll D3D11 3D perspective terrain mesh + fixed HUD reticle
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <DirectXMath.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include "fsx_gauge_res.h"
#include "fsx_acexml_gauge.h"
#include "fsx_autogen_spb.h"
#include "../src/rendering/fsx_lighting.h"
#include "../src/rendering/fsx_terrain_quadtree.h"

using namespace DirectX;

namespace {

struct VertexPosColor {
    float x, y, z;
    float r, g, b, a;
    float u, v;
    float w0, w1, w2, w3;
};

struct FrameConstants {
    XMFLOAT4X4 transform;
    XMFLOAT4   camPos;     // xyz = camera world pos, w = elapsedTimeSec
    XMFLOAT4   texFlags;   // x = useTex, y = blend4, z = alphaClip, w = mode (0=world,1=sky,2=cloud,3=hud)
    XMFLOAT4   sunDir;     // xyz = normalized sun dir, w = fogRange
    XMFLOAT4   fogColor;    // xyz = horizon fog color, w = fogStart
    XMFLOAT4   windParams;  // x = windDirRad, y = windSpeedKts, z = 0, w = 0
    XMFLOAT4   terrainRect; // x = baseX, y = baseZ, z = invSpan, w = hasWaterMask
    XMFLOAT4   waterOpt;    // x = specPow, y = specBoost, z = specBlend, w = whiteCapPow
    XMFLOAT4   waterUvScale;// layer 1, 2, 3, detail*5
    XMFLOAT4   waterRotDeg; // layer 1, 2, 3, detail rotation (deg)
    XMFLOAT4   waterBlend;  // layer 1, 2, 3, detail blend weight
    XMFLOAT4   waterWind;   // layer 1, 2, 3, detail wind weight
    XMFLOAT4   waterTimeX;  // layer 1, 2, 3, detail fTimeX
    XMFLOAT4   waterTimeY;  // layer 1, 2, 3, detail fTimeY
    XMFLOAT4X4 worldMat;
    XMFLOAT4   terrainRectInner; // x = innerBaseX, y = innerBaseZ, z = innerInvSpan, w = hasInnerWaterMask
};

const char* kCleanRoomHlsl1 = R"(
Texture2D    g_tex       : register(t0);
Texture2D    g_tex1      : register(t1);
Texture2D    g_tex2      : register(t2);
Texture2D    g_tex3      : register(t3);
Texture2D    g_waterTex  : register(t4);
Texture2D    g_waterTex2 : register(t5);
Texture2D    g_waterTex3 : register(t6);
Texture2D    g_waterDet  : register(t7);
Texture2D    g_waterCap  : register(t8);
Texture2D    g_waterMask : register(t9);
Texture2D    g_detailTex : register(t10);
Texture2D    g_lmTex     : register(t11);
Texture2D    g_waterRefl : register(t12);
struct DynamicLight {
    float3 positionWS;
    float  range;
    float3 directionWS;
    float  cosOuterCone;
    float3 color;
    float  intensity;
    float  cosInnerCone;
    uint   kind;
    uint   flags;
    uint   pad;
};
StructuredBuffer<DynamicLight> g_dynLights : register(t13);
Texture2DArray<float>          g_shadowCsm : register(t14);
Texture2D                      g_specTex   : register(t15);
Texture2D                      g_bumpTex   : register(t16);
Texture2D                      g_waterMaskInner : register(t17);
Texture2D                      g_cliffTex       : register(t18);
SamplerState g_samp          : register(s0);
SamplerState g_clampSamp     : register(s1);
SamplerState g_waterBumpSamp : register(s2);
SamplerComparisonState g_shadowCmpSamp : register(s3);
cbuffer LightingCB : register(b1) {
    matrix lightViewProj[3];
    float4 cascadeParams;  // x=split0(m), y=split1(m), z=1/shadowSize, w=shadowStrength
    float4 lightMeta;      // x=enabled(0/1), y=lightCount, z=bias0, w=bias1
    float4 cascadeParams2; // x=split2(m, autogen buildings & trees), y=bias2
};
cbuffer FrameConstants : register(b0) {
    matrix transform;
    float4 camPos;
    float4 texFlags;
    float4 sunDir;
    float4 fogColor;
    float4 windParams;
    float4 terrainRect;
    float4 waterOpt;
    float4 waterUvScale;
    float4 waterRotDeg;
    float4 waterBlend;
    float4 waterWind;
    float4 waterTimeX;
    float4 waterTimeY;
    matrix worldMat;
    float4 terrainRectInner;
};
struct VS_IN {
    float3 pos    : POSITION;
    float4 col    : COLOR;
    float2 uv     : TEXCOORD0;
    float4 blendW : TEXCOORD1;
};
struct PS_IN {
    float4 pos      : SV_POSITION;
    float4 col      : COLOR;
    float2 uv       : TEXCOORD0;
    float  fog      : TEXCOORD1;
    float4 blendW   : TEXCOORD2;
    float3 worldPos : TEXCOORD3;
    float4 clipPos  : TEXCOORD4;
};
PS_IN VS_Main(VS_IN input) {
    PS_IN output;
    output.pos = mul(float4(input.pos, 1.0f), transform);
    output.col = input.col;
    // Anti-shimmer minimum screen-space footprint for night light beacons (texFlags.w == 4.0)
    // Prevents distant runway/taxiway/PAPI sprites from dropping below 1px and strobing.
    if (texFlags.w > 3.5f && texFlags.w < 4.5f && output.pos.w > 1.0f) {
        float2 corner = (input.uv - 0.5f) * 2.0f;
        float distM = output.pos.w;
        float minPxFrac = 3.4f / 720.0f; // ~3.4 px minimum radius at 720p (rock-steady, zero pixel drop)
        float estWorldFrac = 0.45f / max(distM * 0.57735f, 0.5f);
        if (estWorldFrac < minPxFrac) {
            float ratio = saturate(estWorldFrac / minPxFrac);
            float2 expand = corner * (minPxFrac - estWorldFrac) * output.pos.w;
            output.pos.x += expand.x * (9.0f / 16.0f);
            output.pos.y += expand.y;
            output.col.a *= pow(ratio, 1.25f);
        }
    }
    output.clipPos = output.pos;
    output.uv  = input.uv;
    output.blendW = input.blendW;
    float3 wp = mul(float4(input.pos, 1.0f), worldMat).xyz;
    output.worldPos = wp;
    float d = length(wp - camPos.xyz);
    output.fog = (texFlags.w > 0.5f && texFlags.w < 3.5f) ? 0.0f : saturate((d - fogColor.w) / max(sunDir.w, 1000.0f));
    return output;
}
float hash31(float3 p) {
    p = frac(p * 0.1031f);
    p += dot(p, p.yzx + 33.33f);
    return frac((p.x + p.y) * p.z);
}
float noise3D(float3 p) {
    float3 i = floor(p);
    float3 f = frac(p);
    f = f * f * (3.0f - 2.0f * f);
    float n000 = hash31(i + float3(0,0,0));
    float n100 = hash31(i + float3(1,0,0));
    float n010 = hash31(i + float3(0,1,0));
    float n110 = hash31(i + float3(1,1,0));
    float n001 = hash31(i + float3(0,0,1));
    float n101 = hash31(i + float3(1,0,1));
    float n011 = hash31(i + float3(0,1,1));
    float n111 = hash31(i + float3(1,1,1));
    return lerp(
        lerp(lerp(n000, n100, f.x), lerp(n010, n110, f.x), f.y),
        lerp(lerp(n001, n101, f.x), lerp(n011, n111, f.x), f.y),
        f.z);
}
float cloudDensity(float3 pos, float coverage, float timeSec, float baseY, float thickY, float2 windVec) {
    float h = saturate((pos.y - baseY) / max(thickY, 200.0f));
    float isTall = saturate((thickY - 1400.0f) / 1400.0f);
    // Tall convective clouds ("Building Storms"): flatter condensation base + taller billowing tops
    float baseRamp = lerp(0.18f, 0.08f, isTall);
    float topRamp  = lerp(0.30f, 0.22f, isTall);
    float hShape = smoothstep(0.0f, baseRamp, h) * smoothstep(1.0f, topRamp, h);
    if (hShape < 0.01f) return 0.0f;
    float scale = lerp(0.00052f, 0.00040f, isTall);
    float3 p = pos * scale + float3(timeSec * windVec.x, 0.0f, timeSec * windVec.y);
    float macro = noise3D(p * 0.65f);
    float f = 0.52f * noise3D(p)
            + 0.31f * noise3D(p * 2.13f + float3(3.1f, 1.7f, 5.2f))
            + 0.17f * noise3D(p * 4.47f + float3(7.4f, 2.3f, 1.9f));
    f = lerp(f, f * 0.68f + macro * 0.38f, isTall);
    // Taper anvil/cauliflower domes slightly narrower with height while keeping clear blue gaps
    float covEff = saturate(coverage - isTall * 0.06f);
    float thresh = lerp(0.68f, 0.30f, covEff) + isTall * h * 0.16f;
    float d = saturate((f - thresh) / max(1.0f - thresh, 0.05f));
    return d * hShape;
}
float hash21(float2 p) {
    p = frac(p * float2(123.34f, 456.21f));
    p += dot(p, p + 45.32f);
    return frac(p.x * p.y);
}
float noise2D(float2 p) {
    float2 i = floor(p);
    float2 f = frac(p);
    f = f * f * (3.0f - 2.0f * f);
    float a = hash21(i);
    float b = hash21(i + float2(1.0f, 0.0f));
    float c = hash21(i + float2(0.0f, 1.0f));
    float d = hash21(i + float2(1.0f, 1.0f));
    return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
}
// Authentic FSX Water40.fx ComputeTextureCoordinates (gentle, realistic ocean swell drift)
float2 computeWaterBumpUV(float2 xz, float rotDeg, float uvScale, float sx, float sy, float t) {
    float waveDir = windParams.x + radians(rotDeg);
    float2 bmp = fmod(xz * (uvScale * 0.0004f), 256.0f);
    float2 sc = float2(sin(waveDir), cos(waveDir));
    float2 tb = bmp + (t * float2(sx, sy) * 0.0000047f);
    return float2(tb.x * sc.y - tb.y * sc.x, tb.x * sc.x + tb.y * sc.y);
}
)" R"(
float sampleCsmSlice(float3 wPos, uint idx) {
    float4 sc = mul(float4(wPos, 1.0f), lightViewProj[idx]);
    float3 pr = sc.xyz / max(sc.w, 1e-6f);
    float2 uv = float2(pr.x * 0.5f + 0.5f, -pr.y * 0.5f + 0.5f);
    if (uv.x < 0.0f || uv.x > 1.0f || uv.y < 0.0f || uv.y > 1.0f || pr.z < 0.0f || pr.z > 1.0f) return 1.0f;
    float bias = (idx == 0u) ? lightMeta.z : ((idx == 1u) ? lightMeta.w : cascadeParams2.y);
    float texel = cascadeParams.z;
    static const float2 kTap[9] = {
        float2(-0.75f, -0.50f), float2( 0.00f, -0.85f), float2( 0.75f, -0.50f),
        float2(-0.85f,  0.00f), float2( 0.00f,  0.00f), float2( 0.85f,  0.00f),
        float2(-0.75f,  0.50f), float2( 0.00f,  0.85f), float2( 0.75f,  0.50f)
    };
    float lit = 0.0f;
    float pcfSpread = (idx == 0u) ? 0.75f : 1.00f;
    [unroll]
    for (int i = 0; i < 9; ++i) {
        lit += g_shadowCsm.SampleCmpLevelZero(g_shadowCmpSamp, float3(uv + kTap[i] * texel * pcfSpread, (float)idx), pr.z - bias);
    }
    return lit / 9.0f;
}
float sampleCsmShadow(float3 wPos, float viewDist) {
    if (lightMeta.x < 0.5f) return 1.0f;
    float split0 = cascadeParams.x;
    float split1 = cascadeParams.y;
    float split2 = max(cascadeParams2.x, split1);
    if (viewDist > split2) return 1.0f;
    float lit = 1.0f;
    if (viewDist < split0) {
        lit = sampleCsmSlice(wPos, 0u);
        float blend0 = smoothstep(split0 * 0.82f, split0, viewDist);
        if (blend0 > 0.0f) lit = lerp(lit, sampleCsmSlice(wPos, 1u), blend0);
    } else if (viewDist < split1) {
        lit = sampleCsmSlice(wPos, 1u);
        float blend1 = smoothstep(split1 * 0.82f, split1, viewDist);
        if (blend1 > 0.0f) lit = lerp(lit, sampleCsmSlice(wPos, 2u), blend1);
    } else {
        lit = sampleCsmSlice(wPos, 2u);
    }
    // Smooth fade over outer 18% of farthest cascade so shadows never pop off abruptly
    float farFade = 1.0f - smoothstep(split2 * 0.82f, split2, viewDist);
    return lerp(1.0f, lit, cascadeParams.w * farFade);
}
float3 evalDynLights(float3 wPos) {
    if (lightMeta.x < 0.5f) return float3(0.0f, 0.0f, 0.0f);
    uint cnt = min((uint)lightMeta.y, 32u);
    float3 acc = float3(0.0f, 0.0f, 0.0f);
    [loop]
    for (uint i = 0u; i < cnt; ++i) {
        DynamicLight L = g_dynLights[i];
        float3 toL = L.positionWS - wPos;
        float dSq = dot(toL, toL);
        float rSq = L.range * L.range;
        if (dSq >= rSq || dSq < 1e-4f) continue;
        float d = sqrt(dSq);
        float ratio = d / L.range;
        float win = saturate(1.0f - ratio * ratio);
        float att = (L.kind == 1u)
            ? ((win * win) / (1.0f + 0.018f * dSq)) // Long smooth throw for landing/taxi spot cones
            : ((win * win) / (1.0f + 0.42f * dSq)); // Tight realistic falloff for nav/strobe/beacon points
        if (L.kind == 1u) {
            float cosT = dot(-(toL / d), normalize(L.directionWS));
            att *= smoothstep(L.cosOuterCone, L.cosInnerCone, cosT);
        }
        acc += L.color * (L.intensity * att);
    }
    return acc;
}
float4 PS_Main(PS_IN input) : SV_TARGET {
    float3 sun = normalize(sunDir.xyz);
    float3 wPos = input.worldPos;
    float3 viewVec = wPos - camPos.xyz;
    float  viewDist = max(length(viewVec), 0.001f);
    float3 viewDir = viewVec / viewDist;

    float dayFactor  = smoothstep(-0.12f, 0.25f, sun.y);
    float nightFactor = 1.0f - dayFactor;
    float duskFactor = saturate(1.0f - abs(sun.y - 0.02f) * 6.0f);

    if (texFlags.w > 7.5f) {
        // Authentic FSX SwarmCloud40.fx pixel shader (1:1 port)
        float4 cColor = input.col * g_tex.Sample(g_clampSamp, input.uv);
        if (cColor.a < 0.01f) discard;
        float3 col = cColor.rgb * lerp(float3(0.055f, 0.070f, 0.110f), float3(1.0f, 1.0f, 1.0f), dayFactor);
        col = lerp(col, fogColor.rgb, input.fog * 0.55f);
        return float4(col, cColor.a);
    }
    if (texFlags.w > 6.5f) {
        // Animated flowing river / stream water with soft feathered banks,
        // Fresnel sky reflection, and downstream flow ripples.
        float u = input.uv.x;
        float bankDist = min(u, 1.0f - u);
        float edgeAlpha = smoothstep(0.0f, 0.20f, bankDist);
        float centerMask = smoothstep(0.05f, 0.42f, bankDist);

        float t = camPos.w;
        float2 flowUV1 = float2(wPos.x * 0.045f, wPos.z * 0.045f) + float2(0.0f, -t * 0.14f);
        float2 flowUV2 = float2(wPos.x * 0.095f + 3.1f, wPos.z * 0.095f - 1.7f) + float2(t * 0.04f, -t * 0.22f);
        float n1 = noise2D(flowUV1);
        float n2 = noise2D(flowUV2);
        float ripple = (n1 * 0.6f + n2 * 0.4f) - 0.5f;

        // Perturbed upward water normal for subtle Fresnel & sun glint
        float3 wn = normalize(float3(ripple * 0.24f, 1.0f, (n2 - 0.5f) * 0.24f));
        float ndotv = saturate(dot(wn, -viewDir));
        float fresnel = 0.08f + 0.72f * pow(max(1.0f - ndotv, 0.0f), 3.5f);

        float3 skyZenith  = lerp(float3(0.02f, 0.03f, 0.06f), float3(0.18f, 0.36f, 0.64f), dayFactor);
        float3 skyHorizon = lerp(float3(0.05f, 0.06f, 0.09f), float3(0.60f, 0.72f, 0.85f), dayFactor);
        skyHorizon = lerp(skyHorizon, float3(0.90f, 0.58f, 0.38f), duskFactor * 0.45f);
        float3 reflDir = reflect(viewDir, wn);
        float3 skyRefl = lerp(skyHorizon, skyZenith, pow(max(saturate(reflDir.y), 1e-4f), 0.7f));

        float3 shallowCol = float3(0.16f, 0.30f, 0.32f) * lerp(0.14f, 1.0f, dayFactor);
        float3 deepCol    = float3(0.06f, 0.19f, 0.31f) * lerp(0.12f, 1.0f, dayFactor);
        float3 baseCol    = lerp(shallowCol, deepCol, centerMask);

        float3 halfV = normalize(sun - viewDir);
        float spec = pow(max(saturate(dot(wn, halfV)), 1e-4f), 90.0f) * dayFactor * 0.65f;
        float foam = smoothstep(0.24f, 0.38f, ripple) * (1.0f - centerMask * 0.5f) * 0.18f * dayFactor;

        float3 waterCol = lerp(baseCol, skyRefl, fresnel * 0.65f) + float3(1.0f, 0.96f, 0.88f) * spec + float3(0.75f, 0.84f, 0.90f) * foam;
        waterCol = lerp(waterCol, fogColor.rgb, input.fog);
        return float4(waterCol, edgeAlpha * (0.72f + 0.24f * centerMask));
    }
    if (texFlags.w > 5.5f) {
        // FSX RainA.bmp / SnowA.bmp scrolling precipitation cylinder
        float2 puv = float2(input.uv.x, input.uv.y - camPos.w * texFlags.y);
        float4 pcol = g_tex.Sample(g_samp, puv);
        float lum = dot(pcol.rgb, float3(0.30f, 0.59f, 0.11f));
        // Only draw crisp falling streaks/flakes (suppress milky RainA.bmp background haze)
        float a = smoothstep(0.28f, 0.85f, lum) * pcol.a * texFlags.z * input.col.a * input.blendW.x * 0.75f;
        if (a < 0.01f) discard;
        return float4(pcol.rgb * input.col.rgb, a);
    }
    if (texFlags.w > 4.5f) {
        // Crisp FSX bitmap cloud sprite (preserve 1024x1024 cauliflower alpha silhouette; only feather outer 6% border)
        float4 texCol = g_tex.Sample(g_clampSamp, input.uv);
        float2 d = (input.blendW.xy - float2(0.5f, 0.5f)) * 2.0f;
        float boxDist = max(abs(d.x), abs(d.y));
        float softMask = smoothstep(1.00f, 0.88f, boxDist);
        float a = saturate(texCol.a * softMask * input.col.a * (1.15f + nightFactor * 1.4f));
        if (a < 0.02f) discard;
        float3 col = texCol.rgb * input.col.rgb * lerp(float3(0.055f, 0.070f, 0.110f), float3(1.0f, 1.0f, 1.0f), dayFactor);
        col = lerp(col, fogColor.rgb, input.fog * 0.25f);
        return float4(col, a);
    }
    if (texFlags.w > 3.5f) {
        // Soft circular radial-glow lights (airport PAPI/edge/taxiway & aircraft nav/beacon lights)
        float2 ld = input.uv * 2.0f - 1.0f;
        float r2 = dot(ld, ld);
        float halo = exp(-r2 * 5.2f);
        if (halo < 0.025f) discard;
        float core = exp(-r2 * 22.0f);
        float3 lCol = lerp(input.col.rgb, float3(1.0f, 1.0f, 1.0f), core * 0.72f);
        float4 outL = float4(lCol, input.col.a * halo);
        return lerp(outL, float4(fogColor.rgb, outL.a), input.fog * 0.55f);
    }
    if (texFlags.w > 2.5f) {
        return input.col; // HUD
    }
    if (texFlags.w > 0.5f && texFlags.w < 1.5f) {
        // Sky dome: smooth day/dusk/night zenith-to-horizon gradient + sun disc/glow + stars
        float elev = saturate(viewDir.y);
        float3 zenithDay   = float3(0.11f, 0.30f, 0.68f);
        float3 zenithNight = float3(0.012f, 0.020f, 0.055f);
        float3 zenithCol   = lerp(zenithNight, zenithDay, dayFactor);
        float3 horizonCol  = fogColor.rgb;
        // Smooth zero-slope horizon transition (eliminates the sharp pow(elev, 0.55) crease at elev=0)
        float tSky = smoothstep(0.0f, 0.82f, elev);
        float3 skyGrad     = lerp(horizonCol, zenithCol, pow(tSky, 0.72f));
        if (texFlags.x > 0.5f && dayFactor > 0.05f) {
            float3 texSky = g_tex.Sample(g_samp, input.uv).rgb;
            // Fade sky texture in smoothly above horizon so elev=0 matches fogColor.rgb exactly (no hard horizon seam)
            skyGrad = lerp(skyGrad, texSky, 0.35f * dayFactor * smoothstep(0.0f, 0.16f, elev));
        }
        float sunCos = saturate(dot(viewDir, sun));
        float sunVis = smoothstep(-0.08f, 0.08f, sun.y) * (1.0f - texFlags.y);
        float sunGlow = (pow(sunCos, 12.0f) * 0.35f + pow(sunCos, 256.0f) * 1.4f) * sunVis;
        float3 sunCol = lerp(float3(1.0f, 0.55f, 0.25f), float3(1.0f, 0.92f, 0.76f), saturate(sun.y * 4.0f));
        skyGrad += sunCol * sunGlow;
        if (abs(texFlags.z) > 0.01f && elev > 0.03f && dayFactor > 0.05f) {
            // Crisp high-altitude feathery cirrus (fibratus/uncinus streaks + real FSX cirrus_*.bmp)
            float2 cPlanar = viewDir.xz / max(viewDir.y + 0.16f, 0.16f);
            float2 cDrift = float2(camPos.w * 0.0022f, camPos.w * 0.0008f);
            float wisp = 0.0f;
            float3 cirCol = lerp(float3(0.96f, 0.98f, 1.00f), float3(1.00f, 0.78f, 0.58f), duskFactor * 0.55f);
            // High-frequency directional filament detail so streaks stay fibrous & crisp (not dissolved)
            float2 fp = float2(cPlanar.x * 1.1f + cPlanar.y * 0.5f, cPlanar.y * 4.8f - cPlanar.x * 0.9f) + cDrift * 1.2f;
            float fWarp = noise2D(fp * 0.35f) * 0.95f;
            float filament = noise2D(fp * 1.6f + float2(fWarp, -fWarp * 0.3f)) * 0.60f
                           + noise2D(fp * 3.8f + float2(2.7f + fWarp, 5.1f)) * 0.40f;
            if (texFlags.z > 0.0f) {
                float2 cuv1 = cPlanar * 0.11f + cDrift;
                float2 cuv2 = float2(cPlanar.x * 0.19f + cPlanar.y * 0.07f, cPlanar.y * 0.24f - cPlanar.x * 0.08f) + cDrift * 0.7f;
                float4 ct1 = g_tex1.Sample(g_samp, cuv1);
                float4 ct2 = g_tex1.Sample(g_samp, cuv2);
                // Sweeping silky FSX cirrus veil with delicate ribbed wavelets across upper sky
                float a1 = smoothstep(0.02f, 0.34f, ct1.a);
                float a2 = smoothstep(0.04f, 0.42f, ct2.a) * 0.65f;
                float veilMask = smoothstep(0.18f, 0.70f, noise2D(cPlanar * 0.18f + cDrift * 0.3f));
                float ripples  = 0.72f + 0.28f * sin(cPlanar.x * 5.5f + cPlanar.y * 2.2f + fWarp * 3.0f);
                wisp = saturate((a1 + a2 * 0.6f) * (0.45f + 0.55f * veilMask) * ripples * (0.85f + 0.25f * filament));
                cirCol = lerp(float3(0.92f, 0.96f, 1.00f), float3(1.00f, 0.80f, 0.62f), duskFactor * 0.55f);
            } else {
                // Anisotropic domain-warped cirrus fibratus streaks (fallback when FSX BMP absent)
                float2 sp = float2(cPlanar.x * 0.65f + cPlanar.y * 0.35f, cPlanar.y * 3.4f - cPlanar.x * 0.65f) + cDrift;
                float warp1 = noise2D(sp * 0.42f) * 1.15f;
                float warp2 = noise2D(sp * 0.95f + float2(warp1, 2.3f)) * 0.45f;
                float s1 = noise2D(sp * 0.85f + float2(warp1 + warp2, -warp1 * 0.35f));
                float s2 = noise2D(sp * 2.40f + float2(3.7f + warp2, 1.9f + warp1));
                float s3 = noise2D(sp * 5.20f + float2(8.3f, 2.1f + warp2));
                float macro = smoothstep(0.38f, 0.78f, noise2D(cPlanar * 0.55f + cDrift));
                wisp = smoothstep(0.46f, 0.82f, s1 * 0.44f + s2 * 0.34f + s3 * 0.22f) * (0.35f + 0.65f * macro);
            }
            float cirFade = smoothstep(0.03f, 0.15f, elev);
            skyGrad = lerp(skyGrad, cirCol, saturate(wisp * cirFade * abs(texFlags.z) * dayFactor));
        }
        if (texFlags.y > 0.01f) {
            float3 ovcSky = lerp(horizonCol, horizonCol * 0.84f, pow(elev, 0.65f));
            skyGrad = lerp(skyGrad, ovcSky, saturate(texFlags.y));
        }
        if (nightFactor > 0.15f && elev > 0.05f) {
            // Anti-aliased stars (derivative-clamped minimum footprint stops flashing while panning)
            float3 starGrid = viewDir * 220.0f;
            float3 starCell = floor(starGrid);
            float sh = hash31(starCell);
            if (sh > 0.9945f) {
                float3 cellOff = frac(starGrid) - 0.5f;
                float dStar = length(cellOff);
                float fwStar = max(length(fwidth(starGrid)) * 0.75f, 0.14f);
                float starRad = max(0.16f, fwStar);
                float starDot = 1.0f - smoothstep(0.0f, starRad, dStar);
                float energy = saturate((0.16f / starRad) * (0.16f / starRad));
                float mag = 0.35f + ((sh - 0.9945f) / 0.0055f) * 0.60f;
                skyGrad += float3(0.86f, 0.91f, 1.0f) * nightFactor * smoothstep(0.05f, 0.25f, elev) * starDot * energy * mag;
            }
        }
        // Interleaved Gradient Noise (IGN) dithering filter to eliminate 8-bit sky gradient banding
        float ign = frac(52.9829189f * frac(dot(input.pos.xy, float2(0.06711056f, 0.00583715f))));
        float dither8 = (ign - 0.5f) * (1.5f / 255.0f);
        skyGrad = max(skyGrad + dither8, 0.0f);
        return float4(skyGrad, 1.0f);
    }
)";
const char* kCleanRoomHlsl2 = R"(
    if (texFlags.w > 1.5f && texFlags.w < 2.5f) {
        // Full 3D Raymarched Volumetric Clouds (FBM + Beer-Lambert self-shadow + HG scattering)
        float baseY  = (terrainRect.x > 100.0f) ? terrainRect.x : 1500.0f;
        float topY   = (terrainRect.y > baseY + 200.0f) ? terrainRect.y : (baseY + 1100.0f);
        float thickY = topY - baseY;
        float wSpd   = max(windParams.y, 4.0f) * 0.0005f;
        float2 windVec = float2(sin(windParams.x), cos(windParams.x)) * wSpd;

        float t0 = (baseY - camPos.y) / (abs(viewDir.y) > 1e-4f ? viewDir.y : 1e-4f);
        float t1 = (topY  - camPos.y) / (abs(viewDir.y) > 1e-4f ? viewDir.y : 1e-4f);
        float tEnter = max(0.0f, min(t0, t1));
        float tExit  = min(38000.0f, max(t0, t1));
        if (camPos.y >= baseY && camPos.y <= topY) {
            tEnter = 0.0f;
            tExit  = (viewDir.y > 0.0f) ? min(38000.0f, t1) : min(38000.0f, t0);
            if (tExit <= 0.0f) tExit = 38000.0f;
        }
        if (tExit <= tEnter + 10.0f) discard;

        const int kSteps = 20;
        float marchLen = min(tExit - tEnter, 9000.0f);
        float stepLen = marchLen / (float)kSteps;
        float dither = frac(sin(dot(input.pos.xy, float2(12.9898f, 78.233f))) * 43758.5453f);
        float tCur = tEnter + dither * stepLen;

        float coverage = saturate(texFlags.x);
        float stormDark = saturate((coverage - 0.65f) / 0.30f);
        float cosTheta = dot(viewDir, sun);
        float g = 0.45f;
        float hg = (1.0f - g * g) / (4.0f * 3.14159265f * pow(max(1.0f + g * g - 2.0f * g * cosTheta, 0.05f), 1.5f));
        float phase = 0.75f + hg * 1.8f;

        float3 accumCol = float3(0.0f, 0.0f, 0.0f);
        float transmittance = 1.0f;
        float isTall = saturate((thickY - 1400.0f) / 1400.0f);
        float3 slateBase  = float3(0.60f, 0.66f, 0.76f);
        float3 ambDay     = lerp(lerp(float3(0.45f, 0.54f, 0.68f), slateBase, isTall * 0.75f), fogColor.rgb, 0.30f) * (1.0f - stormDark * 0.42f);
        float3 ambientCol = lerp(float3(0.03f, 0.04f, 0.07f), ambDay, dayFactor);
        float3 sunLitBase = lerp(float3(0.95f, 0.58f, 0.35f), float3(1.00f, 0.99f, 0.97f), 1.0f - duskFactor * 0.75f) * (1.0f - stormDark * 0.35f);
        float3 sunLitCol  = lerp(float3(0.06f, 0.08f, 0.12f), sunLitBase * (0.94f + 0.22f * saturate(sun.y)), dayFactor);

        [loop]
        for (int s = 0; s < kSteps; ++s) {
            if (transmittance < 0.02f) break;
            float3 samplePos = camPos.xyz + viewDir * tCur;
            float dens = cloudDensity(samplePos, coverage, camPos.w, baseY, thickY, windVec);
            if (dens > 0.004f) {
                float dShadow = cloudDensity(samplePos + sun * 220.0f, coverage, camPos.w, baseY, thickY, windVec) * 0.65f
                              + cloudDensity(samplePos + sun * 520.0f, coverage, camPos.w, baseY, thickY, windVec) * 0.35f;
                float lightT = exp(-dShadow * 2.4f);
                float hFrac = saturate((samplePos.y - baseY) / max(thickY, 200.0f));
                float3 stepCol = lerp(ambientCol, sunLitCol * phase, saturate(lightT * (0.45f + 0.55f * hFrac)));
                float stepAlpha = 1.0f - exp(-dens * stepLen * (0.0032f + nightFactor * 0.0032f));
                accumCol += transmittance * stepCol * stepAlpha;
                transmittance *= (1.0f - stepAlpha);
            }
            tCur += stepLen;
        }
        float cloudAlpha = saturate((1.0f - transmittance) * (1.0f + nightFactor * 0.95f));
        if (cloudAlpha < 0.01f) discard;
        float distFade = 1.0f - saturate((tEnter - 20000.0f) / 18000.0f);
        float3 finalCol = lerp(fogColor.rgb, accumCol / max(cloudAlpha, 0.001f), distFade);
        return float4(finalCol, cloudAlpha * distFade);
    }

    if (terrainRect.w < -0.5f && wPos.y < 3.5f) discard;
    float blueDom = (texFlags.y < -0.5f) ? -1.0f : min(input.col.b - input.col.g * 1.12f, input.col.b - input.col.r * 1.45f);
    bool hasSdfMask = (terrainRect.w > 0.5f && texFlags.y >= -0.5f);
    float shoreDistM = -300.0f;
    float vecMaskVal = 0.0f;
    float innerWmWeight = 0.0f;
    float2 innerMaskUV = float2(0.0f, 0.0f);
    if (hasSdfMask) {
        float2 maskUV = (input.worldPos.xz - terrainRect.xy) * terrainRect.z;
        float2 wmRG = g_waterMask.Sample(g_clampSamp, maskUV).rg;
        if (terrainRectInner.w > 0.5f) {
            innerMaskUV = (input.worldPos.xz - terrainRectInner.xy) * terrainRectInner.z;
            float2 wmInnerRG = g_waterMaskInner.Sample(g_clampSamp, innerMaskUV).rg;
            float edgeD = min(min(innerMaskUV.x, 1.0f - innerMaskUV.x), min(innerMaskUV.y, 1.0f - innerMaskUV.y));
            innerWmWeight = smoothstep(0.02f, 0.10f, edgeD);
            wmRG = lerp(wmRG, wmInnerRG, innerWmWeight);
        }
        vecMaskVal = wmRG.r;
        // Signed distance in [-1, +1] mapped to [-300 m, +300 m] (0 = exact shoreline)
        blueDom = (wmRG.g - 0.5f) * 2.0f;
        shoreDistM = blueDom * 300.0f;
    }
    float shoreZone = (texFlags.y < -0.5f) ? 0.0f : saturate(1.0f - abs(blueDom) * 2.5f);
    if (hasSdfMask) {
        shoreZone *= 1.0f - smoothstep(2.5f, 9.0f, input.worldPos.y);
    }
    // Very subtle shoreline micro-organic perturbation (fades out early to prevent distant sparkle)
    float noiseFade = 1.0f - smoothstep(800.0f, 3200.0f, viewDist);
    float cNoise = ((noise2D(input.worldPos.xz * 0.012f) - 0.5f) * 0.035f
                  + (noise2D(input.worldPos.xz * 0.036f) - 0.5f) * 0.012f) * noiseFade;
    float bluePerturbed = blueDom + cNoise * shoreZone;
    // Near shore (< 1-3.5 km): crisp SDF contour with screen-space AA.
    // Distant shore (> 3.5 km): blend directly to hardware-mipmapped 16x-aniso wmRG.r
    // so smoothstep NEVER re-sharpens distant mipmaps into a shimmering binary edge!
    float distShoreSmooth = smoothstep(800.0f, 3500.0f, viewDist);
    float minAa = hasSdfMask ? lerp(0.025f, 0.14f, distShoreSmooth) : lerp(0.055f, 0.12f, distShoreSmooth);
    float aaWidth = max(fwidth(bluePerturbed) * 2.8f, minAa);
    float sdfMask = smoothstep(-aaWidth, aaWidth, bluePerturbed);
    float waterMask = (texFlags.y < -0.5f) ? 0.0f : (hasSdfMask ? lerp(sdfMask, vecMaskVal, distShoreSmooth) : sdfMask);
    if (hasSdfMask) {
        // Keep sea water off steep coastal cliffs; soften slope mask at distance so
        // coarse 550m triangles never flicker at the waterline of far-off islands.
        float distY0 = lerp(3.5f, 1.0f, distShoreSmooth);
        float distY1 = lerp(11.5f, 18.0f, distShoreSmooth);
        waterMask *= 1.0f - smoothstep(distY0, distY1, input.worldPos.y);
    }

    float4 texCol = float4(1.0f, 1.0f, 1.0f, 1.0f);
)";

const char* kCleanRoomHlsl3 = R"(
    bool isPhotorealDraw = (windParams.z < -1.5f);
    bool isTerrainDraw = (hasSdfMask || windParams.z < -0.5f);
    float3 dpdxT = ddx(wPos);
    float3 dpdyT = ddy(wPos);
    float detG = g_detailTex.Sample(g_samp, wPos.xz * 0.048f).g;
    if (texFlags.x > 0.5f && waterMask < 0.999f) {
        if (texFlags.y > 0.5f) {
            float4 t0 = g_tex.Sample(g_samp, input.uv);
            float4 t1 = g_tex1.Sample(g_samp, input.uv);
            float4 t2 = g_tex2.Sample(g_samp, input.uv);
            float4 t3 = g_tex3.Sample(g_samp, input.uv);
            // Organic domain-warped + height/luminance-aware 4-corner landclass blending
            // breaks linear tile boundaries into natural vegetation/soil patches.
            float warp1 = (noise2D(wPos.xz * 0.0014f) - 0.5f) * 0.24f;
            float warp2 = (noise2D(wPos.xz * 0.0042f + float2(11.3f, 5.7f)) - 0.5f) * 0.12f;
            float warp  = warp1 + warp2;
            float4 lum = float4(
                dot(t0.rgb, float3(0.30f, 0.59f, 0.11f)),
                dot(t1.rgb, float3(0.30f, 0.59f, 0.11f)),
                dot(t2.rgb, float3(0.30f, 0.59f, 0.11f)),
                dot(t3.rgb, float3(0.30f, 0.59f, 0.11f)));
            float4 w = input.blendW;
            w += float4(warp, -warp * 0.45f, -warp * 0.55f, warp * 0.35f) * step(0.001f, w);
            float4 h = (w + lum * 0.22f);
            float maxH = max(max(h.x, h.y), max(h.z, h.w)) - 0.28f;
            w = max(h - maxH, 0.0f) * step(0.001f, input.blendW);
            float wsum = max(w.x + w.y + w.z + w.w, 0.0001f);
            w /= wsum;
            texCol = t0 * w.x + t1 * w.y + t2 * w.z + t3 * w.w;
        } else if (isPhotorealDraw) {
            // Clamp sampler removes wrapping edge seams between adjacent QMID photoreal tiles
            texCol = g_tex.Sample(g_clampSamp, input.uv);
        } else {
            texCol = g_tex.Sample(g_samp, input.uv);
        }
        if (isTerrainDraw) {
            // Subtle macro anti-tiling variation across generic landclass (skip on real aerial photos)
            if (!isPhotorealDraw) {
                float macroN = noise2D(wPos.xz * 0.00055f) * 0.65f + noise2D(wPos.xz * 0.0018f + float2(3.7f, 8.1f)) * 0.35f;
                float macroFade = 1.0f - smoothstep(18000.0f, 45000.0f, viewDist);
                texCol.rgb *= lerp(1.0f, 0.92f + macroN * 0.16f, macroFade);
            }

            // Real FSX detail1.bmp (t10) micro-detail overlay for crisp low-altitude ground/grass/rock relief
            float detFade = 1.0f - smoothstep(450.0f, 2400.0f, viewDist);
            if (detFade > 0.005f) {
                float detStrength = isPhotorealDraw ? 0.22f : 0.58f;
                float detMul = lerp(1.0f, saturate(detG * 1.65f + 0.175f), detFade * detStrength);
                texCol.rgb *= detMul;
            }
            // Match baked-sun aerial imagery contrast/exposure to original FSX (prevents blown-out lakebeds/aprons)
            if (isPhotorealDraw) {
                texCol.rgb = pow(max(texCol.rgb, 0.0f), 1.08f);
            }

            // Real FSX lclookup.bgl slope/rock cliff blending (t18) for generic landclass mountains
            if (!isPhotorealDraw) {
                float3 geoN = cross(dpdxT, dpdyT);
                float geoLen = length(geoN);
                float slope = (geoLen > 1e-6f) ? (1.0f - abs(geoN.y) / geoLen) : 0.0f;
                float cliffBlend = smoothstep(0.09f, 0.30f, slope) * smoothstep(2.0f, 12.0f, wPos.y);
                if (cliffBlend > 0.01f) {
                    float3 cNear = g_cliffTex.Sample(g_samp, wPos.xz * 0.0028f).rgb;
                    float3 cFar  = g_cliffTex.Sample(g_samp, wPos.xz * 0.00095f + float2(0.37f, 0.61f)).rgb;
                    float3 cliffCol = lerp(cNear, cFar, 0.35f);
                    cliffCol *= lerp(1.0f, saturate(detG * 1.8f + 0.1f), detFade * 0.72f);
                    float cliffFade = 1.0f - smoothstep(14000.0f, 38000.0f, viewDist);
                    texCol.rgb = lerp(texCol.rgb, cliffCol, cliffBlend * lerp(0.50f, 0.90f, cliffFade));
                }
            }
        }
    }
    float sunFactor = isPhotorealDraw ? lerp(0.14f, 0.90f, dayFactor) : lerp(0.14f, 1.08f, dayFactor);
    bool isBacklitGauge = (texFlags.z < -0.5f);
    float shadowFactor = (!isBacklitGauge && waterMask < 0.999f && texFlags.w < 0.5f && terrainRect.w >= -0.5f)
        ? sampleCsmShadow(wPos, viewDist)
        : 1.0f;
    float ambientTerm = isPhotorealDraw ? lerp(0.14f, 0.46f, dayFactor) : lerp(0.14f, 0.52f, dayFactor);
    float litShade = isBacklitGauge ? 1.0f : (ambientTerm + (sunFactor - ambientTerm) * lerp(1.0f, shadowFactor, dayFactor));
    float4 litCol = float4(input.col.rgb * texCol.rgb * litShade, input.col.a * texCol.a);
    if (!isBacklitGauge && texFlags.w < 0.5f && waterMask < 0.999f) {
        litCol.rgb += texCol.rgb * evalDynLights(wPos) * (0.28f + 0.72f * nightFactor);
    }
    float3 dpxW = ddx(wPos);
    float3 dpyW = ddy(wPos);
    if (texFlags.w < -1.5f) {
        // Exterior aircraft specular & bump/normal-map relief (t15 = *_spec.dds, t16 = *_bump.dds)
        float3 V = normalize(camPos.xyz - wPos);
        float3 N = normalize(cross(dpxW, dpyW) + 1e-6f);
        if (dot(N, V) < 0.0f) N = -N;
        float4 bumpS = g_bumpTex.SampleLevel(g_samp, input.uv, 0);
        // Handle both standard tangent-space RGB and FSX DXT5nm (A=X, G=Y) normal maps smoothly
        float nx = (bumpS.r > 0.01f && bumpS.a > 0.98f) ? (bumpS.r * 2.0f - 1.0f) : (bumpS.a * 2.0f - 1.0f);
        float ny = bumpS.g * 2.0f - 1.0f;
        float3 T = normalize(dpxW + 1e-6f);
        float3 B = normalize(cross(N, T) + 1e-6f);
        float3 Nb = normalize(N + (T * nx + B * ny) * 0.22f);
        float3 sDir = normalize(sunDir.xyz);
        float3 H = normalize(sDir + V);
        float ndl = saturate(dot(Nb, sDir));
        float3 specCol = g_specTex.SampleLevel(g_samp, input.uv, 0).rgb;
        float specPow = pow(max(dot(Nb, H), 0.0f), 32.0f);
        litCol.rgb *= lerp(0.88f, 1.08f, ndl);
        litCol.rgb += specCol * specPow * dayFactor * 0.55f * shadowFactor;
    }
    if (texFlags.z > 1.5f) {
        // Exterior aircraft cabin/canopy glass: Schlick Fresnel + sky/ground environment reflection + sun glint
        // (NEVER bound during VC pass so interior windshield remains completely untouched)
        float3 V = normalize(camPos.xyz - wPos);
        float3 N = normalize(cross(dpxW, dpyW) + 1e-6f);
        if (dot(N, V) < 0.0f) N = -N;
        float ndv = saturate(dot(N, V));
        float fresnel = 0.10f + 0.90f * pow(1.0f - ndv, 4.0f);
        float3 R = reflect(-V, N);
        float3 sDir = normalize(sunDir.xyz);
        float3 skyRefl = lerp(float3(0.32f, 0.30f, 0.27f),
                              lerp(float3(0.62f, 0.78f, 0.95f), float3(0.18f, 0.42f, 0.82f), saturate(R.y * 1.6f)),
                              saturate(R.y * 3.0f + 0.15f)) * lerp(0.18f, 1.05f, dayFactor);
        float sunSpec = pow(max(dot(R, sDir), 0.0f), 64.0f) * dayFactor * 1.25f;
        float3 glassTint = float3(0.14f, 0.22f, 0.30f) * ambientTerm;
        litCol.rgb = lerp(glassTint, skyRefl, fresnel) + float3(1.0f, 0.97f, 0.90f) * sunSpec;
        litCol.a = saturate(0.20f + fresnel * 0.56f + sunSpec * 0.45f);
    } else if (texFlags.z > 0.5f) {
        // Soft coverage ramp for MSAA 4x Alpha-to-Coverage (prevents hard-clipping edge samples)
        litCol.a = saturate((litCol.a - 0.15f) / 0.55f);
        clip(litCol.a - 0.02f);
    }
    if (windParams.z > 0.5f && nightFactor > 0.05f) {
        // Anti-aliased warm night-lit windows on buildings & autogen houses (prevents sub-pixel shimmering)
        float uW = (wPos.x + wPos.z) * 0.28f;
        float vW = wPos.y * 0.36f;
        float wy = frac(vW);
        float wx = frac(uW);
        float winCell = hash21(floor(float2(uW, vW)));
        if (winCell > 0.48f) {
            float fwX = fwidth(uW);
            float fwY = fwidth(vW);
            float fwMax = max(fwX, fwY);
            float edgeX = max(min(fwX, 0.45f), 0.04f);
            float edgeY = max(min(fwY, 0.45f), 0.04f);
            float maskX = smoothstep(0.25f - edgeX, 0.25f + edgeX, wx) * (1.0f - smoothstep(0.75f - edgeX, 0.75f + edgeX, wx));
            float maskY = smoothstep(0.28f - edgeY, 0.28f + edgeY, wy) * (1.0f - smoothstep(0.72f - edgeY, 0.72f + edgeY, wy));
            // Smoothly fade procedural windows to zero before they become sub-pixel and strobe
            float aaFilter = 1.0f - smoothstep(0.10f, 0.38f, fwMax);
            float distFade = 1.0f - smoothstep(700.0f, 2400.0f, viewDist);
            float winGlow = maskX * maskY * aaFilter * distFade;
            litCol.rgb += float3(1.0f, 0.80f, 0.42f) * nightFactor * 0.85f * winGlow;
        }
    }
    if (windParams.w > 0.5f && nightFactor > 0.05f) {
        float3 lmCol = isPhotorealDraw ? g_lmTex.Sample(g_clampSamp, input.uv).rgb : g_lmTex.Sample(g_samp, input.uv).rgb;
        litCol.rgb += lmCol * nightFactor * 1.15f;
    }
    if (waterMask < 0.999f && shoreZone > 0.01f && hasSdfMask && viewDist < 4000.0f) {
        // Natural beach sand / wet shore edge derived from signed distance (0 .. -55 m)
        // Soften beach sand on steep coastal cliffs so limestone slopes meet the sea cleanly.
        float3 dpdxS = ddx(wPos);
        float3 dpdyS = ddy(wPos);
        float3 geoNS = cross(dpdxS, dpdyS);
        float geoLenS = length(geoNS);
        float shoreSlope = (geoLenS > 1e-6f) ? (1.0f - abs(geoNS.y) / geoLenS) : 0.0f;
        float flatShore = 1.0f - smoothstep(0.08f, 0.24f, shoreSlope);
        float beachFade = 1.0f - smoothstep(1000.0f, 4000.0f, viewDist);
        float beachVar  = (noise2D(wPos.xz * 0.009f) - 0.5f) * 18.0f;
        float beachMask = (1.0f - smoothstep(-58.0f + beachVar, -4.0f, -shoreDistM)) * (1.0f - waterMask) * beachFade * flatShore;
        float wetBand   = (1.0f - smoothstep(-16.0f, 0.0f, -shoreDistM)) * (1.0f - waterMask);
        float sandGrain = lerp(1.0f, saturate(detG * 1.55f + 0.22f), (1.0f - smoothstep(300.0f, 1600.0f, viewDist)) * 0.55f);
        float3 drySand  = float3(0.76f, 0.70f, 0.54f) * sunFactor * sandGrain;
        float3 wetSand  = float3(0.46f, 0.42f, 0.34f) * sunFactor * sandGrain;
        litCol.rgb = lerp(litCol.rgb, lerp(drySand, wetSand, wetBand), beachMask * 0.78f);
    }

    if (waterMask > 0.001f) {
)" R"(
        // Authentic FSX Water40.fx 4-layer animated normal map + whitecaps + Fresnel + sun/moon specular
        float t = camPos.w;
        float windFactor = 0.85f + sqrt(max(windParams.y, 0.0f) / 32.0f) * 0.2f;
        float2 uv1 = computeWaterBumpUV(input.worldPos.xz, waterRotDeg.x, waterUvScale.x, waterTimeX.x, waterTimeY.x, t);
        float2 uv2 = computeWaterBumpUV(input.worldPos.xz, waterRotDeg.y, waterUvScale.y, waterTimeX.y, waterTimeY.y, t);
        float2 uv3 = computeWaterBumpUV(input.worldPos.xz, waterRotDeg.z, waterUvScale.z, waterTimeX.z, waterTimeY.z, t);
        float2 uvD = computeWaterBumpUV(input.worldPos.xz, waterRotDeg.w, waterUvScale.w, waterTimeX.w, waterTimeY.w, t);

        float b1w = waterBlend.x * windFactor * waterWind.x * 0.52f;
        float b2w = waterBlend.y * windFactor * waterWind.y * 0.52f;
        float b3w = waterBlend.z * windFactor * waterWind.z * 0.52f;
        float bDw = waterBlend.w * windFactor * waterWind.w * 0.45f;

        float DetailBumpBlend = pow(saturate(1.0f - viewDist / 750.0f), 1.6f);
        float crashFactor = 0.0f;
        float3 Bump = float3(0.0f, 0.0f, 0.55f);

        float3 bDet = normalize(g_waterDet.Sample(g_waterBumpSamp, uvD).xyz * 2.0f - 1.0f) * bDw;

        float3 tmp1 = normalize(g_waterTex.Sample(g_waterBumpSamp, uv1).xyz * 2.0f - 1.0f);
        crashFactor += b1w * (1.0f - abs(dot(tmp1, Bump)));
        Bump = normalize(Bump + b1w * tmp1);

        float3 tmp2 = b2w * normalize(g_waterTex2.Sample(g_waterBumpSamp, uv2).xyz * 2.0f - 1.0f);
        crashFactor += b2w * (1.0f - abs(dot(tmp2, Bump)));
        Bump = normalize(Bump + tmp2);

        float3 tmp3 = b3w * normalize(g_waterTex3.Sample(g_waterBumpSamp, uv3).xyz * 2.0f - 1.0f);
        crashFactor += b3w * (1.0f - abs(dot(tmp3, Bump)));
        Bump = normalize(Bump + tmp3);

        Bump = normalize(float3(Bump.xy + DetailBumpBlend * bDet.xy, Bump.z));

        // Strong smooth distance attenuation eliminates shimmering across the distant sea
        float waveDistAtten = 1.0f - smoothstep(800.0f, 4200.0f, viewDist);
        float normScale = 0.04f + 0.56f * waveDistAtten;
        float3 vSurfaceNorm = normalize(float3(Bump.x * normScale, Bump.z, Bump.y * normScale));

        // Refract waves near the coast so swells & ripples naturally turn and roll toward the shoreline
        if (hasSdfMask && shoreDistM < 300.0f && waveDistAtten > 0.01f) {
            const float eps = 1.0f / 2048.0f;
            float gL, gR, gD, gU;
            if (innerWmWeight > 0.5f) {
                gL = g_waterMaskInner.SampleLevel(g_clampSamp, innerMaskUV - float2(eps, 0.0f), 1.0f).g;
                gR = g_waterMaskInner.SampleLevel(g_clampSamp, innerMaskUV + float2(eps, 0.0f), 1.0f).g;
                gD = g_waterMaskInner.SampleLevel(g_clampSamp, innerMaskUV - float2(0.0f, eps), 1.0f).g;
                gU = g_waterMaskInner.SampleLevel(g_clampSamp, innerMaskUV + float2(0.0f, eps), 1.0f).g;
            } else {
                float2 muv = (input.worldPos.xz - terrainRect.xy) * terrainRect.z;
                gL = g_waterMask.SampleLevel(g_clampSamp, muv - float2(eps, 0.0f), 1.0f).g;
                gR = g_waterMask.SampleLevel(g_clampSamp, muv + float2(eps, 0.0f), 1.0f).g;
                gD = g_waterMask.SampleLevel(g_clampSamp, muv - float2(0.0f, eps), 1.0f).g;
                gU = g_waterMask.SampleLevel(g_clampSamp, muv + float2(0.0f, eps), 1.0f).g;
            }
            // g decreases from ocean (1) -> shore (0.5) -> land (0), so -grad points toward the coast
            float2 shoreGrad = float2(gL - gR, gD - gU);
            float gLen = length(shoreGrad);
            if (gLen > 0.002f) {
                float2 shoreDir = shoreGrad / gLen;
                float coastalBlend = (1.0f - smoothstep(20.0f, 260.0f, shoreDistM)) * waveDistAtten;
                // Gentle inward-traveling swell phase (increasing t moves crests toward decreasing shoreDistM)
                float swellPhase = shoreDistM * 0.14f + t * 0.0023f;
                float swellSlope = cos(swellPhase) * 0.18f * coastalBlend;
                float3 coastalNorm = normalize(float3(shoreDir.x * swellSlope, 1.0f, shoreDir.y * swellSlope));
                vSurfaceNorm = normalize(lerp(vSurfaceNorm, coastalNorm, coastalBlend * 0.60f));
            }
        }

        // Use flat sea-level Y for water view vector so sloped coastal triangles never show seams
        float3 waterViewDir = normalize(float3(wPos.x, 0.0f, wPos.z) - camPos.xyz);

        // FSX Water40.fx whitecaps from colliding wave layers (txBump[4] = OceanHeight20FieldLayer5.dds)
        float wcRaw = pow(max(waterOpt.w * (crashFactor * 0.85f), 0.0f), 14.0f);
        crashFactor = saturate((0.6f + windParams.y / 32.0f) * wcRaw) * waveDistAtten;
        float3 whiteCap = g_waterCap.Sample(g_samp, uv1 * 3.0f).rgb;

        float lightFactor_sun = saturate(dot(sun, vSurfaceNorm));
        float3 vHN = normalize(sun - waterViewDir);
        float specBase = saturate(dot(vSurfaceNorm, vHN));
        float specPow  = lerp(32.0f, max(waterOpt.x, 8.0f), waveDistAtten);
        float specSharp = pow(max(waterOpt.y * specBase, 0.0f), specPow);
        float specBroad = pow(specBase, 14.0f) * 0.22f;
        float specularFactor = waterOpt.z * (0.65f * specSharp + specBroad) * dayFactor * (0.18f + 0.82f * waveDistAtten);

        // Authentic FSX Water20/40 subtle Fresnel (preserves rich turquoise/azure sea color
        // while letting clouds & distant land reflect softly across the ripples).
        float ndotv = saturate(dot(-waterViewDir, vSurfaceNorm));
        float fresnel = 1.0f - pow(smoothstep(0.0f, 1.0f, ndotv), 0.55f);
        fresnel = lerp(0.08f, 0.46f, fresnel);

        // Exact FSX Water40.fx planar mirror reflection (clouds + sky + tall above-water terrain).
        // Gentle, distance-attenuated wave perturbation keeps reflections crisp & shimmer-free.
        float2 envUV = (input.clipPos.xy / max(input.clipPos.w, 1e-4f)) * float2(0.5f, -0.5f) + 0.5f;
        float2 reflOff = vSurfaceNorm.xz * (0.032f * waveDistAtten);
        float2 rawUV = envUV + reflOff;
        float2 sampleUV = saturate(rawUV);
        float reflMip = lerp(0.5f, 2.2f, smoothstep(800.0f, 18000.0f, viewDist));
        float3 reflDir = reflect(waterViewDir, vSurfaceNorm);
        float3 skyZenith  = lerp(float3(0.02f, 0.04f, 0.08f), float3(0.11f, 0.30f, 0.68f), dayFactor);
        float3 skyHorizon = fogColor.rgb;
        float3 analyticSky = lerp(skyHorizon, skyZenith, pow(saturate(reflDir.y), 0.55f));
        float3 reflTexCol = g_waterRefl.SampleLevel(g_clampSamp, sampleUV, reflMip).rgb;
        float edgeDist = max(max(-rawUV.x, rawUV.x - 1.0f), max(-rawUV.y, rawUV.y - 1.0f));
        float validEdge = 1.0f - smoothstep(0.0f, 0.10f, edgeDist);
        // Prevent dark shoreline cliff/hill silhouettes from casting muddy dark blotches
        // into shallow turquoise water near the beach.
        float coastalReflClean = hasSdfMask ? smoothstep(20.0f, 180.0f, shoreDistM) : 1.0f;
        float farReflFade = 1.0f - smoothstep(14000.0f, 34000.0f, viewDist);
        float3 reflSky = lerp(analyticSky, reflTexCol, 0.58f * validEdge * coastalReflClean * farReflFade) + (pow(crashFactor * 0.5f, 2.0f));

        // Physical Beer-Lambert bathymetry + shallow seabed caustics + organic reef mottling
        // using dual-tier SDF shore distance (0 .. 300 m) inspired by FSX Water20/40.fx.
        float reefN1 = noise2D(input.worldPos.xz * 0.00042f);
        float reefN2 = noise2D(input.worldPos.xz * 0.00135f + float2(7.3f, 2.9f));
        float reefPatch = smoothstep(0.28f, 0.78f, reefN1 * 0.65f + reefN2 * 0.35f);
        float estDepthM = hasSdfMask ? max(shoreDistM, 0.0f) : lerp(0.0f, 300.0f, saturate(bluePerturbed / 0.32f));
        float shallowMask = 1.0f - smoothstep(0.0f, 280.0f, estDepthM);
        float midZone = 1.0f - smoothstep(95.0f, 300.0f, estDepthM);
        // Beer-Lambert optical absorption (red attenuates fastest, blue survives deepest)
        // Tuned to keep FSX Mediterranean/tropical coastal bays bright turquoise across 0..240 m.
        float optDepth = estDepthM * (0.0068f + (1.0f - reefPatch) * 0.0036f);
        float3 beerTrans = exp(-optDepth * float3(2.35f, 0.72f, 0.32f));
        float dayScale = lerp(0.16f, 1.0f, dayFactor);
        float3 deepWater    = float3(0.03f, 0.21f, 0.43f) * dayScale;
        float3 midWater     = float3(0.07f, 0.42f, 0.61f) * dayScale;
        float3 shallowTint  = float3(0.16f, 0.66f, 0.74f) * dayScale;
        float3 seaBedSand   = float3(0.56f, 0.52f, 0.38f) * dayScale;
        // Subtle animated caustics in clear < 16 m shallows (fades smoothly to zero past 350 m)
        float caustFade = hasSdfMask ? (1.0f - smoothstep(2.0f, 22.0f, estDepthM)) * (1.0f - smoothstep(100.0f, 360.0f, viewDist)) * dayFactor : 0.0f;
        float caust1 = noise2D(input.worldPos.xz * 0.16f + Bump.xy * 1.4f + float2(t * 0.00018f, -t * 0.00012f));
        float caust2 = noise2D(input.worldPos.xz * 0.21f - Bump.yx * 1.1f + float2(-t * 0.00014f, t * 0.00017f));
        float caustVal = pow(saturate(1.0f - abs(caust1 - caust2) * 2.4f), 3.0f) * caustFade;
        float3 baseWater = lerp(deepWater, midWater, saturate(reefPatch * 0.60f + midZone * 0.55f));
        baseWater = lerp(baseWater, shallowTint, saturate(shallowMask * 0.72f + reefPatch * 0.18f * midZone));
        baseWater = lerp(baseWater, seaBedSand + float3(0.24f, 0.30f, 0.26f) * caustVal, saturate(beerTrans.r * (1.0f - smoothstep(0.0f, 18.0f, estDepthM)) * 0.72f));
        // Subtle subsurface crest scattering when looking toward the sun across sunlit waves
        float sss = pow(saturate(dot(-waterViewDir, -sun)), 3.0f) * (0.35f + 0.65f * shallowMask) * saturate(1.0f - vSurfaceNorm.y + 0.25f) * dayFactor * waveDistAtten;
        baseWater += float3(0.04f, 0.22f, 0.24f) * sss * 0.42f;

        float3 litBase  = (0.62f * lightFactor_sun * dayFactor + lerp(0.18f, 0.62f, dayFactor)) * baseWater;
        float3 waterCol = lerp(litBase, reflSky, fresnel);

        // Organic broken coastline foam edge (0..18 m off shore, non-repeating noise break-up, fades by 1400 m)
        float shoreFoam = 0.0f;
        if (hasSdfMask && estDepthM < 22.0f && viewDist < 1400.0f) {
            float foamFade = 1.0f - smoothstep(450.0f, 1400.0f, viewDist);
            float foamBreak = noise2D(input.worldPos.xz * 0.065f + float2(t * 0.00004f, -t * 0.00003f));
            float foamEdge = 1.0f - smoothstep(0.0f, 10.5f + (foamBreak - 0.5f) * 9.0f, estDepthM);
            float swash = 0.55f + 0.45f * sin(estDepthM * 0.55f + t * 0.0018f + foamBreak * 4.2f);
            float lumaCap = saturate(dot(whiteCap, float3(0.35f, 0.45f, 0.20f)) * 1.4f + 0.35f);
            shoreFoam = saturate(foamEdge * swash * smoothstep(0.28f, 0.78f, foamBreak) * lumaCap) * foamFade * 0.62f;
        }
        float3 foamCol = (0.78f * lightFactor_sun * dayFactor + lerp(0.16f, 0.42f, dayFactor)) * max(whiteCap, float3(0.75f, 0.80f, 0.84f));
        waterCol = lerp(waterCol, foamCol, saturate(max(crashFactor * 0.60f, shoreFoam)));
        float3 glintCol = lerp(float3(1.0f, 0.68f, 0.34f), float3(1.0f, 0.95f, 0.86f), saturate(sun.y * 2.5f));
        waterCol += glintCol * specularFactor;
        litCol = lerp(litCol, float4(waterCol, 1.0f), waterMask);
    }
    // Authentic FSX FuncLibrary.fxh FogPS exponential atmospheric scattering (1:1 port),
    // combined with the 43.5..67.5 km camera-centered horizon dissolve (no stepping or seams).
    // Skip atmospheric fog and horizon dissolve on camera-relative Virtual Cockpit geometry
    // (wPos is local ~0,0,0 while camPos is world-space, which otherwise washes out the cockpit!)
    float3 outRgb = litCol.rgb;
    if (texFlags.y >= -0.5f && fogColor.w < 1e8f) {
        float3 fragViewDir = normalize(wPos - camPos.xyz);
        float mieGlow = pow(saturate(dot(fragViewDir, sun)), 6.0f) * dayFactor * (0.35f + 0.65f * duskFactor);
        float3 scatterFog = fogColor.rgb + lerp(float3(1.0f, 0.58f, 0.26f), float3(1.0f, 0.92f, 0.78f), saturate(sun.y * 2.0f)) * mieGlow * 0.42f;
        float altHazeScale = 1.0f - saturate((wPos.y - 600.0f) / 3800.0f) * 0.35f;
        float fogDensity = (1.0f / max(sunDir.w, 1000.0f)) * altHazeScale;
        float fogCoeff = saturate(exp(-viewDist * fogDensity)); // FSX: 1.0 / pow(E, dist * density)
        float camHorizDist = length(wPos.xz - camPos.xz);
        float tEdge = smoothstep(43500.0f, 67500.0f, camHorizDist);
        float finalFog = max(1.0f - fogCoeff, tEdge * tEdge);
        outRgb = lerp(litCol.rgb, scatterFog, finalFog);
    }
    // Soft Reinhard-style highlight roll-off above 0.85 to prevent harsh clipping
    float maxC = max(outRgb.r, max(outRgb.g, outRgb.b));
    if (maxC > 0.88f) {
        float rolled = 0.88f + (maxC - 0.88f) / (1.0f + (maxC - 0.88f) * 1.4f);
        outRgb *= (rolled / maxC);
    }
    return float4(outRgb, litCol.a);
}
)";

enum RenderBucket {
    BUCKET_TERRAIN = 0,
    BUCKET_OPAQUE  = 1,
    BUCKET_ALPHA   = 2,
    BUCKET_SHADOW  = 3,
    BUCKET_UI      = 4,
    BUCKET_COUNT   = 5
};

constexpr int kGridN = 257; // 257x257 vertices = 256x256 quads (70.4 km half-span @ 550 m)

HMODULE                  g_hG2d         = nullptr;
ID3D11Device*            g_dev          = nullptr;
ID3D11DeviceContext*     g_ctx          = nullptr;
ID3D11VertexShader*      g_vs           = nullptr;
ID3D11PixelShader*       g_ps           = nullptr;
ID3D11InputLayout*       g_layout       = nullptr;
ID3D11Buffer*            g_terrainVb    = nullptr;
ID3D11Buffer*            g_terrainIb    = nullptr;
// Quadtree LOD terrain buffers (levels 0..4, 550 m -> 34.375 m, crack-free 2:1 balanced)
ID3D11Buffer*            g_qtVb         = nullptr;
ID3D11Buffer*            g_qtIb         = nullptr;
UINT                     g_qtVbCap      = 0;
UINT                     g_qtIbCap      = 0;
UINT                     g_qtIdxCount   = 0;
size_t                   g_qtLeafCount  = 0;
bool                     g_qtLoggedOnce = false;
ID3D11Buffer*            g_runwayVb     = nullptr;
ID3D11Buffer*            g_apBgVb       = nullptr;
ID3D11Buffer*            g_mdlVb        = nullptr;
ID3D11Buffer*            g_mdlIb        = nullptr;
ID3D11Buffer*            g_hudVb        = nullptr;
ID3D11Buffer*            g_cb           = nullptr;
ID3D11VertexShader*      g_shadowVs     = nullptr;
ID3D11VertexShader*      g_shadowAlphaVs = nullptr;
ID3D11PixelShader*       g_shadowAlphaPs = nullptr;
bool                     g_treeShadowsOn = true;
ID3D11Buffer*            g_lightingCb   = nullptr;
ID3D11Buffer*            g_dynLightsBuf = nullptr;
ID3D11ShaderResourceView* g_dynLightsSrv = nullptr;
ID3D11Texture2D*         g_shadowCsmTex = nullptr;
ID3D11ShaderResourceView* g_shadowCsmSrv = nullptr;
ID3D11DepthStencilView*  g_shadowCsmDsv[3] = {};
ID3D11Texture2D*         g_vcShadowTex = nullptr;
ID3D11ShaderResourceView* g_vcShadowSrv = nullptr;
ID3D11DepthStencilView*  g_vcShadowDsv = nullptr;
ID3D11RasterizerState*   g_rsShadow     = nullptr;
ID3D11SamplerState*      g_shadowCmpSamp = nullptr;
bool                     g_dynLightingOn = true;
ID3D11RasterizerState*   g_rsSolid      = nullptr;
ID3D11RasterizerState*   g_rsApBg       = nullptr;
ID3D11RasterizerState*   g_rsRunway     = nullptr;
ID3D11RasterizerState*   g_rsMarkings   = nullptr;
ID3D11DepthStencilState* g_dsWorld      = nullptr;
ID3D11DepthStencilState* g_dsShadow     = nullptr;
ID3D11DepthStencilState* g_dsHud        = nullptr;
ID3D11BlendState*        g_bsAlpha      = nullptr;
ID3D11BlendState*        g_bsAlphaToCov = nullptr;
ID3D11BlendState*        g_bsAdditive   = nullptr;
ID3D11SamplerState*      g_texSamp      = nullptr;
ID3D11ShaderResourceView* g_terrainSrv  = nullptr;
ID3D11ShaderResourceView* g_rwyTexSrv      = nullptr;
ID3D11ShaderResourceView* g_taxiTexSrv     = nullptr;
ID3D11ShaderResourceView* g_apronTexSrv    = nullptr;
ID3D11ShaderResourceView* g_roadTexSrv     = nullptr;
ID3D11ShaderResourceView* g_rwyMarkTexSrv  = nullptr;
ID3D11ShaderResourceView* g_taxiMarkTexSrv = nullptr;
ID3D11ShaderResourceView* g_parkTexSrv     = nullptr;
ID3D11ShaderResourceView* g_bldgTexSrv     = nullptr;
ID3D11ShaderResourceView* g_roofTexSrv     = nullptr;
ID3D11Buffer*             g_navLightVb     = nullptr;
ID3D11ShaderResourceView* g_treeTexSrv  = nullptr;
ID3D11ShaderResourceView* g_skyTexSrv   = nullptr;
ID3D11ShaderResourceView* g_cloudTexSrv    = nullptr;
ID3D11ShaderResourceView* g_cloudTex2Srv   = nullptr;
ID3D11ShaderResourceView* g_cumulusFewSrv  = nullptr;
ID3D11ShaderResourceView* g_cumulusScatSrv = nullptr;
ID3D11ShaderResourceView* g_cumulusBknSrv  = nullptr;
ID3D11ShaderResourceView* g_cbScatSrv      = nullptr;
ID3D11ShaderResourceView* g_cirrusScatSrv  = nullptr; // cirrus_few02.bmp
ID3D11ShaderResourceView* g_cirrusBknSrv   = nullptr; // cirrus_few.bmp
ID3D11ShaderResourceView* g_cirrusVar1Srv  = nullptr; // cirrus_few01.bmp
ID3D11ShaderResourceView* g_cirrusVar3Srv  = nullptr; // cirrus_few03.bmp
ID3D11ShaderResourceView* g_ovcTexSrv      = nullptr;
ID3D11ShaderResourceView* g_ovcAboveTexSrv = nullptr;
ID3D11ShaderResourceView* g_stormTexSrv    = nullptr;
ID3D11ShaderResourceView* g_rainTexSrv     = nullptr;
ID3D11ShaderResourceView* g_snowTexSrv     = nullptr;
ID3D11ShaderResourceView* g_waterTexSrv  = nullptr;
ID3D11ShaderResourceView* g_waterTex2Srv = nullptr;
ID3D11ShaderResourceView* g_waterTex3Srv = nullptr;
ID3D11ShaderResourceView* g_waterDetSrv  = nullptr;
ID3D11ShaderResourceView* g_waterCapSrv  = nullptr;
ID3D11ShaderResourceView* g_detTexSrv    = nullptr;
ID3D11ShaderResourceView* g_cliffTexSrv  = nullptr; // active lclookup.bgl slope/rock texture (borrowed from cache or fallback)
ID3D11ShaderResourceView* g_cliffFallbackSrv = nullptr;
std::string               g_cliffTexPrefix;
ID3D11Texture2D*          g_waterMaskTex = nullptr;
ID3D11ShaderResourceView* g_waterMaskSrv = nullptr;
ID3D11Texture2D*          g_waterMaskInnerTex = nullptr;
ID3D11ShaderResourceView* g_waterMaskInnerSrv = nullptr;
constexpr UINT kWaterReflW = 1920;
constexpr UINT kWaterReflH = 1080;
ID3D11Texture2D*          g_waterReflTex   = nullptr;
ID3D11ShaderResourceView* g_waterReflSrv   = nullptr;
ID3D11RenderTargetView*   g_waterReflRtv   = nullptr;
ID3D11Texture2D*          g_waterReflDepth = nullptr;
ID3D11DepthStencilView*   g_waterReflDsv   = nullptr;
UINT                      g_lastCldVertCount = 0;
ID3D11ShaderResourceView* g_lastCldSrv   = nullptr;
ID3D11SamplerState*       g_clampSamp    = nullptr;
ID3D11SamplerState*       g_waterBumpSamp = nullptr;
float                     g_terrainBaseX = 0.0f;
float                     g_terrainBaseZ = 0.0f;
float                     g_terrainInvSpan = 0.0f;
bool                      g_hasWaterMask = false;
float                     g_wmInnerBaseX = 0.0f;
float                     g_wmInnerBaseZ = 0.0f;
float                     g_wmInnerInvSpan = 0.0f;
bool                      g_hasWaterMaskInner = false;
constexpr int             kWaterMaskN = 2048;
constexpr float           kInnerWmSpanM = 16384.0f; // 16.384 x 16.384 km -> 8.0 m/texel (8.6x finer than outer 68.75 m/texel)
constexpr float           kWaterMaskSdfRangeM = 300.0f;
bool                      g_wmLoggedOnce = false;
ID3D11DepthStencilState*  g_dsCloud     = nullptr;
ID3D11RasterizerState*    g_rsCloud     = nullptr;
ID3D11Buffer*             g_skyVb       = nullptr;
ID3D11Buffer*             g_cloudVb     = nullptr;
ID3D11Buffer*             g_cldVb       = nullptr;

struct FsxCldColorLevel {
    float heightPct;
    float r, g, b, a;
};
struct FsxCldSprite {
    float    x, y, z;
    uint16_t groupId;
    float    w, h;
    float    u0, v0, u1, v1;
};
struct FsxCldGroup {
    std::vector<FsxCldColorLevel> levels;
    std::vector<FsxCldSprite>     sprites;
    std::vector<XMFLOAT3>         groupCenters;
    float minY = 0.0f;
    float maxY = 100.0f;
    bool  useTex02 = false;
};
std::vector<FsxCldGroup> g_cldHumilis;
std::vector<FsxCldGroup> g_cldMediocris;
std::vector<FsxCldGroup> g_cldCongestus;
ID3D11Buffer*             g_ovcVb       = nullptr;
ID3D11Buffer*             g_ovcPuffVb   = nullptr;
ID3D11Buffer*             g_precipVb    = nullptr;
ID3D11Buffer*             g_precipCylVb = nullptr;
ID3D11Buffer*             g_shadowVb    = nullptr;
UINT                      g_skyVertCount   = 0;
UINT                      g_cloudVertCount = 0;
UINT                      g_ovcVertCount   = 0;
UINT                      g_precipCylVertCount = 0;
bool                      g_shadowsOn      = true;
bool                      g_approachLightsOn = true;

struct FSX_SkyState {
    double sunDirX, sunDirY, sunDirZ;
    double visibilityMeters;
    double cloudCoverage;
    double windDirDeg;
    double windSpeedKts;
    double timeOfDayHours;
    double cloudBaseM;
    double cloudTopM;
    int    precipType;
    double precipIntensity;
    double turbulence;
};
using WeatherGetSkyFn = int(__cdecl*)(FSX_SkyState*);
HMODULE         g_hWeather    = nullptr;
WeatherGetSkyFn g_pGetSky     = nullptr;

struct FSX_VfxState {
    double x, y, z;
    double size;
    double alpha;
    int    type;
    float  r, g, b;
};
using VfxInitFn   = int(__cdecl*)(int);
using VfxDeinitFn = void(__cdecl*)(void);
using VfxEmitFn   = int(__cdecl*)(int, double, double, double, double, double, double, int, double, double, double, double);
using VfxTickFn   = int(__cdecl*)(double);
using VfxCountFn  = int(__cdecl*)(void);
using VfxGetFn    = int(__cdecl*)(int, FSX_VfxState*);
HMODULE       g_hVfx          = nullptr;
VfxInitFn     g_pVfxInit      = nullptr;
VfxDeinitFn   g_pVfxDeinit    = nullptr;
VfxEmitFn     g_pVfxEmit      = nullptr;
VfxTickFn     g_pVfxTick      = nullptr;
VfxCountFn    g_pVfxCount     = nullptr;
VfxGetFn      g_pVfxGet       = nullptr;
ID3D11Buffer* g_vfxVb         = nullptr;
double        g_vfxLastTime   = -1.0;
double        g_vfxLastSpray  = -10.0;
bool          g_vfxWasOnGround = true;

// Real FSX Effects\*.fx definitions parsed from the active aircraft's aircraft.cfg [EFFECTS] section
struct FsxFxDef {
    bool   loaded    = false;
    bool   additive  = false;
    float  lifeMin   = 1.0f, lifeMax = 2.0f;
    float  scale0    = 1.0f, scale1  = 6.0f;
    float  velY      = 2.0f;
    float  fadeIn    = 0.05f, fadeOut = 0.5f;
    float  u0 = 0.0f, v0 = 0.0f, u1 = 1.0f, v1 = 1.0f;
    float  r0 = 0.9f, g0 = 0.9f, b0 = 0.9f, a0 = 0.5f;
    float  r1 = 0.9f, g1 = 0.9f, b1 = 0.9f, a1 = 0.0f;
    int    emitCount = 8;
    ID3D11ShaderResourceView* srv = nullptr;
};
FsxFxDef g_fxTouchdown;
FsxFxDef g_fxWater;
std::unordered_map<std::string, ID3D11ShaderResourceView*> g_fxTexCache;
double          g_worldTimeSec = 0.0;

enum AnimChannel {
    ANIM_NONE = 0,
    ANIM_PROP,
    ANIM_ELEVATOR,
    ANIM_AILERON_L,
    ANIM_AILERON_R,
    ANIM_RUDDER,
    ANIM_FLAPS,
    ANIM_WHEEL,
    ANIM_STEER,
    ANIM_YOKE_X,
    ANIM_YOKE_Y,
    ANIM_RUDDER_PEDAL,
    ANIM_THROTTLE,
    ANIM_FLAPS_HANDLE,
    ANIM_GEAR,
    ANIM_MIXTURE,
    ANIM_PROP_LEVER,
    ANIM_TRIM,
    ANIM_MASTER_BAT,
    ANIM_AVIONICS,
    ANIM_MAGNETOS,
    ANIM_PARK_BRAKE,
    ANIM_FUEL_SEL,
    ANIM_LIGHT_SWITCH,
    ANIM_PITOT_HEAT,
    ANIM_AT_ARM,
    ANIM_FD_SWITCH,
    ANIM_SPOILERS
};
enum VisCond {
    VIS_ALWAYS = 0,
    VIS_PROP_STILL,
    VIS_PROP_SLOW,
    VIS_PROP_BLUR,
    VIS_WHEEL_STILL,
    VIS_WHEEL_BLUR,
    VIS_HIDDEN
};
struct MdlRotKey   { float t, qx, qy, qz, qw; };
struct MdlTransKey { float t, x, y, z; };
struct MdlAnimStream {
    AnimChannel channel = ANIM_NONE;
    float length = 100.0f;
    std::vector<MdlRotKey>   rotKeys;
    std::vector<MdlTransKey> transKeys;
};
struct MdlScenNode {
    int16_t  child = -1, peer = -1;
    uint32_t tranIdx = 0;
    int16_t  streamId = -1;
    VisCond  vis = VIS_ALWAYS;
};
struct MdlPartBatch {
    UINT startIndex;
    UINT indexCount;
    ID3D11ShaderResourceView* srv;
    uint32_t nodeIdx;
    VisCond  vis;
    bool     isAlpha;
    bool     alphaClip;
    ID3D11ShaderResourceView* lmSrv = nullptr;
    bool     isAdditive = false;
    bool     isExteriorGlass = false;
    ID3D11ShaderResourceView* specSrv = nullptr;
    ID3D11ShaderResourceView* bumpSrv = nullptr;
};
std::vector<ID3D11ShaderResourceView*> g_mdlSrvs;
std::vector<MdlPartBatch>              g_mdlBatches;
ID3D11ShaderResourceView*              g_regDecalSrv = nullptr;
ID3D11Texture2D*                       g_regDecalTex = nullptr;
std::string                            g_activeAircraftAtcId;
std::string                            g_activeAcFallbackTexDir;
std::vector<MdlScenNode>               g_mdlScen;
std::vector<XMFLOAT4X4>                g_mdlBaseTrans;
std::vector<MdlAnimStream>             g_mdlStreams;
std::vector<XMMATRIX>                  g_mdlNodeMats;

double g_animPropRpm  = 1800.0;
double g_animElev     = 0.0;
double g_animAil      = 0.0;
double g_animRud      = 0.0;
double g_animFlaps    = 0.0;
double g_animFlapsCur = 0.0;
double g_animSpeedKts = 0.0;
bool   g_animOnGround = false;
double g_propPhase01  = 0.0;
double g_wheelPhase01 = 0.0;
LARGE_INTEGER g_animPrevQpc = {};
double        g_animQpcFreq = 0.0;
UINT                     g_terrainIdxCount = 0;
UINT                     g_mdlIdxCount     = 0;
std::vector<VertexPosColor> g_runwayVerts;
std::vector<VertexPosColor> g_rwySurfVerts;
std::vector<VertexPosColor> g_taxiSurfVerts;
std::vector<VertexPosColor> g_apronSurfVerts;
struct AirportSurfSpan {
    UINT    startVert;
    UINT    vertCount;
    uint8_t surface;
};
std::vector<AirportSurfSpan> g_rwySurfSpans;
std::vector<AirportSurfSpan> g_taxiSurfSpans;
std::vector<AirportSurfSpan> g_apronSurfSpans;
uint8_t g_nextAirportSurface = 0xFFu;
std::unordered_map<uint8_t, ID3D11ShaderResourceView*> g_surfTexCache;

static void record_surf_span(std::vector<AirportSurfSpan>& spans, UINT startV, UINT endV, uint8_t surf) {
    if (endV <= startV) return;
    const UINT cnt = endV - startV;
    if (!spans.empty() && spans.back().surface == surf &&
        spans.back().startVert + spans.back().vertCount == startV) {
        spans.back().vertCount += cnt;
    } else {
        spans.push_back({startV, cnt, surf});
    }
}
std::vector<VertexPosColor> g_roadSurfVerts;
std::vector<VertexPosColor> g_rwyMarkVerts;
std::vector<VertexPosColor> g_taxiMarkVerts;
std::vector<VertexPosColor> g_parkVerts;
std::vector<VertexPosColor> g_bldgSurfVerts;
std::vector<VertexPosColor> g_bldgRoofVerts;
std::vector<VertexPosColor> g_signVerts;
std::vector<VertexPosColor> g_lightVerts;
std::vector<VertexPosColor> g_markingVerts;
struct G3dRunwayGeom {
    float cx, cz, altM, halfLen, halfWid;
    float fx, fz, rx, rz;
    int numBase, numRecip;
};
struct G3dHoldShortPt { float x, z; };
std::vector<G3dRunwayGeom> g_runwayGeoms;
std::vector<G3dHoldShortPt> g_holdShortPts;
int g_standCounter = 0;
bool                     g_runwayDirty  = false;
constexpr UINT           kMaxRunwayVerts = 262144;

struct FSX_GenericBldgDesc {
    float    wx, wy, wz, headingDeg, scale;
    uint16_t gbShape, sizeX, sizeZ;
    uint16_t botTex, sizeBotY, texBotX, texBotZ;
    uint16_t winTex, sizeWinY, texWinX, texWinY, texWinZ;
    uint16_t topTex, sizeTopY, texTopX, texTopZ;
    uint16_t roofTex, texRoofX, texRoofZ, sizeRoofY, texRoofY;
    uint16_t gableTex, texGable;
};

struct GbTexturedBatch {
    ID3D11ShaderResourceView* srv;
    std::vector<VertexPosColor> verts;
};
ID3D11Buffer*                                               g_gbVb = nullptr;
UINT                                                        g_gbVbCap = 0;
bool                                                        g_gbDirty = false;
std::unordered_map<ID3D11ShaderResourceView*, std::vector<VertexPosColor>> g_gbBuckets;
std::vector<GbTexturedBatch>                                g_gbDrawList;
std::unordered_map<std::string, ID3D11ShaderResourceView*>  g_sceneryTexCache;

struct StaticMdlAsset {
    ID3D11Buffer*                          vb = nullptr;
    ID3D11Buffer*                          ib = nullptr;
    UINT                                   idxCount = 0;
    float                                  minY = 0.0f;
    std::vector<ID3D11ShaderResourceView*> srvs;
    std::vector<MdlPartBatch>              batches;
};
struct FSX_AiDrawState {
    int   slot;
    float wx, wy, wz, pitchDeg, bankDeg, headingDeg;
};
static constexpr int kMaxAiMdlSlots = 12;
StaticMdlAsset               g_aiMdlAssets[kMaxAiMdlSlots];
std::vector<FSX_AiDrawState> g_aiDrawList;
struct FSX_JetwayDrawState {
    float wx, wy, wz;
    float headingDeg;
    float progress;
};
std::vector<FSX_JetwayDrawState> g_jetwayDrawList;
ID3D11Buffer* g_jetwayVb = nullptr;
struct StaticMdlPlacement {
    std::string guidKey;
    float wx, wy, wz;
    float pitchDeg, bankDeg, headingDeg, scale;
};
std::unordered_map<std::string, StaticMdlAsset> g_staticMdlAssets;
std::vector<StaticMdlPlacement>                 g_staticMdlPlacements;
struct ApBgBatch {
    UINT startVertex;
    UINT vertexCount;
    ID3D11ShaderResourceView* srv;
};
std::vector<VertexPosColor> g_apBgVerts;
std::vector<ApBgBatch>      g_apBgBatches;
bool                        g_apBgDirty  = false;
constexpr UINT              kMaxApBgVerts = 16384;

float g_mdlX = 0.0f, g_mdlY = 18.5f, g_mdlZ = 0.0f;
float g_mdlMinY = -1.35f;
float g_mdlRadius = 5.5f;
float g_mdlPitch = 0.0f, g_mdlBank = 0.0f, g_mdlHeading = 0.0f;
bool  g_chaseCam = true;
int   g_cockpitMode = 0; // 0 = Chase, 1 = 3D Virtual Cockpit, 2 = 2D Cockpit
float g_camYawOffsetDeg   = 0.0f;
float g_camPitchOffsetDeg = 0.0f;

ID3D11Buffer*                          g_vcVb = nullptr;
ID3D11Buffer*                          g_vcIb = nullptr;
UINT                                   g_vcIdxCount = 0;
std::vector<ID3D11ShaderResourceView*> g_vcSrvs;
std::vector<MdlPartBatch>              g_vcBatches;
std::vector<MdlScenNode>               g_vcScen;
std::vector<XMFLOAT4X4>                g_vcBaseTrans;
std::vector<MdlAnimStream>             g_vcStreams;
std::vector<XMMATRIX>                  g_vcNodeMats;
std::vector<VertexPosColor>            g_vcCpuVerts;
std::vector<uint32_t>                  g_vcCpuIndices;
float g_vcEyeX = -0.26f, g_vcEyeY = 0.55f, g_vcEyeZ = 0.10f;
float g_sysGearPos = 1.0f, g_sysMixture = 1.0f, g_sysPropPitch = 1.0f, g_sysTrim = 0.0f, g_sysSpoilers = 0.0f;
int   g_sysBat = 1, g_sysAvn = 1, g_sysMag = 3, g_sysLights = 3;

struct FSX_VcTelemetry {
    float pitchDeg, bankDeg, airspeedKts, altMeters, headingDeg, verticalSpeedFpm;
    float rpm, throttle, flaps, aileron, elevator, rudder;
    float kollsmanHpa, headingBugDeg, sunY;
    int   brakesOn, isStalling, masterBat, avionicsOn, panelLightsOn;
    int   com1Khz, nav1Khz, xpdrCode;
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
FSX_VcTelemetry g_vcTel = {0, 0, 92.0f, 300.0f, 360.0f, 0, 2100.0f, 0.75f, 0, 0, 0, 0, 1013.25f, 360.0f, 0.65f, 0, 0, 1, 1, 0, 118500, 110300, 1200, 360.0f, 0, 0, 0, 0, 0, 0, 0, 350, 0, "", "", 122100, 112700, 0, 0, 0, 0, 0, 0, 2500.0f};
bool g_hasVcTel = false;
int   g_apAtArm = 0, g_apSpdHold = 0, g_apFdActive = 1;
float g_apSpdTargetKts = 250.0f, g_apVsTargetFpm = 0.0f;

ID3D11RenderTargetView*   g_vcRtv1 = nullptr;
ID3D11ShaderResourceView* g_vcSrv1 = nullptr;
ID3D11RenderTargetView*   g_vcRtv2 = nullptr;
ID3D11ShaderResourceView* g_vcSrv2 = nullptr;
ID3D11RenderTargetView*   g_vcRtv3 = nullptr;
ID3D11ShaderResourceView* g_vcSrv3 = nullptr;
ID3D11RenderTargetView*   g_vcRtv4 = nullptr;
ID3D11ShaderResourceView* g_vcSrv4 = nullptr;
ID3D11RenderTargetView*   g_vcB737Rtv = nullptr;
ID3D11ShaderResourceView* g_vcB737Srv = nullptr;

// Dedicated 256x256 live FMS/CDU screen texture projected onto the two dummy B737 CDU faces
ID3D11Texture2D*          g_vcFmcTex = nullptr;
ID3D11ShaderResourceView* g_vcFmcSrv = nullptr;
ID3D11Buffer*             g_vcFmcVb  = nullptr;
bool                      g_vcFmcQuadsBuilt = false;
bool                      g_vcFmcDirty      = true;
struct FmcDisplayState {
    char   origin[8]    = "LGAV";
    char   dest[8]      = "LGZA";
    char   activeLeg[12]= "---";
    int    cruiseAltFt  = 24000;
    int    lnavOn       = 0;
    int    vnavOn       = 0;
    double distNm       = 0.0;
} g_fmcState;

void update_vc_fmc_texture() {
    if (!g_dev || !g_ctx) return;
    if (!g_vcFmcTex || !g_vcFmcSrv) {
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = 256; td.Height = 256; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &g_vcFmcTex))) return;
        D3D11_SHADER_RESOURCE_VIEW_DESC sd = {};
        sd.Format = td.Format;
        sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        sd.Texture2D.MipLevels = 1;
        if (FAILED(g_dev->CreateShaderResourceView(g_vcFmcTex, &sd, &g_vcFmcSrv))) return;
    }
    if (!g_vcFmcDirty) return;
    g_vcFmcDirty = false;

    BITMAPINFO bmi = {};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = 256;
    bmi.bmiHeader.biHeight = -256; // top-down
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    void* bits = nullptr;
    HDC memDc = CreateCompatibleDC(nullptr);
    HBITMAP bmp = CreateDIBSection(memDc, &bmi, DIB_RGB_COLORS, &bits, nullptr, 0);
    if (!bmp || !bits) {
        if (bmp) DeleteObject(bmp);
        DeleteDC(memDc);
        return;
    }
    HGDIOBJ oldBmp = SelectObject(memDc, bmp);
    RECT full = {0, 0, 256, 256};
    HBRUSH bg = CreateSolidBrush(RGB(0, 0, 0));
    FillRect(memDc, &full, bg);
    DeleteObject(bg);
    SetBkMode(memDc, TRANSPARENT);

    HFONT fTitle = CreateFontA(22, 0, 0, 0, FW_BOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, FIXED_PITCH, "Consolas");
    HFONT fLbl   = CreateFontA(15, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, FIXED_PITCH, "Consolas");
    HFONT fData  = CreateFontA(22, 0, 0, 0, FW_BOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, FIXED_PITCH, "Consolas");
    HGDIOBJ oldF = SelectObject(memDc, fTitle);

    SetTextColor(memDc, RGB(235, 240, 245));
    TextOutA(memDc, 14, 10, "ACT RTE", 7);
    SetTextColor(memDc, RGB(105, 220, 250));
    TextOutA(memDc, 160, 14, "OPENFSX", 7);

    char buf[64];
    SelectObject(memDc, fLbl);
    SetTextColor(memDc, RGB(105, 220, 250));
    TextOutA(memDc, 14, 48, "ORIGIN / DEST", 13);
    SelectObject(memDc, fData);
    SetTextColor(memDc, RGB(255, 255, 255));
    std::snprintf(buf, sizeof(buf), "%s -> %s", g_fmcState.origin, g_fmcState.dest);
    TextOutA(memDc, 14, 66, buf, static_cast<int>(strlen(buf)));

    SelectObject(memDc, fLbl);
    SetTextColor(memDc, RGB(105, 220, 250));
    TextOutA(memDc, 14, 106, "ACTIVE LEG", 10);
    SelectObject(memDc, fData);
    SetTextColor(memDc, RGB(255, 100, 255));
    std::snprintf(buf, sizeof(buf), "%s", g_fmcState.activeLeg[0] ? g_fmcState.activeLeg : "---");
    TextOutA(memDc, 14, 124, buf, static_cast<int>(strlen(buf)));
    SetTextColor(memDc, RGB(255, 255, 255));
    std::snprintf(buf, sizeof(buf), "%.1fNM", g_fmcState.distNm);
    TextOutA(memDc, 140, 124, buf, static_cast<int>(strlen(buf)));

    SelectObject(memDc, fLbl);
    SetTextColor(memDc, RGB(105, 220, 250));
    TextOutA(memDc, 14, 164, "CRZ ALT", 7);
    SelectObject(memDc, fData);
    SetTextColor(memDc, RGB(90, 255, 120));
    std::snprintf(buf, sizeof(buf), "FL%03d", g_fmcState.cruiseAltFt / 100);
    TextOutA(memDc, 14, 182, buf, static_cast<int>(strlen(buf)));

    // LNAV / VNAV bottom annunciators
    SelectObject(memDc, fData);
    SetTextColor(memDc, g_fmcState.lnavOn ? RGB(80, 255, 115) : RGB(80, 90, 100));
    TextOutA(memDc, 18, 222, "LNAV", 4);
    SetTextColor(memDc, g_fmcState.vnavOn ? RGB(80, 255, 115) : RGB(80, 90, 100));
    TextOutA(memDc, 166, 222, "VNAV", 4);

    // Subtle divider line
    HPEN p = CreatePen(PS_SOLID, 1, RGB(60, 75, 92));
    HGDIOBJ oldP = SelectObject(memDc, p);
    MoveToEx(memDc, 12, 216, nullptr); LineTo(memDc, 244, 216);
    SelectObject(memDc, oldP); DeleteObject(p);
    SelectObject(memDc, oldF);
    DeleteObject(fTitle); DeleteObject(fLbl); DeleteObject(fData);

    GdiFlush();
    // Convert luminance to alpha so the dark background is completely transparent on the 3D CDU glass
    uint8_t* px = static_cast<uint8_t*>(bits);
    for (int i = 0; i < 256 * 256; ++i) {
        const uint8_t b = px[i * 4 + 0];
        const uint8_t g = px[i * 4 + 1];
        const uint8_t r = px[i * 4 + 2];
        const int peak = (r > g ? (r > b ? r : b) : (g > b ? g : b));
        px[i * 4 + 3] = (peak <= 8) ? 0 : static_cast<uint8_t>(peak < 180 ? (peak * 255 / 180) : 255);
    }
    g_ctx->UpdateSubresource(g_vcFmcTex, 0, nullptr, bits, 256 * 4, 0);

    SelectObject(memDc, oldBmp);
    DeleteObject(bmp);
    DeleteDC(memDc);
}
ID3D11ShaderResourceView* g_kaDecalsSrv = nullptr;
struct B737CabTexSet {
    bool loaded = false;
    ID3D11ShaderResourceView* overhead = nullptr;
    ID3D11ShaderResourceView* pfd = nullptr;
    ID3D11ShaderResourceView* mfd = nullptr;
    ID3D11ShaderResourceView* eicas = nullptr;
    ID3D11ShaderResourceView* autopilot = nullptr;
    ID3D11ShaderResourceView* efis = nullptr;
    ID3D11ShaderResourceView* trim = nullptr;
    ID3D11ShaderResourceView* ann1 = nullptr;
    ID3D11ShaderResourceView* annGear = nullptr;
    ID3D11ShaderResourceView* annLeFlaps = nullptr;
    ID3D11ShaderResourceView* annAutoBrake = nullptr;
    ID3D11ShaderResourceView* annAntiSkid = nullptr;
    ID3D11ShaderResourceView* annSpdBrk = nullptr;
    ID3D11ShaderResourceView* annBelowGs = nullptr;
    ID3D11ShaderResourceView* flapBg = nullptr;
    ID3D11ShaderResourceView* compassBg = nullptr;
    ID3D11ShaderResourceView* clockBg = nullptr;
    ID3D11ShaderResourceView* attBackup = nullptr;
    ID3D11ShaderResourceView* altAsiBackup = nullptr;
    ID3D11ShaderResourceView* adfVorBackup = nullptr;
    void release() {
        loaded = false;
        auto rel = [](ID3D11ShaderResourceView*& p) { if (p) { p->Release(); p = nullptr; } };
        rel(overhead); rel(pfd); rel(mfd); rel(eicas); rel(autopilot); rel(efis); rel(trim);
        rel(ann1); rel(annGear); rel(annLeFlaps); rel(annAutoBrake); rel(annAntiSkid);
        rel(annSpdBrk); rel(annBelowGs); rel(flapBg); rel(compassBg); rel(clockBg);
        rel(attBackup); rel(altAsiBackup); rel(adfVorBackup);
    }
} g_b737Tex;
FsxAceXmlRenderer g_aceRenderer;
enum VcAircraftKind { VC_KIND_GENERIC = 0, VC_KIND_C172 = 1, VC_KIND_KINGAIR = 2, VC_KIND_B737 = 3 };
VcAircraftKind            g_vcKind = VC_KIND_GENERIC;
ID3D11VertexShader*       g_vc2dVs = nullptr;
ID3D11PixelShader*        g_vc2dPs = nullptr;
ID3D11InputLayout*        g_vc2dLayout = nullptr;
ID3D11Buffer*             g_vc2dVb = nullptr;
ID3D11VertexShader*       g_vcTex2dVs = nullptr;
ID3D11PixelShader*        g_vcTex2dPs = nullptr;
ID3D11InputLayout*        g_vcTex2dLayout = nullptr;
ID3D11Buffer*             g_vcTex2dVb = nullptr;
ID3D11SamplerState*       g_vcTexSamp = nullptr;
FSXGaugeTextureSet        g_vcGauges;

using TerrElevFn     = int(__cdecl*)(double, double, double*);
using TerrGetLcTexFn = int(__cdecl*)(double, double, int, char*, int);
using TerrIsWaterFn  = int(__cdecl*)(double, double);
using TerrRastWmFn   = int(__cdecl*)(double, double, double, double, int32_t, int32_t, uint8_t*);
using TerrGetMdlFn   = int(__cdecl*)(const char*, const uint8_t*, uint8_t*, uint32_t, uint32_t*, char*, int);
using TerrExclAgnFn  = int(__cdecl*)(double, double);
using TerrRegClassFn = int(__cdecl*)(double, double, int, uint8_t*, uint8_t*, uint8_t*);
struct FSX_PhotoLeaf {
    int32_t dayIndex;
    int32_t nightIndex;
    int32_t level;
    int32_t pad;
    double  lat0, lat1, lon0, lon1;
};
using TerrGetSlopeTexFn = int(__cdecl*)(double, double, int, int, char*, int);
using TerrPhotoCountFn     = int32_t(__cdecl*)(void);
using TerrPhotoFindFn      = int(__cdecl*)(double, double, int, int32_t, int32_t*, double*, uint32_t*, uint32_t*);
using TerrPhotoDecodeFn    = int(__cdecl*)(double, double, int, int32_t, uint8_t*, int32_t*, double*);
using TerrPhotoQueryFn     = int32_t(__cdecl*)(double, double, double, int, FSX_PhotoLeaf*, int32_t);
using TerrPhotoDecodeIdxFn = int(__cdecl*)(int32_t, uint8_t*);
HMODULE        g_hTerr        = nullptr;
TerrElevFn     g_pTerrElev    = nullptr;
TerrGetLcTexFn g_pTerrLcTex   = nullptr;
TerrGetLcTexFn g_pTerrApTex   = nullptr;
TerrGetSlopeTexFn g_pTerrSlopeTex = nullptr;
TerrIsWaterFn  g_pTerrIsWater = nullptr;
TerrRastWmFn   g_pTerrRastWm  = nullptr;
TerrGetMdlFn   g_pTerrGetMdl  = nullptr;
TerrExclAgnFn  g_pTerrExclAgn = nullptr;
TerrRegClassFn g_pTerrRegClass = nullptr;
TerrPhotoCountFn     g_pTerrPhotoCount     = nullptr;
TerrPhotoFindFn      g_pTerrPhotoFind      = nullptr;
TerrPhotoDecodeFn    g_pTerrPhotoDecode    = nullptr;
TerrPhotoQueryFn     g_pTerrPhotoQuery     = nullptr;
TerrPhotoDecodeIdxFn g_pTerrPhotoDecodeIdx = nullptr;

struct PhotoGpuTile {
    ID3D11ShaderResourceView* srv   = nullptr;
    ID3D11ShaderResourceView* lmSrv = nullptr;
    double lat0 = 0, lat1 = 0, lon0 = 0, lon1 = 0;
};
struct PhotoDrawItem {
    ID3D11ShaderResourceView* srv   = nullptr;
    ID3D11ShaderResourceView* lmSrv = nullptr;
    UINT startVertex = 0;
    UINT vertexCount = 0;
};
std::unordered_map<uint64_t, PhotoGpuTile> g_photoCache;
std::vector<PhotoDrawItem>                 g_photoDrawList;
ID3D11Buffer*                              g_photoVb = nullptr;
UINT                                       g_photoVbCap = 0;
bool                                       g_photoLoggedOnce = false;
double         g_originLat   = 37.92013;
double         g_originLon   = 21.29265;
int            g_lastCellX   = 0x7fffffff;
int            g_lastCellZ   = 0x7fffffff;

// Exact FSX QMID15 (LOD13) ground/autogen cell math
constexpr double kQ15DLon = 3.75 / 256.0;
constexpr double kQ15DLat = 2.8125 / 256.0;

static void fsx_qmid15_from_latlon(double lat, double lon, int32_t& qx, int32_t& qy) {
    qx = static_cast<int32_t>(floor((lon + 180.0) / kQ15DLon));
    qy = static_cast<int32_t>(floor((90.0 - lat) / kQ15DLat));
}

static void fsx_qmid15_bounds(int32_t qx, int32_t qy, double& lat0, double& lat1, double& lon0, double& lon1) {
    lon0 = -180.0 + static_cast<double>(qx) * kQ15DLon;
    lon1 = lon0 + kQ15DLon;
    lat1 = 90.0 - static_cast<double>(qy) * kQ15DLat;
    lat0 = lat1 - kQ15DLat;
}

static uint32_t fsx_qmid15_seed(int32_t qx, int32_t qy) {
    return (static_cast<uint32_t>(qx) * 73856093u) ^ (static_cast<uint32_t>(qy) * 19349663u);
}

struct TerrainBatch {
    UINT startIndex;
    UINT indexCount;
    ID3D11ShaderResourceView* srv[4];
    ID3D11ShaderResourceView* lmSrv = nullptr;
    bool blended = false;
};
std::vector<TerrainBatch> g_terrainBatches;
std::vector<TerrainBatch> g_qtBatches;
std::unordered_map<std::string, ID3D11ShaderResourceView*> g_lcSrvCache;
std::unordered_map<std::string, ID3D11ShaderResourceView*> g_lcLmSrvCache;
std::unordered_map<ID3D11ShaderResourceView*, ID3D11ShaderResourceView*> g_lcSrvToLm;
std::unordered_map<std::string, std::vector<std::string>>  g_lcVarsCache;

struct AgnBuildingRec { float x, y, dirX, dirY, w, d; };
struct AgnVegRec      { float x, y, w, d; };
struct AgnPolyRec {
    uint8_t guid[16];
    std::vector<std::pair<float, float>> pts;
};
struct AgnVegGroup {
    uint8_t guid[16];
    std::vector<AgnVegRec> rects;
};
struct AgnBldgGroup {
    uint8_t guid[16];
    std::vector<AgnBuildingRec> recs;
};
struct Agn2ObjRec {
    uint8_t guid[16];
    AgnBuildingRec rec;
};
struct AgnTileData {
    int32_t heightWeights[4] = {10, 0, 0, 0};
    std::vector<AgnBldgGroup>   bldgGroups;
    std::vector<AgnBuildingRec> rowHouses;
    std::vector<AgnPolyRec>     polyBldgs;
    std::vector<AgnVegGroup>    vegGroups;
    std::vector<AgnVegRec>      vegSpots;
    std::vector<AgnPolyRec>     vegPolys;
    std::vector<Agn2ObjRec>     agn2Objs;
    bool loaded = false;
};
struct AgnCpuSubMesh {
    std::vector<VertexPosColor> verts;
    std::vector<uint32_t>       indices;
    std::string                 texRelPath;
    float minX = 0, maxX = 0, minY = 0, maxY = 0, minZ = 0, maxZ = 0;
    bool valid = false;
    bool alphaClip = false;
};
struct AgnTexBucketCpu {
    std::string                 texRelPath;
    std::vector<VertexPosColor> verts;
};
struct AgnTexBucketGpu {
    ID3D11ShaderResourceView* srv = nullptr;
    UINT startVertex = 0;
    UINT vertexCount = 0;
};
std::unordered_map<std::string, AgnTileData>   g_agnCache;
std::unordered_map<std::string, AgnCpuSubMesh> g_agnMeshCache;
std::mutex                  g_agnMeshMtx;
fsx_agn::AutogenDatabase    g_agnDb;
ID3D11Buffer*               g_agnTreeVb    = nullptr;
ID3D11Buffer*               g_agnBldgVb    = nullptr;
std::vector<AgnTexBucketGpu> g_agnTreeDrawList;
std::vector<AgnTexBucketGpu> g_agnBldgDrawList;
std::vector<AgnTexBucketCpu> g_agnTreeBucketsCpu;
std::vector<AgnTexBucketCpu> g_agnBldgBucketsCpu;
bool                        g_agnDirty     = false;
size_t                      g_agnLastApBgCount = 0;
constexpr UINT              kMaxAgnTreeVerts = 1048576;
constexpr UINT              kMaxAgnBldgVerts = 1572864;

// CVX Road/Stream/Railroad textured strip overlays
std::unordered_map<std::string, std::vector<VertexPosColor>> g_vecStrips;
ID3D11Buffer*                g_vecVb = nullptr;
std::vector<AgnTexBucketGpu> g_vecDrawList;
std::vector<ID3D11ShaderResourceView*> g_vecLmSrvs;
std::vector<bool>            g_vecIsWater;
std::vector<bool>            g_vecIsShore;
bool                         g_vecDirty = false;
struct RiverSeg {
    float x0, z0, x1, z1, pad;
    float minX, maxX, minZ, maxZ;
};
std::mutex                   g_riverSegMtx;
std::vector<RiverSeg>        g_riverSegs;
std::mutex                   g_roadSegMtx;
std::vector<RiverSeg>        g_roadSegs;
constexpr UINT               kMaxVecVerts = 524288;

struct ChunkBuildResult {
    int cellX = 0, cellZ = 0;
    float baseX = 0.0f, baseZ = 0.0f, totalSpan = 0.0f;
    float centerX = 0.0f, centerZ = 0.0f;
    std::vector<VertexPosColor>  gridPts;
    std::vector<std::string>     cornerPrefixes;
    std::vector<uint32_t>        cornerSeeds;
    std::vector<uint8_t>         waterMaskBuf;
    std::vector<uint8_t>         waterMaskInnerBuf;
    float                        wmInnerBaseX = 0.0f, wmInnerBaseZ = 0.0f, wmInnerSpan = kInnerWmSpanM;
    std::vector<AgnTexBucketCpu> agnTreeBuckets;
    std::vector<AgnTexBucketCpu> agnBldgBuckets;
    // Quadtree LOD leaf output (built async on worker thread)
    std::vector<openfsx::rendering::QuadtreeLeaf> qtLeaves;
    std::vector<VertexPosColor>                   qtPatchVerts; // qtLeaves.size() * 81 (9x9 stitched per leaf)
    std::vector<std::string>                      qtPrefixes;   // qtLeaves.size() * 81
    std::vector<uint32_t>                         qtSeeds;      // qtLeaves.size() * 81
    size_t                       apBgCount = 0;
    bool                         hasWaterMask = false;
    bool                         hasWaterMaskInner = false;
};
std::thread       g_chunkWorker;
std::atomic<bool> g_chunkBuilding{false};
std::atomic<bool> g_chunkReady{false};
ChunkBuildResult  g_pendingChunk;
float             g_chunkCenterX = 1e9f;
float             g_chunkCenterZ = 1e9f;
std::mutex        g_agnCacheMtx;

float g_camX       = 0.0f;
float g_camZ       = 0.0f;
float g_camAlt     = 350.0f;
float g_pitchDeg   = -6.0f;
float g_bankDeg    = 0.0f;
float g_headingDeg = 0.0f;

uint32_t g_bucketDraws[BUCKET_COUNT] = {};
bool     g_g3dReady = false;

float terrain_height(float wx, float wz) {
    if (g_pTerrElev) {
        double lat = g_originLat + static_cast<double>(wz) / 111130.55;
        double lon = g_originLon + static_cast<double>(wx) / (111130.55 * cos(g_originLat * 3.14159265358979323846 / 180.0));
        double alt = 0.0;
        if (g_pTerrElev(lat, lon, &alt) == 0) {
            return static_cast<float>(alt);
        }
    }
    float h = 110.0f * sinf(wx * 0.0018f) * cosf(wz * 0.0018f)
            + 55.0f  * sinf(wx * 0.0045f + 0.7f) * sinf(wz * 0.0042f);
    return (h > 0.0f) ? h : 0.0f;
}

void terrain_color(float h, float& r, float& g, float& b) {
    if (h <= 0.5f) {
        r = 0.09f; g = 0.25f; b = 0.45f; // Coastal water
    } else if (h < 60.0f) {
        float t = h / 60.0f;
        r = 0.14f + 0.08f * t; g = 0.40f + 0.10f * t; b = 0.18f;
    } else {
        float t = (h - 60.0f) / 110.0f;
        if (t > 1.0f) t = 1.0f;
        r = 0.28f + 0.35f * t; g = 0.36f + 0.28f * t; b = 0.22f + 0.35f * t;
    }
}

static ID3D11ShaderResourceView* load_fsx_texture_srv(const char* path) {
    if (!g_dev || !path || !*path) return nullptr;
    FILE* f = fopen(path, "rb");
    if (!f) return nullptr;
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize < 64) { fclose(f); return nullptr; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);

    uint32_t w = 0, h = 0, mips = 1, fourcc = 0;
    size_t dataOff = 0;
    DXGI_FORMAT fmt = DXGI_FORMAT_UNKNOWN;
    uint32_t blockBytes = 0;

    if (data.size() >= 128 && memcmp(data.data(), "DDS ", 4) == 0) {
        memcpy(&h, &data[12], 4);
        memcpy(&w, &data[16], 4);
        memcpy(&mips, &data[28], 4);
        if (mips == 0) mips = 1;
        uint32_t pfFlags = 0, rgbBits = 0;
        memcpy(&pfFlags, &data[80], 4);
        memcpy(&fourcc, &data[84], 4);
        memcpy(&rgbBits, &data[88], 4);
        dataOff = 128;
        if (fourcc == 0x31545844) { fmt = DXGI_FORMAT_BC1_UNORM; blockBytes = 8; }
        else if (fourcc == 0x33545844) { fmt = DXGI_FORMAT_BC2_UNORM; blockBytes = 16; }
        else if (fourcc == 0x35545844) { fmt = DXGI_FORMAT_BC3_UNORM; blockBytes = 16; }
        else if ((pfFlags & 0x40) && rgbBits == 32) { fmt = DXGI_FORMAT_B8G8R8A8_UNORM; blockBytes = 4; }
    } else if (data.size() >= 54 && data[0] == 'B' && data[1] == 'M') {
        uint32_t offBits = 0, biSize = 0, biComp = 0;
        int32_t bw = 0, bh = 0;
        uint16_t bpp = 0;
        memcpy(&offBits, &data[10], 4);
        memcpy(&biSize, &data[14], 4);
        memcpy(&bw, &data[18], 4);
        memcpy(&bh, &data[22], 4);
        memcpy(&bpp, &data[28], 2);
        memcpy(&biComp, &data[30], 4);
        w = static_cast<uint32_t>(bw > 0 ? bw : -bw);
        h = static_cast<uint32_t>(bh > 0 ? bh : -bh);
        dataOff = offBits;
        if (biComp == 0x31545844) { fmt = DXGI_FORMAT_BC1_UNORM; blockBytes = 8; }
        else if (biComp == 0x33545844) { fmt = DXGI_FORMAT_BC2_UNORM; blockBytes = 16; }
        else if (biComp == 0x35545844) { fmt = DXGI_FORMAT_BC3_UNORM; blockBytes = 16; }
        if (fmt != DXGI_FORMAT_UNKNOWN) {
            // FSX DXT BMPs store full mipmap chain down to 1x1
            uint32_t dim = (w > h) ? w : h;
            mips = 1;
            while (dim > 1) { dim >>= 1; ++mips; }
        } else if (biComp == 0 && (bpp == 8 || bpp == 24 || bpp == 32) && w > 0 && h > 0 && offBits < data.size()) {
            const uint32_t rowStride = ((w * (bpp / 8u)) + 3u) & ~3u;
            if (static_cast<size_t>(offBits) + static_cast<size_t>(rowStride) * h <= data.size()) {
                std::vector<uint8_t> bgra(static_cast<size_t>(w) * h * 4u, 255);
                const size_t palOff = 14u + biSize;
                for (uint32_t y = 0; y < h; ++y) {
                    uint32_t srcY = (bh > 0) ? (h - 1u - y) : y;
                    const uint8_t* srcRow = &data[offBits + static_cast<size_t>(srcY) * rowStride];
                    uint8_t* dstRow = &bgra[static_cast<size_t>(y) * w * 4u];
                    for (uint32_t x = 0; x < w; ++x) {
                        if (bpp == 8) {
                            uint8_t idx = srcRow[x];
                            size_t po = palOff + static_cast<size_t>(idx) * 4u;
                            if (po + 4 <= offBits) {
                                dstRow[x * 4 + 0] = data[po + 0];
                                dstRow[x * 4 + 1] = data[po + 1];
                                dstRow[x * 4 + 2] = data[po + 2];
                                dstRow[x * 4 + 3] = 255;
                            }
                        } else if (bpp == 24) {
                            dstRow[x * 4 + 0] = srcRow[x * 3 + 0];
                            dstRow[x * 4 + 1] = srcRow[x * 3 + 1];
                            dstRow[x * 4 + 2] = srcRow[x * 3 + 2];
                            dstRow[x * 4 + 3] = 255;
                        } else {
                            memcpy(&dstRow[x * 4], &srcRow[x * 4], 4);
                        }
                    }
                }
                D3D11_TEXTURE2D_DESC td = {};
                td.Width = w; td.Height = h; td.MipLevels = 0; td.ArraySize = 1;
                td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
                td.SampleDesc.Count = 1;
                td.Usage = D3D11_USAGE_DEFAULT;
                td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
                td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
                ID3D11Texture2D* tex = nullptr;
                ID3D11ShaderResourceView* srv = nullptr;
                if (SUCCEEDED(g_dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
                    D3D11_SHADER_RESOURCE_VIEW_DESC srvd = {};
                    srvd.Format = td.Format;
                    srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                    srvd.Texture2D.MipLevels = static_cast<UINT>(-1);
                    srvd.Texture2D.MostDetailedMip = 0;
                    if (SUCCEEDED(g_dev->CreateShaderResourceView(tex, &srvd, &srv)) && srv) {
                        g_ctx->UpdateSubresource(tex, 0, nullptr, bgra.data(), w * 4u, 0);
                        g_ctx->GenerateMips(srv);
                    }
                    tex->Release();
                    if (srv) return srv;
                }
                fprintf(stderr, "[G3D] WARNING: BMP GenerateMips failed for '%s' (%ux%u), falling back to MipLevels=1\n",
                        path ? path : "?", w, h);
                td.MipLevels = 1; td.Usage = D3D11_USAGE_IMMUTABLE;
                td.BindFlags = D3D11_BIND_SHADER_RESOURCE; td.MiscFlags = 0;
                D3D11_SUBRESOURCE_DATA sd = {bgra.data(), w * 4u, 0};
                if (FAILED(g_dev->CreateTexture2D(&td, &sd, &tex)) || !tex) return nullptr;
                g_dev->CreateShaderResourceView(tex, nullptr, &srv);
                tex->Release();
                return srv;
            }
        }
    }

    if (fmt == DXGI_FORMAT_UNKNOWN || w == 0 || h == 0 || dataOff >= data.size()) return nullptr;

    std::vector<D3D11_SUBRESOURCE_DATA> subData;
    size_t off = dataOff;
    uint32_t mw = w, mh = h;
    uint32_t validMips = 0;
    for (uint32_t m = 0; m < mips; ++m) {
        uint32_t pitch = 0, sz = 0;
        if (blockBytes == 4) {
            pitch = mw * 4;
            sz = pitch * mh;
        } else {
            uint32_t bw = (mw + 3) / 4; if (bw < 1) bw = 1;
            uint32_t bh = (mh + 3) / 4; if (bh < 1) bh = 1;
            pitch = bw * blockBytes;
            sz = pitch * bh;
        }
        if (off + sz > data.size()) break;
        D3D11_SUBRESOURCE_DATA sd = {};
        sd.pSysMem = &data[off];
        sd.SysMemPitch = pitch;
        subData.push_back(sd);
        off += sz;
        ++validMips;
        mw = (mw > 1) ? (mw >> 1) : 1;
        mh = (mh > 1) ? (mh >> 1) : 1;
    }
    if (validMips == 0) return nullptr;

    D3D11_TEXTURE2D_DESC td = {};
    td.Width = w;
    td.Height = h;
    td.ArraySize = 1;
    td.Format = fmt;
    td.SampleDesc.Count = 1;
    ID3D11Texture2D* tex = nullptr;
    ID3D11ShaderResourceView* srv = nullptr;
    if (validMips == 1 && blockBytes == 4 && g_ctx &&
        (fmt == DXGI_FORMAT_B8G8R8A8_UNORM || fmt == DXGI_FORMAT_B8G8R8X8_UNORM || fmt == DXGI_FORMAT_R8G8B8A8_UNORM)) {
        td.MipLevels = 0;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
        td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        if (SUCCEEDED(g_dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
            D3D11_SHADER_RESOURCE_VIEW_DESC srvd = {};
            srvd.Format = fmt;
            srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            srvd.Texture2D.MipLevels = static_cast<UINT>(-1);
            srvd.Texture2D.MostDetailedMip = 0;
            if (SUCCEEDED(g_dev->CreateShaderResourceView(tex, &srvd, &srv)) && srv) {
                g_ctx->UpdateSubresource(tex, 0, nullptr, subData[0].pSysMem, subData[0].SysMemPitch, 0);
                g_ctx->GenerateMips(srv);
            }
            tex->Release();
            if (srv) return srv;
        }
    }
    if (validMips == 1) {
        fprintf(stderr, "[G3D] WARNING: DDS texture '%s' (%ux%u fmt=%u) loaded with MipLevels=1\n",
                path ? path : "?", w, h, static_cast<unsigned>(fmt));
    }
    td.MipLevels = validMips;
    td.Usage = D3D11_USAGE_IMMUTABLE;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    td.MiscFlags = 0;
    if (FAILED(g_dev->CreateTexture2D(&td, subData.data(), &tex)) || !tex) return nullptr;
    g_dev->CreateShaderResourceView(tex, nullptr, &srv);
    tex->Release();
    return srv;
}

static const char* get_fsx_root() {
    static char s_root[MAX_PATH] = {};
    if (s_root[0]) return s_root;
    DWORD n = GetEnvironmentVariableA("FSX_ROOT", s_root, sizeof(s_root));
    if (n == 0 || n >= sizeof(s_root)) {
        _snprintf_s(s_root, sizeof(s_root), _TRUNCATE, "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX");
    }
    return s_root;
}

static ID3D11ShaderResourceView* load_fsx_rel_srv(const char* relPath) {
    char full[MAX_PATH] = {};
    _snprintf_s(full, sizeof(full), _TRUNCATE, "%s\\%s", get_fsx_root(), relPath);
    return load_fsx_texture_srv(full);
}

static ID3D11ShaderResourceView* load_scenery_tex_cached(const char* texName, const char* primaryDir) {
    if (!g_dev || !texName || !*texName) return nullptr;
    std::string key;
    if (primaryDir && *primaryDir) { key += primaryDir; key += "|"; }
    for (const char* p = texName; *p; ++p) key.push_back(static_cast<char>(tolower(static_cast<unsigned char>(*p))));
    auto it = g_sceneryTexCache.find(key);
    if (it != g_sceneryTexCache.end()) return it->second;

    auto tryDir = [&](const char* dir) -> ID3D11ShaderResourceView* {
        if (!dir || !*dir) return nullptr;
        std::string full = std::string(dir) + texName;
        if (ID3D11ShaderResourceView* s = load_fsx_texture_srv(full.c_str())) return s;
        size_t dot = full.find_last_of('.');
        if (dot != std::string::npos) {
            std::string ext = full.substr(dot);
            std::string alt = full.substr(0, dot);
            if (_stricmp(ext.c_str(), ".dds") == 0) alt += ".bmp";
            else if (_stricmp(ext.c_str(), ".bmp") == 0) alt += ".dds";
            if (alt.size() != full.size() || _stricmp(alt.c_str(), full.c_str()) != 0) {
                if (ID3D11ShaderResourceView* s = load_fsx_texture_srv(alt.c_str())) return s;
            }
        }
        return nullptr;
    };

    ID3D11ShaderResourceView* srv = tryDir(primaryDir);
    if (!srv && (strchr(texName, '\\') != nullptr || strchr(texName, '/') != nullptr)) {
        char rootDir[MAX_PATH] = {};
        _snprintf_s(rootDir, sizeof(rootDir), _TRUNCATE, "%s\\", get_fsx_root());
        srv = tryDir(rootDir);
    }
    if (!srv) {
        char gDir[MAX_PATH] = {};
        _snprintf_s(gDir, sizeof(gDir), _TRUNCATE, "%s\\Scenery\\Global\\Texture\\", get_fsx_root());
        srv = tryDir(gDir);
    }
    if (!srv) {
        char rDir[MAX_PATH] = {};
        _snprintf_s(rDir, sizeof(rDir), _TRUNCATE, "%s\\Texture\\", get_fsx_root());
        srv = tryDir(rDir);
    }
    g_sceneryTexCache[key] = srv;
    return srv;
}

// Authentic FSX g3d.dll GenericBuilding texture tables (VA 0x207c2798 / 0x207c2f50 / 0x207c47b0)
static const char* const kGbRoofTex[38] = {
    nullptr, nullptr, nullptr, nullptr,
    "roof1.dds", "roof2.dds", "roof3.dds", "roof4.dds", "roof5.dds",
    "flatroof_1.dds", "flatroof_2.dds", "flatroof_3.dds", "flatroof_4.dds",
    "flatroof_5.dds", "flatroof_6.dds", "flatroof_7.dds", "flatroof_8.dds",
    "tileroof_1.dds", "tileroof_2.dds", "tileroof_3.dds", "tileroof_4.dds", "tileroof_5.dds",
    "blueroof.dds", "blueroof2.dds", "blueroof3.dds", "dkgray.dds",
    "dkgrayroof.dds", "dkgrayroof3.dds", "ltgrayroof.dds", "ltgrayroof2.dds", "mdgrayroof.dds",
    "tanroof.dds", "tanroof2.dds", "tanroof3.dds",
    "lightgravelroof.dds", "darkgravelroof.dds", "shingleroof.dds", "corrugatedroof.dds"
};
static const char* const kGbWinTex[120] = {
    nullptr, nullptr, nullptr, nullptr,
    "br_apt1w.dds", "br_apt2w.dds", "br_apt3w.dds", "br_apt4w.dds", "br_apt5w.dds", "br_apt6w.dds",
    "fr_apt1w.dds", "fr_apt2w.dds", "fr_apt3w.dds", "fr_apt4w.dds",
    "gr_apt1w.dds", "gr_apt2w.dds", "gr_apt3w.dds", "gr_apt4w.dds", "gr_apt5w.dds", "gr_apt6w.dds",
    "ap_w1.dds", "ap_w2.dds", "ap_w3.dds", "ap_w4.dds", "ap_w5.dds", "ap_w6.dds",
    "gv_w1.dds", "gv_w2.dds", "gv_w3.dds",
    "wh_w1.dds", "wh_w2.dds", "wh_w3.dds", "wh_w4.dds", "wh_w5.dds", "wh_w6.dds",
    "sky_w_black1.dds", "sky_w_black2.dds", "sky_w_black3.dds",
    "sky_w_blue1.dds", "sky_w_blue2.dds", "sky_w_blue3.dds",
    "sky_w_dkgray1.dds", "sky_w_dkgray2.dds", "sky_w_dkgray3.dds",
    "sky_w_ltgray1.dds", "sky_w_ltgray2.dds", "sky_w_ltgray3.dds", "sky_w_ltgray4.dds",
    "sky_w_midgray1.dds", "sky_w_midgray2.dds", "sky_w_midgray3.dds",
    "sky_w_red1.dds", "sky_w_red2.dds", "sky_w_red3.dds",
    "sky_w_tan1.dds", "sky_w_tan2.dds", "sky_w_tan3.dds",
    "sky_w_white1.dds", "sky_w_white2.dds", "sky_w_white3.dds",
    "air_w1.dds", "air_w2.dds", "air_w3.dds", "air_w4.dds", "air_w5.dds",
    "air_w6.dds", "air_w7.dds", "air_w8.dds", "air_w9.dds", "air_w10.dds",
    "ba_w1.dds", "ba_w2.dds", "ba_w3.dds", "ba_w4.dds", "ba_w5.dds", "ap_w7.dds",
    "sky_w_black4.dds", "sky_w_black5.dds", "sky_w_blue4.dds", "sky_w_dkgray4.dds",
    "sky_w_midgray4.dds", "sky_w_midgray5.dds", "sky_w_midgray6.dds", "sky_w_tan4.dds", "sky_w_white4.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "parkinggarage.dds", "parkinggarage.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds"
};
static const char* const kGbTbTex[76] = {
    nullptr, nullptr, nullptr, nullptr,
    "br_apt1_2.dds", "br_apt3_4.dds", "br_apt5_6.dds",
    "fr_apt1_2.dds", "fr_apt3_4.dds",
    "gr_apt1_2.dds", "gr_apt3_4.dds", "gr_apt5_6.dds",
    "ap_tb1_2.dds", "ap_tb3_4.dds", "ap_tb5_6.dds",
    "gv_tb1_2.dds", "gv_tb3_4.dds",
    "wh_tb1_2.dds", "wh_tb3_4.dds",
    "sky_tb_black1_2.dds", "sky_tb_black3_4.dds",
    "sky_tb_blue1_2.dds", "sky_tb_blue3_4.dds",
    "sky_tb_dkgray1_2.dds", "sky_tb_dkgray3_4.dds",
    "sky_tb_ltgray1_2.dds", "sky_tb_ltgray3_4.dds",
    "sky_tb_midgray1_2.dds", "sky_tb_midgray3_4.dds",
    "sky_tb_red1_2.dds", "sky_tb_red3_4.dds",
    "sky_tb_tan1_2.dds", "sky_tb_tan3_4.dds",
    "sky_tb_white1_2.dds", "sky_tb_white3_4.dds",
    "air_tb1_2.dds", "air_tb3_4.dds", "air_tb5_6.dds", "air_tb7_8.dds", "air_tb9_10.dds",
    "ba_tb1_2.dds", "ba_tb3_4.dds", "sky_tb_tan5_6.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "smallairport.dds", "mediumairport.dds", "largeairport.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds",
    "airporthangars_small.dds", "airporthangars_medium.dds", "airporthangars_large.dds"
};

static ID3D11ShaderResourceView* resolve_gb_tex(uint16_t rawId, bool isRoof, bool isWindowOrEncoded, float& outV0, float& outV1) {
    outV0 = 0.0f; outV1 = 1.0f;
    const char* name = nullptr;
    if (isRoof) {
        if (rawId < 38) name = kGbRoofTex[rawId];
    } else if (isWindowOrEncoded) {
        if (rawId >= 2000 && rawId < 2038) {
            name = kGbRoofTex[rawId - 2000];
        } else if (rawId >= 1000 && rawId < 1120) {
            name = kGbWinTex[rawId - 1000];
        } else if (rawId < 120) {
            name = kGbWinTex[rawId];
        }
    } else {
        uint16_t idx = rawId >> 1;
        if (idx < 76) {
            name = kGbTbTex[idx];
            if (idx < 43) {
                if (rawId & 1) { outV0 = 0.5f; outV1 = 1.0f; }
                else           { outV0 = 0.0f; outV1 = 0.5f; }
            }
        }
    }
    return name ? load_scenery_tex_cached(name, nullptr) : nullptr;
}

} // namespace

extern "C" {

static float g_viewportAspect = 16.0f / 9.0f;

int __cdecl G3D_Init(void) {
    if (g_g3dReady) return 0;

    g_hG2d = LoadLibraryA("g2d.dll");
    if (!g_hG2d) return -1;

    using GetPtrFn = void*(__cdecl*)(void);
    auto pGetDev = reinterpret_cast<GetPtrFn>(reinterpret_cast<void*>(GetProcAddress(g_hG2d, MAKEINTRESOURCEA(18))));
    auto pGetCtx = reinterpret_cast<GetPtrFn>(reinterpret_cast<void*>(GetProcAddress(g_hG2d, MAKEINTRESOURCEA(19))));
    if (!pGetDev || !pGetCtx) return -1;

    g_dev = static_cast<ID3D11Device*>(pGetDev());
    g_ctx = static_cast<ID3D11DeviceContext*>(pGetCtx());
    if (!g_dev || !g_ctx) return -1;

    ID3DBlob* vsBlob = nullptr;
    ID3DBlob* psBlob = nullptr;
    ID3DBlob* errBlob = nullptr;

    std::string hlslSrc = std::string(kCleanRoomHlsl1) + kCleanRoomHlsl2 + kCleanRoomHlsl3;
    HRESULT hr = D3DCompile(hlslSrc.c_str(), hlslSrc.size(), "fsx_3d.hlsl",
                            nullptr, nullptr, "VS_Main", "vs_5_0", 0, 0, &vsBlob, &errBlob);
    if (errBlob) {
        if (FAILED(hr)) {
            fprintf(stderr, "[G3D] VS_Main D3DCompile ERROR:\n%s\n", static_cast<const char*>(errBlob->GetBufferPointer()));
            fflush(stderr);
        }
        errBlob->Release(); errBlob = nullptr;
    }
    if (FAILED(hr) || !vsBlob) return -1;

    hr = D3DCompile(hlslSrc.c_str(), hlslSrc.size(), "fsx_3d.hlsl",
                    nullptr, nullptr, "PS_Main", "ps_5_0", 0, 0, &psBlob, &errBlob);
    if (errBlob) {
        if (FAILED(hr)) {
            fprintf(stderr, "[G3D] PS_Main D3DCompile ERROR:\n%s\n", static_cast<const char*>(errBlob->GetBufferPointer()));
            fflush(stderr);
            OutputDebugStringA(static_cast<const char*>(errBlob->GetBufferPointer()));
        }
        errBlob->Release(); errBlob = nullptr;
    }
    if (FAILED(hr) || !psBlob) {
        vsBlob->Release();
        return -1;
    }

    hr = g_dev->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &g_vs);
    if (SUCCEEDED(hr)) {
        hr = g_dev->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &g_ps);
    }

    const D3D11_INPUT_ELEMENT_DESC layoutDesc[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 28, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 1, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 36, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    if (SUCCEEDED(hr)) {
        hr = g_dev->CreateInputLayout(layoutDesc, 4, vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), &g_layout);
    }
    vsBlob->Release();
    psBlob->Release();
    if (FAILED(hr)) return -1;

    // Build dynamic 3D terrain mesh centered around camera cell (seamless infinite flight)
    std::vector<uint32_t> indices;
    indices.reserve((kGridN - 1) * (kGridN - 1) * 6);
    for (int gz = 0; gz < kGridN - 1; ++gz) {
        for (int gx = 0; gx < kGridN - 1; ++gx) {
            uint32_t i0 = static_cast<uint32_t>(gz * kGridN + gx);
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + kGridN;
            uint32_t i3 = i2 + 1;
            indices.push_back(i0); indices.push_back(i2); indices.push_back(i1);
            indices.push_back(i1); indices.push_back(i2); indices.push_back(i3);
        }
    }
    g_terrainIdxCount = static_cast<UINT>(indices.size());

    D3D11_BUFFER_DESC vbd = {};
    vbd.ByteWidth = static_cast<UINT>((kGridN - 1) * (kGridN - 1) * 4 * sizeof(VertexPosColor));
    vbd.Usage = D3D11_USAGE_DYNAMIC;
    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(g_dev->CreateBuffer(&vbd, nullptr, &g_terrainVb))) return -1;

    D3D11_BUFFER_DESC ibd = {};
    ibd.ByteWidth = static_cast<UINT>(indices.size() * sizeof(uint32_t));
    ibd.Usage = D3D11_USAGE_DYNAMIC;
    ibd.BindFlags = D3D11_BIND_INDEX_BUFFER;
    ibd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    D3D11_SUBRESOURCE_DATA iInit = {indices.data(), 0, 0};
    if (FAILED(g_dev->CreateBuffer(&ibd, &iInit, &g_terrainIb))) return -1;

    // Dynamic runway geometry buffer (asphalt + centerlines from BGL)
    D3D11_BUFFER_DESC rbd = {};
    rbd.ByteWidth = kMaxRunwayVerts * sizeof(VertexPosColor);
    rbd.Usage = D3D11_USAGE_DYNAMIC;
    rbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    rbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(g_dev->CreateBuffer(&rbd, nullptr, &g_runwayVb))) return -1;

    D3D11_BUFFER_DESC abbd = {};
    abbd.ByteWidth = kMaxApBgVerts * sizeof(VertexPosColor);
    abbd.Usage = D3D11_USAGE_DYNAMIC;
    abbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    abbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(g_dev->CreateBuffer(&abbd, nullptr, &g_apBgVb))) return -1;

    D3D11_BUFFER_DESC atbd = {};
    atbd.ByteWidth = kMaxAgnTreeVerts * sizeof(VertexPosColor);
    atbd.Usage = D3D11_USAGE_DYNAMIC;
    atbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    atbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(g_dev->CreateBuffer(&atbd, nullptr, &g_agnTreeVb))) return -1;

    D3D11_BUFFER_DESC abgbd = {};
    abgbd.ByteWidth = kMaxAgnBldgVerts * sizeof(VertexPosColor);
    abgbd.Usage = D3D11_USAGE_DYNAMIC;
    abgbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    abgbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(g_dev->CreateBuffer(&abgbd, nullptr, &g_agnBldgVb))) return -1;

    D3D11_BUFFER_DESC vcbd = {};
    vcbd.ByteWidth = kMaxVecVerts * sizeof(VertexPosColor);
    vcbd.Usage = D3D11_USAGE_DYNAMIC;
    vcbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vcbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    g_dev->CreateBuffer(&vcbd, nullptr, &g_vecVb);

    D3D11_BUFFER_DESC nlbd = {};
    nlbd.ByteWidth = 64 * sizeof(VertexPosColor);
    nlbd.Usage = D3D11_USAGE_DYNAMIC;
    nlbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    nlbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    g_dev->CreateBuffer(&nlbd, nullptr, &g_navLightVb);

    // Fixed HUD aircraft reticle (screen-space NDC)
    const VertexPosColor hudVerts[6] = {
        { 0.0f,   0.04f, 0.0f, 1.0f, 0.85f, 0.20f, 1.0f, 0.0f, 0.0f},
        { 0.045f,-0.03f, 0.0f, 1.0f, 0.85f, 0.20f, 1.0f, 0.0f, 0.0f},
        {-0.045f,-0.03f, 0.0f, 1.0f, 0.85f, 0.20f, 1.0f, 0.0f, 0.0f},
        {-0.12f,  0.005f,0.0f, 0.20f, 0.95f, 0.35f, 1.0f, 0.0f, 0.0f},
        { 0.12f,  0.005f,0.0f, 0.20f, 0.95f, 0.35f, 1.0f, 0.0f, 0.0f},
        { 0.0f,  -0.005f,0.0f, 0.20f, 0.95f, 0.35f, 1.0f, 0.0f, 0.0f},
    };
    D3D11_BUFFER_DESC hbd = {};
    hbd.ByteWidth = sizeof(hudVerts);
    hbd.Usage = D3D11_USAGE_IMMUTABLE;
    hbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA hInit = {hudVerts, 0, 0};
    if (FAILED(g_dev->CreateBuffer(&hbd, &hInit, &g_hudVb))) return -1;

    D3D11_BUFFER_DESC cbd = {};
    cbd.ByteWidth = sizeof(FrameConstants);
    cbd.Usage = D3D11_USAGE_DEFAULT;
    cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    if (FAILED(g_dev->CreateBuffer(&cbd, nullptr, &g_cb))) return -1;

    // Dynamic Lighting & 2-Cascade Texel-Snapped CSM Shadow Pipeline (toggleable for lower-spec PCs)
    {
        static const char* kShadowDepthVsHlsl = R"(
cbuffer FrameConstants : register(b0) { matrix transform; };
struct VS_IN { float3 pos : POSITION; float4 col : COLOR; float2 uv : TEXCOORD0; float4 blendW : TEXCOORD1; };
float4 VS_Shadow(VS_IN input) : SV_POSITION { return mul(float4(input.pos, 1.0f), transform); }
)";
        ID3DBlob* sBlob = nullptr;
        ID3DBlob* sErr = nullptr;
        if (SUCCEEDED(D3DCompile(kShadowDepthVsHlsl, strlen(kShadowDepthVsHlsl), "fsx_shadow_depth", nullptr, nullptr, "VS_Shadow", "vs_4_0", 0, 0, &sBlob, &sErr)) && sBlob) {
            g_dev->CreateVertexShader(sBlob->GetBufferPointer(), sBlob->GetBufferSize(), nullptr, &g_shadowVs);
            sBlob->Release();
        }
        if (sErr) { sErr->Release(); sErr = nullptr; }

        static const char* kShadowAlphaHlsl = R"(
cbuffer FrameConstants : register(b0) { matrix transform; };
Texture2D    g_tex  : register(t0);
SamplerState g_samp : register(s0);
struct VS_IN  { float3 pos : POSITION; float4 col : COLOR; float2 uv : TEXCOORD0; float4 blendW : TEXCOORD1; };
struct VS_OUT { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; };
VS_OUT VS_ShadowAlpha(VS_IN input) {
    VS_OUT o;
    o.pos = mul(float4(input.pos, 1.0f), transform);
    o.uv  = input.uv;
    return o;
}
void PS_ShadowAlpha(VS_OUT input) {
    clip(g_tex.Sample(g_samp, input.uv).a - 0.35f);
}
)";
        ID3DBlob* aVsBlob = nullptr;
        ID3DBlob* aPsBlob = nullptr;
        if (SUCCEEDED(D3DCompile(kShadowAlphaHlsl, strlen(kShadowAlphaHlsl), "fsx_shadow_alpha", nullptr, nullptr, "VS_ShadowAlpha", "vs_4_0", 0, 0, &aVsBlob, &sErr)) && aVsBlob) {
            g_dev->CreateVertexShader(aVsBlob->GetBufferPointer(), aVsBlob->GetBufferSize(), nullptr, &g_shadowAlphaVs);
            aVsBlob->Release();
        }
        if (sErr) { sErr->Release(); sErr = nullptr; }
        if (SUCCEEDED(D3DCompile(kShadowAlphaHlsl, strlen(kShadowAlphaHlsl), "fsx_shadow_alpha", nullptr, nullptr, "PS_ShadowAlpha", "ps_4_0", 0, 0, &aPsBlob, &sErr)) && aPsBlob) {
            g_dev->CreatePixelShader(aPsBlob->GetBufferPointer(), aPsBlob->GetBufferSize(), nullptr, &g_shadowAlphaPs);
            aPsBlob->Release();
        }
        if (sErr) sErr->Release();

        D3D11_BUFFER_DESC lcbd = {};
        lcbd.ByteWidth = sizeof(openfsx::rendering::LightingFrameCB);
        lcbd.Usage = D3D11_USAGE_DEFAULT;
        lcbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        g_dev->CreateBuffer(&lcbd, nullptr, &g_lightingCb);

        D3D11_BUFFER_DESC sbd = {};
        sbd.ByteWidth = sizeof(openfsx::rendering::GpuDynamicLight) * openfsx::rendering::kMaxDynamicLights;
        sbd.Usage = D3D11_USAGE_DYNAMIC;
        sbd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        sbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        sbd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
        sbd.StructureByteStride = sizeof(openfsx::rendering::GpuDynamicLight);
        if (SUCCEEDED(g_dev->CreateBuffer(&sbd, nullptr, &g_dynLightsBuf)) && g_dynLightsBuf) {
            D3D11_SHADER_RESOURCE_VIEW_DESC srvd = {};
            srvd.Format = DXGI_FORMAT_UNKNOWN;
            srvd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
            srvd.Buffer.FirstElement = 0;
            srvd.Buffer.NumElements = openfsx::rendering::kMaxDynamicLights;
            g_dev->CreateShaderResourceView(g_dynLightsBuf, &srvd, &g_dynLightsSrv);
        }

        D3D11_TEXTURE2D_DESC csmTd = {};
        csmTd.Width = openfsx::rendering::kShadowMapSize;
        csmTd.Height = openfsx::rendering::kShadowMapSize;
        csmTd.MipLevels = 1;
        csmTd.ArraySize = openfsx::rendering::kNumShadowCascades;
        csmTd.Format = DXGI_FORMAT_R32_TYPELESS;
        csmTd.SampleDesc.Count = 1;
        csmTd.Usage = D3D11_USAGE_DEFAULT;
        csmTd.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
        if (SUCCEEDED(g_dev->CreateTexture2D(&csmTd, nullptr, &g_shadowCsmTex)) && g_shadowCsmTex) {
            D3D11_SHADER_RESOURCE_VIEW_DESC csmSrvd = {};
            csmSrvd.Format = DXGI_FORMAT_R32_FLOAT;
            csmSrvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
            csmSrvd.Texture2DArray.MostDetailedMip = 0;
            csmSrvd.Texture2DArray.MipLevels = 1;
            csmSrvd.Texture2DArray.FirstArraySlice = 0;
            csmSrvd.Texture2DArray.ArraySize = openfsx::rendering::kNumShadowCascades;
            g_dev->CreateShaderResourceView(g_shadowCsmTex, &csmSrvd, &g_shadowCsmSrv);

            for (UINT ci = 0; ci < openfsx::rendering::kNumShadowCascades; ++ci) {
                D3D11_DEPTH_STENCIL_VIEW_DESC dsvd = {};
                dsvd.Format = DXGI_FORMAT_D32_FLOAT;
                dsvd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2DARRAY;
                dsvd.Texture2DArray.MipSlice = 0;
                dsvd.Texture2DArray.FirstArraySlice = ci;
                dsvd.Texture2DArray.ArraySize = 1;
                g_dev->CreateDepthStencilView(g_shadowCsmTex, &dsvd, &g_shadowCsmDsv[ci]);
            }
        }

        // Dedicated tight 1024x1024 (~4m) VC shadow frustum (Texture2DArray[2] matches t14 type in PS_Main)
        D3D11_TEXTURE2D_DESC vsmTd = {};
        vsmTd.Width = openfsx::rendering::kVcShadowMapSize;
        vsmTd.Height = openfsx::rendering::kVcShadowMapSize;
        vsmTd.MipLevels = 1;
        vsmTd.ArraySize = openfsx::rendering::kNumShadowCascades;
        vsmTd.Format = DXGI_FORMAT_R32_TYPELESS;
        vsmTd.SampleDesc.Count = 1;
        vsmTd.Usage = D3D11_USAGE_DEFAULT;
        vsmTd.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
        if (SUCCEEDED(g_dev->CreateTexture2D(&vsmTd, nullptr, &g_vcShadowTex)) && g_vcShadowTex) {
            D3D11_SHADER_RESOURCE_VIEW_DESC vsmSrvd = {};
            vsmSrvd.Format = DXGI_FORMAT_R32_FLOAT;
            vsmSrvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
            vsmSrvd.Texture2DArray.MostDetailedMip = 0;
            vsmSrvd.Texture2DArray.MipLevels = 1;
            vsmSrvd.Texture2DArray.FirstArraySlice = 0;
            vsmSrvd.Texture2DArray.ArraySize = openfsx::rendering::kNumShadowCascades;
            g_dev->CreateShaderResourceView(g_vcShadowTex, &vsmSrvd, &g_vcShadowSrv);

            D3D11_DEPTH_STENCIL_VIEW_DESC vdsvd = {};
            vdsvd.Format = DXGI_FORMAT_D32_FLOAT;
            vdsvd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2DARRAY;
            vdsvd.Texture2DArray.MipSlice = 0;
            vdsvd.Texture2DArray.FirstArraySlice = 0;
            vdsvd.Texture2DArray.ArraySize = 1;
            g_dev->CreateDepthStencilView(g_vcShadowTex, &vdsvd, &g_vcShadowDsv);
        }

        D3D11_RASTERIZER_DESC srs = {};
        srs.FillMode = D3D11_FILL_SOLID;
        srs.CullMode = D3D11_CULL_NONE;
        srs.DepthClipEnable = TRUE;
        srs.DepthBias = 120;
        srs.SlopeScaledDepthBias = 1.35f;
        g_dev->CreateRasterizerState(&srs, &g_rsShadow);

        D3D11_SAMPLER_DESC scmp = {};
        scmp.Filter = D3D11_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT;
        scmp.AddressU = D3D11_TEXTURE_ADDRESS_BORDER;
        scmp.AddressV = D3D11_TEXTURE_ADDRESS_BORDER;
        scmp.AddressW = D3D11_TEXTURE_ADDRESS_BORDER;
        scmp.BorderColor[0] = scmp.BorderColor[1] = scmp.BorderColor[2] = scmp.BorderColor[3] = 1.0f;
        scmp.ComparisonFunc = D3D11_COMPARISON_LESS_EQUAL;
        scmp.MaxLOD = D3D11_FLOAT32_MAX;
        g_dev->CreateSamplerState(&scmp, &g_shadowCmpSamp);
    }

    D3D11_RASTERIZER_DESC rsDesc = {};
    rsDesc.FillMode = D3D11_FILL_SOLID;
    rsDesc.CullMode = D3D11_CULL_NONE;
    rsDesc.MultisampleEnable = TRUE;
    rsDesc.AntialiasedLineEnable = TRUE;
    g_dev->CreateRasterizerState(&rsDesc, &g_rsSolid);

    // Reverse-Z depth biases: positive values pull decals/runways/markings closer to camera.
    rsDesc.DepthBias = 4;
    rsDesc.SlopeScaledDepthBias = 1.0f;
    g_dev->CreateRasterizerState(&rsDesc, &g_rsApBg);

    rsDesc.DepthBias = 12;
    rsDesc.SlopeScaledDepthBias = 1.5f;
    g_dev->CreateRasterizerState(&rsDesc, &g_rsRunway);

    rsDesc.DepthBias = 24;
    rsDesc.SlopeScaledDepthBias = 2.0f;
    g_dev->CreateRasterizerState(&rsDesc, &g_rsMarkings);

    D3D11_RASTERIZER_DESC cloudRs = {};
    cloudRs.FillMode = D3D11_FILL_SOLID;
    cloudRs.CullMode = D3D11_CULL_FRONT;
    cloudRs.DepthClipEnable = TRUE;
    g_dev->CreateRasterizerState(&cloudRs, &g_rsCloud);

    // Reverse-Z main scene depth state (far = 0.0, near = 1.0)
    D3D11_DEPTH_STENCIL_DESC dsWorld = {};
    dsWorld.DepthEnable = TRUE;
    dsWorld.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dsWorld.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL;
    g_dev->CreateDepthStencilState(&dsWorld, &g_dsWorld);

    // Linear orthographic shadow maps keep standard LESS_EQUAL depth comparison
    D3D11_DEPTH_STENCIL_DESC dsShadow = {};
    dsShadow.DepthEnable = TRUE;
    dsShadow.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dsShadow.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    g_dev->CreateDepthStencilState(&dsShadow, &g_dsShadow);

    D3D11_DEPTH_STENCIL_DESC dsHud = {};
    dsHud.DepthEnable = FALSE;
    g_dev->CreateDepthStencilState(&dsHud, &g_dsHud);

    D3D11_DEPTH_STENCIL_DESC dsCloud = {};
    dsCloud.DepthEnable = TRUE;
    dsCloud.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dsCloud.DepthFunc = D3D11_COMPARISON_GREATER_EQUAL;
    g_dev->CreateDepthStencilState(&dsCloud, &g_dsCloud);

    D3D11_BLEND_DESC bsDesc = {};
    bsDesc.RenderTarget[0].BlendEnable = TRUE;
    bsDesc.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bsDesc.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bsDesc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bsDesc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bsDesc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
    bsDesc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bsDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    g_dev->CreateBlendState(&bsDesc, &g_bsAlpha);

    D3D11_BLEND_DESC addDesc = bsDesc;
    addDesc.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
    addDesc.RenderTarget[0].DestBlend = D3D11_BLEND_ONE;
    g_dev->CreateBlendState(&addDesc, &g_bsAdditive);

    // Alpha-to-Coverage blend state for smooth MSAA 4x tree/foliage silhouettes
    D3D11_BLEND_DESC a2cDesc = {};
    a2cDesc.AlphaToCoverageEnable = TRUE;
    a2cDesc.RenderTarget[0].BlendEnable = FALSE;
    a2cDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    g_dev->CreateBlendState(&a2cDesc, &g_bsAlphaToCov);

    D3D11_SAMPLER_DESC sampDesc = {};
    sampDesc.Filter = D3D11_FILTER_ANISOTROPIC;
    sampDesc.AddressU = D3D11_TEXTURE_ADDRESS_WRAP;
    sampDesc.AddressV = D3D11_TEXTURE_ADDRESS_WRAP;
    sampDesc.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
    sampDesc.MaxAnisotropy = 16;
    sampDesc.MipLODBias = 0.35f;
    sampDesc.MaxLOD = D3D11_FLOAT32_MAX;
    g_dev->CreateSamplerState(&sampDesc, &g_texSamp);

    D3D11_SAMPLER_DESC clampDesc = sampDesc;
    clampDesc.Filter = D3D11_FILTER_ANISOTROPIC;
    clampDesc.MaxAnisotropy = 16;
    clampDesc.MipLODBias = 0.0f;
    clampDesc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    clampDesc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    clampDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    g_dev->CreateSamplerState(&clampDesc, &g_clampSamp);

    // Anisotropic wave normal sampler with zero negative mip bias (prevents distant shimmering)
    D3D11_SAMPLER_DESC wbDesc = {};
    wbDesc.Filter = D3D11_FILTER_ANISOTROPIC;
    wbDesc.MaxAnisotropy = 16;
    wbDesc.AddressU = D3D11_TEXTURE_ADDRESS_WRAP;
    wbDesc.AddressV = D3D11_TEXTURE_ADDRESS_WRAP;
    wbDesc.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
    wbDesc.MipLODBias = 0.35f;
    wbDesc.MaxLOD = D3D11_FLOAT32_MAX;
    g_dev->CreateSamplerState(&wbDesc, &g_waterBumpSamp);

    {
        D3D11_TEXTURE2D_DESC wmd = {};
        wmd.Width = kWaterMaskN;
        wmd.Height = kWaterMaskN;
        wmd.MipLevels = 0; // Full mipmap chain for clean distant coastlines
        wmd.ArraySize = 1;
        wmd.Format = DXGI_FORMAT_R8G8_UNORM; // R = AA water mask, G = signed distance to shore (-300m..+300m)
        wmd.SampleDesc.Count = 1;
        wmd.Usage = D3D11_USAGE_DEFAULT;
        wmd.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
        wmd.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        D3D11_SHADER_RESOURCE_VIEW_DESC wsd = {};
        wsd.Format = wmd.Format;
        wsd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        wsd.Texture2D.MipLevels = static_cast<UINT>(-1);
        wsd.Texture2D.MostDetailedMip = 0;
        if (SUCCEEDED(g_dev->CreateTexture2D(&wmd, nullptr, &g_waterMaskTex)) && g_waterMaskTex) {
            g_dev->CreateShaderResourceView(g_waterMaskTex, &wsd, &g_waterMaskSrv);
        }
        // High-res inner camera bubble water mask (16.384 x 16.384 km -> 8.0 m/texel)
        if (SUCCEEDED(g_dev->CreateTexture2D(&wmd, nullptr, &g_waterMaskInnerTex)) && g_waterMaskInnerTex) {
            g_dev->CreateShaderResourceView(g_waterMaskInnerTex, &wsd, &g_waterMaskInnerSrv);
        }
    }

    // 640x360 mipmapped FSX-style planar mirror reflection RT (16:9 matching viewport)
    // Captures sky dome, 1:1 mirror-aligned clouds, and above-water terrain landmasses.
    {
        D3D11_TEXTURE2D_DESC rd = {};
        rd.Width = kWaterReflW;
        rd.Height = kWaterReflH;
        rd.MipLevels = 0;
        rd.ArraySize = 1;
        rd.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        rd.SampleDesc.Count = 1;
        rd.Usage = D3D11_USAGE_DEFAULT;
        rd.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
        rd.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        if (SUCCEEDED(g_dev->CreateTexture2D(&rd, nullptr, &g_waterReflTex)) && g_waterReflTex) {
            D3D11_SHADER_RESOURCE_VIEW_DESC rsd = {};
            rsd.Format = rd.Format;
            rsd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            rsd.Texture2D.MipLevels = static_cast<UINT>(-1);
            rsd.Texture2D.MostDetailedMip = 0;
            g_dev->CreateShaderResourceView(g_waterReflTex, &rsd, &g_waterReflSrv);
            g_dev->CreateRenderTargetView(g_waterReflTex, nullptr, &g_waterReflRtv);
            D3D11_TEXTURE2D_DESC dd = {};
            dd.Width = kWaterReflW;
            dd.Height = kWaterReflH;
            dd.MipLevels = 1;
            dd.ArraySize = 1;
            dd.Format = DXGI_FORMAT_D32_FLOAT;
            dd.SampleDesc.Count = 1;
            dd.Usage = D3D11_USAGE_DEFAULT;
            dd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
            if (SUCCEEDED(g_dev->CreateTexture2D(&dd, nullptr, &g_waterReflDepth)) && g_waterReflDepth) {
                g_dev->CreateDepthStencilView(g_waterReflDepth, nullptr, &g_waterReflDsv);
            }
        }
    }

    for (uint32_t i = 0; i < BUCKET_COUNT; ++i) g_bucketDraws[i] = 0;
    g_hTerr = LoadLibraryA("terrain.dll");
    if (g_hTerr) {
        g_pTerrElev    = reinterpret_cast<TerrElevFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(10))));
        g_pTerrIsWater = reinterpret_cast<TerrIsWaterFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(38))));
        g_pTerrRastWm  = reinterpret_cast<TerrRastWmFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(65))));
        g_pTerrLcTex   = reinterpret_cast<TerrGetLcTexFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(42))));
        g_pTerrApTex   = reinterpret_cast<TerrGetLcTexFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(43))));
        g_pTerrSlopeTex = reinterpret_cast<TerrGetSlopeTexFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(72))));
        g_pTerrGetMdl  = reinterpret_cast<TerrGetMdlFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(49))));
        g_pTerrExclAgn = reinterpret_cast<TerrExclAgnFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(50))));
        g_pTerrRegClass = reinterpret_cast<TerrRegClassFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(57))));
        g_pTerrPhotoCount     = reinterpret_cast<TerrPhotoCountFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(67))));
        g_pTerrPhotoFind      = reinterpret_cast<TerrPhotoFindFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(68))));
        g_pTerrPhotoDecode    = reinterpret_cast<TerrPhotoDecodeFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(69))));
        g_pTerrPhotoQuery     = reinterpret_cast<TerrPhotoQueryFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(70))));
        g_pTerrPhotoDecodeIdx = reinterpret_cast<TerrPhotoDecodeIdxFn>(reinterpret_cast<void*>(GetProcAddress(g_hTerr, MAKEINTRESOURCEA(71))));
    }
    g_agnDb.ensureLoaded(get_fsx_root());
    g_hWeather = LoadLibraryA("weather.dll");
    if (g_hWeather) {
        g_pGetSky = reinterpret_cast<WeatherGetSkyFn>(reinterpret_cast<void*>(GetProcAddress(g_hWeather, MAKEINTRESOURCEA(41))));
    }
    g_hVfx = LoadLibraryA("visualfx.dll");
    if (g_hVfx) {
        g_pVfxInit   = reinterpret_cast<VfxInitFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(1))));
        g_pVfxDeinit = reinterpret_cast<VfxDeinitFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(2))));
        g_pVfxEmit   = reinterpret_cast<VfxEmitFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(4))));
        g_pVfxTick   = reinterpret_cast<VfxTickFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(5))));
        g_pVfxCount  = reinterpret_cast<VfxCountFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(6))));
        g_pVfxGet    = reinterpret_cast<VfxGetFn>(reinterpret_cast<void*>(GetProcAddress(g_hVfx, MAKEINTRESOURCEA(7))));
        if (g_pVfxInit) g_pVfxInit(1024);
    }
    g_vfxLastTime = -1.0;
    g_vfxLastSpray = -10.0;
    g_vfxWasOnGround = true;
    g_terrainSrv     = load_fsx_rel_srv("Scenery\\World\\Texture\\027b2su1.bmp");
    g_detTexSrv      = load_fsx_rel_srv("Scenery\\World\\Texture\\detail1.bmp");
    g_cliffFallbackSrv = load_fsx_rel_srv("Scenery\\World\\Texture\\142b2su1.bmp");
    if (!g_cliffFallbackSrv) g_cliffFallbackSrv = load_fsx_rel_srv("Scenery\\World\\Texture\\139b2su1.bmp");
    g_cliffTexSrv    = g_cliffFallbackSrv;
    g_cliffTexPrefix.clear();
    g_rwyTexSrv      = load_fsx_rel_srv("Texture\\taxi_asphalt.dds");
    g_taxiTexSrv     = load_fsx_rel_srv("Texture\\taxi_asphalt.dds");
    g_apronTexSrv    = load_fsx_rel_srv("Texture\\taxi_concrete.dds");
    g_roadTexSrv     = load_fsx_rel_srv("Scenery\\World\\Texture\\hiway_2_lane_asphalt_su.bmp");
    if (!g_roadTexSrv) g_roadTexSrv = load_fsx_rel_srv("Texture\\taxi_asphalt.dds");
    g_rwyMarkTexSrv  = load_fsx_rel_srv("Texture\\runway_marks.dds");
    g_taxiMarkTexSrv = load_fsx_rel_srv("Texture\\taxiway_marks.dds");
    g_parkTexSrv     = load_fsx_rel_srv("Texture\\AirportParkingSpace.dds");
    g_bldgTexSrv     = load_fsx_rel_srv("Texture\\BLD_Concrete_Concrete_1.dds");
    g_roofTexSrv     = load_fsx_rel_srv("Texture\\roof_Europe_Central.dds");
    g_treeTexSrv  = load_fsx_rel_srv("Scenery\\Global\\Texture\\veg_Broadleaf_MesquiteOlive.dds");
    if (!g_treeTexSrv) g_treeTexSrv = load_fsx_rel_srv("Scenery\\Global\\Texture\\veg_acacia1.dds");
    g_skyTexSrv      = load_fsx_rel_srv("Texture\\sky_afternoon_0.bmp");
    g_cloudTexSrv    = load_fsx_rel_srv("Texture\\cumulus01.bmp");
    g_cloudTex2Srv   = load_fsx_rel_srv("Texture\\cumulus02.bmp");
    g_cumulusFewSrv  = load_fsx_rel_srv("Texture\\cumulus_few.bmp");

    auto loadFsxCld = [&](const char* relName, FsxCldGroup& out) -> bool {
        char path[MAX_PATH] = {};
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Weather\\clouds\\%s", get_fsx_root(), relName);
        FILE* fp = nullptr;
        if (fopen_s(&fp, path, "rb") != 0 || !fp) return false;
        fseek(fp, 0, SEEK_END);
        long sz = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        if (sz < 66) { fclose(fp); return false; }
        std::vector<uint8_t> buf(static_cast<size_t>(sz));
        fread(buf.data(), 1, buf.size(), fp);
        fclose(fp);
        uint32_t ver = 0, count = 0;
        memcpy(&ver, buf.data(), 4);
        memcpy(&count, buf.data() + 4, 4);
        if (ver != 0x238cu || count == 0 || count > 2000) return false;
        if (static_cast<size_t>(sz) < 66 + static_cast<size_t>(count) * 44) return false;
        char texName[15] = {};
        memcpy(texName, buf.data() + 8, 14);
        out.useTex02 = (_stricmp(texName, "Cumulus02.bmp") == 0);
        uint32_t numLevels = 0;
        memcpy(&numLevels, buf.data() + 22, 4);
        if (numLevels > 5) numLevels = 5;
        out.levels.clear();
        for (uint32_t i = 0; i < numLevels; ++i) {
            size_t lo = 26 + i * 8;
            float hp = 0.0f;
            memcpy(&hp, buf.data() + lo, 4);
            uint8_t b = buf[lo + 4], g = buf[lo + 5], r = buf[lo + 6], a = buf[lo + 7];
            out.levels.push_back({hp, r / 255.0f, g / 255.0f, b / 255.0f, a / 255.0f});
        }
        out.sprites.clear();
        out.sprites.reserve(count);
        out.minY = 1e9f; out.maxY = -1e9f;
        uint16_t maxGid = 0;
        for (uint32_t i = 0; i < count; ++i) {
            size_t so = 66 + static_cast<size_t>(i) * 44;
            FsxCldSprite sp = {};
            memcpy(&sp.x, buf.data() + so, 4);
            memcpy(&sp.y, buf.data() + so + 4, 4);
            memcpy(&sp.z, buf.data() + so + 8, 4);
            uint16_t w16 = 0, h16 = 0;
            memcpy(&sp.groupId, buf.data() + so + 12, 2);
            memcpy(&w16, buf.data() + so + 16, 2);
            memcpy(&h16, buf.data() + so + 18, 2);
            sp.w = static_cast<float>(w16);
            sp.h = static_cast<float>(h16);
            memcpy(&sp.u0, buf.data() + so + 28, 4);
            memcpy(&sp.v0, buf.data() + so + 32, 4);
            memcpy(&sp.u1, buf.data() + so + 36, 4);
            memcpy(&sp.v1, buf.data() + so + 40, 4);
            if (sp.y < out.minY) out.minY = sp.y;
            if (sp.y > out.maxY) out.maxY = sp.y;
            if (sp.groupId > maxGid) maxGid = sp.groupId;
            out.sprites.push_back(sp);
        }
        if (out.maxY <= out.minY + 1.0f) out.maxY = out.minY + 100.0f;
        std::vector<uint32_t> gcnt(static_cast<size_t>(maxGid) + 1, 0);
        out.groupCenters.assign(static_cast<size_t>(maxGid) + 1, XMFLOAT3(0, 0, 0));
        for (const auto& sp : out.sprites) {
            out.groupCenters[sp.groupId].x += sp.x;
            out.groupCenters[sp.groupId].y += sp.y;
            out.groupCenters[sp.groupId].z += sp.z;
            gcnt[sp.groupId]++;
        }
        for (size_t g = 0; g < out.groupCenters.size(); ++g) {
            if (gcnt[g] > 0) {
                float inv = 1.0f / static_cast<float>(gcnt[g]);
                out.groupCenters[g].x *= inv;
                out.groupCenters[g].y *= inv;
                out.groupCenters[g].z *= inv;
            }
        }
        return !out.sprites.empty();
    };
    g_cldHumilis.clear(); g_cldMediocris.clear(); g_cldCongestus.clear();
    const char* kHumFiles[] = {"_cumulusHumilis18-5.cld", "_cumulusHumilis18-6.cld", "_cumulusHumilis28-5.cld", "_cumulusHumilis28-6.cld"};
    const char* kMedFiles[] = {"_cumulusMediocris38-1.cld", "_cumulusMediocris38-2.cld", "_cumulusMediocris48-1.cld", "_cumulusMediocris48-2.cld"};
    const char* kConFiles[] = {"_cumulusCongestus28-1s.cld", "_cumulusCongestus28-2s.cld", "_cumulusCongestus38-1s.cld", "_cumulusCongestus38-2s.cld"};
    for (const char* fn : kHumFiles) { FsxCldGroup g; if (loadFsxCld(fn, g)) g_cldHumilis.push_back(std::move(g)); }
    for (const char* fn : kMedFiles) { FsxCldGroup g; if (loadFsxCld(fn, g)) g_cldMediocris.push_back(std::move(g)); }
    for (const char* fn : kConFiles) { FsxCldGroup g; if (loadFsxCld(fn, g)) g_cldCongestus.push_back(std::move(g)); }
    g_cumulusScatSrv = load_fsx_rel_srv("Texture\\cumulus_scattered.bmp");
    g_cumulusBknSrv  = load_fsx_rel_srv("Texture\\cumulus_broken.bmp");
    g_cbScatSrv      = load_fsx_rel_srv("Texture\\cumulonimbus_scattered.bmp");
    g_cirrusScatSrv  = load_fsx_rel_srv("Texture\\cirrus_few02.bmp");
    if (!g_cirrusScatSrv) g_cirrusScatSrv = load_fsx_rel_srv("Texture\\cirrus_scattered.bmp");
    g_cirrusBknSrv   = load_fsx_rel_srv("Texture\\cirrus_few.bmp");
    if (!g_cirrusBknSrv) g_cirrusBknSrv = load_fsx_rel_srv("Texture\\cirrus_broken.bmp");
    g_cirrusVar1Srv  = load_fsx_rel_srv("Texture\\cirrus_few01.bmp");
    g_cirrusVar3Srv  = load_fsx_rel_srv("Texture\\cirrus_few03.bmp");
    g_ovcTexSrv      = load_fsx_rel_srv("Texture\\stratus_overcast.bmp");
    g_ovcAboveTexSrv = load_fsx_rel_srv("Texture\\stratus_overcast_above.bmp");
    g_stormTexSrv    = load_fsx_rel_srv("Texture\\cumulonimbus_overcast.bmp");
    g_rainTexSrv     = load_fsx_rel_srv("Texture\\RainA.bmp");
    g_snowTexSrv     = load_fsx_rel_srv("Texture\\SnowA.bmp");
    g_waterTexSrv  = load_fsx_rel_srv("Texture\\OceanHeight20FieldLayer1.dds");
    g_waterTex2Srv = load_fsx_rel_srv("Texture\\OceanHeight20FieldLayer2.dds");
    g_waterTex3Srv = load_fsx_rel_srv("Texture\\OceanHeight20FieldLayer3.dds");
    g_waterDetSrv  = load_fsx_rel_srv("Texture\\OceanHeight20FieldLayer4.dds");
    if (!g_waterDetSrv) g_waterDetSrv = load_fsx_rel_srv("Texture\\OceanHeight20FieldHigh.dds");
    g_waterCapSrv  = load_fsx_rel_srv("Texture\\OceanHeight20FieldLayer5.dds");
    if (!g_waterCapSrv) g_waterCapSrv = load_fsx_rel_srv("Scenery\\World\\Texture\\water_detail01.bmp");

    // Build Sky Dome hemisphere (radius 18 km, centered on camera at draw time)
    {
        std::vector<VertexPosColor> skyVerts;
        const int kRings = 10, kSlices = 24;
        const float kR = 18000.0f;
        const float kPi = 3.14159265f;
        auto domePt = [&](int r, int s) -> VertexPosColor {
            float phi = (static_cast<float>(r) / kRings) * (kPi * 0.52f) - 0.04f; // slightly below horizon
            float theta = (static_cast<float>(s) / kSlices) * (kPi * 2.0f);
            float cp = cosf(phi), sp = sinf(phi);
            float x = kR * cp * cosf(theta);
            float y = kR * sp;
            float z = kR * cp * sinf(theta);
            float u = static_cast<float>(s) / kSlices;
            float v = 1.0f - (static_cast<float>(r) / kRings);
            return {x, y, z, 1.0f, 1.0f, 1.0f, 1.0f, u, v};
        };
        for (int r = 0; r < kRings; ++r) {
            for (int s = 0; s < kSlices; ++s) {
                VertexPosColor v0 = domePt(r, s);
                VertexPosColor v1 = domePt(r, s + 1);
                VertexPosColor v2 = domePt(r + 1, s + 1);
                VertexPosColor v3 = domePt(r + 1, s);
                skyVerts.push_back(v0); skyVerts.push_back(v1); skyVerts.push_back(v2);
                skyVerts.push_back(v0); skyVerts.push_back(v2); skyVerts.push_back(v3);
            }
        }
        g_skyVertCount = static_cast<UINT>(skyVerts.size());
        D3D11_BUFFER_DESC sbd = {};
        sbd.ByteWidth = static_cast<UINT>(skyVerts.size() * sizeof(VertexPosColor));
        sbd.Usage = D3D11_USAGE_IMMUTABLE;
        sbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA sInit = {skyVerts.data(), 0, 0};
        g_dev->CreateBuffer(&sbd, &sInit, &g_skyVb);
    }

    // Build 3D Volumetric Cloud Slab Proxy Box ([-24km..+24km] x [1500m..2600m])
    {
        std::vector<VertexPosColor> cloudVerts;
        const float R = 24000.0f, y0 = 1500.0f, y1 = 2600.0f;
        auto pushFace = [&](VertexPosColor a, VertexPosColor b, VertexPosColor c, VertexPosColor d) {
            cloudVerts.push_back(a); cloudVerts.push_back(b); cloudVerts.push_back(c);
            cloudVerts.push_back(a); cloudVerts.push_back(c); cloudVerts.push_back(d);
        };
        VertexPosColor b0 = {-R, y0, -R, 1,1,1,1}, b1 = { R, y0, -R, 1,1,1,1};
        VertexPosColor b2 = { R, y0,  R, 1,1,1,1}, b3 = {-R, y0,  R, 1,1,1,1};
        VertexPosColor t0 = {-R, y1, -R, 1,1,1,1}, t1 = { R, y1, -R, 1,1,1,1};
        VertexPosColor t2 = { R, y1,  R, 1,1,1,1}, t3 = {-R, y1,  R, 1,1,1,1};
        pushFace(b0, b1, b2, b3); // bottom
        pushFace(t0, t3, t2, t1); // top
        pushFace(b0, t0, t1, b1); // -Z
        pushFace(b1, t1, t2, b2); // +X
        pushFace(b2, t2, t3, b3); // +Z
        pushFace(b3, t3, t0, b0); // -X

        g_cloudVertCount = static_cast<UINT>(cloudVerts.size());
        D3D11_BUFFER_DESC cbd2 = {};
        cbd2.ByteWidth = static_cast<UINT>(cloudVerts.size() * sizeof(VertexPosColor));
        cbd2.Usage = D3D11_USAGE_IMMUTABLE;
        cbd2.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA cInit = {cloudVerts.data(), 0, 0};
        g_dev->CreateBuffer(&cbd2, &cInit, &g_cloudVb);
    }

    // Build Curved Horizon-to-Horizon Overcast Bitmap Canopy (for OVC / Storm / Snow)
    {
        std::vector<VertexPosColor> ovcVerts;
        const int kRings = 10, kSlices = 32;
        const float kMaxR = 28000.0f;
        const float kPi = 3.14159265f;
        auto ovcPt = [&](int r, int s) -> VertexPosColor {
            float t = static_cast<float>(r) / kRings;
            float rad = kMaxR * t;
            float theta = (static_cast<float>(s) / kSlices) * (kPi * 2.0f);
            float x = rad * cosf(theta);
            float z = rad * sinf(theta);
            float y = -1150.0f * t * t; // gently curves down toward horizon so no flat edge shows
            float alpha = 1.0f;
            float u = x / 6000.0f;
            float v = z / 6000.0f;
            return {x, y, z, 0.86f, 0.88f, 0.92f, alpha, u, v};
        };
        for (int r = 0; r < kRings; ++r) {
            for (int s = 0; s < kSlices; ++s) {
                VertexPosColor v0 = ovcPt(r, s);
                VertexPosColor v1 = ovcPt(r + 1, s);
                VertexPosColor v2 = ovcPt(r + 1, s + 1);
                VertexPosColor v3 = ovcPt(r, s + 1);
                ovcVerts.push_back(v0); ovcVerts.push_back(v1); ovcVerts.push_back(v2);
                ovcVerts.push_back(v0); ovcVerts.push_back(v2); ovcVerts.push_back(v3);
            }
        }
        g_ovcVertCount = static_cast<UINT>(ovcVerts.size());
        D3D11_BUFFER_DESC obd = {};
        obd.ByteWidth = static_cast<UINT>(ovcVerts.size() * sizeof(VertexPosColor));
        obd.Usage = D3D11_USAGE_IMMUTABLE;
        obd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA oInit = {ovcVerts.data(), 0, 0};
        g_dev->CreateBuffer(&obd, &oInit, &g_ovcVb);
    }

    // Build 3-shell Camera-Centered Precipitation Cylinder (FSX RainA.bmp / SnowA.bmp)
    {
        std::vector<VertexPosColor> pcVerts;
        const float radii[3] = {3.2f, 6.8f, 12.0f};
        const float alphas[3] = {0.42f, 0.32f, 0.22f};
        const int kSegs = 20;
        const float kPi = 3.14159265f;
        const float kHalfH = 60.0f; // tall enough so pitching camera down/up never exposes cylinder rim
        for (int s = 0; s < 3; ++s) {
            float rad = radii[s], al = alphas[s];
            float uRep = 3.0f + s * 2.0f;
            float vRep = (1.5f + s * 0.5f) * 6.0f;
            for (int i = 0; i < kSegs; ++i) {
                float a0 = (static_cast<float>(i) / kSegs) * 2.0f * kPi;
                float a1 = (static_cast<float>(i + 1) / kSegs) * 2.0f * kPi;
                float x0 = rad * cosf(a0), z0 = rad * sinf(a0);
                float x1 = rad * cosf(a1), z1 = rad * sinf(a1);
                float u0 = (static_cast<float>(i) / kSegs) * uRep;
                float u1 = (static_cast<float>(i + 1) / kSegs) * uRep;
                // blendW.x = vertical fade (0 at top/bottom rim, 1 in middle)
                VertexPosColor p0 = {x0, -kHalfH, z0, 0.90f, 0.93f, 0.98f, al, u0, vRep, 0.0f, 0, 0, 0};
                VertexPosColor p1 = {x1, -kHalfH, z1, 0.90f, 0.93f, 0.98f, al, u1, vRep, 0.0f, 0, 0, 0};
                VertexPosColor p2 = {x1, -kHalfH * 0.45f, z1, 0.90f, 0.93f, 0.98f, al, u1, vRep * 0.725f, 1.0f, 0, 0, 0};
                VertexPosColor p3 = {x0, -kHalfH * 0.45f, z0, 0.90f, 0.93f, 0.98f, al, u0, vRep * 0.725f, 1.0f, 0, 0, 0};
                VertexPosColor p4 = {x1,  kHalfH * 0.45f, z1, 0.90f, 0.93f, 0.98f, al, u1, vRep * 0.275f, 1.0f, 0, 0, 0};
                VertexPosColor p5 = {x0,  kHalfH * 0.45f, z0, 0.90f, 0.93f, 0.98f, al, u0, vRep * 0.275f, 1.0f, 0, 0, 0};
                VertexPosColor p6 = {x1,  kHalfH, z1, 0.90f, 0.93f, 0.98f, al, u1, 0.0f, 0.0f, 0, 0, 0};
                VertexPosColor p7 = {x0,  kHalfH, z0, 0.90f, 0.93f, 0.98f, al, u0, 0.0f, 0.0f, 0, 0, 0};
                pcVerts.push_back(p0); pcVerts.push_back(p1); pcVerts.push_back(p2);
                pcVerts.push_back(p0); pcVerts.push_back(p2); pcVerts.push_back(p3);
                pcVerts.push_back(p3); pcVerts.push_back(p2); pcVerts.push_back(p4);
                pcVerts.push_back(p3); pcVerts.push_back(p4); pcVerts.push_back(p5);
                pcVerts.push_back(p5); pcVerts.push_back(p4); pcVerts.push_back(p6);
                pcVerts.push_back(p5); pcVerts.push_back(p6); pcVerts.push_back(p7);
            }
        }
        g_precipCylVertCount = static_cast<UINT>(pcVerts.size());
        D3D11_BUFFER_DESC pcbd = {};
        pcbd.ByteWidth = static_cast<UINT>(pcVerts.size() * sizeof(VertexPosColor));
        pcbd.Usage = D3D11_USAGE_IMMUTABLE;
        pcbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA pcInit = {pcVerts.data(), 0, 0};
        g_dev->CreateBuffer(&pcbd, &pcInit, &g_precipCylVb);
    }
    g_lastCellX = 0x7fffffff;
    g_lastCellZ = 0x7fffffff;
    g_g3dReady = true;
    return 0;
}

void __cdecl G3D_Deinit(void) {
    g_g3dReady = false;
    if (g_chunkWorker.joinable()) g_chunkWorker.join();
    g_chunkBuilding = false;
    g_chunkReady = false;
    g_chunkCenterX = 1e9f;
    g_chunkCenterZ = 1e9f;
    g_pTerrElev = nullptr;
    g_pTerrIsWater = nullptr;
    g_pTerrRastWm  = nullptr;
    g_pTerrLcTex = nullptr;
    g_pTerrApTex = nullptr;
    g_pTerrSlopeTex = nullptr;
    g_cliffTexSrv = nullptr;
    g_cliffTexPrefix.clear();
    g_pTerrGetMdl = nullptr;
    g_pTerrExclAgn = nullptr;
    g_pTerrRegClass = nullptr;
    g_pTerrPhotoCount     = nullptr;
    g_pTerrPhotoFind      = nullptr;
    g_pTerrPhotoDecode    = nullptr;
    g_pTerrPhotoQuery     = nullptr;
    g_pTerrPhotoDecodeIdx = nullptr;
    for (auto& kv : g_photoCache) {
        if (kv.second.srv)   kv.second.srv->Release();
        if (kv.second.lmSrv) kv.second.lmSrv->Release();
    }
    g_photoCache.clear();
    g_photoDrawList.clear();
    if (g_photoVb) { g_photoVb->Release(); g_photoVb = nullptr; g_photoVbCap = 0; }
    g_photoLoggedOnce = false;
    g_vecStrips.clear();
    {
        std::lock_guard<std::mutex> lk(g_riverSegMtx);
        g_riverSegs.clear();
    }
    {
        std::lock_guard<std::mutex> lk(g_roadSegMtx);
        g_roadSegs.clear();
    }
    g_vecDrawList.clear();
    g_vecLmSrvs.clear();
    g_vecIsWater.clear();
    g_vecIsShore.clear();
    g_agnTreeDrawList.clear();
    g_agnBldgDrawList.clear();
    g_agnTreeBucketsCpu.clear();
    g_agnBldgBucketsCpu.clear();
    g_agnMeshCache.clear();
    g_agnCache.clear();
    if (g_vecVb) { g_vecVb->Release(); g_vecVb = nullptr; }
    if (g_detTexSrv) { g_detTexSrv->Release(); g_detTexSrv = nullptr; }
    if (g_cliffFallbackSrv) { g_cliffFallbackSrv->Release(); g_cliffFallbackSrv = nullptr; }
    g_hasWaterMask = false;
    g_hasWaterMaskInner = false;
    g_wmLoggedOnce = false;
    if (g_vfxVb) { g_vfxVb->Release(); g_vfxVb = nullptr; }
    for (auto& kv : g_fxTexCache) if (kv.second) kv.second->Release();
    g_fxTexCache.clear();
    g_fxTouchdown = {}; g_fxWater = {};
    if (g_pVfxDeinit) g_pVfxDeinit();
    if (g_hVfx) { FreeLibrary(g_hVfx); g_hVfx = nullptr; }
    g_pVfxInit = nullptr; g_pVfxDeinit = nullptr; g_pVfxEmit = nullptr;
    g_pVfxTick = nullptr; g_pVfxCount = nullptr; g_pVfxGet = nullptr;
    if (g_hTerr) { FreeLibrary(g_hTerr); g_hTerr = nullptr; }
    for (auto& kv : g_lcSrvCache) if (kv.second) kv.second->Release();
    g_lcSrvCache.clear();
    for (auto& kv : g_lcLmSrvCache) if (kv.second) kv.second->Release();
    g_lcLmSrvCache.clear();
    g_lcSrvToLm.clear();
    g_lcVarsCache.clear();
    g_terrainBatches.clear();
    g_qtBatches.clear();
    for (auto* srv : g_mdlSrvs) if (srv) srv->Release();
    g_mdlSrvs.clear();
    g_mdlBatches.clear();
    g_mdlScen.clear();
    g_mdlBaseTrans.clear();
    g_mdlStreams.clear();
    g_mdlNodeMats.clear();
    g_pGetSky = nullptr;
    if (g_hWeather) { FreeLibrary(g_hWeather); g_hWeather = nullptr; }
    for (int ai = 0; ai < kMaxAiMdlSlots; ++ai) {
        if (g_aiMdlAssets[ai].vb) { g_aiMdlAssets[ai].vb->Release(); g_aiMdlAssets[ai].vb = nullptr; }
        if (g_aiMdlAssets[ai].ib) { g_aiMdlAssets[ai].ib->Release(); g_aiMdlAssets[ai].ib = nullptr; }
        g_aiMdlAssets[ai].idxCount = 0;
        g_aiMdlAssets[ai].srvs.clear();
        g_aiMdlAssets[ai].batches.clear();
    }
    g_aiDrawList.clear();
    if (g_jetwayVb) { g_jetwayVb->Release(); g_jetwayVb = nullptr; }
    g_jetwayDrawList.clear();
    if (g_shadowCmpSamp) { g_shadowCmpSamp->Release(); g_shadowCmpSamp = nullptr; }
    if (g_rsShadow)      { g_rsShadow->Release();      g_rsShadow = nullptr; }
    for (UINT ci = 0; ci < openfsx::rendering::kNumShadowCascades; ++ci) {
        if (g_shadowCsmDsv[ci]) { g_shadowCsmDsv[ci]->Release(); g_shadowCsmDsv[ci] = nullptr; }
    }
    if (g_shadowCsmSrv)  { g_shadowCsmSrv->Release();  g_shadowCsmSrv = nullptr; }
    if (g_shadowCsmTex)  { g_shadowCsmTex->Release();  g_shadowCsmTex = nullptr; }
    if (g_vcShadowDsv)   { g_vcShadowDsv->Release();   g_vcShadowDsv = nullptr; }
    if (g_vcShadowSrv)   { g_vcShadowSrv->Release();   g_vcShadowSrv = nullptr; }
    if (g_vcShadowTex)   { g_vcShadowTex->Release();   g_vcShadowTex = nullptr; }
    if (g_dynLightsSrv)  { g_dynLightsSrv->Release();  g_dynLightsSrv = nullptr; }
    if (g_dynLightsBuf)  { g_dynLightsBuf->Release();  g_dynLightsBuf = nullptr; }
    if (g_lightingCb)    { g_lightingCb->Release();    g_lightingCb = nullptr; }
    if (g_shadowAlphaPs) { g_shadowAlphaPs->Release(); g_shadowAlphaPs = nullptr; }
    if (g_shadowAlphaVs) { g_shadowAlphaVs->Release(); g_shadowAlphaVs = nullptr; }
    if (g_shadowVs)      { g_shadowVs->Release();      g_shadowVs = nullptr; }
    if (g_waterReflDsv)   { g_waterReflDsv->Release();   g_waterReflDsv = nullptr; }
    if (g_waterReflDepth) { g_waterReflDepth->Release(); g_waterReflDepth = nullptr; }
    if (g_waterReflRtv)   { g_waterReflRtv->Release();   g_waterReflRtv = nullptr; }
    if (g_waterReflSrv)   { g_waterReflSrv->Release();   g_waterReflSrv = nullptr; }
    if (g_waterReflTex)   { g_waterReflTex->Release();   g_waterReflTex = nullptr; }
    g_lastCldVertCount = 0;
    g_lastCldSrv = nullptr;
    if (g_waterMaskInnerSrv) { g_waterMaskInnerSrv->Release(); g_waterMaskInnerSrv = nullptr; }
    if (g_waterMaskInnerTex) { g_waterMaskInnerTex->Release(); g_waterMaskInnerTex = nullptr; }
    if (g_waterMaskSrv)  { g_waterMaskSrv->Release();  g_waterMaskSrv = nullptr; }
    if (g_waterMaskTex)  { g_waterMaskTex->Release();  g_waterMaskTex = nullptr; }
    if (g_waterBumpSamp) { g_waterBumpSamp->Release(); g_waterBumpSamp = nullptr; }
    if (g_clampSamp)     { g_clampSamp->Release();     g_clampSamp = nullptr; }
    if (g_waterCapSrv)  { g_waterCapSrv->Release();  g_waterCapSrv = nullptr; }
    if (g_waterDetSrv)  { g_waterDetSrv->Release();  g_waterDetSrv = nullptr; }
    if (g_waterTex3Srv) { g_waterTex3Srv->Release(); g_waterTex3Srv = nullptr; }
    if (g_waterTex2Srv) { g_waterTex2Srv->Release(); g_waterTex2Srv = nullptr; }
    if (g_waterTexSrv)  { g_waterTexSrv->Release();  g_waterTexSrv = nullptr; }
    if (g_shadowVb)       { g_shadowVb->Release();       g_shadowVb = nullptr; }
    if (g_precipCylVb)    { g_precipCylVb->Release();    g_precipCylVb = nullptr; }
    if (g_precipVb)       { g_precipVb->Release();       g_precipVb = nullptr; }
    if (g_ovcPuffVb)      { g_ovcPuffVb->Release();      g_ovcPuffVb = nullptr; }
    if (g_ovcVb)          { g_ovcVb->Release();          g_ovcVb = nullptr; }
    g_cldHumilis.clear(); g_cldMediocris.clear(); g_cldCongestus.clear();
    if (g_cldVb)          { g_cldVb->Release();          g_cldVb = nullptr; }
    if (g_cloudVb)        { g_cloudVb->Release();        g_cloudVb = nullptr; }
    if (g_snowTexSrv)     { g_snowTexSrv->Release();     g_snowTexSrv = nullptr; }
    if (g_rainTexSrv)     { g_rainTexSrv->Release();     g_rainTexSrv = nullptr; }
    if (g_stormTexSrv)    { g_stormTexSrv->Release();    g_stormTexSrv = nullptr; }
    if (g_ovcAboveTexSrv) { g_ovcAboveTexSrv->Release(); g_ovcAboveTexSrv = nullptr; }
    if (g_ovcTexSrv)      { g_ovcTexSrv->Release();      g_ovcTexSrv = nullptr; }
    if (g_cirrusVar3Srv)  { g_cirrusVar3Srv->Release();  g_cirrusVar3Srv = nullptr; }
    if (g_cirrusVar1Srv)  { g_cirrusVar1Srv->Release();  g_cirrusVar1Srv = nullptr; }
    if (g_cirrusBknSrv)   { g_cirrusBknSrv->Release();   g_cirrusBknSrv = nullptr; }
    if (g_cirrusScatSrv)  { g_cirrusScatSrv->Release();  g_cirrusScatSrv = nullptr; }
    if (g_cbScatSrv)      { g_cbScatSrv->Release();      g_cbScatSrv = nullptr; }
    if (g_cumulusBknSrv)  { g_cumulusBknSrv->Release();  g_cumulusBknSrv = nullptr; }
    if (g_cumulusScatSrv) { g_cumulusScatSrv->Release(); g_cumulusScatSrv = nullptr; }
    if (g_cumulusFewSrv)  { g_cumulusFewSrv->Release();  g_cumulusFewSrv = nullptr; }
    if (g_cloudTex2Srv)   { g_cloudTex2Srv->Release();   g_cloudTex2Srv = nullptr; }
    if (g_cloudTexSrv)    { g_cloudTexSrv->Release();    g_cloudTexSrv = nullptr; }
    if (g_skyVb)       { g_skyVb->Release();       g_skyVb = nullptr; }
    if (g_rsCloud)     { g_rsCloud->Release();     g_rsCloud = nullptr; }
    if (g_dsCloud)     { g_dsCloud->Release();     g_dsCloud = nullptr; }
    if (g_treeTexSrv)  { g_treeTexSrv->Release();  g_treeTexSrv = nullptr; }
    if (g_roofTexSrv)     { g_roofTexSrv->Release();     g_roofTexSrv = nullptr; }
    if (g_bldgTexSrv)     { g_bldgTexSrv->Release();     g_bldgTexSrv = nullptr; }
    if (g_parkTexSrv)     { g_parkTexSrv->Release();     g_parkTexSrv = nullptr; }
    if (g_taxiMarkTexSrv) { g_taxiMarkTexSrv->Release(); g_taxiMarkTexSrv = nullptr; }
    if (g_rwyMarkTexSrv)  { g_rwyMarkTexSrv->Release();  g_rwyMarkTexSrv = nullptr; }
    if (g_roadTexSrv)     { g_roadTexSrv->Release();     g_roadTexSrv = nullptr; }
    if (g_apronTexSrv) { g_apronTexSrv->Release(); g_apronTexSrv = nullptr; }
    if (g_taxiTexSrv)  { g_taxiTexSrv->Release();  g_taxiTexSrv = nullptr; }
    if (g_rwyTexSrv)   { g_rwyTexSrv->Release();   g_rwyTexSrv = nullptr; }
    for (auto& kv : g_surfTexCache) if (kv.second) kv.second->Release();
    g_surfTexCache.clear();
    if (g_terrainSrv)  { g_terrainSrv->Release();  g_terrainSrv = nullptr; }
    g_aceRenderer.release();
    g_b737Tex.release();
    g_vcGauges.release();
    if (g_vcTexSamp)     { g_vcTexSamp->Release();     g_vcTexSamp = nullptr; }
    if (g_vcTex2dVb)     { g_vcTex2dVb->Release();     g_vcTex2dVb = nullptr; }
    if (g_vcTex2dLayout) { g_vcTex2dLayout->Release(); g_vcTex2dLayout = nullptr; }
    if (g_vcTex2dPs)     { g_vcTex2dPs->Release();     g_vcTex2dPs = nullptr; }
    if (g_vcTex2dVs)     { g_vcTex2dVs->Release();     g_vcTex2dVs = nullptr; }
    if (g_vc2dVb)        { g_vc2dVb->Release();        g_vc2dVb = nullptr; }
    if (g_vc2dLayout)    { g_vc2dLayout->Release();    g_vc2dLayout = nullptr; }
    if (g_vc2dPs)        { g_vc2dPs->Release();        g_vc2dPs = nullptr; }
    if (g_vc2dVs)        { g_vc2dVs->Release();        g_vc2dVs = nullptr; }
    if (g_kaDecalsSrv)   { g_kaDecalsSrv->Release();   g_kaDecalsSrv = nullptr; }
    if (g_vcFmcVb)       { g_vcFmcVb->Release();       g_vcFmcVb = nullptr; }
    if (g_vcFmcSrv)      { g_vcFmcSrv->Release();      g_vcFmcSrv = nullptr; }
    if (g_vcFmcTex)      { g_vcFmcTex->Release();      g_vcFmcTex = nullptr; }
    if (g_regDecalSrv)   { g_regDecalSrv->Release();   g_regDecalSrv = nullptr; }
    if (g_regDecalTex)   { g_regDecalTex->Release();   g_regDecalTex = nullptr; }
    g_vcFmcQuadsBuilt = false;
    if (g_vcB737Srv)     { g_vcB737Srv->Release();     g_vcB737Srv = nullptr; }
    if (g_vcB737Rtv)     { g_vcB737Rtv->Release();     g_vcB737Rtv = nullptr; }
    if (g_vcSrv4)        { g_vcSrv4->Release();        g_vcSrv4 = nullptr; }
    if (g_vcRtv4)        { g_vcRtv4->Release();        g_vcRtv4 = nullptr; }
    if (g_vcSrv3)        { g_vcSrv3->Release();        g_vcSrv3 = nullptr; }
    if (g_vcRtv3)        { g_vcRtv3->Release();        g_vcRtv3 = nullptr; }
    if (g_vcSrv2)        { g_vcSrv2->Release();        g_vcSrv2 = nullptr; }
    if (g_vcRtv2)        { g_vcRtv2->Release();        g_vcRtv2 = nullptr; }
    if (g_vcSrv1)        { g_vcSrv1->Release();        g_vcSrv1 = nullptr; }
    if (g_vcRtv1)        { g_vcRtv1->Release();        g_vcRtv1 = nullptr; }
    if (g_texSamp)    { g_texSamp->Release();    g_texSamp = nullptr; }
    if (g_bsAlphaToCov) { g_bsAlphaToCov->Release(); g_bsAlphaToCov = nullptr; }
    if (g_bsAdditive)   { g_bsAdditive->Release();   g_bsAdditive = nullptr; }
    if (g_bsAlpha)    { g_bsAlpha->Release();    g_bsAlpha = nullptr; }
    if (g_dsHud)      { g_dsHud->Release();      g_dsHud = nullptr; }
    if (g_dsShadow)  { g_dsShadow->Release();  g_dsShadow = nullptr; }
    if (g_dsWorld)   { g_dsWorld->Release();   g_dsWorld = nullptr; }
    if (g_rsMarkings){ g_rsMarkings->Release();g_rsMarkings = nullptr; }
    if (g_rsRunway)  { g_rsRunway->Release();  g_rsRunway = nullptr; }
    if (g_rsApBg)    { g_rsApBg->Release();    g_rsApBg = nullptr; }
    if (g_rsSolid)   { g_rsSolid->Release();   g_rsSolid = nullptr; }
    if (g_cb)        { g_cb->Release();        g_cb = nullptr; }
    if (g_hudVb)     { g_hudVb->Release();     g_hudVb = nullptr; }
    if (g_mdlIb)     { g_mdlIb->Release();     g_mdlIb = nullptr; }
    if (g_mdlVb)     { g_mdlVb->Release();     g_mdlVb = nullptr; }
    if (g_runwayVb)  { g_runwayVb->Release();  g_runwayVb = nullptr; }
    if (g_apBgVb)    { g_apBgVb->Release();    g_apBgVb = nullptr; }
    if (g_agnTreeVb) { g_agnTreeVb->Release(); g_agnTreeVb = nullptr; }
    if (g_navLightVb) { g_navLightVb->Release(); g_navLightVb = nullptr; }
    if (g_agnBldgVb) { g_agnBldgVb->Release(); g_agnBldgVb = nullptr; }
    if (g_gbVb)      { g_gbVb->Release();      g_gbVb = nullptr; }
    g_gbVbCap = 0;
    g_gbBuckets.clear();
    g_gbDrawList.clear();
    for (auto& kv : g_staticMdlAssets) {
        if (kv.second.vb) kv.second.vb->Release();
        if (kv.second.ib) kv.second.ib->Release();
    }
    g_staticMdlAssets.clear();
    g_staticMdlPlacements.clear();
    for (auto& kv : g_sceneryTexCache) {
        if (kv.second) kv.second->Release();
    }
    g_sceneryTexCache.clear();
    g_agnTreeDrawList.clear();
    g_agnBldgDrawList.clear();
    g_agnTreeBucketsCpu.clear();
    g_agnBldgBucketsCpu.clear();
    g_agnCache.clear();
    g_apBgVerts.clear();
    g_apBgBatches.clear();
    if (g_qtIb)      { g_qtIb->Release();      g_qtIb = nullptr; }
    if (g_qtVb)      { g_qtVb->Release();      g_qtVb = nullptr; }
    g_qtVbCap = 0; g_qtIbCap = 0; g_qtIdxCount = 0; g_qtLeafCount = 0;
    if (g_terrainIb) { g_terrainIb->Release(); g_terrainIb = nullptr; }
    g_mdlIdxCount = 0;
    g_runwayVerts.clear();
    g_roadSurfVerts.clear();
    g_rwyMarkVerts.clear();
    g_taxiMarkVerts.clear();
    g_parkVerts.clear();
    g_bldgSurfVerts.clear();
    g_bldgRoofVerts.clear();
    g_signVerts.clear();
    g_runwayGeoms.clear();
    g_holdShortPts.clear();
    g_standCounter = 0;
    g_lightVerts.clear();
    g_markingVerts.clear();
    if (g_terrainVb) { g_terrainVb->Release(); g_terrainVb = nullptr; }
    if (g_layout)    { g_layout->Release();    g_layout = nullptr; }
    if (g_ps)        { g_ps->Release();        g_ps = nullptr; }
    if (g_vs)        { g_vs->Release();        g_vs = nullptr; }
    g_ctx = nullptr;
    g_dev = nullptr;
    if (g_hG2d) {
        FreeLibrary(g_hG2d);
        g_hG2d = nullptr;
    }
}

void __cdecl G3D_SetCameraAttitude(float pitchDeg, float bankDeg, float altMeters) {
    g_pitchDeg = pitchDeg;
    g_bankDeg  = bankDeg;
    g_camAlt   = (altMeters > 20.0f) ? altMeters : 20.0f;
}

void __cdecl G3D_SetCameraWorldPos(float xMeters, float zMeters, float headingDeg) {
    g_camX = xMeters;
    g_camZ = zMeters;
    g_headingDeg = headingDeg;
}

static ID3D11ShaderResourceView* get_or_load_lc_srv(const char* prefix, uint32_t seed, char* outVarChar = nullptr) {
    if (!prefix || !*prefix) return g_terrainSrv;
    auto& vars = g_lcVarsCache[prefix];
    if (vars.empty()) {
        static const char kVarChars[] = "0123456789abcdef";
        char texDir[MAX_PATH] = {};
        _snprintf_s(texDir, sizeof(texDir), _TRUNCATE, "%s\\Scenery\\World\\Texture\\", get_fsx_root());
        for (int i = 0; i < 16; ++i) {
            char path[512];
            _snprintf_s(path, sizeof(path), _TRUNCATE, "%s%s%c.bmp", texDir, prefix, kVarChars[i]);
            if (GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES) {
                char vc[2] = {kVarChars[i], '\0'};
                vars.emplace_back(std::string(vc) + "|" + path);
            }
        }
        if (vars.empty()) return g_terrainSrv;
    }
    const std::string& entry = vars[seed % vars.size()];
    if (outVarChar && !entry.empty()) *outVarChar = entry[0];
    const std::string chosen = (entry.size() > 2) ? entry.substr(2) : entry;
    ID3D11ShaderResourceView* srv = nullptr;
    auto it = g_lcSrvCache.find(chosen);
    if (it != g_lcSrvCache.end()) {
        srv = it->second;
    } else {
        srv = load_fsx_texture_srv(chosen.c_str());
        g_lcSrvCache[chosen] = srv;
    }
    // Resolve optional FSX landclass night texture (<prefix5>lm<var>.bmp) once per daytime SRV.
    if (srv && g_lcSrvToLm.find(srv) == g_lcSrvToLm.end()) {
        ID3D11ShaderResourceView* lmSrv = nullptr;
        if (strlen(prefix) >= 7) {
            char lmPrefix[32] = {};
            _snprintf_s(lmPrefix, sizeof(lmPrefix), _TRUNCATE, "%s", prefix);
            lmPrefix[5] = 'l';
            lmPrefix[6] = 'm';
            char varCh = (!entry.empty()) ? entry[0] : '1';
            std::string lmKey = std::string(lmPrefix) + varCh;
            auto lmit = g_lcLmSrvCache.find(lmKey);
            if (lmit != g_lcLmSrvCache.end()) {
                lmSrv = lmit->second;
            } else {
                char texDir[MAX_PATH] = {};
                _snprintf_s(texDir, sizeof(texDir), _TRUNCATE, "%s\\Scenery\\World\\Texture\\", get_fsx_root());
                char lmPath[512] = {};
                _snprintf_s(lmPath, sizeof(lmPath), _TRUNCATE, "%s%s%c.bmp", texDir, lmPrefix, varCh);
                if (GetFileAttributesA(lmPath) == INVALID_FILE_ATTRIBUTES) {
                    static const char kVarChars[] = "0123456789abcdef";
                    for (int i = 0; i < 16; ++i) {
                        _snprintf_s(lmPath, sizeof(lmPath), _TRUNCATE, "%s%s%c.bmp", texDir, lmPrefix, kVarChars[i]);
                        if (GetFileAttributesA(lmPath) != INVALID_FILE_ATTRIBUTES) break;
                        lmPath[0] = '\0';
                    }
                }
                if (lmPath[0]) lmSrv = load_fsx_texture_srv(lmPath);
                g_lcLmSrvCache[lmKey] = lmSrv;
            }
        }
        g_lcSrvToLm[srv] = lmSrv;
    }
    return srv ? srv : g_terrainSrv;
}

static char choose_lc_variant_char(const char* prefix, uint32_t seed) {
    static const char kVarChars[] = "0123456789abcdef";
    char texDir[MAX_PATH] = {};
    _snprintf_s(texDir, sizeof(texDir), _TRUNCATE, "%s\\Scenery\\World\\Texture\\", get_fsx_root());
    std::vector<char> avail;
    avail.reserve(16);
    for (int i = 0; i < 16; ++i) {
        char path[512];
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s%s%c.bmp", texDir, prefix, kVarChars[i]);
        if (GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES) avail.push_back(kVarChars[i]);
    }
    if (!avail.empty()) return avail[seed % avail.size()];
    return kVarChars[seed & 15u];
}

static const AgnTileData& load_agn_file_cached(const char* path);

static const AgnTileData& load_agn_tile(const char* lcPrefix, uint32_t seed) {
    static const AgnTileData kEmptyAgn;
    if (!lcPrefix || strlen(lcPrefix) < 7) return kEmptyAgn;
    char agnPrefix[32] = {};
    _snprintf_s(agnPrefix, sizeof(agnPrefix), _TRUNCATE, "%s", lcPrefix);
    agnPrefix[5] = 'a';
    agnPrefix[6] = 'n';

    static const char kVarChars[] = "0123456789abcdef";
    char texDir[MAX_PATH] = {};
    _snprintf_s(texDir, sizeof(texDir), _TRUNCATE, "%s\\Scenery\\World\\Texture\\", get_fsx_root());
    char path[512] = {};
    char chosenVar = choose_lc_variant_char(lcPrefix, seed);
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s%s%c.agn", texDir, agnPrefix, chosenVar);
    if (GetFileAttributesA(path) == INVALID_FILE_ATTRIBUTES) {
        bool found = false;
        for (int i = 0; i < 16; ++i) {
            _snprintf_s(path, sizeof(path), _TRUNCATE, "%s%s%c.agn", texDir, agnPrefix, kVarChars[i]);
            if (GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES) {
                found = true;
                break;
            }
        }
        if (!found) return kEmptyAgn;
    }
    return load_agn_file_cached(path);
}

static void fsx_qmid15_key(int32_t qx, int32_t qy, char outKey[16]) {
    for (int b = 0; b < 15; ++b) {
        int shift = 14 - b;
        int d = ((qx >> shift) & 1) | (((qy >> shift) & 1) << 1);
        outKey[b] = static_cast<char>('0' + d);
    }
    outKey[15] = '\0';
}

static const std::string* find_photoreal_agn_path(int32_t qx, int32_t qy) {
    static std::mutex s_idxMtx;
    static bool s_indexed = false;
    static std::unordered_map<std::string, std::string> s_photoAgnIndex;
    std::lock_guard<std::mutex> lk(s_idxMtx);
    if (!s_indexed) {
        s_indexed = true;
        auto indexAgnDir = [&](const char* texDir, bool overwrite) {
            if (!texDir || !*texDir) return;
            char agnPattern[MAX_PATH] = {};
            _snprintf_s(agnPattern, sizeof(agnPattern), _TRUNCATE, "%s\\*.agn", texDir);
            WIN32_FIND_DATAA fd = {};
            HANDLE fh = FindFirstFileA(agnPattern, &fd);
            if (fh == INVALID_HANDLE_VALUE) return;
            do {
                if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
                std::string fn = fd.cFileName;
                if (fn.size() >= 15) {
                    std::string key = fn.substr(0, 15);
                    bool allQ = true;
                    for (char c : key) if (c < '0' || c > '3') { allQ = false; break; }
                    if (allQ && (overwrite || s_photoAgnIndex.find(key) == s_photoAgnIndex.end())) {
                        char fullPath[MAX_PATH] = {};
                        _snprintf_s(fullPath, sizeof(fullPath), _TRUNCATE, "%s\\%s", texDir, fd.cFileName);
                        s_photoAgnIndex[key] = fullPath;
                    }
                }
            } while (FindNextFileA(fh, &fd));
            FindClose(fh);
        };

        // 1. Default FSX Scenery\Cities\*\texture
        char citiesPattern[MAX_PATH] = {};
        _snprintf_s(citiesPattern, sizeof(citiesPattern), _TRUNCATE, "%s\\Scenery\\Cities\\*", get_fsx_root());
        WIN32_FIND_DATAA cd = {};
        HANDLE ch = FindFirstFileA(citiesPattern, &cd);
        if (ch != INVALID_HANDLE_VALUE) {
            do {
                if (!(cd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
                if (cd.cFileName[0] == '.') continue;
                char tDir[MAX_PATH] = {};
                _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\Scenery\\Cities\\%s\\texture", get_fsx_root(), cd.cFileName);
                indexAgnDir(tDir, false);
            } while (FindNextFileA(ch, &cd));
            FindClose(ch);
        }

        // 2. Addon Scenery\texture and Addon Scenery\*\texture (higher priority than default Cities)
        {
            char tDir[MAX_PATH] = {};
            _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\Addon Scenery\\texture", get_fsx_root());
            indexAgnDir(tDir, true);
            char addonGlob[MAX_PATH] = {};
            _snprintf_s(addonGlob, sizeof(addonGlob), _TRUNCATE, "%s\\Addon Scenery\\*", get_fsx_root());
            WIN32_FIND_DATAA ad = {};
            HANDLE ah = FindFirstFileA(addonGlob, &ad);
            if (ah != INVALID_HANDLE_VALUE) {
                do {
                    if (!(ad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
                    if (ad.cFileName[0] == '.') continue;
                    if (_stricmp(ad.cFileName, "scenery") == 0 || _stricmp(ad.cFileName, "texture") == 0) continue;
                    _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\Addon Scenery\\%s\\texture", get_fsx_root(), ad.cFileName);
                    indexAgnDir(tDir, true);
                } while (FindNextFileA(ah, &ad));
                FindClose(ah);
            }
        }

        // 3. Active custom scenery.cfg areas (override default Cities if overlapping)
        auto indexCfgAgn = [&](const char* cfgPath) {
            FILE* fp = nullptr;
            if (!cfgPath || fopen_s(&fp, cfgPath, "r") != 0 || !fp) return;
            char line[1024] = {};
            std::string localPath;
            bool isActive = true;
            auto flushArea = [&]() {
                if (isActive && !localPath.empty()) {
                    std::string low = localPath;
                    for (char& c : low) {
                        if (c == '/') c = '\\';
                        else c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
                    }
                    bool skipBase = (low.find("scenery\\world") != std::string::npos ||
                                     low.find("scenery\\base") != std::string::npos ||
                                     low.find("scenery\\global") != std::string::npos ||
                                     low.find("scenery\\props") != std::string::npos ||
                                     low.find("scenery\\cities\\") != std::string::npos);
                    if (!skipBase) {
                        char tDir[MAX_PATH] = {};
                        const bool isAbs = (localPath.size() >= 2 && localPath[1] == ':') ||
                                           (localPath.size() >= 2 && localPath[0] == '\\' && localPath[1] == '\\');
                        if (isAbs) _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\texture", localPath.c_str());
                        else       _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\%s\\texture", get_fsx_root(), localPath.c_str());
                        indexAgnDir(tDir, true);
                    }
                }
                localPath.clear();
                isActive = true;
            };
            while (fgets(line, sizeof(line), fp)) {
                char* s = line;
                while (*s == ' ' || *s == '\t') ++s;
                size_t len = strlen(s);
                while (len > 0 && (s[len - 1] == '\r' || s[len - 1] == '\n' || s[len - 1] == ' ' || s[len - 1] == '\t')) s[--len] = '\0';
                if (len == 0 || s[0] == ';') continue;
                if (s[0] == '[') flushArea();
                else if (_strnicmp(s, "Local=", 6) == 0) {
                    localPath = s + 6;
                    while (!localPath.empty() && (localPath.back() == '\\' || localPath.back() == '/')) localPath.pop_back();
                } else if (_strnicmp(s, "Active=", 7) == 0) {
                    isActive = (_stricmp(s + 7, "TRUE") == 0 || strcmp(s + 7, "1") == 0);
                }
            }
            flushArea();
            fclose(fp);
        };
        {
            char cfgPath[MAX_PATH] = {};
            _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\scenery.cfg", get_fsx_root());
            indexCfgAgn(cfgPath);
            char progData[MAX_PATH] = {};
            if (GetEnvironmentVariableA("ProgramData", progData, MAX_PATH) > 0) {
                _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\Microsoft\\FSX\\scenery.cfg", progData);
                indexCfgAgn(cfgPath);
                _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\Microsoft\\FSX-SE\\scenery.cfg", progData);
                indexCfgAgn(cfgPath);
            }
        }
        if (!s_photoAgnIndex.empty()) {
            fprintf(stderr, "[G3D] Indexed %zu photoreal QMID-15 .agn autogen tiles (Cities / Addon Scenery / scenery.cfg)\n",
                    s_photoAgnIndex.size());
            fflush(stderr);
        }
    }
    char keyBuf[16] = {};
    fsx_qmid15_key(qx, qy, keyBuf);
    auto it = s_photoAgnIndex.find(keyBuf);
    return (it != s_photoAgnIndex.end()) ? &it->second : nullptr;
}

static const AgnTileData& load_agn_file_cached(const char* path) {
    static const AgnTileData kEmptyAgn;
    if (!path || !*path) return kEmptyAgn;
    std::lock_guard<std::mutex> agnLock(g_agnCacheMtx);
    auto it = g_agnCache.find(path);
    if (it != g_agnCache.end()) return it->second;

    AgnTileData& data = g_agnCache[path];
    data.loaded = true;

    FILE* fp = nullptr;
    if (fopen_s(&fp, path, "rb") != 0 || !fp) return data;
    fseek(fp, 0, SEEK_END);
    long fsz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsz < 12 || fsz > 4 * 1024 * 1024) {
        fclose(fp);
        return data;
    }
    std::vector<uint8_t> buf(static_cast<size_t>(fsz));
    if (fread(buf.data(), 1, buf.size(), fp) != buf.size()) {
        fclose(fp);
        return data;
    }
    fclose(fp);

    if (memcmp(buf.data(), "RIFF", 4) != 0 || memcmp(buf.data() + 8, "AGNX", 4) != 0) {
        return data;
    }

    auto readU32 = [&](size_t off) -> uint32_t {
        uint32_t v = 0;
        memcpy(&v, buf.data() + off, 4);
        return v;
    };

    size_t pos = 12;
    while (pos + 8 <= buf.size()) {
        const uint8_t* cid = buf.data() + pos;
        uint32_t csz = readU32(pos + 4);
        size_t cstart = pos + 8;
        size_t cend = (cstart + csz <= buf.size()) ? (cstart + csz) : buf.size();

        if (memcmp(cid, "GBDD", 4) == 0 && cstart + 16 <= cend) {
            memcpy(data.heightWeights, buf.data() + cstart, 16);
        } else if (memcmp(cid, "GBLD", 4) == 0) {
            size_t sub = cstart;
            while (sub + 8 <= cend) {
                const uint8_t* sid = buf.data() + sub;
                uint32_t ssz = readU32(sub + 4);
                size_t sstart = sub + 8;
                size_t send = (sstart + ssz <= cend) ? (sstart + ssz) : cend;
                if (memcmp(sid, "GBLR", 4) == 0 && send >= sstart + 16) {
                    AgnBldgGroup grp;
                    memcpy(grp.guid, buf.data() + sstart, 16);
                    size_t recOff = sstart + 16;
                    while (recOff + 24 <= send) {
                        AgnBuildingRec r = {};
                        memcpy(&r, buf.data() + recOff, 24);
                        grp.recs.push_back(r);
                        recOff += 24;
                    }
                    if (!grp.recs.empty()) data.bldgGroups.push_back(std::move(grp));
                }
                sub = sstart + ((static_cast<size_t>(ssz) + 1u) & ~1u);
            }
        } else if (memcmp(cid, "ROWH", 4) == 0) {
            size_t recOff = cstart;
            while (recOff + 24 <= cend) {
                AgnBuildingRec r = {};
                memcpy(&r, buf.data() + recOff, 24);
                data.rowHouses.push_back(r);
                recOff += 24;
            }
        } else if (memcmp(cid, "PBLD", 4) == 0) {
            size_t sub = cstart;
            while (sub + 8 <= cend) {
                const uint8_t* sid = buf.data() + sub;
                uint32_t ssz = readU32(sub + 4);
                size_t sstart = sub + 8;
                size_t send = (sstart + ssz <= cend) ? (sstart + ssz) : cend;
                if (memcmp(sid, "PBDE", 4) == 0 && sstart + 28 <= send) {
                    AgnPolyRec pr;
                    memcpy(pr.guid, buf.data() + sstart, 16);
                    uint32_t nV = readU32(sstart + 24);
                    size_t pOff = sstart + 28;
                    for (uint32_t vi = 0; vi < nV && pOff + 8 <= send; ++vi, pOff += 8) {
                        float px = 0, py = 0;
                        memcpy(&px, buf.data() + pOff, 4);
                        memcpy(&py, buf.data() + pOff + 4, 4);
                        pr.pts.emplace_back(px, py);
                    }
                    if (pr.pts.size() >= 3) data.polyBldgs.push_back(std::move(pr));
                }
                sub = sstart + ((static_cast<size_t>(ssz) + 1u) & ~1u);
            }
        } else if (memcmp(cid, "VGRG", 4) == 0) {
            size_t sub = cstart;
            while (sub + 8 <= cend) {
                const uint8_t* sid = buf.data() + sub;
                uint32_t ssz = readU32(sub + 4);
                size_t sstart = sub + 8;
                size_t send = (sstart + ssz <= cend) ? (sstart + ssz) : cend;
                if (memcmp(sid, "VGRE", 4) == 0 && send >= sstart + 16) {
                    AgnVegGroup vg;
                    memcpy(vg.guid, buf.data() + sstart, 16);
                    size_t recOff = sstart + 16;
                    while (recOff + 16 <= send) {
                        AgnVegRec r = {};
                        memcpy(&r, buf.data() + recOff, 16);
                        vg.rects.push_back(r);
                        recOff += 16;
                    }
                    if (!vg.rects.empty()) data.vegGroups.push_back(std::move(vg));
                }
                sub = sstart + ((static_cast<size_t>(ssz) + 1u) & ~1u);
            }
        } else if (memcmp(cid, "VGRO", 4) == 0) {
            size_t recOff = cstart;
            while (recOff + 16 <= cend) {
                AgnVegRec r = {};
                memcpy(&r, buf.data() + recOff, 16);
                data.vegSpots.push_back(r);
                recOff += 16;
            }
        } else if (memcmp(cid, "PREG", 4) == 0) {
            size_t sub = cstart;
            while (sub + 8 <= cend) {
                const uint8_t* sid = buf.data() + sub;
                uint32_t ssz = readU32(sub + 4);
                size_t sstart = sub + 8;
                size_t send = (sstart + ssz <= cend) ? (sstart + ssz) : cend;
                if (memcmp(sid, "PRDE", 4) == 0 && sstart + 20 <= send) {
                    AgnPolyRec pr;
                    memcpy(pr.guid, buf.data() + sstart, 16);
                    uint32_t nV = readU32(sstart + 16);
                    size_t pOff = sstart + 20;
                    for (uint32_t vi = 0; vi < nV && pOff + 8 <= send; ++vi, pOff += 8) {
                        float px = 0, py = 0;
                        memcpy(&px, buf.data() + pOff, 4);
                        memcpy(&py, buf.data() + pOff + 4, 4);
                        pr.pts.emplace_back(px, py);
                    }
                    if (pr.pts.size() >= 3) data.vegPolys.push_back(std::move(pr));
                }
                sub = sstart + ((static_cast<size_t>(ssz) + 1u) & ~1u);
            }
        } else if (memcmp(cid, "AGN2", 4) == 0) {
            size_t sub = cstart;
            while (sub + 8 <= cend) {
                const uint8_t* sid = buf.data() + sub;
                uint32_t ssz = readU32(sub + 4);
                size_t sstart = sub + 8;
                size_t send = (sstart + ssz <= cend) ? (sstart + ssz) : cend;
                if (memcmp(sid, "A2GE", 4) == 0 && sstart + 16 <= send) {
                    uint8_t clsGuid[16] = {};
                    memcpy(clsGuid, buf.data() + sstart, 16);
                    size_t recOff = sstart + 16;
                    while (recOff + 24 <= send) {
                        Agn2ObjRec a2 = {};
                        memcpy(a2.guid, clsGuid, 16);
                        memcpy(&a2.rec, buf.data() + recOff, 24);
                        data.agn2Objs.push_back(a2);
                        recOff += 24;
                    }
                }
                sub = sstart + ((static_cast<size_t>(ssz) + 1u) & ~1u);
            }
        }
        pos = cstart + ((static_cast<size_t>(csz) + 1u) & ~1u);
    }
    return data;
}

static bool is_inside_airport_bg(const std::vector<VertexPosColor>& apBgVerts, float wx, float wz, float minX, float maxX, float minZ, float maxZ) {
    if (apBgVerts.size() < 3 || wx < minX || wx > maxX || wz < minZ || wz > maxZ) return false;
    for (size_t i = 0; i + 2 < apBgVerts.size(); i += 3) {
        const auto& a = apBgVerts[i];
        const auto& b = apBgVerts[i + 1];
        const auto& c = apBgVerts[i + 2];
        float d1 = (wx - b.x) * (a.z - b.z) - (a.x - b.x) * (wz - b.z);
        float d2 = (wx - c.x) * (b.z - c.z) - (b.x - c.x) * (wz - c.z);
        float d3 = (wx - a.x) * (c.z - a.z) - (c.x - a.x) * (wz - a.z);
        bool hasNeg = (d1 < 0.0f) || (d2 < 0.0f) || (d3 < 0.0f);
        bool hasPos = (d1 > 0.0f) || (d2 > 0.0f) || (d3 > 0.0f);
        if (!(hasNeg && hasPos)) return true;
    }
    return false;
}

static const AgnCpuSubMesh& get_or_load_agn_cpu_mesh(const uint8_t guid[16]) {
    static const AgnCpuSubMesh kEmptyMesh;
    if (!guid || !g_pTerrGetMdl) return kEmptyMesh;
    std::string key(reinterpret_cast<const char*>(guid), 16);
    {
        std::lock_guard<std::mutex> lock(g_agnMeshMtx);
        auto it = g_agnMeshCache.find(key);
        if (it != g_agnMeshCache.end()) return it->second;
    }

    uint32_t mSize = 0;
    char texDir[MAX_PATH] = {};
    int q = g_pTerrGetMdl(get_fsx_root(), guid, nullptr, 0, &mSize, texDir, sizeof(texDir));
    if ((q != 1 && q != 0) || mSize < 24 || mSize > 8u * 1024u * 1024u) {
        std::lock_guard<std::mutex> lock(g_agnMeshMtx);
        return g_agnMeshCache[key];
    }
    std::vector<uint8_t> buf(mSize);
    if (g_pTerrGetMdl(get_fsx_root(), guid, buf.data(), mSize, &mSize, texDir, sizeof(texDir)) != 0 ||
        memcmp(buf.data(), "RIFF", 4) != 0 || memcmp(buf.data() + 8, "MDLX", 4) != 0) {
        std::lock_guard<std::mutex> lock(g_agnMeshMtx);
        return g_agnMeshCache[key];
    }

    AgnCpuSubMesh mesh;
    mesh.minX = mesh.minY = mesh.minZ = 1e9f;
    mesh.maxX = mesh.maxY = mesh.maxZ = -1e9f;

    std::vector<std::string> texNames;
    struct RawVert { float x, y, z, nx, ny, nz, u, v; };
    std::vector<std::vector<RawVert>> verbs;
    const uint8_t* indePtr = nullptr; uint32_t indeBytes = 0;
    const uint8_t* tranPtr = nullptr; uint32_t tranCount = 0;
    const uint8_t* scenPtr = nullptr; uint32_t scenCount = 0;
    const uint8_t* amapPtr = nullptr; uint32_t amapBytes = 0;
    const uint8_t* lodtPtr = nullptr; uint32_t lodtBytes = 0;
    struct MateInfo { int32_t tidx; float r, g, b; };
    std::vector<MateInfo> mates;

    size_t pos = 12;
    while (pos + 8 <= buf.size()) {
        uint32_t csz = fsx_agn::read_u32_le(buf.data() + pos + 4);
        if (memcmp(buf.data() + pos, "MDLD", 4) == 0) {
            size_t p2 = pos + 8;
            size_t mdldEnd = (pos + 8 + csz <= buf.size()) ? (pos + 8 + csz) : buf.size();
            while (p2 + 8 <= mdldEnd) {
                const uint8_t* id = buf.data() + p2;
                uint32_t sz = fsx_agn::read_u32_le(buf.data() + p2 + 4);
                size_t pay = p2 + 8;
                if (pay + sz > mdldEnd) break;
                if (memcmp(id, "TEXT", 4) == 0) {
                    size_t i = 0;
                    while (i < sz) {
                        size_t j = i;
                        while (j < sz && buf[pay + j] != 0) ++j;
                        if (j > i) texNames.emplace_back(reinterpret_cast<const char*>(&buf[pay + i]), j - i);
                        i = j + 1;
                    }
                } else if (memcmp(id, "MATE", 4) == 0) {
                    uint32_t n = sz / 120u;
                    mates.resize(n);
                    for (uint32_t mi = 0; mi < n; ++mi) {
                        const uint8_t* mp = &buf[pay + mi * 120u];
                        mates[mi].tidx = fsx_agn::read_i32_le(mp + 8);
                        mates[mi].r = fsx_agn::read_f32_le(mp + 32);
                        mates[mi].g = fsx_agn::read_f32_le(mp + 36);
                        mates[mi].b = fsx_agn::read_f32_le(mp + 40);
                    }
                } else if (memcmp(id, "VERB", 4) == 0) {
                    std::vector<RawVert> rv;
                    size_t vp = pay;
                    while (vp + 8 <= pay + sz) {
                        uint32_t vsz = fsx_agn::read_u32_le(&buf[vp + 4]);
                        if (memcmp(&buf[vp], "VERT", 4) == 0 && vp + 8 + vsz <= pay + sz && vsz >= 32) {
                            uint32_t nv = vsz / 32u;
                            rv.resize(nv);
                            memcpy(rv.data(), &buf[vp + 8], nv * 32u);
                            break;
                        }
                        vp += 8 + vsz;
                    }
                    verbs.push_back(std::move(rv));
                } else if (memcmp(id, "INDE", 4) == 0) {
                    indePtr = &buf[pay]; indeBytes = sz;
                } else if (memcmp(id, "TRAN", 4) == 0) {
                    tranPtr = &buf[pay]; tranCount = sz / 64u;
                } else if (memcmp(id, "SCEN", 4) == 0) {
                    scenPtr = &buf[pay]; scenCount = sz / 8u;
                } else if (memcmp(id, "AMAP", 4) == 0) {
                    amapPtr = &buf[pay]; amapBytes = sz;
                } else if (memcmp(id, "LODT", 4) == 0) {
                    lodtPtr = &buf[pay]; lodtBytes = sz;
                }
                p2 += 8 + sz;
            }
            break;
        }
        pos += 8 + csz;
    }

    if (lodtPtr && indePtr && !verbs.empty()) {
        uint32_t maxNodes = (scenCount > tranCount) ? scenCount : tranCount;
        if (maxNodes == 0) maxNodes = 1;
        std::vector<XMMATRIX> nodeMats(maxNodes, XMMatrixIdentity());
        auto loadTran = [&](uint32_t idx) -> XMMATRIX {
            if (!tranPtr || idx >= tranCount) return XMMatrixIdentity();
            XMFLOAT4X4 m4;
            memcpy(&m4, tranPtr + idx * 64u, 64);
            return XMLoadFloat4x4(&m4);
        };
        if (tranPtr && tranCount > 0) {
            if (scenPtr && scenCount > 0) {
                struct ScenNode { int16_t child, peer, amap, pad; };
                std::vector<bool> visited(maxNodes, false);
                auto walk = [&](auto& self, int32_t idx, XMMATRIX parentMat) -> void {
                    if (idx < 0 || static_cast<uint32_t>(idx) >= scenCount) return;
                    ScenNode sn;
                    memcpy(&sn, scenPtr + idx * 8u, 8);
                    XMMATRIX curMat = parentMat;
                    if (static_cast<uint32_t>(idx) < maxNodes && !visited[idx]) {
                        visited[idx] = true;
                        uint32_t tranIdx = static_cast<uint32_t>(idx);
                        if (amapPtr && sn.amap >= 0 && static_cast<uint32_t>(sn.amap) + 8u <= amapBytes) {
                            int32_t mi = fsx_agn::read_i32_le(amapPtr + sn.amap + 4);
                            if (mi >= 0) tranIdx = static_cast<uint32_t>(mi);
                        }
                        curMat = loadTran(tranIdx) * parentMat;
                        nodeMats[idx] = curMat;
                    }
                    self(self, sn.child, curMat);
                    self(self, sn.peer, parentMat);
                };
                walk(walk, 0, XMMatrixIdentity());
            } else {
                for (uint32_t i = 0; i < tranCount; ++i) nodeMats[i] = loadTran(i);
            }
        }

        const uint8_t* bestLode = nullptr;
        uint32_t bestLodeBytes = 0, bestLodVal = 0;
        for (size_t lp = 0; lp + 8 <= lodtBytes; ) {
            uint32_t lsz = fsx_agn::read_u32_le(lodtPtr + lp + 4);
            if (memcmp(lodtPtr + lp, "LODE", 4) == 0 && lp + 8 + lsz <= lodtBytes && lsz >= 4) {
                uint32_t lodVal = fsx_agn::read_u32_le(lodtPtr + lp + 8);
                if (lodVal >= bestLodVal) {
                    bestLodVal = lodVal;
                    bestLode = lodtPtr + lp + 12;
                    bestLodeBytes = lsz - 4;
                }
            }
            lp += 8 + lsz;
        }

        if (bestLode) {
            uint32_t totalInde = indeBytes / 2u;
            for (size_t pp = 0; pp + 8 <= bestLodeBytes; ) {
                uint32_t psz = fsx_agn::read_u32_le(bestLode + pp + 4);
                if (memcmp(bestLode + pp, "PART", 4) == 0 && psz >= 32 && pp + 8 + psz <= bestLodeBytes) {
                    uint32_t pv[8] = {};
                    memcpy(pv, bestLode + pp + 8, 32);
                    uint32_t type = pv[0], nodeIdx = pv[1], mateIdx = pv[2], verbIdx = pv[3];
                    uint32_t vertOff = pv[4], vertCnt = pv[5], indeOff = pv[6], indeCnt = pv[7];
                    if (type == 1 && verbIdx < verbs.size() && indeOff + indeCnt <= totalInde) {
                        const auto& vb = verbs[verbIdx];
                        XMMATRIX m = (nodeIdx < nodeMats.size()) ? nodeMats[nodeIdx] : XMMatrixIdentity();
                        if (mesh.texRelPath.empty() && mateIdx < mates.size()) {
                            int32_t tidx = mates[mateIdx].tidx;
                            if (tidx >= 0 && static_cast<size_t>(tidx) < texNames.size()) {
                                const std::string& tn = texNames[static_cast<size_t>(tidx)];
                                if (tn.find("FRESNEL") == std::string::npos && tn.find("fresnel") == std::string::npos) {
                                    if (_strnicmp(tn.c_str(), "VEG_", 4) == 0) {
                                        mesh.texRelPath = "Scenery\\Global\\Texture\\" + tn;
                                        mesh.alphaClip = true;
                                    } else {
                                        mesh.texRelPath = "Texture\\" + tn;
                                    }
                                }
                            }
                        }
                        uint32_t baseV = static_cast<uint32_t>(mesh.verts.size());
                        for (uint32_t vi = 0; vi < vertCnt && (vertOff + vi) < vb.size(); ++vi) {
                            const RawVert& rv = vb[vertOff + vi];
                            XMFLOAT3 pw, nf;
                            XMStoreFloat3(&pw, XMVector3TransformCoord(XMVectorSet(rv.x, rv.y, rv.z, 1.0f), m));
                            XMStoreFloat3(&nf, XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(rv.nx, rv.ny, rv.nz, 0.0f), m)));
                            if (pw.x < mesh.minX) mesh.minX = pw.x;
                            if (pw.x > mesh.maxX) mesh.maxX = pw.x;
                            if (pw.y < mesh.minY) mesh.minY = pw.y;
                            if (pw.y > mesh.maxY) mesh.maxY = pw.y;
                            if (pw.z < mesh.minZ) mesh.minZ = pw.z;
                            if (pw.z > mesh.maxZ) mesh.maxZ = pw.z;
                            float ndotl = nf.x * 0.4f + nf.y * 0.8f + nf.z * 0.4f;
                            float shade = 0.68f + 0.32f * (ndotl > 0.0f ? ndotl : 0.0f);
                            mesh.verts.push_back({pw.x, pw.y, pw.z, shade, shade, shade, 1.0f, rv.u, rv.v, 0,0,0,0});
                        }
                        // Deduplicate exact/back-to-back coplanar triangles across PARTs (eliminates z-fighting under CULL_NONE)
                        std::vector<uint64_t> triKeys;
                        triKeys.reserve(indeCnt / 3u + 1u);
                        auto quantPos = [](const VertexPosColor& v) -> uint64_t {
                            int64_t qx = static_cast<int64_t>(llroundf(v.x * 100.0f)) & 0x1FFFFF;
                            int64_t qy = static_cast<int64_t>(llroundf(v.y * 100.0f)) & 0x1FFFFF;
                            int64_t qz = static_cast<int64_t>(llroundf(v.z * 100.0f)) & 0x1FFFFF;
                            return static_cast<uint64_t>((qx << 42) | (qy << 21) | qz);
                        };
                        for (uint32_t ii = 0; ii + 2 < indeCnt; ii += 3) {
                            uint16_t i0 = 0, i1 = 0, i2 = 0;
                            memcpy(&i0, indePtr + (indeOff + ii) * 2u, 2);
                            memcpy(&i1, indePtr + (indeOff + ii + 1u) * 2u, 2);
                            memcpy(&i2, indePtr + (indeOff + ii + 2u) * 2u, 2);
                            if (i0 < vertCnt && i1 < vertCnt && i2 < vertCnt) {
                                uint32_t a = baseV + i0, b = baseV + i1, c = baseV + i2;
                                uint64_t h0 = quantPos(mesh.verts[a]);
                                uint64_t h1 = quantPos(mesh.verts[b]);
                                uint64_t h2 = quantPos(mesh.verts[c]);
                                uint64_t tk = h0 ^ h1 ^ h2 ^ (h0 + h1 + h2) * 0x9e3779b97f4a7c15ULL;
                                bool dup = false;
                                for (uint64_t ex : triKeys) { if (ex == tk) { dup = true; break; } }
                                if (!dup) {
                                    triKeys.push_back(tk);
                                    mesh.indices.push_back(a);
                                    mesh.indices.push_back(b);
                                    mesh.indices.push_back(c);
                                }
                            }
                        }
                    }
                }
                pp += 8 + psz;
            }
        }
    }
    mesh.valid = (!mesh.verts.empty() && !mesh.indices.empty());

    std::lock_guard<std::mutex> lock(g_agnMeshMtx);
    return g_agnMeshCache.emplace(key, std::move(mesh)).first->second;
}

static bool point_in_2d_poly(const std::vector<std::pair<float, float>>& pts, float px, float py) {
    bool inside = false;
    size_t n = pts.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        float xi = pts[i].first, yi = pts[i].second;
        float xj = pts[j].first, yj = pts[j].second;
        if (((yi > py) != (yj > py)) &&
            (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-9f) + xi)) {
            inside = !inside;
        }
    }
    return inside;
}

static int g_seasonMonthOverride = 0; // 0 = follow system clock month (1..12)
static int get_current_season_month() {
    if (g_seasonMonthOverride >= 1 && g_seasonMonthOverride <= 12) return g_seasonMonthOverride;
    SYSTEMTIME st = {};
    GetLocalTime(&st);
    int m = static_cast<int>(st.wMonth);
    return (m >= 1 && m <= 12) ? m : 6;
}

static const char* pick_fsx_region_wall_tex(int regId) {
    // Verified 1:1 against FSX Scenery\BASE\scenery\regions.bgl and Texture\BLD_*_1.dds
    switch (regId) {
        case 0:  return "Texture\\BLD_Europe_Central_1.dds";
        case 1:  return "Texture\\BLD_North_America_North_1.dds";
        case 2:  return "Texture\\BLD_North_America_Southwest_1.dds";
        case 3:  return "Texture\\BLD_South_America_East_1.dds";
        case 4:  return "Texture\\BLD_Africa_Central_1.dds";
        case 5:  return "Texture\\BLD_Asia_Central_1.dds";
        case 6:  return "Texture\\BLD_Australia_1.dds";
        case 7:  return "Texture\\BLD_Tropical_Pacific_1.dds";
        case 8:  return "Texture\\BLD_Arctic_1.dds";
        case 9:  return "Texture\\BLD_Middle_East_1.dds";
        case 10: return "Texture\\BLD_Europe_Northwest_1.dds";
        case 11: return "Texture\\BLD_Europe_West_1.dds";
        case 12: return "Texture\\BLD_Eurasia_1.dds";
        case 13: return "Texture\\BLD_Europe_Mediterranean_West_1.dds";
        case 14: return "Texture\\BLD_Europe_Mediterranean_East_1.dds";
        case 15: return "Texture\\BLD_North_America_South_1.dds";
        case 16: return "Texture\\BLD_South_America_West_1.dds";
        case 17: return "Texture\\BLD_Tropics_American_1.dds";
        case 18: return "Texture\\BLD_Tropics_Asian_1.dds";
        case 19: return "Texture\\BLD_Africa_South_1.dds";
        case 20: return "Texture\\BLD_Asia_ColdDry_1.dds";
        case 21: return "Texture\\BLD_Asia_Industrial_1.dds";
        case 22: return "Texture\\BLD_Asia_Indian_1.dds";
        case 23: return "Texture\\BLD_Australia_Red_1.dds";
        case 24: return "Texture\\BLD_Australia_1.dds";
        case 25: return "Texture\\BLD_Australia_1.dds";
        default: return nullptr;
    }
}

static const char* pick_fsx_region_roof_tex(int regId) {
    // Verified 1:1 against FSX Scenery\BASE\scenery\regions.bgl and Texture\roof_*.dds
    switch (regId) {
        case 0:  return "Texture\\roof_Europe_Central.dds";
        case 1:  return "Texture\\roof_North_America_North.dds";
        case 2:  return "Texture\\roof_North_America_Southwest.dds";
        case 3:  return "Texture\\roof_South_America_East.dds";
        case 4:  return "Texture\\roof_Africa_Central.dds";
        case 5:  return "Texture\\roof_Asia_Central.dds";
        case 6:  return "Texture\\roof_Australia.dds";
        case 7:  return "Texture\\roof_Tropical_Pacific.dds";
        case 8:  return "Texture\\roof_North_America_North.dds";
        case 9:  return "Texture\\roof_Middle_East.dds";
        case 10: return "Texture\\roof_Europe_West.dds";
        case 11: return "Texture\\roof_Europe_West.dds";
        case 12: return "Texture\\roof_Eurasia.dds";
        case 13: return "Texture\\roof_Europe_Mediterranean_West.dds";
        case 14: return "Texture\\roof_Europe_Mediterranean_East.dds";
        case 15: return "Texture\\roof_North_America_South.dds";
        case 16: return "Texture\\roof_South_America_West.dds";
        case 17: return "Texture\\roof_Tropics_American.dds";
        case 18: return "Texture\\roof_Tropics_Asian.dds";
        case 19: return "Texture\\roof_Africa_South.dds";
        case 20: return "Texture\\roof_Asia_Cold_Dry.dds";
        case 21: return "Texture\\roof_Asia_Industrial.dds";
        case 22: return "Texture\\roof_Asia_Indian.dds";
        case 23: return "Texture\\roof_Australia_Red.dds";
        case 24: return "Texture\\roof_Australia_North.dds";
        case 25: return "Texture\\roof_Oceania_South.dds";
        default: return "Texture\\roof_Europe_Central.dds";
    }
}

static void build_autogen_into(float centerX, float centerZ,
                               const std::vector<VertexPosColor>& apBgSnap,
                               std::vector<AgnTexBucketCpu>& outTreeBuckets,
                               std::vector<AgnTexBucketCpu>& outBldgBuckets,
                               const std::vector<VertexPosColor>* chunkGrid = nullptr,
                               float gridBaseX = 0.0f, float gridBaseZ = 0.0f, float gridCell = 550.0f) {
    outTreeBuckets.clear();
    outBldgBuckets.clear();
    if (!g_pTerrLcTex) return;

    float apMinX = 1e9f, apMaxX = -1e9f, apMinZ = 1e9f, apMaxZ = -1e9f;
    for (const auto& v : apBgSnap) {
        if (v.x < apMinX) apMinX = v.x;
        if (v.x > apMaxX) apMaxX = v.x;
        if (v.z < apMinZ) apMinZ = v.z;
        if (v.z > apMaxZ) apMaxZ = v.z;
    }

    const float kMaxDistSq = 11500.0f * 11500.0f;
    const double metersPerDegLon = 111319.49 * cos(g_originLat * 0.017453292519943295);
    double camLat = g_originLat + static_cast<double>(centerZ) / 111130.55;
    double camLon = g_originLon + static_cast<double>(centerX) / metersPerDegLon;
    int32_t camQx = 0, camQy = 0;
    fsx_qmid15_from_latlon(camLat, camLon, camQx, camQy);

    std::unordered_map<std::string, std::vector<VertexPosColor>> treeMap;
    std::unordered_map<std::string, std::vector<VertexPosColor>> bldgMap;
    size_t totalTreeVerts = 0;
    size_t totalBldgVerts = 0;

    auto emitCpuMesh = [&](std::unordered_map<std::string, std::vector<VertexPosColor>>& dstMap,
                           size_t& vertCounter, size_t maxVerts,
                           const std::string& texOverride, const AgnCpuSubMesh& mesh,
                           float wx, float wy, float wz, float fx, float fz,
                           float sx, float sy, float sz,
                           float uOff, float vOff, bool doubleSided = false) {
        if (!mesh.valid || vertCounter + mesh.indices.size() * (doubleSided ? 2u : 1u) > maxVerts) return;
        const std::string& tkey = texOverride.empty() ? mesh.texRelPath : texOverride;
        auto& dst = dstMap[tkey];
        float rx = -fz, rz = fx;
        for (size_t ii = 0; ii + 2 < mesh.indices.size(); ii += 3) {
            VertexPosColor tri[3];
            for (int k = 0; k < 3; ++k) {
                const VertexPosColor& sv = mesh.verts[mesh.indices[ii + static_cast<size_t>(k)]];
                float lx = sv.x * sx, ly = sv.y * sy, lz = sv.z * sz;
                VertexPosColor v = sv;
                v.x = wx + rx * lx + fx * lz;
                v.y = wy + ly;
                v.z = wz + rz * lx + fz * lz;
                v.u = sv.u + uOff;
                v.v = sv.v + vOff;
                tri[k] = v;
            }
            dst.push_back(tri[0]); dst.push_back(tri[1]); dst.push_back(tri[2]);
            vertCounter += 3;
            if (doubleSided) {
                dst.push_back(tri[0]); dst.push_back(tri[2]); dst.push_back(tri[1]);
                vertCounter += 3;
            }
        }
    };

    auto pushDoubleQuadTree = [&](const std::string& texPath, float wx, float wy, float wz, float w, float h, float rotRad, float tint) {
        if (totalTreeVerts + 24 > kMaxAgnTreeVerts) return;
        auto& dst = treeMap[texPath];
        float c = cosf(rotRad), s = sinf(rotRad);
        float hw = w * 0.5f;
        // FSX VEG_*.dds quadrants pack trunk at v=0.0 and canopy at v=0.495 in top-left [0..0.495, 0..0.495]
        auto addCard = [&](float dx, float dz) {
            VertexPosColor a0 = {wx - dx, wy,     wz - dz, tint, tint, tint, 1.0f, 0.0f,   0.0f,   0,0,0,0};
            VertexPosColor a1 = {wx + dx, wy,     wz + dz, tint, tint, tint, 1.0f, 0.495f, 0.0f,   0,0,0,0};
            VertexPosColor a2 = {wx + dx, wy + h, wz + dz, tint, tint, tint, 1.0f, 0.495f, 0.495f, 0,0,0,0};
            VertexPosColor a3 = {wx - dx, wy + h, wz - dz, tint, tint, tint, 1.0f, 0.0f,   0.495f, 0,0,0,0};
            dst.push_back(a0); dst.push_back(a1); dst.push_back(a2);
            dst.push_back(a0); dst.push_back(a2); dst.push_back(a3);
            dst.push_back(a0); dst.push_back(a2); dst.push_back(a1);
            dst.push_back(a0); dst.push_back(a3); dst.push_back(a2);
        };
        addCard(c * hw, s * hw);
        addCard(-s * hw, c * hw);
        totalTreeVerts += 24;
    };

    auto pushHouse = [&](const std::string& wallTex, int regId, const uint8_t roofGuid[16],
                         float wx, float wy, float wz, float dirX, float dirY,
                         float bw, float bd, float bh, uint32_t bseed) {
        if (totalBldgVerts + 128 > kMaxAgnBldgVerts) return;
        float len = sqrtf(dirX * dirX + dirY * dirY);
        float fx = (len > 1e-4f) ? (dirX / len) : 1.0f;
        float fz = (len > 1e-4f) ? (dirY / len) : 0.0f;
        float rx = -fz, rz = fx;
        // Slight per-building horizontal inset prevents coplanar side-wall z-fighting
        // between abutting/overlapping GBLR row-house and apartment footprints.
        float insetW = 0.15f + static_cast<float>((bseed >> 18) & 0x1Fu) * 0.01f;
        float insetD = 0.15f + static_cast<float>((bseed >> 23) & 0x1Fu) * 0.01f;
        float hw = (bw * 0.5f - insetW > 1.0f) ? (bw * 0.5f - insetW) : (bw * 0.5f);
        float hd = (bd * 0.5f - insetD > 1.0f) ? (bd * 0.5f - insetD) : (bd * 0.5f);
        float bx[4] = {wx - rx * hw - fx * hd, wx + rx * hw - fx * hd, wx + rx * hw + fx * hd, wx - rx * hw + fx * hd};
        float bz[4] = {wz - rz * hw - fz * hd, wz + rz * hw - fz * hd, wz + rz * hw + fz * hd, wz - rz * hw + fz * hd};

        // Choose authentic horizontal facade band (BLD_<Region>_1.dds seamless rows vs legacy BLD<Reg>2.dds sub-cells)
        float uMin = 0.0f, uMax = 0.25f, vTop = 0.004f, vBot = 0.120f;
        bool isRegionalBandTex = (wallTex.find("BLD_") != std::string::npos);
        if (isRegionalBandTex) {
            if (bh < 8.5f) {
                static const float kLowTop[3] = {0.005f, 0.253f, 0.503f};
                static const float kLowBot[3] = {0.118f, 0.308f, 0.726f};
                int bi = static_cast<int>(bseed % 3u);
                vTop = kLowTop[bi];
                vBot = kLowBot[bi];
            } else {
                static const float kTallTop[2] = {0.322f, 0.742f};
                static const float kTallBot[2] = {0.490f, 0.994f};
                int bi = static_cast<int>(bseed % 2u);
                vTop = kTallTop[bi];
                vBot = kTallBot[bi];
            }
        } else {
            if (bh < 8.5f) {
                int col = static_cast<int>(bseed % 6u);
                int row = static_cast<int>((bseed >> 3) % 2u);
                uMin = static_cast<float>(col) * 0.125f + 0.002f;
                uMax = static_cast<float>(col + 1) * 0.125f - 0.002f;
                vTop = static_cast<float>(row) * 0.0625f + 0.002f;
                vBot = static_cast<float>(row + 1) * 0.0625f - 0.002f;
            } else {
                int col = static_cast<int>(bseed % 4u);
                uMin = static_cast<float>(col) * 0.1875f + 0.002f;
                uMax = static_cast<float>(col + 1) * 0.1875f - 0.002f;
                vTop = 0.128f;
                vBot = 0.488f;
            }
        }
        float tone = 0.90f + static_cast<float>((bseed >> 4) % 10u) * 0.01f;
        // Per-building height micro-jitter prevents coplanar roof z-fighting when
        // neighbouring/overlapping GBLR footprints share the same nominal storey height.
        bh += static_cast<float>((bseed >> 12) & 0x3Fu) * 0.015f;
        float wyBase = wy - 1.2f;
        float bhFull = bh + 1.2f;

        auto& wDst = bldgMap[wallTex];
        for (int s = 0; s < 4; ++s) {
            int n = (s + 1) & 3;
            float sideW = (s & 1) ? bd : bw;
            float u0 = uMin;
            float u1 = isRegionalBandTex ? ((sideW / 24.0f > 0.35f) ? (sideW / 24.0f) : 0.35f) : uMax;
            float shade = (s & 1) ? 0.86f : 1.0f;
            VertexPosColor v0 = {bx[s], wyBase,          bz[s], tone * shade, tone * shade, tone * shade, 1.0f, u0, vBot, 0,0,0,0};
            VertexPosColor v1 = {bx[n], wyBase,          bz[n], tone * shade, tone * shade, tone * shade, 1.0f, u1, vBot, 0,0,0,0};
            VertexPosColor v2 = {bx[n], wyBase + bhFull, bz[n], tone * shade, tone * shade, tone * shade, 1.0f, u1, vTop, 0,0,0,0};
            VertexPosColor v3 = {bx[s], wyBase + bhFull, bz[s], tone * shade, tone * shade, tone * shade, 1.0f, u0, vTop, 0,0,0,0};
            wDst.push_back(v0); wDst.push_back(v1); wDst.push_back(v2);
            wDst.push_back(v0); wDst.push_back(v2); wDst.push_back(v3);
            totalBldgVerts += 6;
        }

        // Resolve real 3D FSX roof mesh from RoofDescriptions.spb + roofs.bgl + Materials.spb
        uint8_t roofMdlGuid[16] = {};
        std::string roofTex;
        float uOff = 0.0f, vOff = 0.0f;
        if (g_agnDb.resolveRoof(roofGuid, regId, bseed, roofMdlGuid, roofTex, uOff, vOff)) {
            const AgnCpuSubMesh& rMesh = get_or_load_agn_cpu_mesh(roofMdlGuid);
            float mW = rMesh.maxX - rMesh.minX;
            float mH = rMesh.maxY - rMesh.minY;
            float mD = rMesh.maxZ - rMesh.minZ;
            if (rMesh.valid && mW > 0.5f && mD > 0.5f) {
                float sx = bw / mW;
                float sz = bd / mD;
                float sy = (mH > 0.1f) ? (((bw < bd ? bw : bd) * 0.25f) / mH) : 1.0f;
                if (sy < 0.5f) sy = 0.5f; else if (sy > 2.0f) sy = 2.0f;
                float mCx = (rMesh.minX + rMesh.maxX) * 0.5f * sx;
                float mCz = (rMesh.minZ + rMesh.maxZ) * 0.5f * sz;
                float rOffX = rx * mCx + fx * mCz;
                float rOffZ = rz * mCx + fz * mCz;
                const char* fallbackRoof = pick_fsx_region_roof_tex(regId);
                std::string texRel = roofTex.empty() ? std::string(fallbackRoof) : ("Texture\\" + roofTex);
                if (!rMesh.texRelPath.empty() && _strnicmp(roofTex.c_str(), "BLD", 3) == 0) {
                    texRel = rMesh.texRelPath;
                }
                // Extra clearance + micro-jitter prevents coplanar wall/roof corner flickering
                float roofY = wy + bh + 0.26f - rMesh.minY * sy;
                emitCpuMesh(bldgMap, totalBldgVerts, kMaxAgnBldgVerts, texRel, rMesh,
                            wx - rOffX, roofY, wz - rOffZ, fx, fz, sx, sy, sz, uOff, vOff, false);
                return;
            }
        }
        // Fallback pitched/flat roof cap using exact FSX regional roof texture
        auto& rDst = bldgMap[pick_fsx_region_roof_tex(regId)];
        const float rY = wy + bh + 0.18f;
        VertexPosColor t0 = {bx[0], rY, bz[0], 0.90f, 0.85f, 0.80f, 1.0f, 0.0f, 0.0f, 0,0,0,0};
        VertexPosColor t1 = {bx[1], rY, bz[1], 0.90f, 0.85f, 0.80f, 1.0f, 0.25f, 0.0f, 0,0,0,0};
        VertexPosColor t2 = {bx[2], rY, bz[2], 0.90f, 0.85f, 0.80f, 1.0f, 0.25f, 0.25f, 0,0,0,0};
        VertexPosColor t3 = {bx[3], rY, bz[3], 0.90f, 0.85f, 0.80f, 1.0f, 0.0f, 0.25f, 0,0,0,0};
        rDst.push_back(t0); rDst.push_back(t1); rDst.push_back(t2);
        rDst.push_back(t0); rDst.push_back(t2); rDst.push_back(t3);
        totalBldgVerts += 6;
    };

    struct TileCand {
        int32_t qx, qy;
        double cLat, cLon;
        float cx, cz, tileW, tileH, distSq;
    };
    std::vector<TileCand> tiles;
    tiles.reserve(289);
    for (int32_t dqy = -8; dqy <= 8; ++dqy) {
        for (int32_t dqx = -8; dqx <= 8; ++dqx) {
            int32_t qx = camQx + dqx;
            int32_t qy = camQy + dqy;
            double lat0 = 0, lat1 = 0, lon0 = 0, lon1 = 0;
            fsx_qmid15_bounds(qx, qy, lat0, lat1, lon0, lon1);
            double cLat = (lat0 + lat1) * 0.5;
            double cLon = (lon0 + lon1) * 0.5;
            float cx = static_cast<float>((cLon - g_originLon) * metersPerDegLon);
            float cz = static_cast<float>((cLat - g_originLat) * 111130.55);
            float tileW = static_cast<float>((lon1 - lon0) * metersPerDegLon);
            float tileH = static_cast<float>((lat1 - lat0) * 111130.55);
            float distSq = (cx - centerX) * (cx - centerX) + (cz - centerZ) * (cz - centerZ);
            if (distSq > (kMaxDistSq + 1800.0f * 1800.0f)) continue;
            tiles.push_back({qx, qy, cLat, cLon, cx, cz, tileW, tileH, distSq});
        }
    }
    std::sort(tiles.begin(), tiles.end(), [](const TileCand& a, const TileCand& b) {
        return a.distSq < b.distSq;
    });

    for (const auto& tc : tiles) {
            int32_t qx = tc.qx;
            int32_t qy = tc.qy;
            double cLat = tc.cLat;
            double cLon = tc.cLon;
            float cx = tc.cx;
            float cz = tc.cz;
            float tileW = tc.tileW;
            float tileH = tc.tileH;

            const int seaMonth = get_current_season_month();
            char prefix[32] = {};
            if (g_pTerrLcTex(cLat, cLon, seaMonth, prefix, sizeof(prefix)) != 0 || strlen(prefix) < 7) continue;

            uint8_t regByte = 14, lcByte = 0, seaByte = 3;
            if (g_pTerrRegClass) g_pTerrRegClass(cLat, cLon, seaMonth, &regByte, &lcByte, &seaByte);
            int32_t regId = static_cast<int32_t>(regByte);
            int32_t seaId = static_cast<int32_t>(seaByte);

            char regUp = (prefix[3] >= 'a' && prefix[3] <= 'z') ? static_cast<char>(prefix[3] - 'a' + 'A') : prefix[3];
            if (regUp < 'A' || regUp > 'Z') regUp = 'B';
            std::string wallTex;
            if (const char* rt = pick_fsx_region_wall_tex(regId)) {
                char chk[MAX_PATH] = {};
                _snprintf_s(chk, sizeof(chk), _TRUNCATE, "%s\\%s", get_fsx_root(), rt);
                if (GetFileAttributesA(chk) != INVALID_FILE_ATTRIBUTES) wallTex = rt;
            }
            if (wallTex.empty()) {
                char wallTexBuf[64] = {};
                _snprintf_s(wallTexBuf, sizeof(wallTexBuf), _TRUNCATE, "Texture\\BLD%c2.dds", regUp);
                wallTex = wallTexBuf;
            }

            uint32_t tileSeed = fsx_qmid15_seed(qx, qy);
            // Prefer real photoreal QMID-15 .agn autogen over generic landclass .agn when available.
            const std::string* photoAgnPath = find_photoreal_agn_path(qx, qy);
            const AgnTileData& agn = photoAgnPath
                ? load_agn_file_cached(photoAgnPath->c_str())
                : load_agn_tile(prefix, tileSeed);

            auto sampleRenderMeshY = [&](float wx, float wz) -> float {
                if (chunkGrid && chunkGrid->size() == static_cast<size_t>(kGridN * kGridN)) {
                    float fx = (wx - gridBaseX) / gridCell;
                    float fz = (wz - gridBaseZ) / gridCell;
                    int gx = static_cast<int>(floorf(fx));
                    int gz = static_cast<int>(floorf(fz));
                    if (gx >= 0 && gx < kGridN - 1 && gz >= 0 && gz < kGridN - 1) {
                        float u = fx - static_cast<float>(gx);
                        float v = fz - static_cast<float>(gz);
                        size_t i0 = static_cast<size_t>(gz * kGridN + gx);
                        float y00 = (*chunkGrid)[i0].y;
                        float y10 = (*chunkGrid)[i0 + 1].y;
                        float y01 = (*chunkGrid)[i0 + kGridN].y;
                        float y11 = (*chunkGrid)[i0 + kGridN + 1].y;
                        if (u + v <= 1.0f) {
                            return y00 + u * (y10 - y00) + v * (y01 - y00);
                        } else {
                            return y11 + (1.0f - u) * (y01 - y11) + (1.0f - v) * (y10 - y11);
                        }
                    }
                }
                return terrain_height(wx, wz);
            };
            // Snapshot river & road/railroad segments once for fast lock-free exclusion of trees & houses.
            std::vector<RiverSeg> riverSnap;
            {
                std::lock_guard<std::mutex> lk(g_riverSegMtx);
                riverSnap = g_riverSegs;
            }
            std::vector<RiverSeg> roadSnap;
            {
                std::lock_guard<std::mutex> lk(g_roadSegMtx);
                roadSnap = g_roadSegs;
            }
            auto isOnSegList = [](const std::vector<RiverSeg>& segs, float wx, float wz) -> bool {
                for (const auto& s : segs) {
                    if (wx < s.minX || wx > s.maxX || wz < s.minZ || wz > s.maxZ) continue;
                    float dx = s.x1 - s.x0, dz = s.z1 - s.z0;
                    float lenSq = dx * dx + dz * dz;
                    float t = (lenSq > 1e-4f) ? (((wx - s.x0) * dx + (wz - s.z0) * dz) / lenSq) : 0.0f;
                    if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
                    float px = s.x0 + dx * t - wx;
                    float pz = s.z0 + dz * t - wz;
                    if (px * px + pz * pz <= s.pad * s.pad) return true;
                }
                return false;
            };
            auto isExcluded = [&](float wx, float wz, float minAlt) -> float {
                double ptLat = g_originLat + static_cast<double>(wz) / 111130.55;
                double ptLon = g_originLon + static_cast<double>(wx) / metersPerDegLon;
                if (g_pTerrExclAgn && g_pTerrExclAgn(ptLat, ptLon) != 0) return -1.0f;
                // Keep autogen trees & buildings off CVX rivers/streams and roads/highways/railroads.
                if (isOnSegList(riverSnap, wx, wz)) return -1.0f;
                if (isOnSegList(roadSnap, wx, wz)) return -1.0f;
                // Keep autogen trees & buildings out of CVX ocean/lake water polygons.
                if (g_pTerrIsWater) {
                    const double dLatM = 18.0 / 111130.55;
                    const double dLonM = 18.0 / metersPerDegLon;
                    if (g_pTerrIsWater(ptLat, ptLon) ||
                        g_pTerrIsWater(ptLat + dLatM, ptLon) ||
                        g_pTerrIsWater(ptLat - dLatM, ptLon) ||
                        g_pTerrIsWater(ptLat, ptLon + dLonM) ||
                        g_pTerrIsWater(ptLat, ptLon - dLonM)) {
                        return -1.0f;
                    }
                }
                if (is_inside_airport_bg(apBgSnap, wx, wz, apMinX, apMaxX, apMinZ, apMaxZ)) return -1.0f;
                float h = sampleRenderMeshY(wx, wz);
                if (h <= minAlt) return -1.0f;
                if (sampleRenderMeshY(wx - 22.0f, wz) <= 0.6f || sampleRenderMeshY(wx + 22.0f, wz) <= 0.6f ||
                    sampleRenderMeshY(wx, wz - 22.0f) <= 0.6f || sampleRenderMeshY(wx, wz + 22.0f) <= 0.6f) {
                    return -1.0f;
                }
                return h;
            };

            auto emitTreeAt = [&](const std::vector<fsx_agn::VegResolvedChoice>& choices,
                                  float wx, float wz, uint32_t seed) {
                float dx = wx - centerX, dz = wz - centerZ;
                if (dx * dx + dz * dz > kMaxDistSq) return;
                float wy = isExcluded(wx, wz, 1.0f);
                if (wy < 0.0f) return;

                float ang = static_cast<float>(seed & 255u) * (6.2831853f / 256.0f);
                if (!choices.empty()) {
                    const auto& c = choices[seed % choices.size()];
                    const AgnCpuSubMesh& tMesh = get_or_load_agn_cpu_mesh(c.mdlGuid);
                    if (tMesh.valid) {
                        float t = static_cast<float>((seed >> 8) & 255u) / 255.0f;
                        float s = c.minScale + (c.maxScale - c.minScale) * t;
                        if (s < 0.4f) s = 0.85f; else if (s > 1.8f) s = 1.25f;
                        emitCpuMesh(treeMap, totalTreeVerts, kMaxAgnTreeVerts, std::string(), tMesh,
                                    wx, wy, wz, cosf(ang), sinf(ang), s, s, s, 0.0f, 0.0f, true);
                        return;
                    }
                }
                float th = 8.0f + static_cast<float>((seed >> 8) % 6u);
                pushDoubleQuadTree("Scenery\\Global\\Texture\\veg_Broadleaf_MesquiteOlive.dds", wx, wy, wz, th * 0.85f, th, ang, 0.92f);
            };

            // 1. VGRG / VGRE Vegetation Rectangles (hedgerows, shelterbelts, tree clusters)
            std::vector<fsx_agn::VegResolvedChoice> vegChoices;
            for (size_t gi = 0; gi < agn.vegGroups.size(); ++gi) {
                const auto& vg = agn.vegGroups[gi];
                vegChoices.clear();
                g_agnDb.collectVegModelsRec(fsx_agn::guid16_to_key(vg.guid), regId, seaId, 1.0f, 0, vegChoices);
                size_t stride = (vg.rects.size() > 140) ? (vg.rects.size() / 140) : 1;
                for (size_t ri = 0; ri < vg.rects.size(); ri += stride) {
                    const auto& rec = vg.rects[ri];
                    float rwx = cx + rec.x * tileW;
                    float rwz = cz + rec.y * tileH;
                    float rw = fabsf(rec.w) * tileW;
                    float rd = fabsf(rec.d) * tileH;
                    int nx = (rw > 18.0f) ? static_cast<int>(rw / 13.0f) : 1;
                    int nz = (rd > 18.0f) ? static_cast<int>(rd / 13.0f) : 1;
                    if (nx > 5) nx = 5; if (nz > 5) nz = 5;
                    for (int ix = 0; ix < nx; ++ix) {
                        for (int iz = 0; iz < nz; ++iz) {
                            uint32_t s = tileSeed ^ static_cast<uint32_t>((gi * 131 + ri * 31 + ix * 7 + iz) * 2654435761u);
                            float ox = (nx > 1) ? ((static_cast<float>(ix) + 0.5f) / nx - 0.5f) * rw : 0.0f;
                            float oz = (nz > 1) ? ((static_cast<float>(iz) + 0.5f) / nz - 0.5f) * rd : 0.0f;
                            emitTreeAt(vegChoices, rwx + ox, rwz + oz, s);
                        }
                    }
                }
            }

            // 2. PREG / PRDE Forest Polygons
            for (size_t pi = 0; pi < agn.vegPolys.size(); ++pi) {
                const auto& pr = agn.vegPolys[pi];
                vegChoices.clear();
                g_agnDb.collectVegModelsRec(fsx_agn::guid16_to_key(pr.guid), regId, seaId, 1.0f, 0, vegChoices);
                float minX = 1.0f, maxX = -1.0f, minY = 1.0f, maxY = -1.0f;
                for (const auto& pt : pr.pts) {
                    if (pt.first < minX) minX = pt.first; if (pt.first > maxX) maxX = pt.first;
                    if (pt.second < minY) minY = pt.second; if (pt.second > maxY) maxY = pt.second;
                }
                float stepN = 0.013f; // ~16m spacing
                int count = 0;
                for (float py = minY + stepN * 0.5f; py <= maxY && count < 60; py += stepN) {
                    for (float px = minX + stepN * 0.5f; px <= maxX && count < 60; px += stepN) {
                        if (!point_in_2d_poly(pr.pts, px, py)) continue;
                        uint32_t s = tileSeed ^ static_cast<uint32_t>((pi * 997 + count) * 2654435761u);
                        float jx = (static_cast<float>(s & 255u) / 255.0f - 0.5f) * stepN * 0.6f;
                        float jy = (static_cast<float>((s >> 8) & 255u) / 255.0f - 0.5f) * stepN * 0.6f;
                        emitTreeAt(vegChoices, cx + (px + jx) * tileW, cz + (py + jy) * tileH, s);
                        ++count;
                    }
                }
            }

            // 3. VGRO Tree Spots (FSX VGRG/PREG or legacy FS9 VGRD landclass Terrain Autogen Class)
            if (!agn.vegSpots.empty()) {
                std::vector<fsx_agn::VegResolvedChoice> spotChoices;
                if (!agn.vegGroups.empty()) {
                    g_agnDb.collectVegModelsRec(fsx_agn::guid16_to_key(agn.vegGroups[0].guid), regId, seaId, 1.0f, 0, spotChoices);
                } else if (!agn.vegPolys.empty()) {
                    g_agnDb.collectVegModelsRec(fsx_agn::guid16_to_key(agn.vegPolys[0].guid), regId, seaId, 1.0f, 0, spotChoices);
                } else {
                    const uint8_t* tacGuid = nullptr;
                    // AutogenDescriptions.spb Terrain Autogen Class GUIDs (little-endian binary layout)
                    static const uint8_t kTacFieldsWoodySav[16] = {0x6f,0x5b,0x7d,0x63, 0xcd,0x3a, 0x55,0x4a, 0x8c,0x32, 0x25,0x23,0x95,0x8f,0x98,0x24};
                    static const uint8_t kTacDryWoodyScrub[16]  = {0x6b,0x97,0x7a,0xba, 0x2a,0xee, 0x25,0x46, 0xb5,0x68, 0x53,0x7d,0x89,0x50,0xf6,0xd1};
                    static const uint8_t kTacMedScrub[16]       = {0x77,0x02,0xde,0x2f, 0x97,0x16, 0xab,0x4d, 0xb4,0x81, 0xc3,0x98,0x5c,0x80,0x59,0x6f};
                    static const uint8_t kTacDryCropTown[16]    = {0xd0,0xc9,0xec,0xfa, 0x14,0xa8, 0x94,0x4f, 0x8b,0xc5, 0x5e,0x31,0xe7,0xac,0x3f,0x0a};
                    static const uint8_t kTacConiferForest[16]  = {0x3d,0xb6,0x53,0x00, 0xc0,0xb2, 0xd9,0x4b, 0x98,0x53, 0xd9,0xd2,0x1c,0x9a,0xd1,0xfa};
                    static const uint8_t kTacDecidBroad[16]     = {0xee,0x49,0x91,0xdb, 0x9d,0xbb, 0xa6,0x4d, 0x89,0xc8, 0x2c,0x49,0x00,0xee,0xd8,0xfa};
                    static const uint8_t kTacSavannaWoods[16]   = {0xac,0xb4,0xc5,0x43, 0x66,0x03, 0x0c,0x43, 0xb3,0x03, 0xdc,0x7c,0x61,0xc7,0x11,0xa5};
                    if (lcByte == 91) tacGuid = kTacFieldsWoodySav;
                    else if (lcByte == 46) tacGuid = kTacMedScrub;
                    else if (lcByte == 30 || lcByte == 31) tacGuid = kTacDryCropTown;
                    else if (lcByte == 41 || lcByte == 42 || lcByte == 43) tacGuid = kTacSavannaWoods;
                    else if (lcByte == 23 || lcByte == 24) tacGuid = kTacConiferForest;
                    else if (lcByte == 25 || lcByte == 26) tacGuid = kTacDecidBroad;
                    else if (regId == 13 || regId == 14) tacGuid = kTacDryWoodyScrub;
                    else tacGuid = kTacFieldsWoodySav;
                    g_agnDb.collectVegModelsRec(fsx_agn::guid16_to_key(tacGuid), regId, seaId, 1.0f, 0, spotChoices);
                }
                size_t stride = (agn.vegSpots.size() > 160) ? (agn.vegSpots.size() / 160) : 1;
                for (size_t i = 0; i < agn.vegSpots.size(); i += stride) {
                    const auto& rec = agn.vegSpots[i];
                    uint32_t s = tileSeed ^ (static_cast<uint32_t>(i) * 2246822519u);
                    emitTreeAt(spotChoices, cx + rec.x * tileW, cz + rec.y * tileH, s);
                }
            }

            // Story height picker from GBDD heightWeights
            auto pickWallHeight = [&](uint32_t seed) -> float {
                int32_t sum = 0;
                for (int k = 0; k < 4; ++k) if (agn.heightWeights[k] > 0) sum += agn.heightWeights[k];
                if (sum <= 0) return 4.2f + static_cast<float>(seed % 3u) * 1.4f;
                int32_t pick = static_cast<int32_t>(seed % static_cast<uint32_t>(sum));
                int32_t acc = 0, tier = 0;
                for (int k = 0; k < 4; ++k) {
                    if (agn.heightWeights[k] > 0) acc += agn.heightWeights[k];
                    if (pick < acc) { tier = k; break; }
                }
                if (tier == 0) return 3.6f + static_cast<float>((seed >> 4) % 3u) * 1.3f;
                if (tier == 1) return 9.5f + static_cast<float>((seed >> 4) % 3u) * 2.5f;
                if (tier == 2) return 18.0f + static_cast<float>((seed >> 4) % 3u) * 3.0f;
                return 28.0f + static_cast<float>((seed >> 4) % 4u) * 3.5f;
            };

            // 4. GBLD / GBLR Textured Autogen Buildings + Real 3D Roofs
            for (size_t gi = 0; gi < agn.bldgGroups.size(); ++gi) {
                const auto& bg = agn.bldgGroups[gi];
                size_t stride = (bg.recs.size() > 120) ? (bg.recs.size() / 120) : 1;
                for (size_t i = 0; i < bg.recs.size(); i += stride) {
                    const auto& rec = bg.recs[i];
                    float wx = cx + rec.x * tileW;
                    float wz = cz + rec.y * tileH;
                    float dx = wx - centerX, dz = wz - centerZ;
                    if (dx * dx + dz * dz > kMaxDistSq) continue;
                    float wy = isExcluded(wx, wz, 1.5f);
                    if (wy < 0.0f) continue;

                    float bw = fabsf(rec.w) * tileW;
                    float bd = fabsf(rec.d) * tileH;
                    if (bw < 5.0f) bw = 8.0f; else if (bw > 45.0f) bw = 45.0f;
                    if (bd < 5.0f) bd = 8.0f; else if (bd > 45.0f) bd = 45.0f;
                    uint32_t bseed = tileSeed ^ static_cast<uint32_t>((gi * 257 + i) * 2654435761u);
                    pushHouse(wallTex, regId, bg.guid, wx, wy, wz, rec.dirX, rec.dirY, bw, bd, pickWallHeight(bseed), bseed);
                }
            }

            // 5. ROWH Row Houses
            {
                static const uint8_t kZeroGuid[16] = {};
                size_t stride = (agn.rowHouses.size() > 90) ? (agn.rowHouses.size() / 90) : 1;
                for (size_t i = 0; i < agn.rowHouses.size(); i += stride) {
                    const auto& rec = agn.rowHouses[i];
                    float wx = cx + rec.x * tileW;
                    float wz = cz + rec.y * tileH;
                    float dx = wx - centerX, dz = wz - centerZ;
                    if (dx * dx + dz * dz > kMaxDistSq) continue;
                    float wy = isExcluded(wx, wz, 1.5f);
                    if (wy < 0.0f) continue;
                    float bw = fabsf(rec.w) * tileW;
                    float bd = fabsf(rec.d) * tileH;
                    if (bw < 4.5f) bw = 7.0f; else if (bw > 38.0f) bw = 38.0f;
                    if (bd < 4.5f) bd = 7.0f; else if (bd > 38.0f) bd = 38.0f;
                    uint32_t bseed = tileSeed ^ (static_cast<uint32_t>(i) * 1597334677u);
                    pushHouse(wallTex, regId, kZeroGuid, wx, wy, wz, rec.dirX, rec.dirY, bw, bd, pickWallHeight(bseed), bseed);
                }
            }

            // 6. AGN2 / A2GE Library Objects (default.xml -> autogen.bgl / buildings.bgl)
            {
                size_t stride = (agn.agn2Objs.size() > 40) ? (agn.agn2Objs.size() / 40) : 1;
                for (size_t i = 0; i < agn.agn2Objs.size(); i += stride) {
                    const auto& a2 = agn.agn2Objs[i];
                    float wx = cx + a2.rec.x * tileW;
                    float wz = cz + a2.rec.y * tileH;
                    float dx = wx - centerX, dz = wz - centerZ;
                    if (dx * dx + dz * dz > kMaxDistSq) continue;
                    float wy = isExcluded(wx, wz, 1.5f);
                    if (wy < 0.0f) continue;
                    uint32_t s = tileSeed ^ (static_cast<uint32_t>(i) * 747796405u);
                    uint8_t mdlGuid[16] = {};
                    if (!g_agnDb.resolveAgn2Object(regUp, a2.guid, s, mdlGuid)) continue;
                    const AgnCpuSubMesh& oMesh = get_or_load_agn_cpu_mesh(mdlGuid);
                    if (!oMesh.valid) continue;
                    float len = sqrtf(a2.rec.dirX * a2.rec.dirX + a2.rec.dirY * a2.rec.dirY);
                    float fx = (len > 1e-4f) ? (a2.rec.dirX / len) : 1.0f;
                    float fz = (len > 1e-4f) ? (a2.rec.dirY / len) : 0.0f;
                    emitCpuMesh(bldgMap, totalBldgVerts, kMaxAgnBldgVerts, std::string(), oMesh,
                                wx, wy - oMesh.minY, wz, fx, fz, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, false);
                }
            }
    }

    for (auto& kv : treeMap) {
        if (!kv.second.empty()) outTreeBuckets.push_back({kv.first, std::move(kv.second)});
    }
    for (auto& kv : bldgMap) {
        if (!kv.second.empty()) outBldgBuckets.push_back({kv.first, std::move(kv.second)});
    }
    static bool s_agnLoggedOnce = false;
    if (!s_agnLoggedOnce) {
        s_agnLoggedOnce = true;
        fprintf(stderr, "[G3D] Autogen built around (%.0f, %.0f): %zu tiles, %zu bldgVerts (%zu buckets), %zu treeVerts (%zu buckets)\n",
                centerX, centerZ, tiles.size(), totalBldgVerts, outBldgBuckets.size(), totalTreeVerts, outTreeBuckets.size());
        for (const auto& bk : outBldgBuckets) {
            fprintf(stderr, "  [AGN-BLDG] %s : %zu verts\n", bk.texRelPath.c_str(), bk.verts.size());
        }
        fflush(stderr);
    }
}

static void rebuild_autogen_around_camera() {
    g_agnLastApBgCount = g_apBgVerts.size();
    build_autogen_into(g_camX, g_camZ, g_apBgVerts, g_agnTreeBucketsCpu, g_agnBldgBucketsCpu);
    g_agnDirty = true;
}

static void build_chunk_into(int cellX, int cellZ, float centerX, float centerZ,
                           const std::vector<VertexPosColor>& apBgSnap,
                           bool useTerrainTex, ChunkBuildResult& res) {
    const float cellSize = 550.0f;
    const float halfSpan = 0.5f * (kGridN - 1) * cellSize;
    const float totalSpan = static_cast<float>(kGridN - 1) * cellSize;
    float baseX = static_cast<float>(cellX) * cellSize - halfSpan;
    float baseZ = static_cast<float>(cellZ) * cellSize - halfSpan;

    res.cellX = cellX;
    res.cellZ = cellZ;
    res.baseX = baseX;
    res.baseZ = baseZ;
    res.totalSpan = totalSpan;
    res.centerX = centerX;
    res.centerZ = centerZ;
    res.apBgCount = apBgSnap.size();
    res.gridPts.resize(static_cast<size_t>(kGridN * kGridN));
    res.cornerPrefixes.assign(static_cast<size_t>(kGridN * kGridN), std::string());
    res.cornerSeeds.assign(static_cast<size_t>(kGridN * kGridN), 0u);

    unsigned int hw = std::thread::hardware_concurrency();
    int nWorkers = (hw >= 4) ? 4 : (hw >= 2 ? 2 : 1);
    const double metersPerDegLon = 111319.49 * cos(g_originLat * 0.017453292519943295);
    int32_t origQx = 0, origQy = 0;
    fsx_qmid15_from_latlon(g_originLat, g_originLon, origQx, origQy);
    double origLat0 = 0, origLat1 = 0, origLon0 = 0, origLon1 = 0;
    fsx_qmid15_bounds(origQx, origQy, origLat0, origLat1, origLon0, origLon1);

    const int chunkSeasonMonth = get_current_season_month();
    auto fillGridRows = [&](int r0, int r1) {
        for (int gz = r0; gz < r1; ++gz) {
            float wz = baseZ + gz * cellSize;
            double lat = g_originLat + static_cast<double>(wz) / 111130.55;
            for (int gx = 0; gx < kGridN; ++gx) {
                float wx = baseX + gx * cellSize;
                float wy = terrain_height(wx, wz);
                float r = 0.0f, g = 0.0f, b = 0.0f;
                terrain_color(wy, r, g, b);
                if (useTerrainTex && wy > 0.5f) { r = 1.0f; g = 1.0f; b = 1.0f; }
                double lon = g_originLon + static_cast<double>(wx) / metersPerDegLon;
                float u = static_cast<float>((lon - origLon0) / kQ15DLon);
                float v = static_cast<float>((origLat1 - lat) / kQ15DLat);
                size_t idx = static_cast<size_t>(gz * kGridN + gx);
                res.gridPts[idx] = {wx, wy, wz, r, g, b, 1.0f, u, v, 0,0,0,0};
                if (wy > 0.5f && g_pTerrLcTex) {
                    char prefix[32] = {};
                    if (g_pTerrLcTex(lat, lon, chunkSeasonMonth, prefix, sizeof(prefix)) == 0) {
                        res.cornerPrefixes[idx] = prefix;
                        int32_t qx = 0, qy = 0;
                        fsx_qmid15_from_latlon(lat, lon, qx, qy);
                        res.cornerSeeds[idx] = fsx_qmid15_seed(qx, qy);
                    }
                }
            }
        }
    };

    if (nWorkers > 1) {
        std::vector<std::thread> workers;
        workers.reserve(static_cast<size_t>(nWorkers));
        for (int w = 0; w < nWorkers; ++w) {
            int r0 = (w * kGridN) / nWorkers;
            int r1 = ((w + 1) * kGridN) / nWorkers;
            workers.emplace_back(fillGridRows, r0, r1);
        }
        for (auto& t : workers) t.join();
    } else {
        fillGridRows(0, kGridN);
    }

    // Build crack-free 2:1 balanced Quadtree LOD terrain mesh (550 m horizon -> 8.59 m near aircraft)
    openfsx::rendering::build_terrain_quadtree(baseX, baseZ, centerX, centerZ, res.qtLeaves);
    {
        constexpr int PV = openfsx::rendering::QuadtreeConfig::kPatchVerts; // 9
        constexpr int P2 = PV * PV; // 81
        const size_t nLeaves = res.qtLeaves.size();
        res.qtPatchVerts.resize(nLeaves * P2);
        res.qtPrefixes.assign(nLeaves * P2, std::string());
        res.qtSeeds.assign(nLeaves * P2, 0u);

        auto buildLeafRange = [&](size_t l0, size_t l1) {
            for (size_t li = l0; li < l1; ++li) {
                const auto& leaf = res.qtLeaves[li];
                const size_t base = li * P2;
                for (int gz = 0; gz < PV; ++gz) {
                    const float wz = leaf.minZ + static_cast<float>(gz) * leaf.cellSizeM;
                    const double lat = g_originLat + static_cast<double>(wz) / 111130.55;
                    for (int gx = 0; gx < PV; ++gx) {
                        const float wx = leaf.minX + static_cast<float>(gx) * leaf.cellSizeM;
                        const float wy = terrain_height(wx, wz);
                        float r = 0.0f, g = 0.0f, b = 0.0f;
                        terrain_color(wy, r, g, b);
                        if (useTerrainTex && wy > 0.5f) { r = 1.0f; g = 1.0f; b = 1.0f; }
                        const double lon = g_originLon + static_cast<double>(wx) / metersPerDegLon;
                        const float u = static_cast<float>((lon - origLon0) / kQ15DLon);
                        const float v = static_cast<float>((origLat1 - lat) / kQ15DLat);
                        const size_t idx = base + static_cast<size_t>(gz * PV + gx);
                        res.qtPatchVerts[idx] = {wx, wy, wz, r, g, b, 1.0f, u, v, 0,0,0,0};
                        if (wy > 0.5f && g_pTerrLcTex) {
                            char prefix[32] = {};
                            if (g_pTerrLcTex(lat, lon, chunkSeasonMonth, prefix, sizeof(prefix)) == 0) {
                                res.qtPrefixes[idx] = prefix;
                                int32_t qx = 0, qy = 0;
                                fsx_qmid15_from_latlon(lat, lon, qx, qy);
                                res.qtSeeds[idx] = fsx_qmid15_seed(qx, qy);
                            }
                        }
                    }
                }
                // Snap odd boundary vertices to midpoint of even neighbors when facing coarser leaf (zero cracks)
                if (leaf.stitchMask != openfsx::rendering::STITCH_NONE) {
                    openfsx::rendering::stitch_quadtree_patch_edges(
                        &res.qtPatchVerts[base], leaf.stitchMask,
                        [](const VertexPosColor& a, const VertexPosColor& b) -> VertexPosColor {
                            return {
                                0.5f * (a.x + b.x), 0.5f * (a.y + b.y), 0.5f * (a.z + b.z),
                                0.5f * (a.r + b.r), 0.5f * (a.g + b.g), 0.5f * (a.b + b.b),
                                1.0f,
                                0.5f * (a.u + b.u), 0.5f * (a.v + b.v),
                                0, 0, 0, 0
                            };
                        });
                }
            }
        };
        if (nWorkers > 1 && nLeaves >= 16) {
            std::vector<std::thread> lw;
            lw.reserve(static_cast<size_t>(nWorkers));
            for (int w = 0; w < nWorkers; ++w) {
                size_t l0 = (static_cast<size_t>(w) * nLeaves) / static_cast<size_t>(nWorkers);
                size_t l1 = (static_cast<size_t>(w + 1) * nLeaves) / static_cast<size_t>(nWorkers);
                lw.emplace_back(buildLeafRange, l0, l1);
            }
            for (auto& t : lw) t.join();
        } else {
            buildLeafRange(0, nLeaves);
        }
    }

    res.hasWaterMask = false;
    res.hasWaterMaskInner = false;
    if (g_pTerrRastWm || g_pTerrIsWater) {
        auto buildWaterMaskSdf = [&](float wmBaseX, float wmBaseZ, float wmSpanM, std::vector<uint8_t>& outBuf) {
            constexpr int wmN = kWaterMaskN;
            const size_t nPix = static_cast<size_t>(wmN) * static_cast<size_t>(wmN);
            const float texStep = wmSpanM / static_cast<float>(wmN);
            // Match exact physical world-meter SDF range (+/-300 m) regardless of texel density
            int maxDistTex = static_cast<int>(ceilf(kWaterMaskSdfRangeM / texStep)) + 2;
            if (maxDistTex < 8) maxDistTex = 8;
            if (maxDistTex > 48) maxDistTex = 48; // keeps kInf <= 145 < 255 in uint8_t Chamfer pass

            std::vector<uint8_t> rawMask(nPix, 0);
            const double minLat = g_originLat + static_cast<double>(wmBaseZ) / 111130.55;
            const double maxLat = g_originLat + static_cast<double>(wmBaseZ + wmSpanM) / 111130.55;
            const double minLon = g_originLon + static_cast<double>(wmBaseX) / metersPerDegLon;
            const double maxLon = g_originLon + static_cast<double>(wmBaseX + wmSpanM) / metersPerDegLon;
            if (g_pTerrRastWm) {
                g_pTerrRastWm(minLat, minLon, maxLat, maxLon, wmN, wmN, rawMask.data());
            } else {
                auto fillWmRows = [&](int y0, int y1) {
                    for (int py = y0; py < y1; ++py) {
                        float wz = wmBaseZ + (static_cast<float>(py) + 0.5f) * texStep;
                        double lat = g_originLat + static_cast<double>(wz) / 111130.55;
                        for (int px = 0; px < wmN; ++px) {
                            float wx = wmBaseX + (static_cast<float>(px) + 0.5f) * texStep;
                            double lon = g_originLon + static_cast<double>(wx) / metersPerDegLon;
                            rawMask[static_cast<size_t>(py * wmN + px)] = g_pTerrIsWater(lat, lon) ? 255 : 0;
                        }
                    }
                };
                if (nWorkers > 1) {
                    std::vector<std::thread> wmWorkers;
                    wmWorkers.reserve(static_cast<size_t>(nWorkers));
                    for (int w = 0; w < nWorkers; ++w) {
                        wmWorkers.emplace_back(fillWmRows, (w * wmN) / nWorkers, ((w + 1) * wmN) / nWorkers);
                    }
                    for (auto& t : wmWorkers) t.join();
                } else {
                    fillWmRows(0, wmN);
                }
            }

            // Compute fast 2-pass Chamfer 3-4 signed distance transform (clamped to +/-300 m).
            // Gives razor-sharp anti-aliased coastlines, real beach widths, and bathymetry.
            const uint8_t kInf = static_cast<uint8_t>(maxDistTex * 3 + 1);
            std::vector<uint8_t> dWater(nPix), dLand(nPix);
            for (size_t i = 0; i < nPix; ++i) {
                if (rawMask[i] >= 128) { dWater[i] = kInf; dLand[i] = 0; }
                else                   { dWater[i] = 0;    dLand[i] = kInf; }
            }
            auto chamferPass = [&](std::vector<uint8_t>& d) {
                for (int y = 0; y < wmN; ++y) {
                    size_t row = static_cast<size_t>(y) * wmN;
                    for (int x = 0; x < wmN; ++x) {
                        uint8_t v = d[row + x];
                        if (v == 0) continue;
                        if (x > 0) {
                            uint8_t c = static_cast<uint8_t>(d[row + x - 1] + 3);
                            if (c < v) v = c;
                        }
                        if (y > 0) {
                            size_t prow = row - wmN;
                            uint8_t c = static_cast<uint8_t>(d[prow + x] + 3);
                            if (c < v) v = c;
                            if (x > 0) {
                                uint8_t cd = static_cast<uint8_t>(d[prow + x - 1] + 4);
                                if (cd < v) v = cd;
                            }
                            if (x + 1 < wmN) {
                                uint8_t cd = static_cast<uint8_t>(d[prow + x + 1] + 4);
                                if (cd < v) v = cd;
                            }
                        }
                        d[row + x] = v;
                    }
                }
                for (int y = wmN - 1; y >= 0; --y) {
                    size_t row = static_cast<size_t>(y) * wmN;
                    for (int x = wmN - 1; x >= 0; --x) {
                        uint8_t v = d[row + x];
                        if (v == 0) continue;
                        if (x + 1 < wmN) {
                            uint8_t c = static_cast<uint8_t>(d[row + x + 1] + 3);
                            if (c < v) v = c;
                        }
                        if (y + 1 < wmN) {
                            size_t nrow = row + wmN;
                            uint8_t c = static_cast<uint8_t>(d[nrow + x] + 3);
                            if (c < v) v = c;
                            if (x + 1 < wmN) {
                                uint8_t cd = static_cast<uint8_t>(d[nrow + x + 1] + 4);
                                if (cd < v) v = cd;
                            }
                            if (x > 0) {
                                uint8_t cd = static_cast<uint8_t>(d[nrow + x - 1] + 4);
                                if (cd < v) v = cd;
                            }
                        }
                        d[row + x] = v;
                    }
                }
            };
            chamferPass(dWater);
            chamferPass(dLand);

            // Smooth the signed distance field (2-pass separable 5-tap blur) to round harsh 90-degree
            // CVX polygon corners into natural bays & capes without shifting straight coastlines.
            std::vector<uint8_t> sdf(nPix), sdfTmp(nPix);
            const float metersPerChamferUnit = texStep / 3.0f;
            const float invRangeM = 1.0f / kWaterMaskSdfRangeM;
            for (size_t i = 0; i < nPix; ++i) {
                float signedNorm = 0.0f;
                if (rawMask[i] >= 128) {
                    float distM = (static_cast<float>(dWater[i]) - 1.5f) * metersPerChamferUnit;
                    signedNorm = (std::min)(1.0f, distM * invRangeM);
                    if (signedNorm < 0.01f) signedNorm = 0.01f;
                } else {
                    float distM = (static_cast<float>(dLand[i]) - 1.5f) * metersPerChamferUnit;
                    signedNorm = -(std::min)(1.0f, distM * invRangeM);
                    if (signedNorm > -0.01f) signedNorm = -0.01f;
                }
                int sdfByte = static_cast<int>(127.5f + signedNorm * 127.5f);
                if (sdfByte < 0) sdfByte = 0; else if (sdfByte > 255) sdfByte = 255;
                sdf[i] = static_cast<uint8_t>(sdfByte);
            }
            for (int pass = 0; pass < 2; ++pass) {
                for (int y = 0; y < wmN; ++y) {
                    const uint8_t* srcRow = &sdf[static_cast<size_t>(y) * wmN];
                    uint8_t* dstRow = &sdfTmp[static_cast<size_t>(y) * wmN];
                    for (int x = 0; x < wmN; ++x) {
                        int x0 = (x > 1) ? (x - 2) : 0;
                        int x1 = (x > 0) ? (x - 1) : 0;
                        int x3 = (x + 1 < wmN) ? (x + 1) : (wmN - 1);
                        int x4 = (x + 2 < wmN) ? (x + 2) : (wmN - 1);
                        dstRow[x] = static_cast<uint8_t>((srcRow[x0] + srcRow[x1] + srcRow[x] + srcRow[x3] + srcRow[x4]) / 5);
                    }
                }
                for (int y = 0; y < wmN; ++y) {
                    int y0 = (y > 1) ? (y - 2) : 0;
                    int y1 = (y > 0) ? (y - 1) : 0;
                    int y3 = (y + 1 < wmN) ? (y + 1) : (wmN - 1);
                    int y4 = (y + 2 < wmN) ? (y + 2) : (wmN - 1);
                    uint8_t* dstRow = &sdf[static_cast<size_t>(y) * wmN];
                    for (int x = 0; x < wmN; ++x) {
                        dstRow[x] = static_cast<uint8_t>((
                            sdfTmp[static_cast<size_t>(y0) * wmN + x] +
                            sdfTmp[static_cast<size_t>(y1) * wmN + x] +
                            sdfTmp[static_cast<size_t>(y)  * wmN + x] +
                            sdfTmp[static_cast<size_t>(y3) * wmN + x] +
                            sdfTmp[static_cast<size_t>(y4) * wmN + x]) / 5);
                    }
                }
            }
            // Pack into R8G8_UNORM: R = mask, G = smoothed normalized SDF (0 = -300m land, 128 = shore, 255 = +300m water)
            outBuf.resize(nPix * 2);
            for (size_t i = 0; i < nPix; ++i) {
                outBuf[i * 2 + 0] = rawMask[i];
                outBuf[i * 2 + 1] = sdf[i];
            }
        };

        // Outer mask: 2048x2048 over full 140.8 x 140.8 km terrain chunk (68.75 m/texel)
        buildWaterMaskSdf(baseX, baseZ, totalSpan, res.waterMaskBuf);
        res.hasWaterMask = true;

        // Inner high-res mask: 2048x2048 over 16.384 x 16.384 km camera bubble (8.0 m/texel, 8.6x finer)
        res.wmInnerSpan  = kInnerWmSpanM;
        res.wmInnerBaseX = centerX - 0.5f * kInnerWmSpanM;
        res.wmInnerBaseZ = centerZ - 0.5f * kInnerWmSpanM;
        buildWaterMaskSdf(res.wmInnerBaseX, res.wmInnerBaseZ, res.wmInnerSpan, res.waterMaskInnerBuf);
        res.hasWaterMaskInner = true;
    }

    build_autogen_into(centerX, centerZ, apBgSnap, res.agnTreeBuckets, res.agnBldgBuckets,
                       &res.gridPts, baseX, baseZ, cellSize);
}

static void apply_chunk_result(ChunkBuildResult& res) {
    static std::vector<ID3D11ShaderResourceView*> s_cornerSrvs(kGridN * kGridN);
    for (size_t i = 0; i < static_cast<size_t>(kGridN * kGridN); ++i) {
        s_cornerSrvs[i] = res.cornerPrefixes[i].empty()
            ? g_terrainSrv
            : get_or_load_lc_srv(res.cornerPrefixes[i].c_str(), res.cornerSeeds[i]);
    }

    struct QuadKey {
        ID3D11ShaderResourceView* s[4];
        bool operator==(const QuadKey& o) const {
            return s[0] == o.s[0] && s[1] == o.s[1] && s[2] == o.s[2] && s[3] == o.s[3];
        }
    };
    struct QuadKeyHash {
        size_t operator()(const QuadKey& k) const {
            size_t h = reinterpret_cast<size_t>(k.s[0]);
            h ^= reinterpret_cast<size_t>(k.s[1]) * 0x9e3779b9u + (h << 6) + (h >> 2);
            h ^= reinterpret_cast<size_t>(k.s[2]) * 0x9e3779b9u + (h << 6) + (h >> 2);
            h ^= reinterpret_cast<size_t>(k.s[3]) * 0x9e3779b9u + (h << 6) + (h >> 2);
            return h;
        }
    };

    static std::vector<VertexPosColor> s_quadVerts((kGridN - 1) * (kGridN - 1) * 4);
    std::unordered_map<QuadKey, std::vector<uint32_t>, QuadKeyHash> buckets;

    for (int gz = 0; gz < kGridN - 1; ++gz) {
        for (int gx = 0; gx < kGridN - 1; ++gx) {
            uint32_t c00 = static_cast<uint32_t>(gz * kGridN + gx);
            uint32_t c10 = c00 + 1;
            uint32_t c01 = c00 + kGridN;
            uint32_t c11 = c01 + 1;

            uint32_t baseV = static_cast<uint32_t>((gz * (kGridN - 1) + gx) * 4);
            VertexPosColor v0 = res.gridPts[c00]; v0.w0 = 1.0f;
            VertexPosColor v1 = res.gridPts[c10]; v1.w1 = 1.0f;
            VertexPosColor v2 = res.gridPts[c01]; v2.w2 = 1.0f;
            VertexPosColor v3 = res.gridPts[c11]; v3.w3 = 1.0f;
            s_quadVerts[baseV + 0] = v0;
            s_quadVerts[baseV + 1] = v1;
            s_quadVerts[baseV + 2] = v2;
            s_quadVerts[baseV + 3] = v3;

            QuadKey key = {{s_cornerSrvs[c00], s_cornerSrvs[c10], s_cornerSrvs[c01], s_cornerSrvs[c11]}};
            auto& idx = buckets[key];
            idx.push_back(baseV + 0); idx.push_back(baseV + 2); idx.push_back(baseV + 1);
            idx.push_back(baseV + 1); idx.push_back(baseV + 2); idx.push_back(baseV + 3);
        }
    }

    D3D11_MAPPED_SUBRESOURCE mapped = {};
    if (SUCCEEDED(g_ctx->Map(g_terrainVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
        memcpy(mapped.pData, s_quadVerts.data(), s_quadVerts.size() * sizeof(VertexPosColor));
        g_ctx->Unmap(g_terrainVb, 0);
        g_lastCellX = res.cellX;
        g_lastCellZ = res.cellZ;
        g_chunkCenterX = res.centerX;
        g_chunkCenterZ = res.centerZ;
    }

    g_terrainBaseX = res.baseX;
    g_terrainBaseZ = res.baseZ;
    g_terrainInvSpan = 1.0f / res.totalSpan;
    g_hasWaterMask = false;
    const size_t wmBytes = static_cast<size_t>(kWaterMaskN) * static_cast<size_t>(kWaterMaskN) * 2u;
    if (res.hasWaterMask && g_waterMaskTex && g_waterMaskSrv && res.waterMaskBuf.size() == wmBytes) {
        g_ctx->UpdateSubresource(g_waterMaskTex, 0, nullptr, res.waterMaskBuf.data(), kWaterMaskN * 2u, 0);
        g_ctx->GenerateMips(g_waterMaskSrv);
        g_hasWaterMask = true;
    }
    g_wmInnerBaseX = res.wmInnerBaseX;
    g_wmInnerBaseZ = res.wmInnerBaseZ;
    g_wmInnerInvSpan = 1.0f / res.wmInnerSpan;
    g_hasWaterMaskInner = false;
    if (res.hasWaterMaskInner && g_waterMaskInnerTex && g_waterMaskInnerSrv && res.waterMaskInnerBuf.size() == wmBytes) {
        g_ctx->UpdateSubresource(g_waterMaskInnerTex, 0, nullptr, res.waterMaskInnerBuf.data(), kWaterMaskN * 2u, 0);
        g_ctx->GenerateMips(g_waterMaskInnerSrv);
        g_hasWaterMaskInner = true;
    }
    if (g_hasWaterMask && !g_wmLoggedOnce) {
        g_wmLoggedOnce = true;
        fprintf(stderr, "[G3D] Dual-tier water mask SDF active: outer %.1f km (%.2f m/texel), inner %.2f km (%.2f m/texel), SDF range +/-%.0f m\n",
                res.totalSpan * 0.001f, res.totalSpan / static_cast<float>(kWaterMaskN),
                res.wmInnerSpan * 0.001f, res.wmInnerSpan / static_cast<float>(kWaterMaskN),
                kWaterMaskSdfRangeM);
        fflush(stderr);
    }

    static std::vector<uint32_t> s_sortedIndices;
    s_sortedIndices.clear();
    s_sortedIndices.reserve(g_terrainIdxCount);
    g_terrainBatches.clear();
    g_qtBatches.clear();
    auto pickBatchLm = [](const ID3D11ShaderResourceView* const srvs[4], bool blended) -> ID3D11ShaderResourceView* {
        int lmHits = 0;
        ID3D11ShaderResourceView* firstLm = nullptr;
        const int n = blended ? 4 : 1;
        for (int k = 0; k < n; ++k) {
            auto it = g_lcSrvToLm.find(const_cast<ID3D11ShaderResourceView*>(srvs[k]));
            if (it != g_lcSrvToLm.end() && it->second) {
                if (!firstLm) firstLm = it->second;
                ++lmHits;
            }
        }
        // On blended transition quads, require at least 2 urban corners so isolated edges don't light rural grass.
        return (!blended || lmHits >= 2) ? firstLm : nullptr;
    };
    for (const auto& kv : buckets) {
        if (kv.second.empty()) continue;
        TerrainBatch b = {};
        b.startIndex = static_cast<UINT>(s_sortedIndices.size());
        b.indexCount = static_cast<UINT>(kv.second.size());
        for (int k = 0; k < 4; ++k) b.srv[k] = kv.first.s[k];
        b.blended = !(b.srv[0] == b.srv[1] && b.srv[0] == b.srv[2] && b.srv[0] == b.srv[3]);
        b.lmSrv = pickBatchLm(b.srv, b.blended);
        g_terrainBatches.push_back(b);
        s_sortedIndices.insert(s_sortedIndices.end(), kv.second.begin(), kv.second.end());
    }
    D3D11_MAPPED_SUBRESOURCE ibMapped = {};
    if (!s_sortedIndices.empty() && SUCCEEDED(g_ctx->Map(g_terrainIb, 0, D3D11_MAP_WRITE_DISCARD, 0, &ibMapped))) {
        memcpy(ibMapped.pData, s_sortedIndices.data(), s_sortedIndices.size() * sizeof(uint32_t));
        g_ctx->Unmap(g_terrainIb, 0);
    }

    // Upload crack-free Quadtree LOD terrain buffers (550 m -> 34.375 m)
    if (!res.qtLeaves.empty() && g_dev) {
        constexpr int PQ = openfsx::rendering::QuadtreeConfig::kPatchQuads; // 8
        constexpr int PV = openfsx::rendering::QuadtreeConfig::kPatchVerts; // 9
        constexpr int P2 = PV * PV; // 81
        const size_t nLeaves = res.qtLeaves.size();
        const size_t nQuads  = nLeaves * PQ * PQ;
        const UINT   needV   = static_cast<UINT>(nQuads * 4);
        const UINT   needI   = static_cast<UINT>(nQuads * 6);

        if (!g_qtVb || g_qtVbCap < needV) {
            if (g_qtVb) { g_qtVb->Release(); g_qtVb = nullptr; }
            UINT cap = needV + needV / 4;
            D3D11_BUFFER_DESC vbd = {};
            vbd.ByteWidth = cap * static_cast<UINT>(sizeof(VertexPosColor));
            vbd.Usage = D3D11_USAGE_DYNAMIC;
            vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            if (SUCCEEDED(g_dev->CreateBuffer(&vbd, nullptr, &g_qtVb))) g_qtVbCap = cap;
        }
        if (!g_qtIb || g_qtIbCap < needI) {
            if (g_qtIb) { g_qtIb->Release(); g_qtIb = nullptr; }
            UINT cap = needI + needI / 4;
            D3D11_BUFFER_DESC ibd = {};
            ibd.ByteWidth = cap * static_cast<UINT>(sizeof(uint32_t));
            ibd.Usage = D3D11_USAGE_DYNAMIC;
            ibd.BindFlags = D3D11_BIND_INDEX_BUFFER;
            ibd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            if (SUCCEEDED(g_dev->CreateBuffer(&ibd, nullptr, &g_qtIb))) g_qtIbCap = cap;
        }

        if (g_qtVb && g_qtIb) {
            static std::vector<ID3D11ShaderResourceView*> s_qtSrvs;
            s_qtSrvs.resize(nLeaves * P2);
            for (size_t i = 0; i < nLeaves * P2; ++i) {
                s_qtSrvs[i] = res.qtPrefixes[i].empty()
                    ? g_terrainSrv
                    : get_or_load_lc_srv(res.qtPrefixes[i].c_str(), res.qtSeeds[i]);
            }

            static std::vector<VertexPosColor> s_qtQuadVerts;
            s_qtQuadVerts.resize(needV);
            std::unordered_map<QuadKey, std::vector<uint32_t>, QuadKeyHash> qtBuckets;
            qtBuckets.reserve(256);

            UINT curV = 0;
            for (size_t li = 0; li < nLeaves; ++li) {
                const size_t base = li * P2;
                for (int gz = 0; gz < PQ; ++gz) {
                    for (int gx = 0; gx < PQ; ++gx) {
                        const size_t c00 = base + static_cast<size_t>(gz * PV + gx);
                        const size_t c10 = c00 + 1;
                        const size_t c01 = c00 + PV;
                        const size_t c11 = c01 + 1;
                        VertexPosColor v0 = res.qtPatchVerts[c00]; v0.w0 = 1.0f;
                        VertexPosColor v1 = res.qtPatchVerts[c10]; v1.w1 = 1.0f;
                        VertexPosColor v2 = res.qtPatchVerts[c01]; v2.w2 = 1.0f;
                        VertexPosColor v3 = res.qtPatchVerts[c11]; v3.w3 = 1.0f;
                        s_qtQuadVerts[curV + 0] = v0;
                        s_qtQuadVerts[curV + 1] = v1;
                        s_qtQuadVerts[curV + 2] = v2;
                        s_qtQuadVerts[curV + 3] = v3;
                        QuadKey key = {{s_qtSrvs[c00], s_qtSrvs[c10], s_qtSrvs[c01], s_qtSrvs[c11]}};
                        auto& idx = qtBuckets[key];
                        idx.push_back(curV + 0); idx.push_back(curV + 2); idx.push_back(curV + 1);
                        idx.push_back(curV + 1); idx.push_back(curV + 2); idx.push_back(curV + 3);
                        curV += 4;
                    }
                }
            }

            D3D11_MAPPED_SUBRESOURCE vm = {};
            if (SUCCEEDED(g_ctx->Map(g_qtVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &vm))) {
                memcpy(vm.pData, s_qtQuadVerts.data(), s_qtQuadVerts.size() * sizeof(VertexPosColor));
                g_ctx->Unmap(g_qtVb, 0);
            }

            static std::vector<uint32_t> s_qtIdx;
            s_qtIdx.clear();
            s_qtIdx.reserve(needI);
            g_qtBatches.clear();
            g_qtBatches.reserve(qtBuckets.size());
            for (const auto& kv : qtBuckets) {
                if (kv.second.empty()) continue;
                TerrainBatch b = {};
                b.startIndex = static_cast<UINT>(s_qtIdx.size());
                b.indexCount = static_cast<UINT>(kv.second.size());
                for (int k = 0; k < 4; ++k) b.srv[k] = kv.first.s[k];
                b.blended = !(b.srv[0] == b.srv[1] && b.srv[0] == b.srv[2] && b.srv[0] == b.srv[3]);
                b.lmSrv = pickBatchLm(b.srv, b.blended);
                g_qtBatches.push_back(b);
                s_qtIdx.insert(s_qtIdx.end(), kv.second.begin(), kv.second.end());
            }
            D3D11_MAPPED_SUBRESOURCE im = {};
            if (!s_qtIdx.empty() && SUCCEEDED(g_ctx->Map(g_qtIb, 0, D3D11_MAP_WRITE_DISCARD, 0, &im))) {
                memcpy(im.pData, s_qtIdx.data(), s_qtIdx.size() * sizeof(uint32_t));
                g_ctx->Unmap(g_qtIb, 0);
            }
            g_qtIdxCount = static_cast<UINT>(s_qtIdx.size());
            g_qtLeafCount = nLeaves;
            if (!g_qtLoggedOnce) {
                g_qtLoggedOnce = true;
                const float minCellM = openfsx::rendering::QuadtreeConfig::kRootTileM /
                    static_cast<float>(openfsx::rendering::QuadtreeConfig::kPatchQuads << openfsx::rendering::QuadtreeConfig::kMaxLevel);
                fprintf(stderr, "[G3D] Quadtree LOD active: %zu leaves (levels 0..%d, 550m -> %.2fm), %zu quads, %zu batches\n",
                        nLeaves, openfsx::rendering::QuadtreeConfig::kMaxLevel, minCellM, nQuads, g_qtBatches.size());
                fflush(stderr);
            }
        }
    }

    // Refresh FSX photoreal imagery using a gap-free, non-overlapping concentric quadtree LOD partition
    g_photoDrawList.clear();
    if (g_dev && g_ctx && g_pTerrPhotoCount && g_pTerrPhotoQuery && g_pTerrPhotoDecodeIdx && g_pTerrPhotoCount() > 0) {
        const double mPerLon = 111319.49 * cos(g_originLat * 0.017453292519943295);
        const int seaMonth = get_current_season_month();
        auto makeRgbaSrv = [&](const uint8_t* rgba256) -> ID3D11ShaderResourceView* {
            D3D11_TEXTURE2D_DESC td = {};
            td.Width = 256; td.Height = 256;
            td.MipLevels = 0; td.ArraySize = 1;
            td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
            td.SampleDesc.Count = 1;
            td.Usage = D3D11_USAGE_DEFAULT;
            td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
            td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
            ID3D11Texture2D* tex = nullptr;
            if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &tex)) || !tex) return nullptr;
            g_ctx->UpdateSubresource(tex, 0, nullptr, rgba256, 256u * 4u, 0);
            D3D11_SHADER_RESOURCE_VIEW_DESC sd = {};
            sd.Format = td.Format;
            sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            sd.Texture2D.MipLevels = static_cast<UINT>(-1);
            sd.Texture2D.MostDetailedMip = 0;
            ID3D11ShaderResourceView* srv = nullptr;
            g_dev->CreateShaderResourceView(tex, &sd, &srv);
            if (srv) g_ctx->GenerateMips(srv);
            tex->Release();
            return srv;
        };

        const double centerLat = g_originLat + static_cast<double>(res.centerZ) / 111130.55;
        const double centerLon = g_originLon + static_cast<double>(res.centerX) / mPerLon;
        // Resolve real FSX lclookup.bgl steep slope/rock texture for the active region & season
        if (g_pTerrSlopeTex) {
            char sPrefix[32] = {};
            if (g_pTerrSlopeTex(centerLat, centerLon, seaMonth, 2, sPrefix, sizeof(sPrefix)) == 0 && sPrefix[0]) {
                if (g_cliffTexPrefix != sPrefix) {
                    char relBuf[128] = {};
                    _snprintf_s(relBuf, sizeof(relBuf), _TRUNCATE, "Scenery\\World\\Texture\\%s1.bmp", sPrefix);
                    ID3D11ShaderResourceView* cSrv = load_scenery_tex_cached(relBuf, nullptr);
                    if (!cSrv) {
                        // Fallback to summer variant if seasonal rock file is missing
                        std::string suPrefix(sPrefix);
                        if (suPrefix.size() >= 2) { suPrefix[suPrefix.size() - 2] = 's'; suPrefix[suPrefix.size() - 1] = 'u'; }
                        _snprintf_s(relBuf, sizeof(relBuf), _TRUNCATE, "Scenery\\World\\Texture\\%s1.bmp", suPrefix.c_str());
                        cSrv = load_scenery_tex_cached(relBuf, nullptr);
                    }
                    g_cliffTexSrv = cSrv ? cSrv : g_cliffFallbackSrv;
                    g_cliffTexPrefix = sPrefix;
                    fprintf(stderr, "[G3D] Region slope/cliff texture (lclookup.bgl): %s\n", relBuf);
                    fflush(stderr);
                }
            }
        }
        constexpr int32_t kMaxLeaves = 1024;
        static std::vector<FSX_PhotoLeaf> s_leaves;
        s_leaves.resize(kMaxLeaves);
        const int32_t leafCount = g_pTerrPhotoQuery(centerLat, centerLon, 22000.0, seaMonth, s_leaves.data(), kMaxLeaves);
        if (leafCount > 0) {
            if (g_photoCache.size() > 1600) {
                for (auto& kv : g_photoCache) {
                    if (kv.second.srv)   kv.second.srv->Release();
                    if (kv.second.lmSrv) kv.second.lmSrv->Release();
                }
                g_photoCache.clear();
            }
            std::vector<VertexPosColor> photoVerts;
            photoVerts.reserve(static_cast<size_t>(leafCount) * 4u * 4u * 6u);
            static uint8_t s_rgbaDay[256 * 256 * 4];
            static uint8_t s_rgbaNgt[256 * 256 * 4];
            constexpr int kPatch = 4;
            for (int32_t i = 0; i < leafCount; ++i) {
                const FSX_PhotoLeaf& lf = s_leaves[static_cast<size_t>(i)];
                const uint64_t key = static_cast<uint64_t>(static_cast<uint32_t>(lf.dayIndex));
                auto it = g_photoCache.find(key);
                if (it == g_photoCache.end()) {
                    if (g_pTerrPhotoDecodeIdx(lf.dayIndex, s_rgbaDay) != 0) continue;
                    PhotoGpuTile pt;
                    pt.srv = makeRgbaSrv(s_rgbaDay);
                    if (!pt.srv) continue;
                    pt.lat0 = lf.lat0; pt.lat1 = lf.lat1;
                    pt.lon0 = lf.lon0; pt.lon1 = lf.lon1;
                    if (lf.nightIndex >= 0 && g_pTerrPhotoDecodeIdx(lf.nightIndex, s_rgbaNgt) == 0) {
                        pt.lmSrv = makeRgbaSrv(s_rgbaNgt);
                    }
                    it = g_photoCache.emplace(key, pt).first;
                }
                const auto& pt = it->second;
                const UINT startV = static_cast<UINT>(photoVerts.size());
                // Slight height clearance above bare terrain mesh while staying below taxiways/runways (+0.35..+0.52m)
                const float yLift = (lf.level >= 17) ? 0.04f : ((lf.level >= 15) ? 0.08f : 0.14f);
                for (int gz = 0; gz < kPatch; ++gz) {
                    float v0 = static_cast<float>(gz) / static_cast<float>(kPatch);
                    float v1 = static_cast<float>(gz + 1) / static_cast<float>(kPatch);
                    double latA = pt.lat1 - (pt.lat1 - pt.lat0) * v0;
                    double latB = pt.lat1 - (pt.lat1 - pt.lat0) * v1;
                    float zA = static_cast<float>((latA - g_originLat) * 111130.55);
                    float zB = static_cast<float>((latB - g_originLat) * 111130.55);
                    for (int gx = 0; gx < kPatch; ++gx) {
                        float u0 = static_cast<float>(gx) / static_cast<float>(kPatch);
                        float u1 = static_cast<float>(gx + 1) / static_cast<float>(kPatch);
                        double lonA = pt.lon0 + (pt.lon1 - pt.lon0) * u0;
                        double lonB = pt.lon0 + (pt.lon1 - pt.lon0) * u1;
                        float xA = static_cast<float>((lonA - g_originLon) * mPerLon);
                        float xB = static_cast<float>((lonB - g_originLon) * mPerLon);
                        float y00 = terrain_height(xA, zA) + yLift;
                        float y10 = terrain_height(xB, zA) + yLift;
                        float y01 = terrain_height(xA, zB) + yLift;
                        float y11 = terrain_height(xB, zB) + yLift;
                        VertexPosColor p0 = {xA, y00, zA, 1,1,1,1, u0, v0, 0,0,0,0};
                        VertexPosColor p1 = {xB, y10, zA, 1,1,1,1, u1, v0, 0,0,0,0};
                        VertexPosColor p2 = {xB, y11, zB, 1,1,1,1, u1, v1, 0,0,0,0};
                        VertexPosColor p3 = {xA, y01, zB, 1,1,1,1, u0, v1, 0,0,0,0};
                        photoVerts.push_back(p0); photoVerts.push_back(p2); photoVerts.push_back(p1);
                        photoVerts.push_back(p0); photoVerts.push_back(p3); photoVerts.push_back(p2);
                    }
                }
                g_photoDrawList.push_back({pt.srv, pt.lmSrv, startV, static_cast<UINT>(kPatch * kPatch * 6)});
            }
            if (!photoVerts.empty()) {
                const UINT needV = static_cast<UINT>(photoVerts.size());
                if (!g_photoVb || g_photoVbCap < needV) {
                    if (g_photoVb) { g_photoVb->Release(); g_photoVb = nullptr; }
                    UINT cap = needV + needV / 4;
                    D3D11_BUFFER_DESC pbd = {};
                    pbd.ByteWidth = cap * static_cast<UINT>(sizeof(VertexPosColor));
                    pbd.Usage = D3D11_USAGE_DYNAMIC;
                    pbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                    pbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                    if (SUCCEEDED(g_dev->CreateBuffer(&pbd, nullptr, &g_photoVb))) g_photoVbCap = cap;
                }
                D3D11_MAPPED_SUBRESOURCE pm = {};
                if (g_photoVb && SUCCEEDED(g_ctx->Map(g_photoVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &pm))) {
                    memcpy(pm.pData, photoVerts.data(), photoVerts.size() * sizeof(VertexPosColor));
                    g_ctx->Unmap(g_photoVb, 0);
                }
                if (!g_photoLoggedOnce) {
                    g_photoLoggedOnce = true;
                    fprintf(stderr, "[G3D] Photoreal quadtree draping active: %zu leaves around (%.4f, %.4f)\n",
                            g_photoDrawList.size(), centerLat, centerLon);
                    fflush(stderr);
                }
            }
        }
    }

    g_agnTreeBucketsCpu.swap(res.agnTreeBuckets);
    g_agnBldgBucketsCpu.swap(res.agnBldgBuckets);
    g_agnLastApBgCount = res.apBgCount;
    g_agnDirty = true;
}

static void update_terrain_grid_around_camera() {
    if (g_chunkReady.load()) {
        if (g_chunkWorker.joinable()) g_chunkWorker.join();
        g_chunkReady = false;
        g_chunkBuilding = false;
        apply_chunk_result(g_pendingChunk);
    }

    const float cellSize = 550.0f;
    int cellX = static_cast<int>(floorf(g_camX / cellSize));
    int cellZ = static_cast<int>(floorf(g_camZ / cellSize));

    if (g_lastCellX == 0x7fffffff) {
        if (g_chunkWorker.joinable()) g_chunkWorker.join();
        g_chunkBuilding = false;
        g_chunkReady = false;
        ChunkBuildResult initRes;
        build_chunk_into(cellX, cellZ, g_camX, g_camZ, g_apBgVerts, g_terrainSrv != nullptr, initRes);
        apply_chunk_result(initRes);
        return;
    }

    static float s_prevCamX = 0.0f, s_prevCamZ = 0.0f;
    static float s_velX = 0.0f, s_velZ = 0.0f;
    static bool  s_hasPrevCam = false;
    static ULONGLONG s_prevTickMs = 0;
    {
        ULONGLONG nowMs = GetTickCount64();
        if (s_hasPrevCam && nowMs > s_prevTickMs) {
            float dt = static_cast<float>(nowMs - s_prevTickMs) * 0.001f;
            if (dt > 0.001f && dt < 1.0f) {
                float ivx = (g_camX - s_prevCamX) / dt;
                float ivz = (g_camZ - s_prevCamZ) / dt;
                // Ignore teleports / origin jumps
                if (fabsf(ivx) < 1200.0f && fabsf(ivz) < 1200.0f) {
                    s_velX = s_velX * 0.85f + ivx * 0.15f;
                    s_velZ = s_velZ * 0.85f + ivz * 0.15f;
                }
            }
        }
        s_prevCamX = g_camX;
        s_prevCamZ = g_camZ;
        s_prevTickMs = nowMs;
        s_hasPrevCam = true;
    }

    // Smart predictive preloading: start early (1.2 km) and bias chunk center ahead of flight path
    // so fast aircraft stay centered in high-detail terrain & autogen with zero visible popping.
    if (!g_chunkBuilding.load() &&
        (fabsf(g_camX - g_chunkCenterX) > 1200.0f || fabsf(g_camZ - g_chunkCenterZ) > 1200.0f)) {
        if (g_chunkWorker.joinable()) g_chunkWorker.join();
        g_chunkBuilding = true;
        g_chunkReady = false;
        float leadX = s_velX * 8.0f;
        float leadZ = s_velZ * 8.0f;
        if (leadX >  2800.0f) leadX =  2800.0f;
        if (leadX < -2800.0f) leadX = -2800.0f;
        if (leadZ >  2800.0f) leadZ =  2800.0f;
        if (leadZ < -2800.0f) leadZ = -2800.0f;
        float cx = g_camX + leadX, cz = g_camZ + leadZ;
        int predCellX = static_cast<int>(floorf(cx / cellSize));
        int predCellZ = static_cast<int>(floorf(cz / cellSize));
        bool useTex = (g_terrainSrv != nullptr);
        std::vector<VertexPosColor> apSnap = g_apBgVerts;
        g_chunkWorker = std::thread([predCellX, predCellZ, cx, cz, apSnap = std::move(apSnap), useTex]() mutable {
            build_chunk_into(predCellX, predCellZ, cx, cz, apSnap, useTex, g_pendingChunk);
            g_chunkReady = true;
            g_chunkBuilding = false;
        });
    }
}

void __cdecl G3D_SetOrigin(double latDeg, double lonDeg) {
    if (g_chunkWorker.joinable()) g_chunkWorker.join();
    g_chunkBuilding = false;
    g_chunkReady = false;
    g_originLat = latDeg;
    g_originLon = lonDeg;
    g_lastCellX = 0x7fffffff;
    g_lastCellZ = 0x7fffffff;
    g_chunkCenterX = 1e9f;
    g_chunkCenterZ = 1e9f;
}

static void pushLightBeacon(std::vector<VertexPosColor>& dst, float x, float y, float z, float s, float r, float g, float b) {
    if (dst.size() + 12 > kMaxRunwayVerts) return;
    VertexPosColor a0 = {x - s, y - s, z, r, g, b, 1.0f, 0.0f, 1.0f};
    VertexPosColor a1 = {x + s, y - s, z, r, g, b, 1.0f, 1.0f, 1.0f};
    VertexPosColor a2 = {x + s, y + s, z, r, g, b, 1.0f, 1.0f, 0.0f};
    VertexPosColor a3 = {x - s, y + s, z, r, g, b, 1.0f, 0.0f, 0.0f};
    dst.push_back(a0); dst.push_back(a1); dst.push_back(a2);
    dst.push_back(a0); dst.push_back(a2); dst.push_back(a3);
    VertexPosColor b0 = {x, y - s, z - s, r, g, b, 1.0f, 0.0f, 1.0f};
    VertexPosColor b1 = {x, y - s, z + s, r, g, b, 1.0f, 1.0f, 1.0f};
    VertexPosColor b2 = {x, y + s, z + s, r, g, b, 1.0f, 1.0f, 0.0f};
    VertexPosColor b3 = {x, y + s, z - s, r, g, b, 1.0f, 0.0f, 0.0f};
    dst.push_back(b0); dst.push_back(b1); dst.push_back(b2);
    dst.push_back(b0); dst.push_back(b2); dst.push_back(b3);
}

static ID3D11ShaderResourceView* get_fsx_surface_srv(uint8_t surface, ID3D11ShaderResourceView* fallbackSrv) {
    if (surface == 0xFFu) return fallbackSrv;
    auto it = g_surfTexCache.find(surface);
    if (it != g_surfTexCache.end()) return it->second ? it->second : fallbackSrv;
    const char* rel = nullptr;
    std::string grassPath;
    switch (surface) {
        case 0:  rel = "Texture\\taxi_concrete.dds"; break; // CONCRETE
        case 1: {                                           // GRASS (seasonal)
            const int m = get_current_season_month();
            const char* sea = (m == 12 || m == 1 || m == 2) ? "wi"
                            : (m >= 3 && m <= 5) ? "sp"
                            : (m >= 9 && m <= 11) ? "fa" : "su";
            grassPath = std::string("Texture\\taxi_grass_") + sea + ".dds";
            rel = grassPath.c_str();
            break;
        }
        case 4:  rel = "Texture\\taxi_asphalt.dds"; break;  // ASPHALT
        case 7:  rel = "Texture\\taxi_dirt.dds"; break;     // CLAY
        case 8:  rel = "Texture\\taxi_ice.dds"; break;      // SNOW
        case 9:  rel = "Texture\\taxi_ice.dds"; break;      // ICE
        case 12: rel = "Texture\\taxi_dirt.dds"; break;     // DIRT
        case 13: rel = "Texture\\taxi_coral.dds"; break;    // CORAL
        case 14: rel = "Texture\\taxi_gravel.dds"; break;   // GRAVEL
        case 15: rel = "Texture\\taxi_bitu.dds"; break;     // OIL_TREATED
        case 16: rel = "Texture\\taxi_steel.dds"; break;    // STEEL_MATS
        case 17: rel = "Texture\\taxi_bitu.dds"; break;     // BITUMINOUS
        case 18: rel = "Texture\\taxi_shale.dds"; break;    // BRICK
        case 19: rel = "Texture\\taxi_macadam.dds"; break;  // MACADAM
        case 20: rel = "Texture\\taxi_planks.dds"; break;   // PLANKS
        case 21: rel = "Texture\\taxi_sand.dds"; break;     // SAND
        case 22: rel = "Texture\\taxi_shale.dds"; break;    // SHALE
        case 23: rel = "Texture\\taxi_tarmac.dds"; break;   // TARMAC
        default: rel = nullptr; break;
    }
    ID3D11ShaderResourceView* srv = rel ? load_fsx_rel_srv(rel) : nullptr;
    g_surfTexCache[surface] = srv;
    return srv ? srv : fallbackSrv;
}

void __cdecl G3D_SetNextAirportSurface(uint8_t surfaceCode) {
    g_nextAirportSurface = surfaceCode;
}

void __cdecl G3D_AddTaxiway(float x0, float z0, float x1, float z1, float altMeters, float widthMeters) {
    const uint8_t surfCode = g_nextAirportSurface;
    g_nextAirportSurface = 0xFFu;
    const UINT surfStartV = static_cast<UINT>(g_taxiSurfVerts.size());
    constexpr int kCapSegs = 10;
    const size_t needSurf = 6 + static_cast<size_t>(kCapSegs) * 6;
    if (g_taxiSurfVerts.size() + needSurf > kMaxRunwayVerts || g_taxiMarkVerts.size() + 6 > kMaxRunwayVerts) return;
    float dx = x1 - x0, dz = z1 - z0;
    float len = sqrtf(dx * dx + dz * dz);
    if (len < 0.5f) return;
    float nx = -dz / len, nz = dx / len;
    float hw = widthMeters * 0.5f;
    // Layering: Terrain/ApBg < Taxiway (+0.35m..+0.38m) < Apron (+0.42m) < TaxiMark (+0.46m) < Runway (+0.52m)
    // Micro-stagger overlapping/perpendicular taxiway segments & caps so they never Z-fight.
    static uint32_t s_taxiLayerCounter = 0;
    float layerJitter = static_cast<float>((s_taxiLayerCounter++) & 7u) * 0.0045f;
    float y = altMeters + 0.35f + layerJitter;
    float yCap = y - 0.006f;

    auto pushSeg = [&](std::vector<VertexPosColor>& dst, float halfW, float yOff, float r, float g, float b, float u0, float u1, float vScale) {
        float v1 = (vScale > 0.0f) ? (len / vScale) : 0.0f;
        VertexPosColor p0 = {x0 - nx * halfW, y + yOff, z0 - nz * halfW, r, g, b, 1.0f, u0, 0.0f};
        VertexPosColor p1 = {x0 + nx * halfW, y + yOff, z0 + nz * halfW, r, g, b, 1.0f, u1, 0.0f};
        VertexPosColor p2 = {x1 + nx * halfW, y + yOff, z1 + nz * halfW, r, g, b, 1.0f, u1, v1};
        VertexPosColor p3 = {x1 - nx * halfW, y + yOff, z1 - nz * halfW, r, g, b, 1.0f, u0, v1};
        dst.push_back(p0); dst.push_back(p2); dst.push_back(p1);
        dst.push_back(p0); dst.push_back(p3); dst.push_back(p2);
    };
    auto pushCap = [&](float cx, float cz) {
        VertexPosColor center = {cx, yCap, cz, 0.85f, 0.85f, 0.85f, 1.0f, 0.5f, 0.5f};
        for (int s = 0; s < kCapSegs; ++s) {
            float a0 = static_cast<float>(s) * (6.2831853f / kCapSegs);
            float a1 = static_cast<float>(s + 1) * (6.2831853f / kCapSegs);
            VertexPosColor p0 = {cx + cosf(a0) * hw, yCap, cz + sinf(a0) * hw, 0.85f, 0.85f, 0.85f, 1.0f, 0.5f + 0.4f * cosf(a0), 0.5f + 0.4f * sinf(a0)};
            VertexPosColor p1 = {cx + cosf(a1) * hw, yCap, cz + sinf(a1) * hw, 0.85f, 0.85f, 0.85f, 1.0f, 0.5f + 0.4f * cosf(a1), 0.5f + 0.4f * sinf(a1)};
            g_taxiSurfVerts.push_back(center);
            g_taxiSurfVerts.push_back(p1);
            g_taxiSurfVerts.push_back(p0);
        }
    };
    pushSeg(g_taxiSurfVerts, hw, 0.0f, 0.85f, 0.85f, 0.85f, 0.0f, 1.0f, 16.0f);
    pushCap(x0, z0);
    pushCap(x1, z1);
    // Subtle FSX yellow centerline (0.44m wide), kept safely below runway height (+0.52m).
    pushSeg(g_taxiMarkVerts, 0.22f, 0.012f, 0.88f, 0.86f, 0.78f, 0.025f, 0.075f, 12.0f);
    // Blue taxiway edge lights every ~50m
    int nLights = static_cast<int>(len / 50.0f);
    if (nLights > 24) nLights = 24;
    for (int li = 1; li <= nLights; ++li) {
        float t = static_cast<float>(li) / static_cast<float>(nLights + 1);
        float lx = x0 + dx * t, lz = z0 + dz * t;
        pushLightBeacon(g_lightVerts, lx - nx * (hw + 0.5f), y + 0.45f, lz - nz * (hw + 0.5f), 0.38f, 0.15f, 0.45f, 1.0f);
        pushLightBeacon(g_lightVerts, lx + nx * (hw + 0.5f), y + 0.45f, lz + nz * (hw + 0.5f), 0.38f, 0.15f, 0.45f, 1.0f);
    }

    // Authentic ICAO/FSX hold-short bars + 3D runway holding-position signs where taxiways approach a runway
    auto emitHoldShortAt = [&](float ex, float ez, float dirX, float dirZ) {
        // dir points from the hold-short toward the runway
        for (const auto& rwy : g_runwayGeoms) {
            if (fabsf(altMeters - rwy.altM) > 15.0f) continue;
            float vx = ex - rwy.cx, vz = ez - rwy.cz;
            float along = vx * rwy.fx + vz * rwy.fz;
            float across = vx * rwy.rx + vz * rwy.rz;
            float absAcross = fabsf(across);
            if (fabsf(along) > rwy.halfLen + 8.0f) continue;
            if (absAcross < rwy.halfWid + 12.0f || absAcross > rwy.halfWid + 72.0f) continue;
            // Must approach roughly toward the runway centerline
            float sideSign = (across >= 0.0f) ? 1.0f : -1.0f;
            float approachDot = -(dirX * rwy.rx * sideSign + dirZ * rwy.rz * sideSign);
            if (approachDot < 0.25f) continue;

            // Place bar slightly back from endpoint on taxiway side
            float barX = ex - dirX * 4.5f;
            float barZ = ez - dirZ * 4.5f;
            bool dup = false;
            for (const auto& hp : g_holdShortPts) {
                float hx = hp.x - barX, hz = hp.z - barZ;
                if (hx * hx + hz * hz < 18.0f * 18.0f) { dup = true; break; }
            }
            if (dup) continue;
            if (g_markingVerts.size() + 180 > kMaxRunwayVerts || g_signVerts.size() + 96 > kMaxRunwayVerts) continue;
            g_holdShortPts.push_back({barX, barZ});

            // Perpendicular to taxiway direction
            float px = -dirZ, pz = dirX;
            float yMark = altMeters + 0.475f;
            auto pushHoldQuad = [&](float lOff, float halfAlong, float p0, float p1, float r, float g, float b) {
                float cx0 = barX + dirX * (lOff - halfAlong), cz0 = barZ + dirZ * (lOff - halfAlong);
                float cx1 = barX + dirX * (lOff + halfAlong), cz1 = barZ + dirZ * (lOff + halfAlong);
                VertexPosColor v0 = {cx0 + px * p0, yMark, cz0 + pz * p0, r, g, b, 1.0f, 0, 0};
                VertexPosColor v1 = {cx0 + px * p1, yMark, cz0 + pz * p1, r, g, b, 1.0f, 0, 0};
                VertexPosColor v2 = {cx1 + px * p1, yMark, cz1 + pz * p1, r, g, b, 1.0f, 0, 0};
                VertexPosColor v3 = {cx1 + px * p0, yMark, cz1 + pz * p0, r, g, b, 1.0f, 0, 0};
                g_markingVerts.push_back(v0); g_markingVerts.push_back(v2); g_markingVerts.push_back(v1);
                g_markingVerts.push_back(v0); g_markingVerts.push_back(v3); g_markingVerts.push_back(v2);
            };
            float span = (hw > 4.0f) ? (hw - 0.8f) : 4.0f;
            // Double solid yellow bars (taxiway side: negative lOff)
            pushHoldQuad(-0.65f, 0.16f, -span, span, 0.96f, 0.80f, 0.10f);
            pushHoldQuad(-0.22f, 0.16f, -span, span, 0.96f, 0.80f, 0.10f);
            // Double dashed yellow bars (runway side: positive lOff)
            for (float s = -span; s < span - 0.4f; s += 2.4f) {
                float s1 = (s + 1.2f < span) ? (s + 1.2f) : span;
                pushHoldQuad(0.22f, 0.16f, s, s1, 0.96f, 0.80f, 0.10f);
                pushHoldQuad(0.65f, 0.16f, s, s1, 0.96f, 0.80f, 0.10f);
            }

            // 3D Runway Holding-Position Sign (red face with white bar accents) + Taxiway Location Sign (black/yellow)
            float sx = barX - px * (hw + 2.4f);
            float sz = barZ - pz * (hw + 2.4f);
            float syBase = altMeters + 0.35f;
            auto pushSignBox = [&](float cX, float cZ, float l0, float l1, float p0, float p1, float y0, float y1,
                                   float r, float g, float b) {
                auto vtx = [&](float ll, float pp, float yy, float shade) -> VertexPosColor {
                    return {cX + dirX * ll + px * pp, yy, cZ + dirZ * ll + pz * pp, r * shade, g * shade, b * shade, 1.0f, 0, 0};
                };
                auto sq = [&](VertexPosColor a, VertexPosColor b_, VertexPosColor c, VertexPosColor d) {
                    g_signVerts.push_back(a); g_signVerts.push_back(b_); g_signVerts.push_back(c);
                    g_signVerts.push_back(a); g_signVerts.push_back(c); g_signVerts.push_back(d);
                };
                sq(vtx(l0, p0, y0, 1.00f), vtx(l0, p1, y0, 1.00f), vtx(l0, p1, y1, 1.00f), vtx(l0, p0, y1, 1.00f)); // approaching face
                sq(vtx(l1, p1, y0, 0.65f), vtx(l1, p0, y0, 0.65f), vtx(l1, p0, y1, 0.65f), vtx(l1, p1, y1, 0.65f)); // back
                sq(vtx(l0, p0, y1, 0.90f), vtx(l0, p1, y1, 0.90f), vtx(l1, p1, y1, 0.90f), vtx(l1, p0, y1, 0.90f)); // top
                sq(vtx(l1, p0, y0, 0.72f), vtx(l0, p0, y0, 0.72f), vtx(l0, p0, y1, 0.72f), vtx(l1, p0, y1, 0.72f)); // side
                sq(vtx(l0, p1, y0, 0.72f), vtx(l1, p1, y0, 0.72f), vtx(l1, p1, y1, 0.72f), vtx(l0, p1, y1, 0.72f)); // side
            };
            // Mounting posts
            pushSignBox(sx, sz, -0.06f, 0.06f, -1.05f, -0.95f, syBase, syBase + 0.55f, 0.20f, 0.20f, 0.22f);
            pushSignBox(sx, sz, -0.06f, 0.06f,  0.95f,  1.05f, syBase, syBase + 0.55f, 0.20f, 0.20f, 0.22f);
            // Red runway holding sign housing (left)
            pushSignBox(sx, sz, -0.14f, 0.14f, -1.25f, 0.15f, syBase + 0.55f, syBase + 1.32f, 0.80f, 0.10f, 0.09f);
            // White Legend bar inside red face
            pushSignBox(sx, sz, -0.155f, -0.141f, -1.05f, -0.05f, syBase + 0.80f, syBase + 1.08f, 0.96f, 0.96f, 0.96f);
            // Black taxiway location sign housing (right) with yellow border strip
            pushSignBox(sx, sz, -0.14f, 0.14f, 0.16f, 1.25f, syBase + 0.55f, syBase + 1.32f, 0.12f, 0.12f, 0.13f);
            pushSignBox(sx, sz, -0.155f, -0.141f, 0.28f, 1.13f, syBase + 0.64f, syBase + 0.70f, 0.96f, 0.82f, 0.12f);
            pushSignBox(sx, sz, -0.155f, -0.141f, 0.28f, 1.13f, syBase + 1.17f, syBase + 1.23f, 0.96f, 0.82f, 0.12f);
            break;
        }
    };
    emitHoldShortAt(x0, z0, -dx / len, -dz / len);
    emitHoldShortAt(x1, z1,  dx / len,  dz / len);
    record_surf_span(g_taxiSurfSpans, surfStartV, static_cast<UINT>(g_taxiSurfVerts.size()), surfCode);
    g_runwayDirty = true;
}

void __cdecl G3D_AddApronPolygon(const float* xzPairs, int count, float altMeters) {
    const uint8_t surfCode = g_nextAirportSurface;
    g_nextAirportSurface = 0xFFu;
    const UINT surfStartV = static_cast<UINT>(g_apronSurfVerts.size());
    if (!xzPairs || count < 3) return;
    if (g_apronSurfVerts.size() + static_cast<size_t>(count - 2) * 3 > kMaxRunwayVerts) return;
    float y = altMeters + 0.42f;
    const float uvS = 1.0f / 24.0f;
    struct P2 { float x, z; };
    std::vector<P2> poly;
    poly.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        P2 np = {xzPairs[i * 2], xzPairs[i * 2 + 1]};
        if (!poly.empty()) {
            float dx = np.x - poly.back().x, dz = np.z - poly.back().z;
            if (dx * dx + dz * dz < 0.25f) continue;
        }
        poly.push_back(np);
    }
    while (poly.size() > 3) {
        float dx = poly.back().x - poly.front().x, dz = poly.back().z - poly.front().z;
        if (dx * dx + dz * dz < 0.25f) poly.pop_back();
        else break;
    }
    if (poly.size() < 3) return;
    double area = 0.0;
    for (size_t i = 0; i < poly.size(); ++i) {
        const P2& a = poly[i];
        const P2& b = poly[(i + 1) % poly.size()];
        area += static_cast<double>(a.x) * b.z - static_cast<double>(b.x) * a.z;
    }
    if (area < 0.0) std::reverse(poly.begin(), poly.end());
    auto makeV = [&](const P2& p) -> VertexPosColor {
        return {p.x, y, p.z, 0.85f, 0.85f, 0.85f, 1.0f, p.x * uvS, p.z * uvS};
    };
    auto crossXZ = [](const P2& a, const P2& b, const P2& c) -> float {
        return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
    };
    auto ptInTri = [](const P2& p, const P2& a, const P2& b, const P2& c) -> bool {
        float c1 = (b.x - a.x) * (p.z - a.z) - (b.z - a.z) * (p.x - a.x);
        float c2 = (c.x - b.x) * (p.z - b.z) - (c.z - b.z) * (p.x - b.x);
        float c3 = (a.x - c.x) * (p.z - c.z) - (a.z - c.z) * (p.x - c.x);
        return (c1 >= 0.0f && c2 >= 0.0f && c3 >= 0.0f);
    };
    std::vector<size_t> rem(poly.size());
    for (size_t i = 0; i < poly.size(); ++i) rem[i] = i;
    size_t guard = 0;
    while (rem.size() > 3 && guard++ < poly.size() * poly.size()) {
        bool clipped = false;
        for (size_t ri = 0; ri < rem.size(); ++ri) {
            size_t iPrev = rem[(ri + rem.size() - 1) % rem.size()];
            size_t iCurr = rem[ri];
            size_t iNext = rem[(ri + 1) % rem.size()];
            const P2& a = poly[iPrev], b = poly[iCurr], c = poly[iNext];
            if (crossXZ(a, b, c) <= 1e-4f) continue;
            bool insideOther = false;
            for (size_t rj = 0; rj < rem.size(); ++rj) {
                size_t k = rem[rj];
                if (k == iPrev || k == iCurr || k == iNext) continue;
                if (ptInTri(poly[k], a, b, c)) { insideOther = true; break; }
            }
            if (insideOther) continue;
            g_apronSurfVerts.push_back(makeV(a));
            g_apronSurfVerts.push_back(makeV(b));
            g_apronSurfVerts.push_back(makeV(c));
            rem.erase(rem.begin() + static_cast<ptrdiff_t>(ri));
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (rem.size() == 3) {
        g_apronSurfVerts.push_back(makeV(poly[rem[0]]));
        g_apronSurfVerts.push_back(makeV(poly[rem[1]]));
        g_apronSurfVerts.push_back(makeV(poly[rem[2]]));
    }
    record_surf_span(g_apronSurfSpans, surfStartV, static_cast<UINT>(g_apronSurfVerts.size()), surfCode);
    g_runwayDirty = true;
}

void __cdecl G3D_ClearRunways(void) {
    g_runwayVerts.clear();
    g_rwySurfVerts.clear();
    g_taxiSurfVerts.clear();
    g_apronSurfVerts.clear();
    g_rwySurfSpans.clear();
    g_taxiSurfSpans.clear();
    g_apronSurfSpans.clear();
    g_nextAirportSurface = 0xFFu;
    g_roadSurfVerts.clear();
    g_rwyMarkVerts.clear();
    g_taxiMarkVerts.clear();
    g_parkVerts.clear();
    g_bldgSurfVerts.clear();
    g_bldgRoofVerts.clear();
    g_signVerts.clear();
    g_runwayGeoms.clear();
    g_holdShortPts.clear();
    g_standCounter = 0;
    g_lightVerts.clear();
    g_markingVerts.clear();
    g_gbBuckets.clear();
    g_gbDrawList.clear();
    g_gbDirty = true;
    g_staticMdlPlacements.clear();
    g_runwayDirty = true;
    g_apBgVerts.clear();
    g_apBgBatches.clear();
    g_apBgDirty = true;
    g_vecStrips.clear();
    {
        std::lock_guard<std::mutex> lk(g_riverSegMtx);
        g_riverSegs.clear();
    }
    {
        std::lock_guard<std::mutex> lk(g_roadSegMtx);
        g_roadSegs.clear();
    }
    g_vecDrawList.clear();
    g_vecLmSrvs.clear();
    g_vecIsWater.clear();
    g_vecIsShore.clear();
    g_vecDirty = true;
}

void __cdecl G3D_AddAirportBackground(const float* xzPairs, int count, float altMeters, double latDeg, double lonDeg) {
    (void)altMeters;
    if (!xzPairs || count < 3) return;
    if (g_apBgVerts.size() + static_cast<size_t>(count) * 3 > kMaxApBgVerts) return;
    ID3D11ShaderResourceView* srv = g_terrainSrv;
    if (g_pTerrApTex) {
        char prefix[32] = {};
        if (g_pTerrApTex(latDeg, lonDeg, get_current_season_month(), prefix, sizeof(prefix)) == 0) {
            srv = get_or_load_lc_srv(prefix, 1u);
        }
    }

    // Build clean polygon ring (drop duplicate closing vertex if present) and ear-clip triangulate
    struct P2 { float x, z; };
    std::vector<P2> poly;
    poly.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        poly.push_back({xzPairs[i * 2], xzPairs[i * 2 + 1]});
    }
    while (poly.size() > 3) {
        float dx = poly.back().x - poly.front().x, dz = poly.back().z - poly.front().z;
        if (dx * dx + dz * dz < 1.0f) poly.pop_back();
        else break;
    }
    if (poly.size() < 3) return;

    double signedArea = 0.0;
    for (size_t i = 0; i < poly.size(); ++i) {
        const P2& a = poly[i];
        const P2& b = poly[(i + 1) % poly.size()];
        signedArea += static_cast<double>(a.x) * b.z - static_cast<double>(b.x) * a.z;
    }
    if (signedArea < 0.0) std::reverse(poly.begin(), poly.end());

    float centX = 0.0f, centZ = 0.0f;
    for (const auto& pt : poly) { centX += pt.x; centZ += pt.z; }
    centX /= static_cast<float>(poly.size());
    centZ /= static_cast<float>(poly.size());
    float centerH = terrain_height(centX, centZ);
    bool useFlatAlt = (altMeters > -500.0f && fabsf(altMeters - centerH) < 30.0f);

    const double metersPerDegLon = 111319.49 * cos(g_originLat * 0.017453292519943295);
    int32_t origQx = 0, origQy = 0;
    fsx_qmid15_from_latlon(g_originLat, g_originLon, origQx, origQy);
    double oLat0 = 0, oLat1 = 0, oLon0 = 0, oLon1 = 0;
    fsx_qmid15_bounds(origQx, origQy, oLat0, oLat1, oLon0, oLon1);
    auto makeV = [&](const P2& p) -> VertexPosColor {
        double lat = g_originLat + static_cast<double>(p.z) / 111130.55;
        double lon = g_originLon + static_cast<double>(p.x) / metersPerDegLon;
        float u = static_cast<float>((lon - oLon0) / kQ15DLon);
        float v = static_cast<float>((oLat1 - lat) / kQ15DLat);
        float sx = p.x * 0.998f + centX * 0.002f;
        float sz = p.z * 0.998f + centZ * 0.002f;
        float y = (useFlatAlt ? altMeters : terrain_height(sx, sz)) + 0.16f;
        return {p.x, y, p.z, 1.0f, 1.0f, 1.0f, 1.0f, u, v, 0,0,0,0};
    };

    std::vector<size_t> rem(poly.size());
    for (size_t i = 0; i < poly.size(); ++i) rem[i] = i;

    auto crossXZ = [](const P2& a, const P2& b, const P2& c) -> float {
        return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
    };
    auto ptInTri = [](const P2& p, const P2& a, const P2& b, const P2& c) -> bool {
        float c1 = (b.x - a.x) * (p.z - a.z) - (b.z - a.z) * (p.x - a.x);
        float c2 = (c.x - b.x) * (p.z - b.z) - (c.z - b.z) * (p.x - b.x);
        float c3 = (a.x - c.x) * (p.z - c.z) - (a.z - c.z) * (p.x - c.x);
        return (c1 >= 0.0f && c2 >= 0.0f && c3 >= 0.0f);
    };

    UINT startV = static_cast<UINT>(g_apBgVerts.size());
    size_t guard = 0;
    while (rem.size() > 3 && guard++ < poly.size() * poly.size()) {
        bool clipped = false;
        for (size_t ri = 0; ri < rem.size(); ++ri) {
            size_t iPrev = rem[(ri + rem.size() - 1) % rem.size()];
            size_t iCurr = rem[ri];
            size_t iNext = rem[(ri + 1) % rem.size()];
            const P2& a = poly[iPrev];
            const P2& b = poly[iCurr];
            const P2& c = poly[iNext];
            if (crossXZ(a, b, c) <= 1e-4f) continue;
            bool insideOther = false;
            for (size_t rj = 0; rj < rem.size(); ++rj) {
                size_t k = rem[rj];
                if (k == iPrev || k == iCurr || k == iNext) continue;
                if (ptInTri(poly[k], a, b, c)) { insideOther = true; break; }
            }
            if (insideOther) continue;
            g_apBgVerts.push_back(makeV(a));
            g_apBgVerts.push_back(makeV(b));
            g_apBgVerts.push_back(makeV(c));
            rem.erase(rem.begin() + static_cast<ptrdiff_t>(ri));
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (rem.size() == 3) {
        g_apBgVerts.push_back(makeV(poly[rem[0]]));
        g_apBgVerts.push_back(makeV(poly[rem[1]]));
        g_apBgVerts.push_back(makeV(poly[rem[2]]));
    }
    if (g_apBgVerts.size() > startV) {
        ApBgBatch b = {startV, static_cast<UINT>(g_apBgVerts.size()) - startV, srv};
        g_apBgBatches.push_back(b);
        g_apBgDirty = true;
    }
}

void __cdecl G3D_AddVectorStrip(const float* xzPairs, int ptCount, float widthMeters, const char* texName, float yBias) {
    if (!xzPairs || ptCount < 2 || widthMeters <= 0.1f) return;
    std::string rawTex = (texName && *texName) ? std::string(texName) : std::string();
    std::string lowTex = rawTex;
    for (char& ch : lowTex) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
    const bool isRiver = (lowTex.find("river") != std::string::npos ||
                          lowTex.find("stream") != std::string::npos ||
                          lowTex.find("water") != std::string::npos);

    std::string tkey = isRiver
        ? "__river_water__"
        : (!rawTex.empty() ? ("Scenery\\World\\Texture\\" + rawTex)
                           : "Scenery\\World\\Texture\\hiway_2_lane_asphalt_su.bmp");
    auto& dst = g_vecStrips[tkey];

    float useWidth = isRiver ? ((widthMeters * 1.15f > 16.0f) ? widthMeters * 1.15f : 16.0f) : widthMeters;
    float halfW = useWidth * 0.5f;
    float bias = isRiver ? 0.16f : ((yBias > 0.01f) ? (yBias + 0.22f) : 0.45f);

    struct P2 { float x, z; };
    std::vector<P2> pts;
    pts.reserve(static_cast<size_t>(ptCount));
    for (int i = 0; i < ptCount; ++i) {
        P2 p = {xzPairs[i * 2], xzPairs[i * 2 + 1]};
        if (!pts.empty()) {
            float dx = p.x - pts.back().x, dz = p.z - pts.back().z;
            if (dx * dx + dz * dz < 1.0f) continue;
        }
        pts.push_back(p);
    }
    if (pts.size() < 2) return;

    // Smooth sharp bends on rivers (2 passes) and roads/railroads (1 pass) with Chaikin corner-cutting.
    if (pts.size() >= 3) {
        const int chaikinPasses = isRiver ? 2 : 1;
        for (int pass = 0; pass < chaikinPasses; ++pass) {
            std::vector<P2> sm;
            sm.reserve(pts.size() * 2);
            sm.push_back(pts.front());
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                P2 a = pts[i], b = pts[i + 1];
                sm.push_back({a.x * 0.75f + b.x * 0.25f, a.z * 0.75f + b.z * 0.25f});
                sm.push_back({a.x * 0.25f + b.x * 0.75f, a.z * 0.25f + b.z * 0.75f});
            }
            sm.push_back(pts.back());
            pts.swap(sm);
        }
    }

    // Subdivide long spans so ribbons hug quadtree terrain smoothly without floating or sinking.
    std::vector<P2> sub;
    sub.reserve(pts.size() * 2);
    sub.push_back(pts.front());
    const float maxSeg = isRiver ? 30.0f : 25.0f;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        P2 a = pts[i], b = pts[i + 1];
        float dx = b.x - a.x, dz = b.z - a.z;
        float len = sqrtf(dx * dx + dz * dz);
        int steps = static_cast<int>(ceilf(len / maxSeg));
        if (steps < 1) steps = 1; else if (steps > 24) steps = 24;
        for (int s = 1; s <= steps; ++s) {
            float t = static_cast<float>(s) / static_cast<float>(steps);
            sub.push_back({a.x + dx * t, a.z + dz * t});
        }
    }
    if (sub.size() < 2) return;

    // Build continuous mitered ribbon (zero cracks/notches at bends!).
    const size_t n = sub.size();
    std::vector<float> yVals(n);
    std::vector<float> cumDist(n, 0.0f);
    for (size_t i = 0; i < n; ++i) {
        yVals[i] = terrain_height(sub[i].x, sub[i].z) + bias;
        if (i > 0) {
            float dx = sub[i].x - sub[i - 1].x, dz = sub[i].z - sub[i - 1].z;
            cumDist[i] = cumDist[i - 1] + sqrtf(dx * dx + dz * dz);
        }
    }
    if (n >= 3) {
        std::vector<float> ys = yVals;
        for (size_t i = 1; i + 1 < n; ++i) {
            ys[i] = yVals[i - 1] * 0.25f + yVals[i] * 0.50f + yVals[i + 1] * 0.25f;
        }
        // Never sink road centers below the sampled terrain height + slight bias
        if (isRiver) {
            yVals.swap(ys);
        } else {
            for (size_t i = 1; i + 1 < n; ++i) {
                if (ys[i] > yVals[i]) yVals[i] = ys[i];
            }
        }
    }

    std::vector<P2> leftEdge(n), rightEdge(n);
    for (size_t i = 0; i < n; ++i) {
        float nx0 = 0.0f, nz0 = 0.0f, nx1 = 0.0f, nz1 = 0.0f;
        bool has0 = false, has1 = false;
        if (i > 0) {
            float dx = sub[i].x - sub[i - 1].x, dz = sub[i].z - sub[i - 1].z;
            float l = sqrtf(dx * dx + dz * dz);
            if (l > 1e-3f) { nx0 = -dz / l; nz0 = dx / l; has0 = true; }
        }
        if (i + 1 < n) {
            float dx = sub[i + 1].x - sub[i].x, dz = sub[i + 1].z - sub[i].z;
            float l = sqrtf(dx * dx + dz * dz);
            if (l > 1e-3f) { nx1 = -dz / l; nz1 = dx / l; has1 = true; }
        }
        float mx = 0.0f, mz = 1.0f;
        float miterLen = halfW;
        if (has0 && has1) {
            mx = nx0 + nx1;
            mz = nz0 + nz1;
            float ml = sqrtf(mx * mx + mz * mz);
            if (ml > 1e-3f) {
                mx /= ml; mz /= ml;
                float denom = mx * nx1 + mz * nz1;
                if (denom < 0.5f) denom = 0.5f;
                miterLen = halfW / denom;
                if (miterLen > halfW * 2.0f) miterLen = halfW * 2.0f;
            } else {
                mx = nx1; mz = nz1;
            }
        } else if (has0) { mx = nx0; mz = nz0; }
        else if (has1)   { mx = nx1; mz = nz1; }
        leftEdge[i]  = {sub[i].x - mx * miterLen, sub[i].z - mz * miterLen};
        rightEdge[i] = {sub[i].x + mx * miterLen, sub[i].z + mz * miterLen};
    }

    if (isRiver) {
        const float pad = halfW + 10.0f;
        std::lock_guard<std::mutex> lk(g_riverSegMtx);
        for (size_t i = 0; i + 1 < n; ++i) {
            float x0 = sub[i].x, z0 = sub[i].z;
            float x1 = sub[i + 1].x, z1 = sub[i + 1].z;
            RiverSeg rs = {};
            rs.x0 = x0; rs.z0 = z0; rs.x1 = x1; rs.z1 = z1; rs.pad = pad;
            rs.minX = ((x0 < x1) ? x0 : x1) - pad;
            rs.maxX = ((x0 > x1) ? x0 : x1) + pad;
            rs.minZ = ((z0 < z1) ? z0 : z1) - pad;
            rs.maxZ = ((z0 > z1) ? z0 : z1) + pad;
            g_riverSegs.push_back(rs);
        }
    } else {
        // Mask autogen trees & buildings off CVX roads, highways, freeways, and railroads.
        const bool isHighway = (lowTex.find("hiway") != std::string::npos ||
                                lowTex.find("freeway") != std::string::npos ||
                                lowTex.find("motorway") != std::string::npos ||
                                useWidth >= 14.0f);
        const float pad = halfW + (isHighway ? 12.0f : 8.0f);
        std::lock_guard<std::mutex> lk(g_roadSegMtx);
        for (size_t i = 0; i + 1 < n; ++i) {
            float x0 = sub[i].x, z0 = sub[i].z;
            float x1 = sub[i + 1].x, z1 = sub[i + 1].z;
            RiverSeg rs = {};
            rs.x0 = x0; rs.z0 = z0; rs.x1 = x1; rs.z1 = z1; rs.pad = pad;
            rs.minX = ((x0 < x1) ? x0 : x1) - pad;
            rs.maxX = ((x0 > x1) ? x0 : x1) + pad;
            rs.minZ = ((z0 < z1) ? z0 : z1) - pad;
            rs.maxZ = ((z0 > z1) ? z0 : z1) + pad;
            g_roadSegs.push_back(rs);
        }
    }
    for (size_t i = 0; i + 1 < n; ++i) {
        if (dst.size() + 6 > kMaxVecVerts) break;
        float v0 = cumDist[i] / useWidth;
        float v1 = cumDist[i + 1] / useWidth;
        VertexPosColor p0 = {leftEdge[i].x,      yVals[i],     leftEdge[i].z,      0.96f, 0.96f, 0.96f, 1.0f, 0.0f, v0, 0,0,0,0};
        VertexPosColor p1 = {rightEdge[i].x,     yVals[i],     rightEdge[i].z,     0.96f, 0.96f, 0.96f, 1.0f, 1.0f, v0, 0,0,0,0};
        VertexPosColor p2 = {rightEdge[i + 1].x, yVals[i + 1], rightEdge[i + 1].z, 0.96f, 0.96f, 0.96f, 1.0f, 1.0f, v1, 0,0,0,0};
        VertexPosColor p3 = {leftEdge[i + 1].x,  yVals[i + 1], leftEdge[i + 1].z,  0.96f, 0.96f, 0.96f, 1.0f, 0.0f, v1, 0,0,0,0};
        dst.push_back(p0); dst.push_back(p2); dst.push_back(p1);
        dst.push_back(p0); dst.push_back(p3); dst.push_back(p2);
    }
    g_vecDirty = true;
}

void __cdecl G3D_AddRunway(float centerX, float centerZ, float altMeters,
                           float lengthMeters, float widthMeters, float headingDeg) {
    const uint8_t surfCode = g_nextAirportSurface;
    g_nextAirportSurface = 0xFFu;
    const UINT surfStartV = static_cast<UINT>(g_rwySurfVerts.size());
    if (g_rwySurfVerts.size() + 12 > kMaxRunwayVerts) return;
    const float rad = headingDeg * (3.14159265f / 180.0f);
    // North = +Z, East = +X
    const float fx = sinf(rad), fz = cosf(rad);
    const float rx = cosf(rad), rz = -sinf(rad);
    const float hl = lengthMeters * 0.5f;
    const float hw = widthMeters * 0.5f;
    const float y = altMeters + 0.52f;

    auto pushRect = [&](std::vector<VertexPosColor>& dst, float offX, float offL, float halfW, float halfL, float yOff, float u0, float u1, float vMax) {
        float cx = centerX + rx * offX + fx * offL;
        float cz = centerZ + rz * offX + fz * offL;
        VertexPosColor p0 = {cx - rx * halfW - fx * halfL, y + yOff, cz - rz * halfW - fz * halfL, 0.92f, 0.92f, 0.92f, 1.0f, u0, 0.0f};
        VertexPosColor p1 = {cx + rx * halfW - fx * halfL, y + yOff, cz + rz * halfW - fz * halfL, 0.92f, 0.92f, 0.92f, 1.0f, u1, 0.0f};
        VertexPosColor p2 = {cx + rx * halfW + fx * halfL, y + yOff, cz + rz * halfW + fz * halfL, 0.92f, 0.92f, 0.92f, 1.0f, u1, vMax};
        VertexPosColor p3 = {cx - rx * halfW + fx * halfL, y + yOff, cz - rz * halfW + fz * halfL, 0.92f, 0.92f, 0.92f, 1.0f, u0, vMax};
        dst.push_back(p0); dst.push_back(p2); dst.push_back(p1);
        dst.push_back(p0); dst.push_back(p3); dst.push_back(p2);
    };

    // Base runway asphalt (taxi_asphalt.dds) - fine grain tiling matching FSX
    pushRect(g_rwySurfVerts, 0.0f, 0.0f, hw, hl, 0.0f, 0.0f, widthMeters / 10.0f, lengthMeters / 10.0f);

    // Authentic FSX white runway markings (left half of runway_marks.dds: U = 0.05..0.42)
    // 1. Left & right edge stripes (flush at +0.008m so painted stripes never cast double-shadow parallax)
    pushRect(g_rwyMarkVerts, -(hw - 1.2f), 0.0f, 0.45f, hl - 4.0f, 0.008f, 0.05f, 0.42f, lengthMeters / 20.0f);
    pushRect(g_rwyMarkVerts,  (hw - 1.2f), 0.0f, 0.45f, hl - 4.0f, 0.008f, 0.05f, 0.42f, lengthMeters / 20.0f);

    // 2. Threshold piano-key bars + Aiming points + Touchdown bars at both ends
    for (int endSign = -1; endSign <= 1; endSign += 2) {
        float endL = endSign * (hl - 22.0f);
        int nBars = (widthMeters >= 35.0f) ? 12 : 8;
        float span = widthMeters * 0.84f;
        for (int b = 0; b < nBars; ++b) {
            float t = (static_cast<float>(b) + 0.5f) / static_cast<float>(nBars) - 0.5f;
            float bx = t * span;
            if (fabsf(bx) < 1.8f) continue;
            pushRect(g_rwyMarkVerts, bx, endL, 0.62f, 14.0f, 0.008f, 0.05f, 0.42f, 2.0f);
        }
        // Aiming point blocks (300m from threshold)
        if (lengthMeters > 800.0f) {
            float aimL = endSign * (hl - 300.0f);
            float aimX = hw * 0.42f;
            pushRect(g_rwyMarkVerts, -aimX, aimL, 2.6f, 22.0f, 0.008f, 0.05f, 0.42f, 2.0f);
            pushRect(g_rwyMarkVerts,  aimX, aimL, 2.6f, 22.0f, 0.008f, 0.05f, 0.42f, 2.0f);
        }
        // Touchdown zone bars (150m & 450m from threshold)
        if (lengthMeters > 1100.0f) {
            for (float tdOff : {150.0f, 450.0f}) {
                float tdL = endSign * (hl - tdOff);
                float tdX = hw * 0.36f;
                pushRect(g_rwyMarkVerts, -tdX - 1.5f, tdL, 0.7f, 11.0f, 0.008f, 0.05f, 0.42f, 1.0f);
                pushRect(g_rwyMarkVerts, -tdX + 1.5f, tdL, 0.7f, 11.0f, 0.008f, 0.05f, 0.42f, 1.0f);
                pushRect(g_rwyMarkVerts,  tdX - 1.5f, tdL, 0.7f, 11.0f, 0.008f, 0.05f, 0.42f, 1.0f);
                pushRect(g_rwyMarkVerts,  tdX + 1.5f, tdL, 0.7f, 11.0f, 0.008f, 0.05f, 0.42f, 1.0f);
            }
        }
    }

    // 3. Dashed runway centerline (36m dash, 24m gap)
    for (float l = -(hl - 72.0f); l < (hl - 72.0f); l += 60.0f) {
        pushRect(g_rwyMarkVerts, 0.0f, l, 0.55f, 18.0f, 0.008f, 0.05f, 0.42f, 2.0f);
    }

    // 4. ICAO / FSX Runway Designator Numbers at both ends (e.g. "16" / "34")
    int rwyBase = static_cast<int>(lroundf(headingDeg / 10.0f)) % 36;
    if (rwyBase <= 0) rwyBase += 36;
    g_runwayGeoms.push_back({centerX, centerZ, altMeters, hl, hw, fx, fz, rx, rz, rwyBase, ((rwyBase + 17) % 36) + 1});
    static const uint8_t kSegMask[10] = {
        0x3F, // 0: A,B,C,D,E,F
        0x06, // 1: B,C
        0x5B, // 2: A,B,D,E,G
        0x4F, // 3: A,B,C,D,G
        0x66, // 4: B,C,F,G
        0x6D, // 5: A,C,D,F,G
        0x7D, // 6: A,C,D,E,F,G
        0x07, // 7: A,B,C
        0x7F, // 8: A..G
        0x6F  // 9: A,B,C,D,F,G
    };
    auto drawDigit = [&](int digit, float offX, float offL, float dirSign) {
        if (digit < 0 || digit > 9) return;
        uint8_t m = kSegMask[digit];
        const float dW = 3.2f;  // half-width of digit (6.4m wide)
        const float dH = 7.5f;  // half-height of digit (15m tall)
        const float t  = 0.85f; // stroke half-thickness (1.7m)
        auto seg = [&](float lx, float ly, float hwS, float hlS) {
            pushRect(g_rwyMarkVerts, offX + dirSign * lx, offL + dirSign * ly, hwS, hlS, 0.008f, 0.05f, 0.42f, 1.0f);
        };
        if (m & 0x01) seg(0.0f,  dH - t, dW, t);              // A (top)
        if (m & 0x02) seg(dW - t,  dH * 0.5f, t, dH * 0.5f);  // B (top-right)
        if (m & 0x04) seg(dW - t, -dH * 0.5f, t, dH * 0.5f);  // C (bot-right)
        if (m & 0x08) seg(0.0f, -dH + t, dW, t);              // D (bottom)
        if (m & 0x10) seg(-dW + t, -dH * 0.5f, t, dH * 0.5f); // E (bot-left)
        if (m & 0x20) seg(-dW + t,  dH * 0.5f, t, dH * 0.5f); // F (top-left)
        if (m & 0x40) seg(0.0f,  0.0f, dW, t);                // G (middle)
    };
    if (lengthMeters > 300.0f) {
        for (int endSign = -1; endSign <= 1; endSign += 2) {
            // endSign = -1 -> landing toward +fx,+fz (rwyBase); endSign = +1 -> landing toward -fx,-fz (reciprocal)
            int num = (endSign == -1) ? rwyBase : (((rwyBase + 17) % 36) + 1);
            float dirSign = (endSign == -1) ? 1.0f : -1.0f;
            float numL = endSign * (hl - 54.0f);
            drawDigit(num / 10, -dirSign * 4.5f, numL, dirSign);
            drawDigit(num % 10,  dirSign * 4.5f, numL, dirSign);
        }
    }

    // 5. Runway edge lights, threshold green/red lights, and 4-light PAPI bars
    for (float l = -hl; l <= hl + 1.0f; l += 60.0f) {
        bool cautionZone = (l > hl - 600.0f) || (l < -hl + 600.0f);
        float lr = 1.0f, lg = cautionZone ? 0.72f : 0.96f, lb = cautionZone ? 0.18f : 0.85f;
        pushLightBeacon(g_lightVerts, centerX - rx * (hw + 1.2f) + fx * l, y + 0.55f, centerZ - rz * (hw + 1.2f) + fz * l, 0.55f, lr, lg, lb);
        pushLightBeacon(g_lightVerts, centerX + rx * (hw + 1.2f) + fx * l, y + 0.55f, centerZ + rz * (hw + 1.2f) + fz * l, 0.55f, lr, lg, lb);
    }
    for (float wx = -hw + 2.0f; wx <= hw - 2.0f; wx += 5.0f) {
        pushLightBeacon(g_lightVerts, centerX + rx * wx - fx * (hl + 1.0f), y + 0.55f, centerZ + rz * wx - fz * (hl + 1.0f), 0.55f, 0.15f, 1.0f, 0.30f);
        pushLightBeacon(g_lightVerts, centerX + rx * wx + fx * (hl + 1.0f), y + 0.55f, centerZ + rz * wx + fz * (hl + 1.0f), 0.55f, 1.0f, 0.15f, 0.15f);
    }
    if (lengthMeters > 800.0f) {
        for (int p = 0; p < 4; ++p) {
            float pxOff = -(hw + 8.0f + static_cast<float>(p) * 6.0f);
            float pl = -(hl - 300.0f);
            bool isWhite = (p >= 2);
            pushLightBeacon(g_lightVerts, centerX + rx * pxOff + fx * pl, y + 0.85f, centerZ + rz * pxOff + fz * pl,
                            0.85f, 1.0f, isWhite ? 0.96f : 0.12f, isWhite ? 0.88f : 0.12f);
        }
    }
    record_surf_span(g_rwySurfSpans, surfStartV, static_cast<UINT>(g_rwySurfVerts.size()), surfCode);
    g_runwayDirty = true;
}

void __cdecl G3D_AddParkingSpot(float cx, float cz, float altMeters, float radiusMeters, float headingDeg) {
    if (g_parkVerts.size() + 6 > kMaxRunwayVerts) return;
    const float rad = headingDeg * (3.14159265f / 180.0f);
    const float fx = sinf(rad), fz = cosf(rad);
    const float rx = cosf(rad), rz = -sinf(rad);
    const float hr = (radiusMeters > 4.0f ? radiusMeters : 10.0f) * 0.95f;
    const float y = altMeters + 0.36f;
    VertexPosColor p0 = {cx - rx * hr - fx * hr, y, cz - rz * hr - fz * hr, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f};
    VertexPosColor p1 = {cx + rx * hr - fx * hr, y, cz + rz * hr - fz * hr, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f};
    VertexPosColor p2 = {cx + rx * hr + fx * hr, y, cz + rz * hr + fz * hr, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    VertexPosColor p3 = {cx - rx * hr + fx * hr, y, cz - rz * hr + fz * hr, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f};
    g_parkVerts.push_back(p0); g_parkVerts.push_back(p2); g_parkVerts.push_back(p1);
    g_parkVerts.push_back(p0); g_parkVerts.push_back(p3); g_parkVerts.push_back(p2);

    // Crisp yellow gate lead-in line, T-bar stop line, and 7-segment stand/gate number
    int standNum = (++g_standCounter % 99);
    if (standNum == 0) standNum = 1;
    if (g_markingVerts.size() + 180 <= kMaxRunwayVerts) {
        const float yM = altMeters + 0.47f;
        const float yr = 0.96f, yg = 0.80f, yb = 0.12f;
        auto pushGateRect = [&](float offX, float offL, float halfW, float halfL) {
            float gcx = cx + rx * offX + fx * offL;
            float gcz = cz + rz * offX + fz * offL;
            VertexPosColor a = {gcx - rx * halfW - fx * halfL, yM, gcz - rz * halfW - fz * halfL, yr, yg, yb, 1.0f, 0, 0};
            VertexPosColor b = {gcx + rx * halfW - fx * halfL, yM, gcz + rz * halfW - fz * halfL, yr, yg, yb, 1.0f, 0, 0};
            VertexPosColor c = {gcx + rx * halfW + fx * halfL, yM, gcz + rz * halfW + fz * halfL, yr, yg, yb, 1.0f, 0, 0};
            VertexPosColor d = {gcx - rx * halfW + fx * halfL, yM, gcz - rz * halfW + fz * halfL, yr, yg, yb, 1.0f, 0, 0};
            g_markingVerts.push_back(a); g_markingVerts.push_back(c); g_markingVerts.push_back(b);
            g_markingVerts.push_back(a); g_markingVerts.push_back(d); g_markingVerts.push_back(c);
        };
        // Lead-in line from behind parking spot to nose stop bar
        pushGateRect(0.0f, -hr * 0.25f, 0.16f, hr * 0.72f);
        // Perpendicular T-bar stop line
        pushGateRect(0.0f, hr * 0.46f, (hr * 0.28f < 3.6f ? hr * 0.28f : 3.6f), 0.22f);
        // 7-segment stand number painted near the lead-in entrance
        static const uint8_t kGateSeg[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
        auto drawGateDigit = [&](int digit, float ox, float ol) {
            uint8_t m = kGateSeg[digit % 10];
            float dW = 0.62f, dH = 1.25f, t = 0.15f;
            if (m & 0x01) pushGateRect(ox, ol + dH - t, dW, t);
            if (m & 0x02) pushGateRect(ox + dW - t, ol + dH * 0.5f, t, dH * 0.5f);
            if (m & 0x04) pushGateRect(ox + dW - t, ol - dH * 0.5f, t, dH * 0.5f);
            if (m & 0x08) pushGateRect(ox, ol - dH + t, dW, t);
            if (m & 0x10) pushGateRect(ox - dW + t, ol - dH * 0.5f, t, dH * 0.5f);
            if (m & 0x20) pushGateRect(ox - dW + t, ol + dH * 0.5f, t, dH * 0.5f);
            if (m & 0x40) pushGateRect(ox, ol, dW, t);
        };
        float numL = hr * 0.76f;
        if (standNum >= 10) {
            drawGateDigit(standNum / 10, -0.85f, numL);
            drawGateDigit(standNum % 10,  0.85f, numL);
        } else {
            drawGateDigit(standNum, 0.0f, numL);
        }
    }
    g_runwayDirty = true;
}

void __cdecl G3D_AddBuildingBox(float cx, float cz, float altMeters,
                                float widthM, float depthM, float heightM,
                                float headingDeg, uint16_t typeId) {
    if (g_bldgSurfVerts.size() + 24 > kMaxRunwayVerts || g_bldgRoofVerts.size() + 6 > kMaxRunwayVerts) return;
    const float rad = headingDeg * (3.14159265f / 180.0f);
    const float fx = sinf(rad), fz = cosf(rad);
    const float rx = cosf(rad), rz = -sinf(rad);
    const float hw = widthM * 0.5f, hd = depthM * 0.5f;
    const float y0 = altMeters;
    const float y1 = altMeters + heightM;

    // Color tint by object type (hangar/generic building/tower)
    float br = 0.90f, bg = 0.88f, bb = 0.84f;
    if (typeId == 0x000b) { br = 0.82f; bg = 0.86f; bb = 0.92f; } // LibraryObject
    else if (typeId == 0x0010) { br = 0.95f; bg = 0.62f; bb = 0.45f; } // Windsock/beacon

    auto pt = [&](float lx, float y, float lz, float shade, float u, float v) -> VertexPosColor {
        return {cx + rx * lx + fx * lz, y, cz + rz * lx + fz * lz, br * shade, bg * shade, bb * shade, 1.0f, u, v};
    };
    auto quad = [&](std::vector<VertexPosColor>& dst, VertexPosColor a, VertexPosColor b, VertexPosColor c, VertexPosColor d) {
        dst.push_back(a); dst.push_back(b); dst.push_back(c);
        dst.push_back(a); dst.push_back(c); dst.push_back(d);
    };
    float uW = widthM / 8.0f, uD = depthM / 8.0f, vH = heightM / 6.0f;
    quad(g_bldgSurfVerts, pt(-hw, y0, -hd, 0.82f, 0, 0), pt( hw, y0, -hd, 0.82f, uW, 0), pt( hw, y1, -hd, 0.92f, uW, vH), pt(-hw, y1, -hd, 0.92f, 0, vH));
    quad(g_bldgSurfVerts, pt( hw, y0,  hd, 0.72f, 0, 0), pt(-hw, y0,  hd, 0.72f, uW, 0), pt(-hw, y1,  hd, 0.82f, uW, vH), pt( hw, y1,  hd, 0.82f, 0, vH));
    quad(g_bldgSurfVerts, pt(-hw, y0,  hd, 0.90f, 0, 0), pt(-hw, y0, -hd, 0.90f, uD, 0), pt(-hw, y1, -hd, 1.00f, uD, vH), pt(-hw, y1,  hd, 1.00f, 0, vH));
    quad(g_bldgSurfVerts, pt( hw, y0, -hd, 0.68f, 0, 0), pt( hw, y0,  hd, 0.68f, uD, 0), pt( hw, y1,  hd, 0.78f, uD, vH), pt( hw, y1, -hd, 0.78f, 0, vH));
    quad(g_bldgRoofVerts, pt(-hw, y1, -hd, 1.00f, 0, 0), pt( hw, y1, -hd, 1.00f, uW, 0), pt( hw, y1,  hd, 1.00f, uW, uD), pt(-hw, y1,  hd, 1.00f, 0, uD));
    g_runwayDirty = true;
}

void __cdecl G3D_AddGenericBuilding(const FSX_GenericBldgDesc* d) {
    if (!d) return;
    float sc = (d->scale > 0.05f && d->scale < 50.0f) ? d->scale : 1.0f;
    float sx = (d->sizeX > 0 ? static_cast<float>(d->sizeX) : 20.0f) * sc;
    float sz = (d->sizeZ > 0 ? static_cast<float>(d->sizeZ) : 20.0f) * sc;
    float hBot = static_cast<float>(d->sizeBotY) * sc;
    float hWin = static_cast<float>(d->sizeWinY) * sc;
    float hTop = static_cast<float>(d->sizeTopY) * sc;
    if (hBot + hWin + hTop < 1.0f) hWin = 5.0f * sc;

    const float rad = d->headingDeg * (3.14159265f / 180.0f);
    const float fx = sinf(rad), fz = cosf(rad);
    const float rx = cosf(rad), rz = -sinf(rad);
    const float hw = sx * 0.5f, hd = sz * 0.5f;

    auto pt = [&](float lx, float y, float lz, float shade, float u, float v) -> VertexPosColor {
        return {d->wx + rx * lx + fx * lz, y, d->wz + rz * lx + fz * lz, shade, shade, shade, 1.0f, u, v};
    };
    auto pushQuad = [&](ID3D11ShaderResourceView* srv, VertexPosColor a, VertexPosColor b, VertexPosColor c, VertexPosColor e) {
        auto& dst = g_gbBuckets[srv];
        dst.push_back(a); dst.push_back(b); dst.push_back(c);
        dst.push_back(a); dst.push_back(c); dst.push_back(e);
    };
    auto pushWallBand = [&](float y0, float h, uint16_t texId, bool isWinOrEnc, uint16_t rawUx, uint16_t rawUy, uint16_t rawUz) {
        if (h <= 0.05f) return;
        float v0 = 0.0f, v1 = 1.0f;
        ID3D11ShaderResourceView* srv = resolve_gb_tex(texId, false, isWinOrEnc, v0, v1);
        if (isWinOrEnc && rawUy > 0) {
            v0 = 0.0f;
            v1 = static_cast<float>(rawUy) / 256.0f;
        }
        float uX = (rawUx > 0) ? (static_cast<float>(rawUx) / 256.0f) : (sx / 8.0f);
        float uZ = (rawUz > 0) ? (static_cast<float>(rawUz) / 256.0f) : (sz / 8.0f);
        float y1 = y0 + h;
        // Note: in top-down DDS/BMP, v=v0 is upper row (roofline), v=v1 is lower row (ground)
        pushQuad(srv, pt(-hw, y0, -hd, 0.85f, 0, v1), pt( hw, y0, -hd, 0.85f, uX, v1), pt( hw, y1, -hd, 0.96f, uX, v0), pt(-hw, y1, -hd, 0.96f, 0, v0));
        pushQuad(srv, pt( hw, y0,  hd, 0.78f, 0, v1), pt(-hw, y0,  hd, 0.78f, uX, v1), pt(-hw, y1,  hd, 0.88f, uX, v0), pt( hw, y1,  hd, 0.88f, 0, v0));
        pushQuad(srv, pt(-hw, y0,  hd, 0.92f, 0, v1), pt(-hw, y0, -hd, 0.92f, uZ, v1), pt(-hw, y1, -hd, 1.00f, uZ, v0), pt(-hw, y1,  hd, 1.00f, 0, v0));
        pushQuad(srv, pt( hw, y0, -hd, 0.72f, 0, v1), pt( hw, y0,  hd, 0.72f, uZ, v1), pt( hw, y1,  hd, 0.82f, uZ, v0), pt( hw, y1, -hd, 0.82f, 0, v0));
    };

    float yCur = d->wy;
    pushWallBand(yCur, hBot, d->botTex, false, d->texBotX, 0, d->texBotZ);
    yCur += hBot;
    pushWallBand(yCur, hWin, d->winTex, true, d->texWinX, d->texWinY, d->texWinZ);
    yCur += hWin;
    pushWallBand(yCur, hTop, d->topTex, false, d->texTopX, 0, d->texTopZ);
    yCur += hTop;

    float dummyV0 = 0.0f, dummyV1 = 1.0f;
    ID3D11ShaderResourceView* roofSrv = resolve_gb_tex(d->roofTex, true, false, dummyV0, dummyV1);
    float uRx = (d->texRoofX > 0) ? (static_cast<float>(d->texRoofX) / 256.0f) : (sx / 6.0f);
    float uRz = (d->texRoofZ > 0) ? (static_cast<float>(d->texRoofZ) / 256.0f) : (sz / 6.0f);

    if (d->gbShape == 6 && d->sizeRoofY > 0) {
        float hR = static_cast<float>(d->sizeRoofY) * sc;
        float yPeak = yCur + hR;
        // Sloped roof planes along X ridge
        pushQuad(roofSrv, pt(-hw, yCur, -hd, 0.88f, 0, 0), pt( hw, yCur, -hd, 0.88f, uRx, 0), pt( hw, yPeak, 0.0f, 0.96f, uRx, uRz * 0.5f), pt(-hw, yPeak, 0.0f, 0.96f, 0, uRz * 0.5f));
        pushQuad(roofSrv, pt( hw, yCur,  hd, 0.92f, 0, 0), pt(-hw, yCur,  hd, 0.92f, uRx, 0), pt(-hw, yPeak, 0.0f, 1.00f, uRx, uRz * 0.5f), pt( hw, yPeak, 0.0f, 1.00f, 0, uRz * 0.5f));
        // Triangular gable ends at -X and +X
        uint16_t gId = d->gableTex ? d->gableTex : (d->topTex ? d->topTex : d->botTex);
        bool gEnc = (d->gableTex >= 1000);
        float gv0 = 0.0f, gv1 = 1.0f;
        ID3D11ShaderResourceView* gSrv = resolve_gb_tex(gId, false, gEnc, gv0, gv1);
        auto& gDst = g_gbBuckets[gSrv];
        float uG = (d->texGable > 0) ? (static_cast<float>(d->texGable) / 256.0f) : (sz / 6.0f);
        gDst.push_back(pt(-hw, yCur, -hd, 0.92f, 0, gv1));
        gDst.push_back(pt(-hw, yCur,  hd, 0.92f, uG, gv1));
        gDst.push_back(pt(-hw, yPeak, 0.0f, 0.98f, uG * 0.5f, gv0));
        gDst.push_back(pt( hw, yCur,  hd, 0.78f, 0, gv1));
        gDst.push_back(pt( hw, yCur, -hd, 0.78f, uG, gv1));
        gDst.push_back(pt( hw, yPeak, 0.0f, 0.85f, uG * 0.5f, gv0));
    } else if (d->gbShape == 7 && d->sizeRoofY > 0) {
        float hR = static_cast<float>(d->sizeRoofY) * sc;
        float yPeak = yCur + hR;
        auto& rDst = g_gbBuckets[roofSrv];
        VertexPosColor apex = pt(0.0f, yPeak, 0.0f, 1.00f, uRx * 0.5f, uRz * 0.5f);
        rDst.push_back(pt(-hw, yCur, -hd, 0.88f, 0, 0));   rDst.push_back(pt( hw, yCur, -hd, 0.88f, uRx, 0));   rDst.push_back(apex);
        rDst.push_back(pt( hw, yCur, -hd, 0.78f, uRx, 0)); rDst.push_back(pt( hw, yCur,  hd, 0.78f, uRx, uRz)); rDst.push_back(apex);
        rDst.push_back(pt( hw, yCur,  hd, 0.85f, uRx, uRz)); rDst.push_back(pt(-hw, yCur,  hd, 0.85f, 0, uRz)); rDst.push_back(apex);
        rDst.push_back(pt(-hw, yCur,  hd, 0.95f, 0, uRz)); rDst.push_back(pt(-hw, yCur, -hd, 0.95f, 0, 0));   rDst.push_back(apex);
    } else {
        pushQuad(roofSrv, pt(-hw, yCur, -hd, 1.00f, 0, 0), pt( hw, yCur, -hd, 1.00f, uRx, 0), pt( hw, yCur,  hd, 1.00f, uRx, uRz), pt(-hw, yCur,  hd, 1.00f, 0, uRz));
    }
    g_gbDirty = true;
}

void __cdecl G3D_AddWindsock(float wx, float wy, float wz, float poleHeight, float sockLength) {
    float ph = (poleHeight > 1.0f && poleHeight < 40.0f) ? poleHeight : 5.5f;
    float sl = (sockLength > 0.5f && sockLength < 20.0f) ? sockLength : 3.5f;
    if (g_markingVerts.size() + 60 > kMaxRunwayVerts) return;
    auto pushTri = [&](float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2, float r, float g, float b) {
        g_markingVerts.push_back({x0, y0, z0, r, g, b, 1.0f});
        g_markingVerts.push_back({x1, y1, z1, r, g, b, 1.0f});
        g_markingVerts.push_back({x2, y2, z2, r, g, b, 1.0f});
    };
    // White/gray mast
    float pr = 0.08f;
    for (int i = 0; i < 4; ++i) {
        float a0 = i * 1.5707963f, a1 = (i + 1) * 1.5707963f;
        float c0 = cosf(a0) * pr, s0 = sinf(a0) * pr, c1 = cosf(a1) * pr, s1 = sinf(a1) * pr;
        pushTri(wx + c0, wy, wz + s0, wx + c1, wy, wz + s1, wx + c1, wy + ph, wz + s1, 0.85f, 0.85f, 0.88f);
        pushTri(wx + c0, wy, wz + s0, wx + c1, wy + ph, wz + s1, wx + c0, wy + ph, wz + s0, 0.85f, 0.85f, 0.88f);
    }
    // Striped orange & white conical windsock extending along +X
    const int kSegs = 5;
    float sy = wy + ph - 0.15f;
    for (int seg = 0; seg < kSegs; ++seg) {
        float t0 = static_cast<float>(seg) / kSegs, t1 = static_cast<float>(seg + 1) / kSegs;
        float x0 = wx + 0.15f + t0 * sl, x1 = wx + 0.15f + t1 * sl;
        float r0 = 0.40f * (1.0f - t0 * 0.65f), r1 = 0.40f * (1.0f - t1 * 0.65f);
        float y0 = sy - t0 * 0.35f, y1 = sy - t1 * 0.35f;
        bool orange = ((seg & 1) == 0);
        float cr = orange ? 0.96f : 0.96f, cg = orange ? 0.36f : 0.94f, cb = orange ? 0.06f : 0.92f;
        for (int k = 0; k < 6; ++k) {
            float a0 = k * (6.2831853f / 6.0f), a1 = (k + 1) * (6.2831853f / 6.0f);
            pushTri(x0, y0 + cosf(a0) * r0, wz + sinf(a0) * r0, x0, y0 + cosf(a1) * r0, wz + sinf(a1) * r0, x1, y1 + cosf(a1) * r1, wz + sinf(a1) * r1, cr, cg, cb);
            pushTri(x0, y0 + cosf(a0) * r0, wz + sinf(a0) * r0, x1, y1 + cosf(a1) * r1, wz + sinf(a1) * r1, x1, y1 + cosf(a0) * r1, wz + sinf(a0) * r1, cr, cg, cb);
        }
    }
    g_runwayDirty = true;
}

void __cdecl G3D_AddShorelineSegment(float x0, float z0, float x1, float z1, float altMeters, float widthMeters) {
    // Only drape real FSX shoresu.bmp DXT5 shoreline strips on gentle, flat coastal beaches.
    // Steep rocky cliffs (e.g. LGZA Zakynthos) stay clean via PS_Main SDF cliff blending.
    (void)altMeters;
    const float dx = x1 - x0, dz = z1 - z0;
    const float len = sqrtf(dx * dx + dz * dz);
    if (len < 1.0f || len > 2500.0f) return;
    const float y0 = terrain_height(x0, z0);
    const float y1 = terrain_height(x1, z1);
    const float ym = terrain_height(0.5f * (x0 + x1), 0.5f * (z0 + z1));
    if (y0 > 2.2f || y1 > 2.2f || ym > 2.2f) return;
    // Reject steep coastal slopes perpendicular to the shoreline segment
    const float nx = -dz / len, nz = dx / len;
    const float probe = 12.0f;
    const float mx = 0.5f * (x0 + x1), mz = 0.5f * (z0 + z1);
    const float slope = fabsf(terrain_height(mx + nx * probe, mz + nz * probe) -
                              terrain_height(mx - nx * probe, mz - nz * probe)) / (2.0f * probe);
    if (slope > 0.08f) return;

    const float halfW = ((widthMeters > 4.0f) ? widthMeters : 14.0f) * 0.5f;
    const float yDraw = ((y0 + y1) * 0.5f > 0.0f ? (y0 + y1) * 0.5f : 0.0f) + 0.09f;
    auto& dst = g_vecStrips["__shore__"];
    if (dst.size() + 6 > kMaxVecVerts) return;
    const float vLen = len / (halfW * 2.0f);
    VertexPosColor p0 = {x0 - nx * halfW, yDraw, z0 - nz * halfW, 0.92f, 0.90f, 0.86f, 0.78f, 0.0f, 0.0f, 0,0,0,0};
    VertexPosColor p1 = {x0 + nx * halfW, yDraw, z0 + nz * halfW, 0.92f, 0.90f, 0.86f, 0.78f, 1.0f, 0.0f, 0,0,0,0};
    VertexPosColor p2 = {x1 + nx * halfW, yDraw, z1 + nz * halfW, 0.92f, 0.90f, 0.86f, 0.78f, 1.0f, vLen, 0,0,0,0};
    VertexPosColor p3 = {x1 - nx * halfW, yDraw, z1 - nz * halfW, 0.92f, 0.90f, 0.86f, 0.78f, 0.0f, vLen, 0,0,0,0};
    dst.push_back(p0); dst.push_back(p2); dst.push_back(p1);
    dst.push_back(p0); dst.push_back(p3); dst.push_back(p2);
    g_vecDirty = true;
}

void __cdecl G3D_SetAircraftPose(float x, float y, float z, float pitchDeg, float bankDeg, float headingDeg) {
    g_mdlX = x; g_mdlY = y; g_mdlZ = z;
    g_mdlPitch = pitchDeg; g_mdlBank = bankDeg; g_mdlHeading = headingDeg;
}

void __cdecl G3D_SetChaseCamera(int enabled) {
    g_chaseCam = (enabled != 0);
    g_cockpitMode = g_chaseCam ? 0 : 2;
}

void __cdecl G3D_SetCockpitMode(int mode) {
    g_cockpitMode = mode;
    g_chaseCam = (mode == 0);
}

void __cdecl G3D_SetCockpitTelemetry(const FSX_VcTelemetry* tel) {
    if (!tel) return;
    g_vcTel = *tel;
    g_hasVcTel = true;
}

static void ensure_vc_gauge_resources() {
    if (!g_dev) return;
    auto makeRt = [&](ID3D11RenderTargetView** outRtv, ID3D11ShaderResourceView** outSrv) {
        if (*outRtv && *outSrv) return;
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = 512; td.Height = 512; td.MipLevels = 0; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
        td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        ID3D11Texture2D* tex = nullptr;
        if (SUCCEEDED(g_dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
            g_dev->CreateRenderTargetView(tex, nullptr, outRtv);
            D3D11_SHADER_RESOURCE_VIEW_DESC srvd = {};
            srvd.Format = td.Format;
            srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            srvd.Texture2D.MipLevels = static_cast<UINT>(-1);
            srvd.Texture2D.MostDetailedMip = 0;
            g_dev->CreateShaderResourceView(tex, &srvd, outSrv);
            tex->Release();
        }
    };
    makeRt(&g_vcRtv1, &g_vcSrv1);
    makeRt(&g_vcRtv2, &g_vcSrv2);
    makeRt(&g_vcRtv3, &g_vcSrv3);
    makeRt(&g_vcRtv4, &g_vcSrv4);
    if (!g_vcB737Rtv || !g_vcB737Srv) {
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = 1024; td.Height = 1024; td.MipLevels = 0; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
        td.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
        ID3D11Texture2D* tex = nullptr;
        if (SUCCEEDED(g_dev->CreateTexture2D(&td, nullptr, &tex)) && tex) {
            g_dev->CreateRenderTargetView(tex, nullptr, &g_vcB737Rtv);
            D3D11_SHADER_RESOURCE_VIEW_DESC srvd = {};
            srvd.Format = td.Format;
            srvd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            srvd.Texture2D.MipLevels = static_cast<UINT>(-1);
            srvd.Texture2D.MostDetailedMip = 0;
            g_dev->CreateShaderResourceView(tex, &srvd, &g_vcB737Srv);
            tex->Release();
        }
    }
    if (!g_kaDecalsSrv) {
        g_kaDecalsSrv = load_fsx_rel_srv("SimObjects\\Airplanes\\Beech_King_Air_350\\panel\\Kingair_Panel_Decals.bmp");
    }

    if (!g_vc2dVs) {
        const char* hlsl = R"(
struct VS_IN { float2 pos : POSITION; float4 col : COLOR; };
struct PS_IN { float4 pos : SV_POSITION; float4 col : COLOR; };
PS_IN VS_Vc2d(VS_IN i) { PS_IN o; o.pos = float4(i.pos, 0.0f, 1.0f); o.col = i.col; return o; }
float4 PS_Vc2d(PS_IN i) : SV_TARGET { return i.col; }
)";
        ID3DBlob* vsb = nullptr, *psb = nullptr, *err = nullptr;
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "vc2d.hlsl", nullptr, nullptr, "VS_Vc2d", "vs_4_0", 0, 0, &vsb, &err))) {
            g_dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &g_vc2dVs);
            const D3D11_INPUT_ELEMENT_DESC desc[] = {
                {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 8, D3D11_INPUT_PER_VERTEX_DATA, 0},
            };
            g_dev->CreateInputLayout(desc, 2, vsb->GetBufferPointer(), vsb->GetBufferSize(), &g_vc2dLayout);
            vsb->Release();
        }
        if (err) { err->Release(); err = nullptr; }
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "vc2d.hlsl", nullptr, nullptr, "PS_Vc2d", "ps_4_0", 0, 0, &psb, &err))) {
            g_dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &g_vc2dPs);
            psb->Release();
        }
        if (err) err->Release();
    }
    if (!g_vc2dVb) {
        D3D11_BUFFER_DESC vbd = {};
        vbd.ByteWidth = 16384 * 24;
        vbd.Usage = D3D11_USAGE_DYNAMIC;
        vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        g_dev->CreateBuffer(&vbd, nullptr, &g_vc2dVb);
    }
    if (!g_vcTex2dVs) {
        const char* hlsl = R"(
Texture2D g_tex : register(t0);
SamplerState g_samp : register(s0);
struct VS_IN { float2 pos : POSITION; float2 uv : TEXCOORD0; float4 col : COLOR; };
struct PS_IN { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; float4 col : COLOR; };
PS_IN VS_VcTex2d(VS_IN i) { PS_IN o; o.pos = float4(i.pos, 0.0f, 1.0f); o.uv = i.uv; o.col = i.col; return o; }
float4 PS_VcTex2d(PS_IN i) : SV_TARGET {
    float4 c = g_tex.Sample(g_samp, i.uv) * i.col;
    if (c.a < 0.02f) discard;
    return c;
}
)";
        ID3DBlob* vsb = nullptr, *psb = nullptr, *err = nullptr;
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "vc_tex2d.hlsl", nullptr, nullptr, "VS_VcTex2d", "vs_4_0", 0, 0, &vsb, &err))) {
            g_dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &g_vcTex2dVs);
            const D3D11_INPUT_ELEMENT_DESC desc[] = {
                {"POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0,  8, D3D11_INPUT_PER_VERTEX_DATA, 0},
                {"COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0},
            };
            g_dev->CreateInputLayout(desc, 3, vsb->GetBufferPointer(), vsb->GetBufferSize(), &g_vcTex2dLayout);
            vsb->Release();
        }
        if (err) { err->Release(); err = nullptr; }
        if (SUCCEEDED(D3DCompile(hlsl, strlen(hlsl), "vc_tex2d.hlsl", nullptr, nullptr, "PS_VcTex2d", "ps_4_0", 0, 0, &psb, &err))) {
            g_dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &g_vcTex2dPs);
            psb->Release();
        }
        if (err) err->Release();
    }
    if (!g_vcTex2dVb) {
        D3D11_BUFFER_DESC vbd = {};
        vbd.ByteWidth = 6 * 32;
        vbd.Usage = D3D11_USAGE_DYNAMIC;
        vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        g_dev->CreateBuffer(&vbd, nullptr, &g_vcTex2dVb);
    }
    if (!g_vcTexSamp) {
        D3D11_SAMPLER_DESC sd = {};
        sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        g_dev->CreateSamplerState(&sd, &g_vcTexSamp);
    }
    if (!g_b737Tex.loaded && g_vcKind == VC_KIND_B737) {
        g_b737Tex.loaded = true;
        char tmpRoot[MAX_PATH] = {}, cabDir[MAX_PATH] = {}, cabPath[MAX_PATH] = {};
        if (GetTempPathA(sizeof(tmpRoot), tmpRoot) > 0) {
            _snprintf_s(cabDir, sizeof(cabDir), _TRUNCATE, "%sopenfsx_b737_cab", tmpRoot);
            CreateDirectoryA(cabDir, nullptr);
            _snprintf_s(cabPath, sizeof(cabPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\B737_800\\panel\\B737_800.cab", get_fsx_root());
            char probe[MAX_PATH] = {};
            _snprintf_s(probe, sizeof(probe), _TRUNCATE, "%s\\adf_vor_backup.xml", cabDir);
            if (GetFileAttributesA(probe) == INVALID_FILE_ATTRIBUTES && GetFileAttributesA(cabPath) != INVALID_FILE_ATTRIBUTES) {
                char cmd[1024] = {};
                _snprintf_s(cmd, sizeof(cmd), _TRUNCATE, "expand.exe -F:* \"%s\" \"%s\"", cabPath, cabDir);
                STARTUPINFOA si = {}; si.cb = sizeof(si);
                PROCESS_INFORMATION pi = {};
                if (CreateProcessA(nullptr, cmd, nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
                    WaitForSingleObject(pi.hProcess, 15000);
                    CloseHandle(pi.hThread);
                    CloseHandle(pi.hProcess);
                }
            }
            g_aceRenderer.setCabDir(cabDir);
            g_aceRenderer.loadFsxFonts(get_fsx_root());
            auto loadCab = [&](const char* nm) -> ID3D11ShaderResourceView* {
                char fp[MAX_PATH] = {};
                _snprintf_s(fp, sizeof(fp), _TRUNCATE, "%s\\%s", cabDir, nm);
                return load_fsx_texture_srv(fp);
            };
            g_b737Tex.overhead     = loadCab("overhead_popup_background.bmp");
            g_b737Tex.pfd          = loadCab("pfd_background_on.bmp");
            g_b737Tex.mfd          = loadCab("mfd_centered_background.bmp");
            g_b737Tex.eicas        = loadCab("eicas_background.bmp");
            g_b737Tex.autopilot    = loadCab("autopilot_background.bmp");
            g_b737Tex.efis         = loadCab("efis_control_panel_background.bmp");
            g_b737Tex.trim         = loadCab("trim_popup_background.bmp");
            g_b737Tex.ann1         = loadCab("annunciator_panel_1_background.bmp");
            g_b737Tex.annGear      = loadCab("annunciator_panel_background.bmp");
            g_b737Tex.annLeFlaps   = loadCab("annunciator_le_flaps_background.bmp");
            g_b737Tex.annAutoBrake = loadCab("annunciator_auto_brake_disarm_off.bmp");
            g_b737Tex.annAntiSkid  = loadCab("annunciator_anti_skid_inop_off.bmp");
            g_b737Tex.annSpdBrk    = loadCab("annunciator_speed_brake_armed_off.bmp");
            g_b737Tex.annBelowGs   = loadCab("annunciator_below_glideslope_off.bmp");
            g_b737Tex.flapBg       = loadCab("flap_indicator_background.bmp");
            g_b737Tex.compassBg    = loadCab("compass_background.bmp");
            g_b737Tex.clockBg      = loadCab("clock_background.bmp");
            g_b737Tex.attBackup    = loadCab("attitude_backup_background.bmp");
            g_b737Tex.altAsiBackup = loadCab("alti_and_asi_backup_background.bmp");
            g_b737Tex.adfVorBackup = loadCab("adf_vor_backup_background.bmp");
        }
    }
    if (!g_vcGauges.loaded) {
        g_vcGauges.load(g_dev, get_fsx_root());
    }
}

static void render_vc_cockpit_textures() {
    ensure_vc_gauge_resources();
    if (!g_ctx || !g_vc2dVs || !g_vc2dPs || !g_vc2dLayout || !g_vc2dVb) return;

    struct Vc2dVert { float x, y, r, g, b, a; };
    struct VcTex2dVert { float x, y, u, v, r, g, b, a; };
    const float kPi = 3.14159265f;
    const FSX_VcTelemetry& tel = g_vcTel;
    float litR = tel.panelLightsOn ? 1.00f : 0.95f;
    float litG = tel.panelLightsOn ? 0.82f : 0.95f;
    float litB = tel.panelLightsOn ? 0.58f : 0.95f;

    auto renderSheet = [&](ID3D11RenderTargetView* rtv, int sheetIdx) {
        if (!rtv) return;
        const float clearCol[4] = {0.04f, 0.04f, 0.05f, 1.0f};
        g_ctx->OMSetRenderTargets(1, &rtv, nullptr);
        g_ctx->ClearRenderTargetView(rtv, clearCol);
        D3D11_VIEWPORT vp = {0.0f, 0.0f, 512.0f, 512.0f, 0.0f, 1.0f};
        g_ctx->RSSetViewports(1, &vp);
        g_ctx->RSSetState(g_rsApBg ? g_rsApBg : g_rsSolid);
        g_ctx->OMSetDepthStencilState(g_dsHud, 0);
        if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);

        std::vector<Vc2dVert> tris, lines;
        tris.reserve(4096);
        lines.reserve(4096);

        auto toX = [](float px) -> float { return (px / 512.0f) * 2.0f - 1.0f; };
        auto toY = [](float py) -> float { return 1.0f - (py / 512.0f) * 2.0f; };
        auto drawVcRotTex = [&](const FSXGaugeTex& tex, float cx, float cy, float w, float h,
                                float pivU, float pivV, float rotDeg, float r, float g, float b, float a) {
            if (!tex.srv || !g_vcTex2dVs || !g_vcTex2dPs || !g_vcTex2dLayout || !g_vcTex2dVb || !g_vcTexSamp) return;
            float rad = rotDeg * (kPi / 180.0f);
            float cs = cosf(rad), sn = sinf(rad);
            float x0 = -pivU * w, x1 = (1.0f - pivU) * w;
            float y0 = -pivV * h, y1 = (1.0f - pivV) * h;
            auto rx = [&](float lx, float ly) -> float { return toX(cx + lx * cs - ly * sn); };
            auto ry = [&](float lx, float ly) -> float { return toY(cy + lx * sn + ly * cs); };
            VcTex2dVert q[6] = {
                {rx(x0, y0), ry(x0, y0), 0.0f, 0.0f, r, g, b, a},
                {rx(x1, y0), ry(x1, y0), 1.0f, 0.0f, r, g, b, a},
                {rx(x1, y1), ry(x1, y1), 1.0f, 1.0f, r, g, b, a},
                {rx(x0, y0), ry(x0, y0), 0.0f, 0.0f, r, g, b, a},
                {rx(x1, y1), ry(x1, y1), 1.0f, 1.0f, r, g, b, a},
                {rx(x0, y1), ry(x0, y1), 0.0f, 1.0f, r, g, b, a},
            };
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vcTex2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, q, sizeof(q));
                g_ctx->Unmap(g_vcTex2dVb, 0);
                UINT st = sizeof(VcTex2dVert), off = 0;
                g_ctx->IASetInputLayout(g_vcTex2dLayout);
                g_ctx->IASetVertexBuffers(0, 1, &g_vcTex2dVb, &st, &off);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                g_ctx->VSSetShader(g_vcTex2dVs, nullptr, 0);
                g_ctx->PSSetShader(g_vcTex2dPs, nullptr, 0);
                g_ctx->PSSetShaderResources(0, 1, &tex.srv);
                g_ctx->PSSetSamplers(0, 1, &g_vcTexSamp);
                g_ctx->Draw(6, 0);
                ID3D11ShaderResourceView* nullSrv = nullptr;
                g_ctx->PSSetShaderResources(0, 1, &nullSrv);
            }
        };
        auto drawVcTex = [&](const FSXGaugeTex& tex, float x, float y, float w, float h, float r, float g, float b, float a) {
            drawVcRotTex(tex, x + w * 0.5f, y + h * 0.5f, w, h, 0.5f, 0.5f, 0.0f, r, g, b, a);
        };
        auto drawVcNeedle = [&](const FSXGaugeTex& needle, const FSXGaugeTex& dial,
                                float cx, float cy, float dialW, float deg) {
            if (!needle.srv || dial.w <= 0) return;
            float sc = dialW / static_cast<float>(dial.w);
            drawVcRotTex(needle, cx, cy, static_cast<float>(needle.w) * sc, static_cast<float>(needle.h) * sc,
                         0.22f, 0.50f, deg - 90.0f, litR, litG, litB, 1.0f);
        };
        auto pTri = [&](float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
            if (tris.size() + 3 > 16384) return;
            tris.push_back({x0, y0, r, g, b, a});
            tris.push_back({x1, y1, r, g, b, a});
            tris.push_back({x2, y2, r, g, b, a});
        };
        auto pQuad = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
            pTri(x0, y0, x1, y0, x1, y1, r, g, b, a);
            pTri(x0, y0, x1, y1, x0, y1, r, g, b, a);
        };
        auto pLine = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
            if (lines.size() + 2 > 16384) return;
            lines.push_back({x0, y0, r, g, b, a});
            lines.push_back({x1, y1, r, g, b, a});
        };
        auto pCircle = [&](float cx, float cy, float rad, float r, float g, float b, float a, int segs = 28) {
            float xc = toX(cx), yc = toY(cy);
            for (int i = 0; i < segs; ++i) {
                float a0 = (static_cast<float>(i) / segs) * 2.0f * kPi;
                float a1 = (static_cast<float>(i + 1) / segs) * 2.0f * kPi;
                pTri(xc, yc, toX(cx + cosf(a0) * rad), toY(cy + sinf(a0) * rad),
                     toX(cx + cosf(a1) * rad), toY(cy + sinf(a1) * rad), r, g, b, a);
            }
        };
        auto pArc = [&](float cx, float cy, float rIn, float rOut, float deg0, float deg1,
                        float r, float g, float b, float a, int segs = 14) {
            for (int i = 0; i < segs; ++i) {
                float d0 = deg0 + (deg1 - deg0) * (static_cast<float>(i) / segs);
                float d1 = deg0 + (deg1 - deg0) * (static_cast<float>(i + 1) / segs);
                float a0 = d0 * (kPi / 180.0f), a1 = d1 * (kPi / 180.0f);
                float s0 = sinf(a0), c0 = -cosf(a0), s1 = sinf(a1), c1 = -cosf(a1);
                pTri(toX(cx + s0 * rIn), toY(cy + c0 * rIn), toX(cx + s0 * rOut), toY(cy + c0 * rOut),
                     toX(cx + s1 * rOut), toY(cy + c1 * rOut), r, g, b, a);
                pTri(toX(cx + s0 * rIn), toY(cy + c0 * rIn), toX(cx + s1 * rOut), toY(cy + c1 * rOut),
                     toX(cx + s1 * rIn), toY(cy + c1 * rIn), r, g, b, a);
            }
        };
        auto pNeedle = [&](float cx, float cy, float deg, float len, float tailLen, float hw,
                           float r, float g, float b, float a) {
            float rad = deg * (kPi / 180.0f);
            float sx = sinf(rad), sy = -cosf(rad), px = -sy, py = sx;
            pTri(toX(cx + sx * len), toY(cy + sy * len),
                 toX(cx - sx * tailLen + px * hw), toY(cy - sy * tailLen + py * hw),
                 toX(cx - sx * tailLen - px * hw), toY(cy - sy * tailLen - py * hw), r, g, b, a);
            pCircle(cx, cy, hw * 1.6f, 0.18f, 0.18f, 0.20f, 1.0f, 10);
        };
        auto pTick = [&](float cx, float cy, float deg, float r0, float r1, float r, float g, float b, float a) {
            float rad = deg * (kPi / 180.0f);
            float sx = sinf(rad), sy = -cosf(rad);
            pLine(toX(cx + sx * r0), toY(cy + sy * r0), toX(cx + sx * r1), toY(cy + sy * r1), r, g, b, a);
        };
        auto pDial = [&](float cx, float cy, float rad) {
            pCircle(cx, cy, rad, 0.06f, 0.06f, 0.07f, 1.0f, 32);
        };
        auto pChar = [&](char ch, float x, float y, float w, float h, float r, float g, float b, float a) {
            if (ch >= '0' && ch <= '9') {
                static const uint8_t kSegs[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
                uint8_t m = kSegs[ch - '0'];
                float x0 = toX(x), x1 = toX(x + w), y1 = toY(y), ym = toY(y + h * 0.5f), y0 = toY(y + h);
                if (m & 0x01) pLine(x0, y1, x1, y1, r, g, b, a);
                if (m & 0x02) pLine(x1, ym, x1, y1, r, g, b, a);
                if (m & 0x04) pLine(x1, y0, x1, ym, r, g, b, a);
                if (m & 0x08) pLine(x0, y0, x1, y0, r, g, b, a);
                if (m & 0x10) pLine(x0, y0, x0, ym, r, g, b, a);
                if (m & 0x20) pLine(x0, ym, x0, y1, r, g, b, a);
                if (m & 0x40) pLine(x0, ym, x1, ym, r, g, b, a);
            } else if (ch == '.') {
                pLine(toX(x + w * 0.4f), toY(y + h), toX(x + w * 0.6f), toY(y + h * 0.9f), r, g, b, a);
            } else if (ch == 'N') {
                pLine(toX(x), toY(y + h), toX(x), toY(y), r, g, b, a);
                pLine(toX(x), toY(y), toX(x + w), toY(y + h), r, g, b, a);
                pLine(toX(x + w), toY(y + h), toX(x + w), toY(y), r, g, b, a);
            } else if (ch == 'E') {
                pLine(toX(x), toY(y + h), toX(x), toY(y), r, g, b, a);
                pLine(toX(x), toY(y), toX(x + w), toY(y), r, g, b, a);
                pLine(toX(x), toY(y + h * 0.5f), toX(x + w), toY(y + h * 0.5f), r, g, b, a);
                pLine(toX(x), toY(y + h), toX(x + w), toY(y + h), r, g, b, a);
            } else if (ch == 'S') {
                pLine(toX(x + w), toY(y), toX(x), toY(y), r, g, b, a);
                pLine(toX(x), toY(y), toX(x), toY(y + h * 0.5f), r, g, b, a);
                pLine(toX(x), toY(y + h * 0.5f), toX(x + w), toY(y + h * 0.5f), r, g, b, a);
                pLine(toX(x + w), toY(y + h * 0.5f), toX(x + w), toY(y + h), r, g, b, a);
                pLine(toX(x + w), toY(y + h), toX(x), toY(y + h), r, g, b, a);
            } else if (ch == 'W') {
                pLine(toX(x), toY(y), toX(x + w * 0.25f), toY(y + h), r, g, b, a);
                pLine(toX(x + w * 0.25f), toY(y + h), toX(x + w * 0.5f), toY(y + h * 0.4f), r, g, b, a);
                pLine(toX(x + w * 0.5f), toY(y + h * 0.4f), toX(x + w * 0.75f), toY(y + h), r, g, b, a);
                pLine(toX(x + w * 0.75f), toY(y + h), toX(x + w), toY(y), r, g, b, a);
            }
        };
        auto pStr = [&](const char* s, float x, float y, float w, float h, float r, float g, float b, float a) {
            for (int i = 0; s[i]; ++i) pChar(s[i], x + i * (w * 1.4f), y, w, h, r, g, b, a);
        };

        if (sheetIdx == 1) {
            // [VCockpit01] ($C172s_1): Radio Stack, VOR1, VOR2, ADF, Engine Gauges, Whiskey Compass
            bool radioOn = (tel.masterBat != 0) && (tel.avionicsOn != 0);
            float rr = radioOn ? 1.0f : 0.22f, rg = radioOn ? 0.45f : 0.14f, rb = radioOn ? 0.12f : 0.10f;
            if (g_vcGauges.bkAudio.srv) {
                drawVcTex(g_vcGauges.bkAudio,   0.0f,   0.0f, 258.0f, 50.0f, litR, litG, litB, 1.0f);
                drawVcTex(g_vcGauges.bkNavCom1, 0.0f,  51.0f, 258.0f, 95.0f, litR, litG, litB, 1.0f);
                drawVcTex(g_vcGauges.bkNavCom2, 0.0f, 147.0f, 258.0f, 95.0f, litR, litG, litB, 1.0f);
                drawVcTex(g_vcGauges.bkAdf,     0.0f, 243.0f, 258.0f, 66.0f, litR, litG, litB, 1.0f);
                drawVcTex(g_vcGauges.bkDme,     0.0f, 310.0f, 258.0f, 66.0f, litR, litG, litB, 1.0f);
                drawVcTex(g_vcGauges.bkXpndr,   0.0f, 377.0f, 258.0f, 78.0f, litR, litG, litB, 1.0f);
            } else {
                pQuad(toX(2), toY(450), toX(256), toY(2), 0.08f, 0.08f, 0.09f, 1.0f);
            }
            char cBuf[16], csBuf[16], nBuf[16], nsBuf[16], aBuf[16], dBuf[24], xBuf[16];
            snprintf(cBuf,  sizeof(cBuf),  "%d.%02d", tel.com1Khz / 1000, (tel.com1Khz % 1000) / 10);
            snprintf(csBuf, sizeof(csBuf), "%d.%02d", tel.com1StbyKhz / 1000, (tel.com1StbyKhz % 1000) / 10);
            snprintf(nBuf,  sizeof(nBuf),  "%d.%02d", tel.nav1Khz / 1000, (tel.nav1Khz % 1000) / 10);
            snprintf(nsBuf, sizeof(nsBuf), "%d.%02d", tel.nav1StbyKhz / 1000, (tel.nav1StbyKhz % 1000) / 10);
            snprintf(aBuf, sizeof(aBuf), "%04d", tel.adfKhz);
            if (tel.nav1HasDme && tel.nav1Ident[0]) {
                snprintf(dBuf, sizeof(dBuf), "%.1f %s", tel.nav1DmeNm, tel.nav1Ident);
            } else if (tel.nav1Ident[0]) {
                snprintf(dBuf, sizeof(dBuf), "%s", tel.nav1Ident);
            } else {
                snprintf(dBuf, sizeof(dBuf), "---");
            }
            snprintf(xBuf, sizeof(xBuf), "%04d", tel.xpdrCode);
            pStr(cBuf,  24, 72,  8, 18, rr, rg, rb, 1.0f);
            pStr(csBuf, 146, 72, 8, 18, rr * 0.85f, rg * 0.85f, rb, 1.0f);
            pStr(nBuf,  24, 168, 8, 18, rr, rg, rb, 1.0f);
            pStr(nsBuf, 146, 168, 8, 18, rr * 0.85f, rg * 0.85f, rb, 1.0f);
            pStr(aBuf,  84, 266, 9, 16, rr, rg, rb, 1.0f);
            pStr(dBuf,  36, 334, 8, 16, rr, rg, rb, 1.0f);
            pStr(xBuf,  84, 396, 10, 20, rr, rg, rb, 1.0f);
            if (radioOn && tel.apMaster) {
                pStr("AP", 18, 398, 7, 14, 0.25f, 1.0f, 0.35f, 1.0f);
            }
            // VOR1 (259,1,140,140), VOR2 (259,142,140,140), ADF (259,283,145,145)
            if (g_vcGauges.vor1Dial.srv) {
                drawVcTex(g_vcGauges.vor1Dial, 259.0f, 1.0f, 140.0f, 140.0f, litR, litG, litB, 1.0f);
                if (g_vcGauges.vor1Card.srv) drawVcRotTex(g_vcGauges.vor1Card, 329.0f, 71.0f, 140.0f, 140.0f, 0.5f, 0.5f, -tel.obs1Deg, litR, litG, litB, 1.0f);
                if (g_vcGauges.vor1Needle.srv) drawVcRotTex(g_vcGauges.vor1Needle, 329.0f + tel.nav1Cdi * 20.0f, 71.0f, 64.0f, 4.0f, 0.5f, 0.5f, 90.0f, litR, litG, litB, 1.0f);
                if (tel.nav1HasGs && g_vcGauges.vor1Needle.srv) {
                    drawVcRotTex(g_vcGauges.vor1Needle, 329.0f, 71.0f - tel.nav1Gs * 20.0f, 64.0f, 4.0f, 0.5f, 0.5f, 0.0f, litR, litG, litB, 1.0f);
                }
                if (tel.nav1ToFrom == 1 || tel.nav1ToFrom == 2) {
                    pStr(tel.nav1ToFrom == 1 ? "TO" : "FR", 344.0f, 66.0f, 4.5f, 7.0f, 0.95f, 0.85f, 0.35f, 1.0f);
                }
            }
            if (g_vcGauges.vor2Dial.srv) {
                drawVcTex(g_vcGauges.vor2Dial, 259.0f, 142.0f, 140.0f, 140.0f, litR, litG, litB, 1.0f);
                if (g_vcGauges.vor2Card.srv) drawVcRotTex(g_vcGauges.vor2Card, 329.0f, 212.0f, 140.0f, 140.0f, 0.5f, 0.5f, 0.0f, litR, litG, litB, 1.0f);
                if (g_vcGauges.vor2Needle.srv) drawVcRotTex(g_vcGauges.vor2Needle, 329.0f, 212.0f, 67.0f, 4.0f, 0.5f, 0.5f, 90.0f, litR, litG, litB, 1.0f);
            }
            if (g_vcGauges.adfDial.srv) {
                drawVcTex(g_vcGauges.adfDial, 259.0f, 283.0f, 145.0f, 145.0f, litR, litG, litB, 1.0f);
                if (g_vcGauges.adfCard.srv) drawVcRotTex(g_vcGauges.adfCard, 331.5f, 355.5f, 145.0f, 145.0f, 0.5f, 0.5f, -tel.headingDeg, litR, litG, litB, 1.0f);
                float adfRel = tel.adfValid ? (tel.adfBearingDeg - tel.headingDeg) : (tel.headingBugDeg - tel.headingDeg);
                if (g_vcGauges.adfNeedle.srv) drawVcRotTex(g_vcGauges.adfNeedle, 331.5f, 355.5f, 89.0f, 10.0f, 0.5f, 0.5f, adfRel - 90.0f, litR, litG, litB, 1.0f);
            }
            // Fuel (400,1,107,107), EGT (400,109,107,107), Vac/Amp (405,217,107,107), Oil (405,325,107,107)
            auto drawDualEngine = [&](const FSXGaugeTex& dial, const FSXGaugeTex& needle, float x, float y, float angL, float angR) {
                if (dial.srv) {
                    drawVcTex(dial, x, y, 107.0f, 107.0f, litR, litG, litB, 1.0f);
                    if (needle.srv) {
                        drawVcRotTex(needle, x + 22.0f, y + 53.5f, 24.0f, 7.0f, 0.2f, 0.5f, angL, litR, litG, litB, 1.0f);
                        drawVcRotTex(needle, x + 85.0f, y + 53.5f, 24.0f, 7.0f, 0.2f, 0.5f, angR, litR, litG, litB, 1.0f);
                    }
                }
            };
            drawDualEngine(g_vcGauges.fuelDial, g_vcGauges.egtNeedle, 400.0f,   1.0f, -25.0f, 205.0f);
            drawDualEngine(g_vcGauges.egtDial,  g_vcGauges.egtNeedle, 400.0f, 109.0f, -10.0f + (tel.rpm / 2700.0f) * 30.0f, 190.0f);
            drawDualEngine(g_vcGauges.vacDial,  g_vcGauges.vacNeedle, 405.0f, 217.0f, -15.0f, 180.0f);
            drawDualEngine(g_vcGauges.oilDial,  g_vcGauges.oilNeedle, 405.0f, 325.0f, -20.0f, 195.0f);
            // OMI Lights (0,456,44,24) & Annunciator (0,481,99,25)
            if (g_vcGauges.omiLightsBg.srv)   drawVcTex(g_vcGauges.omiLightsBg,   0.0f, 456.0f, 44.0f, 24.0f, litR, litG, litB, 1.0f);
            if (g_vcGauges.annunciatorBg.srv) drawVcTex(g_vcGauges.annunciatorBg, 0.0f, 481.0f, 99.0f, 25.0f, litR, litG, litB, 1.0f);
            // Whiskey Compass (100,456, 56,39)
            if (g_vcGauges.whiskeyTape.srv && g_vcTex2dVs && g_vcTex2dPs && g_vcTex2dLayout && g_vcTex2dVb && g_vcTexSamp) {
                float hNorm = fmodf(fmodf(tel.headingDeg, 360.0f) + 360.0f, 360.0f) / 360.0f;
                float uWin = 56.0f / 289.0f;
                float u0 = hNorm * (1.0f - uWin);
                float u1 = u0 + uWin;
                VcTex2dVert wq[6] = {
                    {toX(100), toY(456), u0, 0.0f, litR, litG, litB, 1.0f},
                    {toX(156), toY(456), u1, 0.0f, litR, litG, litB, 1.0f},
                    {toX(156), toY(495), u1, 1.0f, litR, litG, litB, 1.0f},
                    {toX(100), toY(456), u0, 0.0f, litR, litG, litB, 1.0f},
                    {toX(156), toY(495), u1, 1.0f, litR, litG, litB, 1.0f},
                    {toX(100), toY(495), u0, 1.0f, litR, litG, litB, 1.0f},
                };
                D3D11_MAPPED_SUBRESOURCE wm = {};
                if (SUCCEEDED(g_ctx->Map(g_vcTex2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &wm))) {
                    memcpy(wm.pData, wq, sizeof(wq));
                    g_ctx->Unmap(g_vcTex2dVb, 0);
                    UINT st = sizeof(VcTex2dVert), off = 0;
                    g_ctx->IASetInputLayout(g_vcTex2dLayout);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vcTex2dVb, &st, &off);
                    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                    g_ctx->VSSetShader(g_vcTex2dVs, nullptr, 0);
                    g_ctx->PSSetShader(g_vcTex2dPs, nullptr, 0);
                    g_ctx->PSSetShaderResources(0, 1, &g_vcGauges.whiskeyTape.srv);
                    g_ctx->PSSetSamplers(0, 1, &g_vcTexSamp);
                    g_ctx->Draw(6, 0);
                    ID3D11ShaderResourceView* nullSrv = nullptr;
                    g_ctx->PSSetShaderResources(0, 1, &nullSrv);
                }
                pLine(toX(128), toY(458), toX(128), toY(493), 0.95f, 0.95f, 0.95f, 0.95f);
            } else {
                pQuad(toX(100), toY(495), toX(156), toY(456), 0.09f, 0.10f, 0.12f, 1.0f);
                char hBuf[8];
                snprintf(hBuf, sizeof(hBuf), "%03d", (static_cast<int>(tel.headingDeg + 0.5f) % 360 + 360) % 360);
                pStr(hBuf, 108, 466, 7, 16, 0.98f, 0.92f, 0.70f, 1.0f);
            }
        } else {
            // [VCockpit02] ($C172s_2): Six-Pack + AP + Tachometer + Flaps
            // (1) Heading Indicator (0,0,163,162) -> center (81.5, 81)
            {
                float cx = 81.5f, cy = 81.0f, rad = 74.0f;
                const FSXGaugeTex& hdgFace = (tel.panelLightsOn && g_vcGauges.hdgBezelNight.srv)
                                                 ? g_vcGauges.hdgBezelNight : g_vcGauges.hdgBezel;
                if (hdgFace.srv && g_vcGauges.hdgCompass.srv) {
                    drawVcTex(hdgFace, 0.0f, 0.0f, 163.0f, 162.0f, litR, litG, litB, 1.0f);
                    float sc = 163.0f / static_cast<float>(hdgFace.w);
                    drawVcRotTex(g_vcGauges.hdgCompass, cx, cy,
                                 static_cast<float>(g_vcGauges.hdgCompass.w) * sc,
                                 static_cast<float>(g_vcGauges.hdgCompass.h) * sc,
                                 0.5f, 0.5f, -tel.headingDeg, litR, litG, litB, 1.0f);
                    if (g_vcGauges.hdgBug.srv) {
                        drawVcRotTex(g_vcGauges.hdgBug, cx, cy,
                                     static_cast<float>(g_vcGauges.hdgBug.w) * sc,
                                     static_cast<float>(g_vcGauges.hdgBug.h) * sc,
                                     0.5f, 0.5f, 0.0f, litR, litG, litB, 1.0f);
                    }
                    float bugR = (tel.headingBugDeg - tel.headingDeg) * (kPi / 180.0f);
                    float bx = sinf(bugR), by = -cosf(bugR), bpx = -by, bpy = bx;
                    pTri(toX(cx + bx * (rad - 18)), toY(cy + by * (rad - 18)),
                         toX(cx + bx * (rad - 6) + bpx * 6), toY(cy + by * (rad - 6) + bpy * 6),
                         toX(cx + bx * (rad - 6) - bpx * 6), toY(cy + by * (rad - 6) - bpy * 6), 1.0f, 0.55f, 0.10f, 1.0f);
                } else {
                    pDial(cx, cy, rad);
                    for (int deg = 0; deg < 360; deg += 10) {
                        float rel = static_cast<float>(deg) - tel.headingDeg;
                        pTick(cx, cy, rel, rad - ((deg % 30 == 0) ? 16 : 9), rad - 4, litR, litG, litB, 0.95f);
                        if (deg % 90 == 0) {
                            const char* c = (deg == 0) ? "N" : (deg == 90 ? "E" : (deg == 180 ? "S" : "W"));
                            float rr = rel * (kPi / 180.0f);
                            pStr(c, cx + sinf(rr) * (rad - 26) - 5, cy - cosf(rr) * (rad - 26) - 6, 9, 13,
                                 (deg == 0) ? 1.0f : litR, (deg == 0) ? 0.35f : litG, (deg == 0) ? 0.25f : litB, 1.0f);
                        }
                    }
                    float bugR = (tel.headingBugDeg - tel.headingDeg) * (kPi / 180.0f);
                    float bx = sinf(bugR), by = -cosf(bugR), bpx = -by, bpy = bx;
                    pTri(toX(cx + bx * (rad - 14)), toY(cy + by * (rad - 14)),
                         toX(cx + bx * (rad - 2) + bpx * 7), toY(cy + by * (rad - 2) + bpy * 7),
                         toX(cx + bx * (rad - 2) - bpx * 7), toY(cy + by * (rad - 2) - bpy * 7), 1.0f, 0.55f, 0.10f, 1.0f);
                    pLine(toX(cx - 18), toY(cy), toX(cx + 18), toY(cy), 1.0f, 0.80f, 0.20f, 1.0f);
                    pLine(toX(cx), toY(cy - 18), toX(cx), toY(cy + 18), 1.0f, 0.80f, 0.20f, 1.0f);
                }
            }
            // (2) Turn Coordinator (164,0,158,158) -> center (243, 79)
            {
                float cx = 243.0f, cy = 79.0f, rad = 72.0f;
                float tilt = tel.bankDeg * 0.7f;
                if (tilt > 25.0f) tilt = 25.0f; if (tilt < -25.0f) tilt = -25.0f;
                const FSXGaugeTex& tcFace = (tel.panelLightsOn && g_vcGauges.turnDialNight.srv)
                                                ? g_vcGauges.turnDialNight : g_vcGauges.turnDial;
                if (tcFace.srv && g_vcGauges.turnPlane.srv) {
                    drawVcTex(tcFace, 164.0f, 0.0f, 158.0f, 158.0f, litR, litG, litB, 1.0f);
                    float sc = 158.0f / static_cast<float>(tcFace.w);
                    drawVcRotTex(g_vcGauges.turnPlane, cx, cy - 6.0f,
                                 static_cast<float>(g_vcGauges.turnPlane.w) * sc,
                                 static_cast<float>(g_vcGauges.turnPlane.h) * sc,
                                 0.5f, 0.5f, tilt, litR, litG, litB, 1.0f);
                    float ballX = cx + tel.rudder * 18.0f - tel.aileron * 8.0f;
                    if (ballX < cx - 22.0f) ballX = cx - 22.0f; if (ballX > cx + 22.0f) ballX = cx + 22.0f;
                    pCircle(ballX, cy + 33.0f, 5.0f, 0.08f, 0.08f, 0.10f, 1.0f, 12);
                } else {
                    pDial(cx, cy, rad);
                    pTick(cx, cy, -90, rad - 15, rad - 4, litR, litG, litB, 0.95f);
                    pTick(cx, cy, -70, rad - 15, rad - 4, litR, litG, litB, 0.95f);
                    pTick(cx, cy,  90, rad - 15, rad - 4, litR, litG, litB, 0.95f);
                    pTick(cx, cy,  70, rad - 15, rad - 4, litR, litG, litB, 0.95f);
                    float tr = tilt * (kPi / 180.0f), ct = cosf(tr), st_ = sinf(tr);
                    pLine(toX(cx - 36 * ct), toY(cy - 6 - 36 * st_), toX(cx + 36 * ct), toY(cy - 6 + 36 * st_), 1, 1, 1, 1);
                    pQuad(toX(cx - 28), toY(cy + 40), toX(cx + 28), toY(cy + 26), 0.78f, 0.82f, 0.85f, 1.0f);
                    float ballX = cx + tel.rudder * 18.0f - tel.aileron * 8.0f;
                    if (ballX < cx - 22.0f) ballX = cx - 22.0f; if (ballX > cx + 22.0f) ballX = cx + 22.0f;
                    pCircle(ballX, cy + 33.0f, 5.5f, 0.08f, 0.08f, 0.10f, 1.0f, 12);
                }
            }
            // (3) Attitude Indicator (323,0,158,158) -> center (402, 79)
            {
                float cx = 402.0f, cy = 79.0f, rad = 72.0f;
                float bankRad = -tel.bankDeg * (kPi / 180.0f);
                float cosB = cosf(bankRad), sinB = sinf(bankRad);
                float pitchPx = tel.pitchDeg * 1.6f;
                if (pitchPx > 34.0f) pitchPx = 34.0f; if (pitchPx < -34.0f) pitchPx = -34.0f;
                const FSXGaugeTex& attBezel = g_vcGauges.bellAttBezel.srv ? g_vcGauges.bellAttBezel : g_vcGauges.attitudeBezel;
                const FSXGaugeTex& attCard  = g_vcGauges.bellAttCard.srv  ? g_vcGauges.bellAttCard  : g_vcGauges.attitudeCard;
                if (attBezel.srv && attCard.srv && g_vcTex2dVs && g_vcTex2dPs && g_vcTex2dLayout && g_vcTexSamp) {
                    // Draw circularly-cropped sky/ground horizon card inside bezel window
                    const float rWin = 68.0f;
                    const float cardSpan = 160.0f;
                    float bankRot = tel.bankDeg * (kPi / 180.0f);
                    float csB = cosf(bankRot), snB = sinf(bankRot);
                    std::vector<VcTex2dVert> fan;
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
                    fbd.ByteWidth = static_cast<UINT>(fan.size() * sizeof(VcTex2dVert));
                    fbd.Usage = D3D11_USAGE_IMMUTABLE;
                    fbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                    D3D11_SUBRESOURCE_DATA fsd = { fan.data(), 0, 0 };
                    ID3D11Buffer* fanVb = nullptr;
                    if (SUCCEEDED(g_dev->CreateBuffer(&fbd, &fsd, &fanVb)) && fanVb) {
                        UINT st = sizeof(VcTex2dVert), off = 0;
                        g_ctx->IASetInputLayout(g_vcTex2dLayout);
                        g_ctx->IASetVertexBuffers(0, 1, &fanVb, &st, &off);
                        g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                        g_ctx->VSSetShader(g_vcTex2dVs, nullptr, 0);
                        g_ctx->PSSetShader(g_vcTex2dPs, nullptr, 0);
                        g_ctx->PSSetShaderResources(0, 1, &attCard.srv);
                        g_ctx->PSSetSamplers(0, 1, &g_vcTexSamp);
                        g_ctx->Draw(static_cast<UINT>(fan.size()), 0);
                        ID3D11ShaderResourceView* nullSrv = nullptr;
                        g_ctx->PSSetShaderResources(0, 1, &nullSrv);
                        fanVb->Release();
                    }
                    drawVcTex(attBezel, 323.0f, 0.0f, 158.0f, 158.0f, litR, litG, litB, 1.0f);
                    if (g_vcGauges.bellAttOverlay.srv) {
                        drawVcRotTex(g_vcGauges.bellAttOverlay, cx, cy, 158.0f, 158.0f, 0.5f, 0.5f, -tel.bankDeg, litR, litG, litB, 1.0f);
                    }
                    if (g_vcGauges.attitudePlane.srv) {
                        drawVcTex(g_vcGauges.attitudePlane, cx - 36.5f, cy - 12.0f, 73.0f, 43.0f, litR, litG, litB, 1.0f);
                    } else {
                        pLine(toX(cx - 28), toY(cy), toX(cx - 8), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                        pLine(toX(cx - 8), toY(cy), toX(cx), toY(cy + 7), 1.0f, 0.65f, 0.10f, 1.0f);
                        pLine(toX(cx), toY(cy + 7), toX(cx + 8), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                        pLine(toX(cx + 8), toY(cy), toX(cx + 28), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                    }
                } else {
                    pDial(cx, cy, rad);
                    float rIn = rad - 5.0f;
                    for (int i = 0; i < 32; ++i) {
                        float a0 = (static_cast<float>(i) / 32) * 2.0f * kPi;
                        float a1 = (static_cast<float>(i + 1) / 32) * 2.0f * kPi;
                        float amid = 0.5f * (a0 + a1);
                        float dy = (cosf(amid) * rIn * 0.6f) * sinB + (sinf(amid) * rIn * 0.6f) * cosB;
                        bool gnd = (dy > pitchPx);
                        pTri(toX(cx), toY(cy), toX(cx + cosf(a0) * rIn), toY(cy + sinf(a0) * rIn),
                             toX(cx + cosf(a1) * rIn), toY(cy + sinf(a1) * rIn),
                             gnd ? 0.44f : 0.16f, gnd ? 0.27f : 0.46f, gnd ? 0.14f : 0.78f, 1.0f);
                    }
                    float hLen = sqrtf((rIn * rIn > pitchPx * pitchPx) ? (rIn * rIn - pitchPx * pitchPx) : 0.0f);
                    if (hLen > 3.0f) {
                        pLine(toX(cx - hLen * cosB - pitchPx * sinB), toY(cy - hLen * sinB + pitchPx * cosB),
                              toX(cx + hLen * cosB - pitchPx * sinB), toY(cy + hLen * sinB + pitchPx * cosB), 1, 1, 1, 1);
                    }
                    pLine(toX(cx - 28), toY(cy), toX(cx - 8), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                    pLine(toX(cx - 8), toY(cy), toX(cx), toY(cy + 7), 1.0f, 0.65f, 0.10f, 1.0f);
                    pLine(toX(cx), toY(cy + 7), toX(cx + 8), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                    pLine(toX(cx + 8), toY(cy), toX(cx + 28), toY(cy), 1.0f, 0.65f, 0.10f, 1.0f);
                }
            }
            // (4) Altimeter (0,163,158,156) -> center (79, 241)
            {
                float cx = 79.0f, cy = 241.0f, rad = 72.0f;
                float altFt = tel.altMeters * 3.28084f + (tel.kollsmanHpa - 1013.25f) * 28.0f;
                if (altFt < 0.0f) altFt = 0.0f;
                float deg10k = fmodf(altFt, 100000.0f) / 100000.0f * 360.0f;
                float deg1k  = fmodf(altFt, 10000.0f)  / 10000.0f  * 360.0f;
                float deg100 = fmodf(altFt, 1000.0f)   / 1000.0f   * 360.0f;
                const FSXGaugeTex& altFace = (tel.panelLightsOn && g_vcGauges.altimeterDialNight.srv)
                                                 ? g_vcGauges.altimeterDialNight : g_vcGauges.altimeterDial;
                if (altFace.srv && g_vcGauges.altNeedle100.srv) {
                    drawVcTex(altFace, 0.0f, 163.0f, 158.0f, 156.0f, litR, litG, litB, 1.0f);
                    if (g_vcGauges.altNeedle10k.srv) {
                        float sc = 158.0f / static_cast<float>(altFace.w);
                        drawVcRotTex(g_vcGauges.altNeedle10k, cx, cy,
                                     static_cast<float>(g_vcGauges.altNeedle10k.w) * sc,
                                     static_cast<float>(g_vcGauges.altNeedle10k.h) * sc,
                                     0.5f, 0.5f, deg10k, litR, litG, litB, 1.0f);
                    }
                    if (g_vcGauges.altNeedle1k.srv) drawVcNeedle(g_vcGauges.altNeedle1k, altFace, cx, cy, 158.0f, deg1k);
                    drawVcNeedle(g_vcGauges.altNeedle100, altFace, cx, cy, 158.0f, deg100);
                } else {
                    pDial(cx, cy, rad);
                    for (int i = 0; i < 50; ++i) pTick(cx, cy, i * 7.2f, rad - ((i % 5 == 0) ? 16 : 9), rad - 4, litR, litG, litB, 0.95f);
                    pNeedle(cx, cy, deg10k, rad - 6, 10, 2.0f, 0.85f, 0.85f, 0.90f, 1.0f);
                    pNeedle(cx, cy, deg1k,  rad - 28, 10, 5.0f, 0.96f, 0.96f, 0.96f, 1.0f);
                    pNeedle(cx, cy, deg100, rad - 10, 14, 3.0f, 1.00f, 1.00f, 1.00f, 1.0f);
                }
            }
            // (5) Airspeed (164,159,155,155) -> center (241.5, 236.5)
            {
                float cx = 241.5f, cy = 236.5f, rad = 71.0f;
                auto iasToDeg = [](float kts) -> float {
                    if (kts <= 0.0f) return 0.0f;
                    if (kts < 40.0f) return kts * 0.75f;
                    float d = 30.0f + (kts - 40.0f) * (290.0f / 160.0f);
                    return (d > 335.0f) ? 335.0f : d;
                };
                if (g_vcGauges.airspeedDial.srv && g_vcGauges.airspeedNeedle.srv) {
                    drawVcTex(g_vcGauges.airspeedDial, 164.0f, 159.0f, 155.0f, 155.0f, litR, litG, litB, 1.0f);
                    drawVcNeedle(g_vcGauges.airspeedNeedle, g_vcGauges.airspeedDial, cx, cy, 155.0f, iasToDeg(tel.airspeedKts));
                } else {
                    pDial(cx, cy, rad);
                    pArc(cx, cy, rad - 13, rad - 8, iasToDeg(40), iasToDeg(85), 0.92f, 0.94f, 0.96f, 0.95f, 10);
                    pArc(cx, cy, rad - 9, rad - 4, iasToDeg(45), iasToDeg(128), 0.18f, 0.78f, 0.28f, 0.95f, 16);
                    pArc(cx, cy, rad - 9, rad - 4, iasToDeg(128), iasToDeg(163), 0.95f, 0.82f, 0.15f, 0.95f, 10);
                    pArc(cx, cy, rad - 12, rad - 4, iasToDeg(163), iasToDeg(166), 0.95f, 0.18f, 0.15f, 1.0f, 4);
                    for (int k = 40; k <= 200; k += 10) pTick(cx, cy, iasToDeg(static_cast<float>(k)), rad - ((k % 20 == 0) ? 18 : 11), rad - 4, litR, litG, litB, 0.95f);
                    pNeedle(cx, cy, iasToDeg(tel.airspeedKts), rad - 10, 14, 3.2f, 1, 1, 1, 1);
                }
            }
            // (6) Vertical Speed (323,159,156,157) -> center (401, 237.5)
            {
                float cx = 401.0f, cy = 237.5f, rad = 71.0f;
                auto vsiToDeg = [](float fpm) -> float {
                    float c = fpm; if (c > 2000.0f) c = 2000.0f; if (c < -2000.0f) c = -2000.0f;
                    return -90.0f + (c / 2000.0f) * 165.0f;
                };
                const FSXGaugeTex& vsiFace = (tel.panelLightsOn && g_vcGauges.vsiDialNight.srv)
                                                 ? g_vcGauges.vsiDialNight : g_vcGauges.vsiDial;
                if (vsiFace.srv && g_vcGauges.vsiNeedle.srv) {
                    drawVcTex(vsiFace, 323.0f, 159.0f, 156.0f, 157.0f, litR, litG, litB, 1.0f);
                    drawVcNeedle(g_vcGauges.vsiNeedle, vsiFace, cx, cy, 156.0f, vsiToDeg(tel.verticalSpeedFpm));
                } else {
                    pDial(cx, cy, rad);
                    for (int f = -2000; f <= 2000; f += 250) pTick(cx, cy, vsiToDeg(static_cast<float>(f)), rad - ((f % 500 == 0) ? 16 : 9), rad - 4, litR, litG, litB, 0.95f);
                    pNeedle(cx, cy, vsiToDeg(tel.verticalSpeedFpm), rad - 10, 14, 3.0f, 1, 1, 1, 1);
                }
            }
            // (7) Tachometer (260,318,143,143) -> center (331.5, 389.5)
            {
                float cx = 331.5f, cy = 389.5f, rad = 66.0f;
                auto rpmToDeg = [](float rpm) -> float {
                    float c = rpm; if (c < 0.0f) c = 0.0f; if (c > 3500.0f) c = 3500.0f;
                    return -135.0f + (c / 3500.0f) * 270.0f;
                };
                if (g_vcGauges.tachDial.srv && g_vcGauges.tachNeedle.srv) {
                    drawVcTex(g_vcGauges.tachDial, 260.0f, 318.0f, 143.0f, 143.0f, litR, litG, litB, 1.0f);
                    drawVcNeedle(g_vcGauges.tachNeedle, g_vcGauges.tachDial, cx, cy, 143.0f, rpmToDeg(tel.rpm));
                } else {
                    pDial(cx, cy, rad);
                    pArc(cx, cy, rad - 10, rad - 4, rpmToDeg(2100), rpmToDeg(2700), 0.18f, 0.78f, 0.28f, 0.95f, 10);
                    pArc(cx, cy, rad - 12, rad - 4, rpmToDeg(2700), rpmToDeg(2760), 0.95f, 0.18f, 0.15f, 1.0f, 4);
                    for (int r = 0; r <= 3500; r += 500) pTick(cx, cy, rpmToDeg(static_cast<float>(r)), rad - 16, rad - 4, litR, litG, litB, 0.95f);
                    pNeedle(cx, cy, rpmToDeg(tel.rpm), rad - 10, 12, 3.0f, 1, 1, 1, 1);
                }
            }
            // (8) Bendix-King AP (0,321,258,77)
            {
                bool radioOn = (tel.masterBat != 0) && (tel.avionicsOn != 0);
                if (g_vcGauges.bkAp.srv) {
                    drawVcTex(g_vcGauges.bkAp, 0.0f, 321.0f, 258.0f, 77.0f, litR, litG, litB, 1.0f);
                } else {
                    pQuad(toX(2), toY(396), toX(256), toY(323), 0.08f, 0.08f, 0.09f, 1.0f);
                }
                char aBuf[8];
                snprintf(aBuf, sizeof(aBuf), "%03d", (static_cast<int>(tel.headingBugDeg + 0.5f) % 360 + 360) % 360);
                pStr(aBuf, 110, 344, 10, 20, radioOn ? 1.0f : 0.22f, radioOn ? 0.45f : 0.14f, radioOn ? 0.12f : 0.10f, 1.0f);
            }
            // (9) Flaps (88,400,78,105) & (10) Clock (0,400,86,86)
            if (g_vcGauges.clockDial.srv) {
                drawVcTex(g_vcGauges.clockDial, 0.0f, 400.0f, 86.0f, 86.0f, litR, litG, litB, 1.0f);
                pStr("15:00", 19, 438, 6, 11, 0.96f, 0.20f, 0.14f, 1.0f);
            }
            {
                if (g_vcGauges.flapsBg.srv) {
                    drawVcTex(g_vcGauges.flapsBg, 88.0f, 400.0f, 78.0f, 105.0f, litR, litG, litB, 1.0f);
                } else {
                    pQuad(toX(92), toY(500), toX(160), toY(405), 0.10f, 0.10f, 0.12f, 1.0f);
                    pQuad(toX(104), toY(492), toX(120), toY(414), 0.22f, 0.22f, 0.25f, 1.0f);
                }
                float barY = 416.0f + tel.flaps * 60.0f;
                pQuad(toX(102), toY(barY + 14), toX(122), toY(barY), 0.95f, 0.95f, 0.95f, 1.0f);
            }
        }

        g_ctx->IASetInputLayout(g_vc2dLayout);
        g_ctx->VSSetShader(g_vc2dVs, nullptr, 0);
        g_ctx->PSSetShader(g_vc2dPs, nullptr, 0);
        UINT stride2d = sizeof(Vc2dVert), off2d = 0;

        if (!tris.empty()) {
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, tris.data(), tris.size() * sizeof(Vc2dVert));
                g_ctx->Unmap(g_vc2dVb, 0);
                g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                g_ctx->Draw(static_cast<UINT>(tris.size()), 0);
            }
        }
        if (!lines.empty()) {
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, lines.data(), lines.size() * sizeof(Vc2dVert));
                g_ctx->Unmap(g_vc2dVb, 0);
                g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                g_ctx->Draw(static_cast<UINT>(lines.size()), 0);
            }
        }
    };

    auto renderKingAirSheet = [&](ID3D11RenderTargetView* rtv, int sheetIdx) {
        if (!rtv) return;
        const float dim = (sheetIdx <= 2) ? 512.0f : 256.0f;
        const float clearCol[4] = {0.03f, 0.03f, 0.04f, 1.0f};
        g_ctx->OMSetRenderTargets(1, &rtv, nullptr);
        g_ctx->ClearRenderTargetView(rtv, clearCol);
        D3D11_VIEWPORT vp = {0.0f, 0.0f, 512.0f, 512.0f, 0.0f, 1.0f};
        g_ctx->RSSetViewports(1, &vp);
        g_ctx->RSSetState(g_rsApBg ? g_rsApBg : g_rsSolid);
        g_ctx->OMSetDepthStencilState(g_dsHud, 0);
        if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);

        std::vector<Vc2dVert> tris, lines;
        tris.reserve(4096);
        lines.reserve(4096);
        auto kx = [&](float px) -> float { return (px / dim) * 2.0f - 1.0f; };
        auto ky = [&](float py) -> float { return 1.0f - (py / dim) * 2.0f; };
        auto kTri = [&](float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
            if (tris.size() + 3 > 16384) return;
            tris.push_back({x0, y0, r, g, b, a});
            tris.push_back({x1, y1, r, g, b, a});
            tris.push_back({x2, y2, r, g, b, a});
        };
        auto kQuad = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
            kTri(kx(x0), ky(y0), kx(x1), ky(y0), kx(x1), ky(y1), r, g, b, a);
            kTri(kx(x0), ky(y0), kx(x1), ky(y1), kx(x0), ky(y1), r, g, b, a);
        };
        auto kLine = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
            if (lines.size() + 2 > 16384) return;
            lines.push_back({kx(x0), ky(y0), r, g, b, a});
            lines.push_back({kx(x1), ky(y1), r, g, b, a});
        };
        auto kCircle = [&](float cx, float cy, float rad, float r, float g, float b, float a, int segs = 28) {
            for (int i = 0; i < segs; ++i) {
                float a0 = (static_cast<float>(i) / segs) * 2.0f * kPi;
                float a1 = (static_cast<float>(i + 1) / segs) * 2.0f * kPi;
                kTri(kx(cx), ky(cy), kx(cx + cosf(a0) * rad), ky(cy + sinf(a0) * rad),
                     kx(cx + cosf(a1) * rad), ky(cy + sinf(a1) * rad), r, g, b, a);
            }
        };
        auto kDial = [&](float x, float y, float w, float h, float norm01, float ar, float ag, float ab) {
            float cx = x + w * 0.5f, cy = y + h * 0.5f, rad = (std::min)(w, h) * 0.46f;
            kCircle(cx, cy, rad * 1.04f, 0.14f, 0.15f, 0.17f, 1.0f, 24);
            kCircle(cx, cy, rad * 0.94f, 0.05f, 0.05f, 0.07f, 1.0f, 24);
            // Green normal arc + ticks
            for (int i = 0; i <= 10; ++i) {
                float ang = (135.0f + static_cast<float>(i) * 27.0f) * (kPi / 180.0f);
                float r0 = rad * ((i % 2 == 0) ? 0.72f : 0.80f), r1 = rad * 0.90f;
                float tr = (i >= 8) ? 0.95f : ar, tg = (i >= 8) ? 0.25f : ag, tb = (i >= 8) ? 0.20f : ab;
                kLine(cx + cosf(ang) * r0, cy + sinf(ang) * r0, cx + cosf(ang) * r1, cy + sinf(ang) * r1, tr, tg, tb, 1.0f);
            }
            float cl = (norm01 < 0.0f) ? 0.0f : (norm01 > 1.0f ? 1.0f : norm01);
            float nAng = (135.0f + cl * 270.0f) * (kPi / 180.0f);
            kLine(cx, cy, cx + cosf(nAng) * rad * 0.78f, cy + sinf(nAng) * rad * 0.78f, 0.96f, 0.96f, 0.92f, 1.0f);
            kCircle(cx, cy, rad * 0.11f, 0.35f, 0.36f, 0.38f, 1.0f, 12);
        };
        auto drawKaTex = [&](ID3D11ShaderResourceView* srv, float x, float y, float w, float h, float rotDeg = 0.0f) {
            if (!srv || !g_vcTex2dVs || !g_vcTex2dPs || !g_vcTex2dLayout || !g_vcTex2dVb || !g_vcTexSamp) return;
            float cx = x + w * 0.5f, cy = y + h * 0.5f;
            float rad = rotDeg * (kPi / 180.0f), cs = cosf(rad), sn = sinf(rad);
            float x0 = -w * 0.5f, x1 = w * 0.5f, y0 = -h * 0.5f, y1 = h * 0.5f;
            auto rx = [&](float lx, float ly) { return kx(cx + lx * cs - ly * sn); };
            auto ry = [&](float lx, float ly) { return ky(cy + lx * sn + ly * cs); };
            VcTex2dVert q[6] = {
                {rx(x0, y0), ry(x0, y0), 0.0f, 0.0f, litR, litG, litB, 1.0f},
                {rx(x1, y0), ry(x1, y0), 1.0f, 0.0f, litR, litG, litB, 1.0f},
                {rx(x1, y1), ry(x1, y1), 1.0f, 1.0f, litR, litG, litB, 1.0f},
                {rx(x0, y0), ry(x0, y0), 0.0f, 0.0f, litR, litG, litB, 1.0f},
                {rx(x1, y1), ry(x1, y1), 1.0f, 1.0f, litR, litG, litB, 1.0f},
                {rx(x0, y1), ry(x0, y1), 0.0f, 1.0f, litR, litG, litB, 1.0f},
            };
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vcTex2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, q, sizeof(q));
                g_ctx->Unmap(g_vcTex2dVb, 0);
                UINT st = sizeof(VcTex2dVert), off = 0;
                g_ctx->IASetInputLayout(g_vcTex2dLayout);
                g_ctx->IASetVertexBuffers(0, 1, &g_vcTex2dVb, &st, &off);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                g_ctx->VSSetShader(g_vcTex2dVs, nullptr, 0);
                g_ctx->PSSetShader(g_vcTex2dPs, nullptr, 0);
                g_ctx->PSSetShaderResources(0, 1, &srv);
                g_ctx->PSSetSamplers(0, 1, &g_vcTexSamp);
                g_ctx->Draw(6, 0);
                ID3D11ShaderResourceView* nullSrv = nullptr;
                g_ctx->PSSetShaderResources(0, 1, &nullSrv);
            }
        };

        if (sheetIdx == 1) {
            // [VCockpit01] ($KINGAIR_1, 512x512)
            float engNorm = (tel.rpm / 2700.0f);
            float thrNorm = tel.throttle;
            kDial(0,   0, 74, 74, 0.35f + 0.45f * thrNorm, 0.25f, 0.85f, 0.35f); // ITT1
            kDial(79,  0, 74, 74, 0.35f + 0.45f * thrNorm, 0.25f, 0.85f, 0.35f); // ITT2
            kDial(0,  74, 74, 74, 0.15f + 0.70f * thrNorm, 0.25f, 0.85f, 0.35f); // Torque1
            kDial(79, 74, 74, 74, 0.15f + 0.70f * thrNorm, 0.25f, 0.85f, 0.35f); // Torque2
            kDial(0, 148, 74, 74, 0.55f + 0.35f * thrNorm, 0.25f, 0.85f, 0.35f); // PropRPM1
            kDial(79,148, 74, 74, 0.55f + 0.35f * thrNorm, 0.25f, 0.85f, 0.35f); // PropRPM2
            kDial(0, 222, 74, 74, engNorm, 0.25f, 0.85f, 0.35f);                 // RPM1
            kDial(79,222, 74, 74, engNorm, 0.25f, 0.85f, 0.35f);                 // RPM2
            kDial(0, 296, 74, 74, 0.20f + 0.60f * thrNorm, 0.25f, 0.85f, 0.35f); // FuelFlow1
            kDial(79,296, 74, 74, 0.20f + 0.60f * thrNorm, 0.25f, 0.85f, 0.35f); // FuelFlow2
            kDial(0, 371, 74, 74, 0.55f, 0.25f, 0.85f, 0.35f);                   // Oil PT1
            kDial(79,371, 74, 74, 0.55f, 0.25f, 0.85f, 0.35f);                   // Oil PT2
            kQuad(2, 447, 125, 512, 0.08f, 0.10f, 0.12f, 1.0f);                  // Altimeter selector
            kQuad(131, 481, 305, 509, 0.08f, 0.09f, 0.10f, 1.0f);                // Autofeather light
            // Center flight instruments (face + card/needle)
            drawKaTex(g_vcGauges.vsiDial.srv,       158,   0, 154, 154);                                  // VSI
            if (g_vcGauges.vsiNeedle.srv) {
                float vsDeg = (std::max)(-170.0f, (std::min)(170.0f, tel.verticalSpeedFpm * 0.085f));
                drawKaTex(g_vcGauges.vsiNeedle.srv, 195,  69,  80,  16, vsDeg + 180.0f);
            }
            drawKaTex(g_vcGauges.vor1Dial.srv,      157, 156, 157, 160);                                  // RMI
            if (g_vcGauges.vor1Card.srv) {
                drawKaTex(g_vcGauges.vor1Card.srv,  169, 168, 133, 136, -tel.headingDeg);
            }
            drawKaTex(g_vcGauges.altimeterDial.srv, 154, 317, 157, 160);                                  // Altimeter
            if (g_vcGauges.altNeedle1k.srv) {
                float altFt = tel.altMeters * 3.28084f;
                drawKaTex(g_vcGauges.altNeedle1k.srv, 195, 389, 75, 16, fmodf(altFt, 1000.0f) * 0.36f - 90.0f);
            }
            // Right primary instruments (bezel FIRST, then live card/compass/horizon ON TOP)
            drawKaTex(g_vcGauges.attitudeBezel.srv, 317,   0, 196, 183);                                  // Attitude bezel
            {
                const FSXGaugeTex& attCard = g_vcGauges.bellAttCard.srv ? g_vcGauges.bellAttCard : g_vcGauges.attitudeCard;
                if (attCard.srv) {
                    drawKaTex(attCard.srv, 341, 20, 148, 143, tel.bankDeg);                               // Live horizon card
                } else {
                    kCircle(415, 91, 66, 0.16f, 0.44f, 0.78f, 1.0f, 24);
                }
                // Orange miniature aircraft symbol
                kLine(375, 91, 400, 91, 1.0f, 0.62f, 0.12f, 1.0f);
                kLine(430, 91, 455, 91, 1.0f, 0.62f, 0.12f, 1.0f);
                kCircle(415, 91, 4.0f, 1.0f, 0.62f, 0.12f, 1.0f, 10);
            }
            drawKaTex(g_vcGauges.hdgBezel.srv,      317, 184, 196, 183);                                  // HSI bezel
            if (g_vcGauges.hdgCompass.srv) {
                drawKaTex(g_vcGauges.hdgCompass.srv,   336, 201, 158, 150, -tel.headingDeg);              // Live HSI compass card
                kLine(415, 201, 415, 221, 1.0f, 0.80f, 0.18f, 1.0f);                                      // Lubber line
                kLine(400, 275, 430, 275, 1.0f, 0.80f, 0.18f, 1.0f);
                kLine(415, 260, 415, 290, 1.0f, 0.80f, 0.18f, 1.0f);
            }
            drawKaTex(g_vcGauges.airspeedDial.srv,  367, 369, 144, 144);                                  // Airspeed
            if (g_vcGauges.airspeedNeedle.srv) {
                float asiDeg = (std::max)(0.0f, (std::min)(300.0f, tel.airspeedKts * 1.35f)) - 90.0f;
                drawKaTex(g_vcGauges.airspeedNeedle.srv, 405, 434, 68, 14, asiDeg);
            }
            // Gear 3-green indicator lights
            kQuad(323, 385, 351, 413, 0.06f, 0.07f, 0.08f, 1.0f);
            float gr = g_sysGearPos > 0.9f ? 0.18f : 0.95f;
            float gg = g_sysGearPos > 0.9f ? 0.95f : 0.20f;
            kCircle(337, 391, 4.0f, gr, gg, 0.18f, 1.0f, 12);
            kCircle(330, 404, 4.0f, gr, gg, 0.18f, 1.0f, 12);
            kCircle(344, 404, 4.0f, gr, gg, 0.18f, 1.0f, 12);
            // Master Warning / Caution / OMI
            kQuad(314, 452, 360, 482, tel.isStalling ? 0.95f : 0.30f, 0.08f, 0.06f, 1.0f);
            kQuad(314, 482, 360, 512, tel.masterBat ? 0.28f : 0.90f, tel.masterBat ? 0.22f : 0.68f, 0.06f, 1.0f);
            kQuad(320, 369, 358, 382, 0.08f, 0.09f, 0.10f, 1.0f);
        } else if (sheetIdx == 2) {
            // [VCockpit02] ($KINGAIR_2, 512x512)
            if (g_kaDecalsSrv) drawKaTex(g_kaDecalsSrv, 0, 0, 512, 512);
            // Radio stack (2 columns x 3 rows)
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 2; ++c) {
                    float rx = 310.0f + c * 100.0f, ry = r * 110.0f;
                    kQuad(rx + 2, ry + 2, rx + 98, ry + 108, 0.08f, 0.09f, 0.11f, 1.0f);
                    kQuad(rx + 10, ry + 14, rx + 90, ry + 34, 0.05f, 0.03f, 0.02f, 1.0f);
                    kQuad(rx + 14, ry + 18, rx + 86, ry + 30, 0.95f, 0.42f, 0.12f, 0.85f);
                    kCircle(rx + 50, ry + 72, 16.0f, 0.20f, 0.21f, 0.23f, 1.0f, 16);
                }
            }
            // DME
            kQuad(366, 333, 510, 409, 0.07f, 0.08f, 0.10f, 1.0f);
            kQuad(376, 345, 500, 375, 0.95f, 0.45f, 0.10f, 0.80f);
            // Fuel Quantity Right/Left
            kDial(96, 0, 107, 94, 0.72f, 0.25f, 0.85f, 0.35f);
            kDial(202, 0, 107, 94, 0.72f, 0.25f, 0.85f, 0.35f);
            // Turn coordinator & Clock
            drawKaTex(g_vcGauges.turnDial.srv, 349, 415, 97, 97);
            kDial(1, 1, 90, 93, 0.25f, 0.75f, 0.75f, 0.78f);
        } else if (sheetIdx == 3) {
            // [VCockpit03] ($KINGAIR_3, 256x256): Trims + Magnetic Compass
            kQuad(177, 0, 256, 186, 0.10f, 0.11f, 0.13f, 1.0f);
            kQuad(206, 20, 226, 166, 0.03f, 0.03f, 0.04f, 1.0f);
            kQuad(192, 85, 240, 102, 0.65f, 0.65f, 0.68f, 1.0f);
            kDial(0, 139, 107, 117, 0.50f, 0.75f, 0.75f, 0.78f);
            kDial(134, 188, 122, 68, 0.50f, 0.75f, 0.75f, 0.78f);
            kDial(0, 0, 138, 138, fmodf(tel.headingDeg, 360.0f) / 360.0f, 0.85f, 0.85f, 0.88f);
        } else {
            // [VCockpit04] ($KINGAIR_4, 256x256): Autopilot + N-number plaque
            kQuad(0, 0, 146, 35, 0.07f, 0.08f, 0.10f, 1.0f);
            for (int b = 0; b < 5; ++b) {
                kQuad(10 + b * 26.0f, 10, 30 + b * 26.0f, 25, (b == 0 && tel.apMaster) ? 0.18f : 0.25f,
                      (b == 0 && tel.apMaster) ? 0.90f : 0.28f, 0.20f, 1.0f);
            }
            kQuad(0, 40, 90, 65, 0.78f, 0.79f, 0.82f, 1.0f);
        }

        // Flush King Air vector overlay on top of dial textures
        g_ctx->IASetInputLayout(g_vc2dLayout);
        g_ctx->VSSetShader(g_vc2dVs, nullptr, 0);
        g_ctx->PSSetShader(g_vc2dPs, nullptr, 0);
        UINT stride2d = sizeof(Vc2dVert), off2d = 0;
        if (!tris.empty()) {
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, tris.data(), tris.size() * sizeof(Vc2dVert));
                g_ctx->Unmap(g_vc2dVb, 0);
                g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                g_ctx->Draw(static_cast<UINT>(tris.size()), 0);
            }
        }
        if (!lines.empty()) {
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, lines.data(), lines.size() * sizeof(Vc2dVert));
                g_ctx->Unmap(g_vc2dVb, 0);
                g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                g_ctx->Draw(static_cast<UINT>(lines.size()), 0);
            }
        }
    };

    auto renderB737Sheet = [&](ID3D11RenderTargetView* rtv) {
        if (!rtv) return;
        const float W = 1024.0f, H = 1024.0f;
        const float bg[4] = {0.09f, 0.10f, 0.12f, 1.0f};
        g_ctx->OMSetRenderTargets(1, &rtv, nullptr);
        g_ctx->ClearRenderTargetView(rtv, bg);
        D3D11_VIEWPORT vp = {0.0f, 0.0f, W, H, 0.0f, 1.0f};
        g_ctx->RSSetViewports(1, &vp);
        g_ctx->RSSetState(g_rsSolid);
        g_ctx->OMSetDepthStencilState(g_dsHud, 0);
        g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);

        std::vector<Vc2dVert> tris, lines;
        tris.reserve(8192);
        lines.reserve(4096);
        auto bX = [&](float x) { return (x / W) * 2.0f - 1.0f; };
        auto bY = [&](float y) { return 1.0f - (y / H) * 2.0f; };
        auto bQuad = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a = 1.0f) {
            float l = bX(x0), rt = bX(x1), t = bY(y0), bt = bY(y1);
            tris.push_back({l, t, r, g, b, a}); tris.push_back({rt, t, r, g, b, a}); tris.push_back({rt, bt, r, g, b, a});
            tris.push_back({l, t, r, g, b, a}); tris.push_back({rt, bt, r, g, b, a}); tris.push_back({l, bt, r, g, b, a});
        };
        auto bLine = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a = 1.0f) {
            lines.push_back({bX(x0), bY(y0), r, g, b, a});
            lines.push_back({bX(x1), bY(y1), r, g, b, a});
        };
        auto bRect = [&](float x0, float y0, float x1, float y1, float r, float g, float b, float a = 1.0f) {
            bLine(x0, y0, x1, y0, r, g, b, a); bLine(x1, y0, x1, y1, r, g, b, a);
            bLine(x1, y1, x0, y1, r, g, b, a); bLine(x0, y1, x0, y0, r, g, b, a);
        };
        auto bArc = [&](float cx, float cy, float rad, float a0, float a1, int segs, float r, float g, float b) {
            for (int i = 0; i < segs; ++i) {
                float t0 = a0 + (a1 - a0) * (float)i / segs;
                float t1 = a0 + (a1 - a0) * (float)(i + 1) / segs;
                bLine(cx + sinf(t0) * rad, cy - cosf(t0) * rad, cx + sinf(t1) * rad, cy - cosf(t1) * rad, r, g, b);
            }
        };
        auto bCircle = [&](float cx, float cy, float rad, float r, float g, float b) {
            bArc(cx, cy, rad, 0.0f, 6.2831853f, 24, r, g, b);
        };
        auto bSegDigit = [&](float x, float y, float w, float h, int d, float r, float g, float b) {
            static const uint8_t kSeg[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
            if (d < 0 || d > 9) return;
            uint8_t m = kSeg[d];
            float t = (w < h ? w : h) * 0.22f; if (t < 1.5f) t = 1.5f;
            float ym = y + h * 0.5f;
            if (m & 0x01) bQuad(x + t * 0.5f, y, x + w - t * 0.5f, y + t, r, g, b);
            if (m & 0x02) bQuad(x + w - t, y + t * 0.5f, x + w, ym, r, g, b);
            if (m & 0x04) bQuad(x + w - t, ym, x + w, y + h - t * 0.5f, r, g, b);
            if (m & 0x08) bQuad(x + t * 0.5f, y + h - t, x + w - t * 0.5f, y + h, r, g, b);
            if (m & 0x10) bQuad(x, ym, x + t, y + h - t * 0.5f, r, g, b);
            if (m & 0x20) bQuad(x, y + t * 0.5f, x + t, ym, r, g, b);
            if (m & 0x40) bQuad(x + t * 0.5f, ym - t * 0.5f, x + w - t * 0.5f, ym + t * 0.5f, r, g, b);
        };
        auto bNumber = [&](float x, float y, float dw, float dh, float gap, int val, int digits, float r, float g, float b) {
            if (val < 0) val = 0;
            for (int i = digits - 1; i >= 0; --i) {
                bSegDigit(x + i * (dw + gap), y, dw, dh, val % 10, r, g, b);
                val /= 10;
            }
        };
        auto bDialNeedle = [&](float cx, float cy, float len, float angRad, float r, float g, float b) {
            bLine(cx, cy, cx + sinf(angRad) * len, cy - cosf(angRad) * len, r, g, b);
            bLine(cx + 1.0f, cy, cx + 1.0f + sinf(angRad) * len, cy - cosf(angRad) * len, r, g, b);
        };

        const bool pwr = (tel.masterBat != 0);
        const bool avn = pwr && (tel.avionicsOn != 0);
        const float kPi = 3.14159265f;
        const float altFt = tel.altMeters * 3.28084f;
        const float iasKts = tel.airspeedKts;
        const bool gearDown = g_animOnGround || (altFt < 300.0f);
        const float n1Pct = (tel.throttle > 0.0) ? static_cast<float>(20.0 + tel.throttle * 78.0) : 20.0f;

        // Try true 1:1 FSX AceXML (.cab) gauge renderer first
        FSX_AceTelemetry at;
        at.pitchDeg = tel.pitchDeg;
        at.bankDeg = tel.bankDeg;
        at.airspeedKts = tel.airspeedKts;
        at.altMeters = tel.altMeters;
        at.headingDeg = tel.headingDeg;
        at.verticalSpeedFpm = tel.verticalSpeedFpm;
        at.rpm = tel.rpm;
        at.throttle = tel.throttle;
        at.flaps = tel.flaps;
        at.kollsmanHpa = tel.kollsmanHpa;
        at.headingBugDeg = tel.headingBugDeg;
        at.obs1Deg = tel.obs1Deg;
        at.apAltTargetFt = tel.apAltTargetFt;
        at.nav1Cdi = tel.nav1Cdi;
        at.nav1Gs = tel.nav1Gs;
        at.nav1DmeNm = tel.nav1DmeNm;
        at.masterBat = tel.masterBat;
        at.avionicsOn = tel.avionicsOn;
        at.panelLightsOn = tel.panelLightsOn;
        at.brakesOn = tel.brakesOn;
        at.gearDown = gearDown ? 1 : 0;
        at.apMaster = tel.apMaster;
        at.apHdgHold = tel.apHdgHold;
        at.apNavHold = tel.apNavHold;
        at.apAprHold = tel.apAprHold;
        at.apAltHold = tel.apAltHold;
        at.apAtArm = g_apAtArm;
        at.apSpdHold = g_apSpdHold;
        at.apFdActive = g_apFdActive;
        at.apSpdTargetKts = g_apSpdTargetKts;
        at.apVsTargetFpm = g_apVsTargetFpm;
        at.navGpsMode = tel.navGpsMode;
        at.com1Khz = tel.com1Khz;
        at.nav1Khz = tel.nav1Khz;
        at.adfKhz = tel.adfKhz;
        at.xpdrCode = tel.xpdrCode;
        at.nav1HasGs = tel.nav1HasGs;
        at.nav1HasDme = tel.nav1HasDme;
        at.adfBearingDeg = tel.adfBearingDeg;
        at.n1Pct = n1Pct;
        at.n2Pct = 40.0f + n1Pct * 0.6f;
        at.egtC = 380.0f + n1Pct * 4.4f;
        at.oatC = 20.0f;

        if (const auto* gPfd = g_aceRenderer.getOrLoadGauge("pfd.xml")) {
            struct AceSlot { const char* xml; float x, y, w, h; };
            static const AceSlot kSlots[] = {
                {"overhead_popup.xml",              4,   4,   581, 529},
                {"pfd.xml",                         6,   536, 260, 260},
                {"trim_popup.xml",                  6,   801, 194, 154},
                {"annunciator_speed_brake_armed.xml", 6, 961, 51,  28},
                {"annunciator_below_glideslope.xml",  6, 994, 52,  27},
                {"annunciator_panel_1.xml",         64,  961, 132, 40},
                {"mfd.xml",                         347, 536, 260, 260},
                {"autopilot.xml",                   205, 801, 463, 90},
                {"annunciator_panel_gear.xml",      205, 895, 66,  71},
                {"annunciator_le_flaps.xml",        204, 974, 100, 28},
                {"annunciator_auto_brake_disarm.xml", 275, 895, 47, 27},
                {"annunciator_anti_skid_inop.xml",  275, 925, 37,  27},
                {"flap_indicator.xml",              308, 960, 59,  59},
                {"compass.xml",                     325, 895, 91,  62},
                {"compass.xml",                     370, 960, 50,  50},
                {"clock.xml",                       424, 896, 105, 105},
                {"attitude_backup.xml",             533, 896, 104, 105},
                {"alti_and_asi_backup.xml",         641, 909, 103, 103},
                {"eicas.xml",                       704, 541, 260, 260},
                {"adf_vor_backup.xml",              757, 908, 104, 105},
                {"efis_control_panel.xml",          672, 815, 143, 76},
            };
            for (const auto& sl : kSlots) {
                const auto* gg = (strcmp(sl.xml, "pfd.xml") == 0) ? gPfd : g_aceRenderer.getOrLoadGauge(sl.xml);
                if (gg) g_aceRenderer.renderGauge(g_dev, g_ctx, *gg, at, sl.x, sl.y, sl.w, sl.h, W, H);
            }
            // Radio stack (737-400.dll binary gauge) overlay
            static const float kRadioY[7] = {4, 87, 169, 249, 330, 411, 454};
            static const float kRadioH[7] = {78, 78, 77, 78, 78, 40, 80};
            for (int ri = 0; ri < 7; ++ri) {
                float ry = kRadioY[ri], rh = kRadioH[ri];
                bQuad(589, ry, 779, ry + rh, 0.11f, 0.12f, 0.14f);
                bRect(591, ry + 2, 777, ry + rh - 2, 0.30f, 0.32f, 0.35f);
                if (ri != 5) {
                    bQuad(602, ry + 16, 682, ry + 42, 0.03f, 0.03f, 0.04f);
                    bQuad(694, ry + 16, 766, ry + 42, 0.03f, 0.03f, 0.04f);
                    if (avn) {
                        int val = (ri == 0) ? tel.xpdrCode : (ri == 1) ? (tel.nav1Khz / 10) : (ri == 2) ? (tel.nav1Khz / 10) : (ri == 3) ? (tel.com1Khz / 10) : (ri == 4) ? (tel.com1Khz / 10) : tel.adfKhz;
                        bNumber(608, ry + 20, 8, 18, 4, val, (ri == 0 || ri == 5) ? 4 : 5, 1.0f, 0.55f, 0.08f);
                    }
                }
            }
            // Vertical speed vertical line bar on the right edge of the PFD horizon gauge (x=252..260, y=608..724)
            if (avn) {
                const float vsCy = 666.0f, vsHalfH = 58.0f;
                bQuad(252, vsCy - vsHalfH, 260, vsCy + vsHalfH, 0.04f, 0.06f, 0.16f, 0.78f);
                // Scale ticks at 0, +/-1000, +/-2000 fpm
                for (int tk = -2; tk <= 2; ++tk) {
                    float ty = vsCy - (static_cast<float>(tk) * 1000.0f / 3000.0f) * vsHalfH;
                    bLine(250, ty, 260, ty, (tk == 0) ? 1.0f : 0.75f, (tk == 0) ? 1.0f : 0.78f, (tk == 0) ? 1.0f : 0.85f);
                }
                float vsNorm = tel.verticalSpeedFpm / 3000.0f;
                if (vsNorm > 1.0f) vsNorm = 1.0f;
                if (vsNorm < -1.0f) vsNorm = -1.0f;
                float vsTipY = vsCy - vsNorm * vsHalfH;
                if (vsNorm >= 0.0f) {
                    bQuad(254, vsTipY, 258, vsCy, 0.18f, 0.95f, 0.30f, 0.95f);
                } else {
                    bQuad(254, vsCy, 258, vsTipY, 1.0f, 0.65f, 0.12f, 0.95f);
                }
                bLine(251, vsTipY, 261, vsTipY, 1.0f, 1.0f, 1.0f);
            }
            // Flush radio stack vector overlay
            g_ctx->IASetInputLayout(g_vc2dLayout);
            g_ctx->VSSetShader(g_vc2dVs, nullptr, 0);
            g_ctx->PSSetShader(g_vc2dPs, nullptr, 0);
            UINT s2d = sizeof(Vc2dVert), o2d = 0;
            if (!tris.empty()) {
                D3D11_MAPPED_SUBRESOURCE m = {};
                if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    memcpy(m.pData, tris.data(), tris.size() * sizeof(Vc2dVert));
                    g_ctx->Unmap(g_vc2dVb, 0);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &s2d, &o2d);
                    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                    g_ctx->Draw(static_cast<UINT>(tris.size()), 0);
                }
            }
            if (!lines.empty()) {
                D3D11_MAPPED_SUBRESOURCE m = {};
                if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    memcpy(m.pData, lines.data(), lines.size() * sizeof(Vc2dVert));
                    g_ctx->Unmap(g_vc2dVb, 0);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &s2d, &o2d);
                    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                    g_ctx->Draw(static_cast<UINT>(lines.size()), 0);
                }
            }
            return;
        }

        // Draw real FSX B737_800.cab bitmaps at exact [VCockpit01] coordinates before live vector overlays
        auto drawB737Tex = [&](ID3D11ShaderResourceView* srv, float x, float y, float w, float h) {
            if (!srv || !g_vcTex2dVs || !g_vcTex2dPs || !g_vcTex2dLayout || !g_vcTex2dVb || !g_vcTexSamp) return;
            float l = bX(x), rt = bX(x + w), t = bY(y), bt = bY(y + h);
            VcTex2dVert q[6] = {
                {l, t, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
                {rt, t, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
                {rt, bt, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
                {l, t, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f},
                {rt, bt, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
                {l, bt, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
            };
            D3D11_MAPPED_SUBRESOURCE m = {};
            if (SUCCEEDED(g_ctx->Map(g_vcTex2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                memcpy(m.pData, q, sizeof(q));
                g_ctx->Unmap(g_vcTex2dVb, 0);
                UINT s2 = sizeof(VcTex2dVert), o2 = 0;
                g_ctx->IASetInputLayout(g_vcTex2dLayout);
                g_ctx->VSSetShader(g_vcTex2dVs, nullptr, 0);
                g_ctx->PSSetShader(g_vcTex2dPs, nullptr, 0);
                g_ctx->PSSetSamplers(0, 1, &g_vcTexSamp);
                g_ctx->PSSetShaderResources(0, 1, &srv);
                g_ctx->IASetVertexBuffers(0, 1, &g_vcTex2dVb, &s2, &o2);
                g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                g_ctx->Draw(6, 0);
            }
        };
        drawB737Tex(g_b737Tex.overhead,     4,   4,   581, 529);
        drawB737Tex(g_b737Tex.pfd,          6,   536, 260, 260);
        drawB737Tex(g_b737Tex.trim,         6,   801, 194, 154);
        drawB737Tex(g_b737Tex.annSpdBrk,    6,   961, 51,  28);
        drawB737Tex(g_b737Tex.annBelowGs,   6,   994, 52,  27);
        drawB737Tex(g_b737Tex.ann1,         64,  961, 132, 40);
        drawB737Tex(g_b737Tex.mfd,          347, 536, 260, 260);
        drawB737Tex(g_b737Tex.autopilot,    205, 801, 463, 90);
        drawB737Tex(g_b737Tex.annGear,      205, 895, 66,  71);
        drawB737Tex(g_b737Tex.annLeFlaps,   204, 974, 100, 28);
        drawB737Tex(g_b737Tex.annAutoBrake, 275, 895, 47,  27);
        drawB737Tex(g_b737Tex.annAntiSkid,  275, 925, 37,  27);
        drawB737Tex(g_b737Tex.flapBg,       308, 960, 59,  59);
        drawB737Tex(g_b737Tex.compassBg,    325, 895, 91,  62);
        drawB737Tex(g_b737Tex.compassBg,    370, 960, 50,  50);
        drawB737Tex(g_b737Tex.clockBg,      424, 896, 105, 105);
        drawB737Tex(g_b737Tex.attBackup,    533, 896, 104, 105);
        drawB737Tex(g_b737Tex.altAsiBackup, 641, 909, 103, 103);
        drawB737Tex(g_b737Tex.eicas,        704, 541, 260, 260);
        drawB737Tex(g_b737Tex.adfVorBackup, 757, 908, 104, 105);
        drawB737Tex(g_b737Tex.efis,         672, 815, 143, 76);

        // 1. Overhead Panel (4, 4, 581, 529) - keep fallback only if bitmap missing
        if (!g_b737Tex.overhead) {
            bQuad(4, 4, 585, 533, 0.24f, 0.26f, 0.29f);
            for (int c = 0; c < 4; ++c) {
                float sx = 18.0f + c * 140.0f;
                bRect(sx, 18, sx + 126, 515, 0.14f, 0.15f, 0.17f);
                for (int r = 0; r < 6; ++r) {
                    float sy = 36.0f + r * 76.0f;
                    bQuad(sx + 18, sy, sx + 108, sy + 24, 0.12f, 0.13f, 0.15f);
                    bool on = (c == 0 && r == 0) ? pwr : (c == 1 && r == 1) ? avn : (c == 2 && r == 2) ? (tel.panelLightsOn != 0) : false;
                    bQuad(sx + 26, sy + 34, sx + 48, sy + 46, on ? 0.15f : 0.28f, on ? 0.85f : 0.30f, on ? 0.22f : 0.32f);
                    bQuad(sx + 68, sy + 30, sx + 88, sy + 56, 0.45f, 0.47f, 0.50f);
                }
            }
        }

        // 2. Radio Stack (589, 4..534, 190x530)
        static const float kRadioY[7] = {4, 87, 169, 249, 330, 411, 454};
        static const float kRadioH[7] = {78, 78, 77, 78, 78, 40, 80};
        for (int ri = 0; ri < 7; ++ri) {
            float ry = kRadioY[ri], rh = kRadioH[ri];
            bQuad(589, ry, 779, ry + rh, 0.11f, 0.12f, 0.14f);
            bRect(591, ry + 2, 777, ry + rh - 2, 0.30f, 0.32f, 0.35f);
            if (ri != 5) {
                bQuad(602, ry + 16, 682, ry + 42, 0.03f, 0.03f, 0.04f);
                bQuad(694, ry + 16, 766, ry + 42, 0.03f, 0.03f, 0.04f);
                if (avn) {
                    int val = (ri == 0) ? 1200 : (ri == 1) ? 11340 : (ri == 2) ? 11050 : (ri == 3) ? 12150 : (ri == 4) ? 12830 : 340;
                    bNumber(608, ry + 20, 8, 18, 4, val, (ri == 0 || ri == 5) ? 4 : 5, 1.0f, 0.55f, 0.08f);
                }
            }
        }

        // 3. PFD (6, 536, 260, 260) — classic FSX 737-800 deep navy CRT
        bQuad(10, 540, 262, 792, 0.03f, 0.05f, 0.22f);
        if (!g_b737Tex.pfd) {
            bRect(7, 537, 265, 795, 0.25f, 0.27f, 0.30f);
        }
        if (avn) {
            // FMA top mode strip
            bQuad(12, 542, 260, 566, 0.06f, 0.08f, 0.10f);
            if (tel.apMaster)  bQuad(18, 546, 70, 562, 0.12f, 0.88f, 0.25f);
            if (tel.apHdgHold) bQuad(92, 546, 152, 562, 0.12f, 0.88f, 0.25f);
            if (tel.apNavHold) bQuad(92, 546, 152, 562, 0.15f, 0.85f, 0.90f);
            if (tel.apAltHold) bQuad(178, 546, 250, 562, 0.12f, 0.88f, 0.25f);

            // Artificial Horizon box (62..204, 580..722)
            float hcx = 133.0f, hcy = 651.0f;
            float pitchOff = tel.pitchDeg * 2.2f;
            if (pitchOff > 52.0f) pitchOff = 52.0f;
            if (pitchOff < -52.0f) pitchOff = -52.0f;
            float bankR = -tel.bankDeg * (kPi / 180.0f);
            float splitY = hcy + pitchOff;
            if (splitY < 582.0f) splitY = 582.0f;
            if (splitY > 720.0f) splitY = 720.0f;
            bQuad(62, 580, 204, splitY, 0.13f, 0.54f, 0.85f);
            bQuad(62, splitY, 204, 722, 0.48f, 0.28f, 0.12f);
            float hx = cosf(bankR) * 66.0f, hy = sinf(bankR) * 66.0f;
            bLine(hcx - hx, splitY - hy, hcx + hx, splitY + hy, 1.0f, 1.0f, 1.0f);
            // Fixed pitch ladder & aircraft symbol
            for (int p = -20; p <= 20; p += 10) {
                if (p == 0) continue;
                float py = splitY - p * 2.2f;
                if (py >= 584.0f && py <= 718.0f) bLine(hcx - 18, py, hcx + 18, py, 0.92f, 0.92f, 0.95f);
            }
            bQuad(hcx - 32, hcy - 2, hcx - 12, hcy + 3, 0.98f, 0.88f, 0.12f);
            bQuad(hcx + 12, hcy - 2, hcx + 32, hcy + 3, 0.98f, 0.88f, 0.12f);
            bQuad(hcx - 3, hcy - 3, hcx + 3, hcy + 3, 0.98f, 0.88f, 0.12f);
            bArc(hcx, hcy, 62.0f, -0.85f, 0.85f, 16, 0.92f, 0.92f, 0.95f);

            // Airspeed Tape (12..54, 578..728)
            bQuad(12, 578, 54, 728, 0.24f, 0.26f, 0.38f, 0.88f);
            bQuad(10, 640, 56, 664, 0.02f, 0.03f, 0.10f);
            bRect(10, 640, 56, 664, 0.95f, 0.95f, 0.98f);
            bNumber(14, 644, 9, 16, 3, static_cast<int>(iasKts < 0 ? 0 : iasKts), 3, 0.95f, 0.98f, 0.95f);

            // Altitude Tape (212..258, 578..728)
            bQuad(212, 578, 258, 728, 0.24f, 0.26f, 0.38f, 0.88f);
            bQuad(208, 640, 260, 664, 0.02f, 0.03f, 0.10f);
            bRect(208, 640, 260, 664, 0.95f, 0.95f, 0.98f);
            bNumber(211, 645, 7, 14, 2, static_cast<int>(altFt < 0 ? 0 : altFt), 5, 0.95f, 0.98f, 0.95f);
            // Selected alt box (magenta)
            bNumber(211, 568, 7, 10, 2, static_cast<int>(tel.apAltTargetFt), 5, 0.95f, 0.25f, 0.95f);

            // Baro QNH green readout (bottom right)
            bNumber(206, 766, 6, 10, 2, static_cast<int>(tel.kollsmanHpa), 4, 0.20f, 0.95f, 0.35f);

            // Heading Arc bottom
            bArc(133, 790, 56, -0.95f, 0.95f, 16, 0.90f, 0.92f, 0.95f);
            bQuad(113, 738, 153, 756, 0.02f, 0.03f, 0.10f);
            bRect(113, 738, 153, 756, 0.85f, 0.88f, 0.90f);
            int hdgInt = ((static_cast<int>(tel.headingDeg) % 360) + 360) % 360;
            bNumber(117, 741, 8, 12, 3, hdgInt, 3, 0.20f, 0.95f, 0.35f);
        }

        // 4. MFD / Navigation Display (347, 536, 260, 260) — deep navy CRT
        bQuad(351, 540, 603, 792, 0.03f, 0.05f, 0.22f);
        if (!g_b737Tex.mfd) {
            bRect(348, 537, 606, 795, 0.25f, 0.27f, 0.30f);
        }
        if (avn) {
            float mcx = 477.0f, mcy = 720.0f;
            bArc(mcx, mcy, 60.0f, -1.1f, 1.1f, 18, 0.78f, 0.82f, 0.86f);
            bArc(mcx, mcy, 115.0f, -1.05f, 1.05f, 22, 0.78f, 0.82f, 0.86f);
            bArc(mcx, mcy, 156.0f, -0.95f, 0.95f, 24, 0.92f, 0.94f, 0.96f);
            // Aircraft triangle
            bLine(mcx, mcy - 12, mcx - 9, mcy + 8, 0.98f, 0.98f, 1.0f);
            bLine(mcx, mcy - 12, mcx + 9, mcy + 8, 0.98f, 0.98f, 1.0f);
            bLine(mcx - 9, mcy + 8, mcx + 9, mcy + 8, 0.98f, 0.98f, 1.0f);
            // Heading bug line (magenta)
            float hBugDiff = (tel.headingBugDeg - tel.headingDeg) * (kPi / 180.0f);
            bLine(mcx, mcy, mcx + sinf(hBugDiff) * 154.0f, mcy - cosf(hBugDiff) * 154.0f, 0.95f, 0.22f, 0.95f);
            // Top HDG & GS digital readouts
            int hdgInt = ((static_cast<int>(tel.headingDeg) % 360) + 360) % 360;
            bNumber(456, 544, 9, 15, 3, hdgInt, 3, 0.20f, 0.95f, 0.35f);
            bNumber(356, 544, 8, 14, 2, static_cast<int>(iasKts < 0 ? 0 : iasKts), 3, 0.92f, 0.95f, 0.98f);
        }

        // 5. Upper EICAS (704, 541, 260, 260) — deep navy CRT matching original FSX 737-800
        bQuad(708, 545, 960, 797, 0.03f, 0.05f, 0.22f);
        if (!g_b737Tex.eicas) {
            bRect(705, 542, 963, 800, 0.25f, 0.27f, 0.30f);
        }
        if (avn) {
            // Two big N1 & EGT circular gauges (left/middle)
            for (int e = 0; e < 2; ++e) {
                float ecx = 760.0f + e * 76.0f;
                // N1 dial
                bArc(ecx, 610.0f, 28.0f, -1.6f, 2.2f, 18, 0.92f, 0.94f, 0.98f);
                float n1Ang = -1.6f + (n1Pct / 105.0f) * 3.8f;
                bDialNeedle(ecx, 610.0f, 26.0f, n1Ang, 0.98f, 0.98f, 1.0f);
                bRect(ecx - 16, 594, ecx + 20, 612, 0.85f, 0.88f, 0.94f);
                bNumber(ecx - 13, 596, 7, 13, 2, static_cast<int>(n1Pct), 3, 0.20f, 0.95f, 0.35f);
                // EGT dial
                float egt = 380.0f + n1Pct * 4.4f;
                bArc(ecx, 678.0f, 26.0f, -1.6f, 2.0f, 16, 0.92f, 0.94f, 0.98f);
                float egtAng = -1.6f + ((egt - 200.0f) / 800.0f) * 3.6f;
                bDialNeedle(ecx, 678.0f, 24.0f, egtAng, (egt > 880.0f) ? 0.95f : 0.95f, (egt > 880.0f) ? 0.20f : 0.98f, 0.20f);
                bRect(ecx - 16, 662, ecx + 20, 680, 0.85f, 0.88f, 0.94f);
                bNumber(ecx - 13, 664, 7, 13, 2, static_cast<int>(egt), 3, 0.95f, 0.98f, 0.98f);
            }
            // Lower-left secondary engine data rows (N2, FF, OIL P, OIL T, VIB)
            for (int r = 0; r < 5; ++r) {
                float ry = 716.0f + r * 14.0f;
                bQuad(724, ry, 756, ry + 7, 0.72f, 0.78f, 0.88f);
                bQuad(778, ry, 814, ry + 7, 0.72f, 0.78f, 0.88f);
                bQuad(828, ry, 862, ry + 7, 0.72f, 0.78f, 0.88f);
            }
            // Right column: 3 stacked circular FUEL LBS gauges (CTR, Tank 1, Tank 2)
            for (int f = 0; f < 3; ++f) {
                float fcy = 638.0f + f * 58.0f;
                bArc(918.0f, fcy, 22.0f, -2.0f, 2.0f, 16, 0.92f, 0.94f, 0.98f);
                bArc(918.0f, fcy, 20.0f, -2.0f, 0.6f, 12, 0.95f, 0.95f, 0.98f);
                bNumber(904, fcy - 5, 6, 10, 2, (f == 0) ? 285 : 862, 3, 0.92f, 0.96f, 0.98f);
            }
            // Gear status top right
            bQuad(902, 558, 948, 574, gearDown ? 0.12f : 0.85f, gearDown ? 0.88f : 0.18f, 0.18f);
        }

        // 6. Autopilot MCP (205, 801, 463, 90)
        if (!g_b737Tex.autopilot) {
            bQuad(205, 801, 668, 891, 0.22f, 0.25f, 0.29f);
            bRect(206, 802, 667, 890, 0.40f, 0.43f, 0.47f);
        }
        // LED windows (CRS, IAS, HDG, ALT, VS)
        bQuad(222, 814, 272, 836, 0.04f, 0.04f, 0.05f);
        bQuad(296, 814, 356, 836, 0.04f, 0.04f, 0.05f);
        bQuad(382, 814, 438, 836, 0.04f, 0.04f, 0.05f);
        bQuad(512, 814, 588, 836, 0.04f, 0.04f, 0.05f);
        bQuad(600, 814, 658, 836, 0.04f, 0.04f, 0.05f);
        if (avn) {
            bNumber(228, 817, 9, 15, 3, static_cast<int>(tel.obs1Deg) % 360, 3, 1.0f, 0.62f, 0.12f);
            bNumber(304, 817, 9, 15, 3, static_cast<int>(iasKts < 0 ? 0 : iasKts), 3, 1.0f, 0.62f, 0.12f);
            bNumber(388, 817, 9, 15, 3, static_cast<int>(tel.headingBugDeg) % 360, 3, 1.0f, 0.62f, 0.12f);
            bNumber(518, 817, 9, 15, 3, static_cast<int>(tel.apAltTargetFt), 5, 1.0f, 0.62f, 0.12f);
        }
        // MCP Mode buttons: FD/AT, N1/SPD, HDG SEL, VOR LOC, APP, ALT HLD, CMD A
        auto mcpBtn = [&](float bx, float by, float bw, float bh, bool lit) {
            bQuad(bx, by, bx + bw, by + bh, 0.14f, 0.16f, 0.18f);
            bRect(bx, by, bx + bw, by + bh, 0.50f, 0.52f, 0.56f);
            bQuad(bx + 4, by + bh - 8, bx + bw - 4, by + bh - 3, lit ? 0.18f : 0.18f, lit ? 0.95f : 0.24f, lit ? 0.22f : 0.18f);
        };
        mcpBtn(222, 850, 44, 28, pwr);
        mcpBtn(296, 850, 44, 28, false);
        mcpBtn(386, 850, 46, 28, tel.apHdgHold != 0);
        mcpBtn(440, 850, 40, 28, tel.apNavHold != 0);
        mcpBtn(486, 850, 38, 28, tel.apAprHold != 0);
        mcpBtn(530, 850, 52, 28, tel.apAltHold != 0);
        mcpBtn(596, 850, 60, 28, tel.apMaster != 0);

        // 7. EFIS panel (672, 815, 143, 76)
        if (!g_b737Tex.efis) {
            bQuad(672, 815, 815, 891, 0.20f, 0.22f, 0.25f);
            bCircle(705, 850, 18, 0.65f, 0.68f, 0.72f);
            bCircle(775, 850, 18, 0.65f, 0.68f, 0.72f);
        }

        // 8. Trim popup (6, 801, 194, 154)
        if (!g_b737Tex.trim) {
            bQuad(6, 801, 200, 955, 0.12f, 0.13f, 0.16f);
            bRect(8, 803, 198, 953, 0.35f, 0.37f, 0.40f);
            bQuad(60, 825, 140, 935, 0.04f, 0.04f, 0.05f);
            bQuad(72, 870, 128, 882, 0.90f, 0.92f, 0.95f);
        }

        // 9. Gear & Annunciators
        if (!g_b737Tex.annGear) bQuad(205, 895, 271, 966, 0.08f, 0.09f, 0.11f);
        bQuad(228, 905, 248, 922, gearDown ? 0.12f : 0.88f, gearDown ? 0.90f : 0.16f, 0.16f);
        bQuad(211, 932, 231, 949, gearDown ? 0.12f : 0.88f, gearDown ? 0.90f : 0.16f, 0.16f);
        bQuad(245, 932, 265, 949, gearDown ? 0.12f : 0.88f, gearDown ? 0.90f : 0.16f, 0.16f);
        if (!g_b737Tex.annSpdBrk)    bQuad(6, 961, 57, 989, 0.10f, 0.11f, 0.13f);
        if (!g_b737Tex.annBelowGs)   bQuad(6, 994, 58, 1021, 0.10f, 0.11f, 0.13f);
        if (!g_b737Tex.ann1) {
            bQuad(64, 961, 102, 1001, 0.78f, 0.16f, 0.12f); // FIRE WARN (red)
            bQuad(106, 961, 144, 1001, 0.88f, 0.62f, 0.12f); // MAST CAUT (amber)
            bQuad(148, 961, 196, 1001, 0.18f, 0.19f, 0.21f); // FUEL / OVHT/DET / ELEC
        }
        if (!g_b737Tex.annLeFlaps)   bQuad(204, 974, 304, 1002, 0.10f, 0.11f, 0.13f);
        if (!g_b737Tex.annAutoBrake) bQuad(275, 895, 322, 922, 0.10f, 0.11f, 0.13f);
        if (!g_b737Tex.annAntiSkid)  bQuad(275, 925, 312, 952, 0.10f, 0.11f, 0.13f);

        // 10. Flap indicator (308, 960, 59, 59)
        if (!g_b737Tex.flapBg) {
            bQuad(308, 960, 367, 1019, 0.05f, 0.06f, 0.08f);
            bCircle(337.5f, 989.5f, 24.0f, 0.85f, 0.86f, 0.88f);
        }
        bDialNeedle(337.5f, 989.5f, 20.0f, static_cast<float>(tel.flaps) * 2.2f, 0.95f, 0.95f, 0.98f);

        // 11. Compass (325, 895, 91, 62) & (370, 960, 50, 50)
        if (!g_b737Tex.compassBg) {
            bQuad(325, 895, 416, 957, 0.06f, 0.07f, 0.09f);
            bQuad(370, 960, 420, 1010, 0.06f, 0.07f, 0.09f);
            bCircle(395, 985, 20, 0.82f, 0.84f, 0.86f);
        }
        bLine(370, 899, 370, 953, 0.95f, 0.25f, 0.20f);

        // 12. Clock (424, 896, 105, 105)
        if (!g_b737Tex.clockBg) {
            bQuad(424, 896, 529, 1001, 0.05f, 0.06f, 0.08f);
            bCircle(476.5f, 948.5f, 44.0f, 0.85f, 0.86f, 0.88f);
        }
        bDialNeedle(476.5f, 948.5f, 34.0f, 0.8f, 0.95f, 0.95f, 0.98f);
        bDialNeedle(476.5f, 948.5f, 22.0f, 2.1f, 0.95f, 0.95f, 0.98f);

        // 13. Backup Attitude (533, 896, 104, 105)
        if (!g_b737Tex.attBackup) bQuad(533, 896, 637, 1001, 0.05f, 0.06f, 0.08f);
        float bpy = 948.5f + (tel.pitchDeg * 0.9f);
        if (bpy < 912.0f) bpy = 912.0f;
        if (bpy > 985.0f) bpy = 985.0f;
        bQuad(545, 908, 625, bpy, 0.10f, 0.42f, 0.76f);
        bQuad(545, bpy, 625, 989, 0.42f, 0.25f, 0.10f);
        bLine(552, 948.5f, 618, 948.5f, 0.98f, 0.88f, 0.12f);
        bCircle(585, 948.5f, 42, 0.88f, 0.90f, 0.92f);

        // 14. Backup Altimeter/ASI (641, 909, 103, 103)
        if (!g_b737Tex.altAsiBackup) {
            bQuad(641, 909, 744, 1012, 0.05f, 0.06f, 0.08f);
            bCircle(692.5f, 960.5f, 42.0f, 0.85f, 0.86f, 0.88f);
        }
        bDialNeedle(692.5f, 960.5f, 34.0f, (altFt / 1000.0f) * 2.0f * kPi, 0.95f, 0.95f, 0.98f);
        bDialNeedle(692.5f, 960.5f, 24.0f, (iasKts / 400.0f) * 2.0f * kPi, 0.95f, 0.65f, 0.15f);

        // 15. Backup ADF/VOR RMI (757, 908, 104, 105)
        if (!g_b737Tex.adfVorBackup) {
            bQuad(757, 908, 861, 1013, 0.05f, 0.06f, 0.08f);
            bCircle(809.0f, 960.5f, 42.0f, 0.85f, 0.86f, 0.88f);
        }
        bDialNeedle(809.0f, 960.5f, 34.0f, (tel.headingDeg * kPi / 180.0f), 0.25f, 0.95f, 0.35f);

        // Flush B737 vector sheet
        g_ctx->IASetInputLayout(g_vc2dLayout);
        g_ctx->VSSetShader(g_vc2dVs, nullptr, 0);
        g_ctx->PSSetShader(g_vc2dPs, nullptr, 0);
        UINT stride2d = sizeof(Vc2dVert), off2d = 0;
        if (!tris.empty()) {
            size_t off = 0;
            while (off < tris.size()) {
                size_t cnt = tris.size() - off;
                if (cnt > 16000) cnt = 16000;
                D3D11_MAPPED_SUBRESOURCE m = {};
                if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    memcpy(m.pData, tris.data() + off, cnt * sizeof(Vc2dVert));
                    g_ctx->Unmap(g_vc2dVb, 0);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                    g_ctx->Draw(static_cast<UINT>(cnt), 0);
                }
                off += cnt;
            }
        }
        if (!lines.empty()) {
            size_t off = 0;
            while (off < lines.size()) {
                size_t cnt = lines.size() - off;
                if (cnt > 16000) cnt = 16000;
                D3D11_MAPPED_SUBRESOURCE m = {};
                if (SUCCEEDED(g_ctx->Map(g_vc2dVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    memcpy(m.pData, lines.data() + off, cnt * sizeof(Vc2dVert));
                    g_ctx->Unmap(g_vc2dVb, 0);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vc2dVb, &stride2d, &off2d);
                    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
                    g_ctx->Draw(static_cast<UINT>(cnt), 0);
                }
                off += cnt;
            }
        }
    };

    if (g_vcKind == VC_KIND_B737) {
        renderB737Sheet(g_vcB737Rtv);
    } else if (g_vcKind == VC_KIND_KINGAIR) {
        renderKingAirSheet(g_vcRtv1, 1);
        renderKingAirSheet(g_vcRtv2, 2);
        renderKingAirSheet(g_vcRtv3, 3);
        renderKingAirSheet(g_vcRtv4, 4);
    } else {
        renderSheet(g_vcRtv1, 1);
        renderSheet(g_vcRtv2, 2);
    }
    g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
    ID3D11RenderTargetView* nullRtv = nullptr;
    g_ctx->OMSetRenderTargets(1, &nullRtv, nullptr);
    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    if (g_vcKind == VC_KIND_B737) {
        if (g_vcB737Srv) g_ctx->GenerateMips(g_vcB737Srv);
    } else if (g_vcKind == VC_KIND_KINGAIR) {
        if (g_vcSrv1) g_ctx->GenerateMips(g_vcSrv1);
        if (g_vcSrv2) g_ctx->GenerateMips(g_vcSrv2);
        if (g_vcSrv3) g_ctx->GenerateMips(g_vcSrv3);
        if (g_vcSrv4) g_ctx->GenerateMips(g_vcSrv4);
    } else {
        if (g_vcSrv1) g_ctx->GenerateMips(g_vcSrv1);
        if (g_vcSrv2) g_ctx->GenerateMips(g_vcSrv2);
    }
}

void __cdecl G3D_SetAutopilotExtra(int atArm, int spdHold, float spdTargetKts, float vsTargetFpm, int fdActive) {
    g_apAtArm = atArm ? 1 : 0;
    g_apSpdHold = spdHold ? 1 : 0;
    g_apSpdTargetKts = spdTargetKts;
    g_apVsTargetFpm = vsTargetFpm;
    g_apFdActive = fdActive ? 1 : 0;
}

void __cdecl G3D_SetCameraLookOffset(float yawDeg, float pitchDeg) {
    g_camYawOffsetDeg   = yawDeg;
    g_camPitchOffsetDeg = pitchDeg;
}

void __cdecl G3D_SetAircraftAnimState(double propRpm, double elevatorNorm, double aileronNorm,
                                      double rudderNorm, double flapsNorm, double speedKts, int onGround) {
    g_animPropRpm  = propRpm;
    g_animElev     = elevatorNorm;
    g_animAil      = aileronNorm;
    g_animRud      = rudderNorm;
    g_animFlaps    = flapsNorm;
    g_animSpeedKts = speedKts;
    g_animOnGround = (onGround != 0);
}

// Parse FSX RIFF/MDLX model from memory (MDLD -> TEXT + MATE + VERB/VERT + INDE + TRAN + SCEN + LODT/LODE/PART)
static int load_mdl_from_buffer(const uint8_t* rawPtr, size_t rawBytes, const char* primaryTexDir,
                                bool isStaticScenery,
                                ID3D11Buffer** outVb, ID3D11Buffer** outIb, UINT* outIdxCount, float* outMinY,
                                std::vector<ID3D11ShaderResourceView*>& outSrvs,
                                std::vector<MdlPartBatch>& outBatches,
                                std::vector<MdlScenNode>& outScen,
                                std::vector<XMFLOAT4X4>& outBaseTrans,
                                std::vector<MdlAnimStream>& outStreams,
                                std::vector<XMMATRIX>& outNodeMats,
                                std::vector<VertexPosColor>* outCpuVerts = nullptr,
                                std::vector<uint32_t>* outCpuIndices = nullptr,
                                float* outRadius = nullptr) {
    if (!g_g3dReady || !g_dev || !rawPtr || rawBytes < 24) return -1;
    if (memcmp(rawPtr, "RIFF", 4) != 0 || memcmp(rawPtr + 8, "MDLX", 4) != 0) return -1;

    std::vector<VertexPosColor> mdlVerts;
    std::vector<uint32_t> mdlIndices;
    std::vector<MdlPartBatch> newBatches;
    float mdlMinY = 1e9f;
    float mdlMaxAbs = 0.0f;
    if (!isStaticScenery) {
        for (auto* srv : outSrvs) if (srv) srv->Release();
    }
    outSrvs.clear();
    outBatches.clear();
    outScen.clear();
    outBaseTrans.clear();
    outStreams.clear();
    outNodeMats.clear();
    if (outCpuVerts) outCpuVerts->clear();
    if (outCpuIndices) outCpuIndices->clear();

    std::string texDir = primaryTexDir ? primaryTexDir : "";
    std::vector<std::string> texNames;

    size_t pos = 12;
    while (pos + 8 <= rawBytes) {
        uint32_t csz = 0;
        memcpy(&csz, rawPtr + pos + 4, 4);
        if (memcmp(rawPtr + pos, "MDLD", 4) == 0) {
            size_t p2 = pos + 8;
            size_t mdldEnd = (pos + 8 + csz <= rawBytes) ? (pos + 8 + csz) : rawBytes;
            const uint8_t* data = rawPtr;
            const uint8_t* indePtr = nullptr;
            uint32_t indeBytes = 0;
            const uint8_t* tranPtr = nullptr;
            uint32_t tranCount = 0;
            const uint8_t* scenPtr = nullptr;
            uint32_t scenCount = 0;
            const uint8_t* amapPtr = nullptr;
            uint32_t amapBytes = 0;
            const uint8_t* sgalPtr = nullptr;
            uint32_t sgalBytes = 0;
            const uint8_t* sgvlPtr = nullptr;
            uint32_t sgvlBytes = 0;
            const uint8_t* vislPtr = nullptr;
            uint32_t vislBytes = 0;
            const uint8_t* anibPtr = nullptr;
            uint32_t anibBytes = 0;
            const uint8_t* lodtPtr = nullptr;
            uint32_t lodtBytes = 0;
            struct MateInfo {
                int32_t  tidx;
                float    r, g, b, a;
                uint32_t srcBlend;
                uint32_t dstBlend;
                uint32_t matFlags;
                float    finalAlpha;
            };
            std::vector<MateInfo> mates;

            struct RawVert { float x, y, z, nx, ny, nz, u, v; };
            std::vector<std::vector<RawVert>> verbBuffers;

            while (p2 + 8 <= mdldEnd) {
                uint32_t scsz = 0;
                memcpy(&scsz, &data[p2 + 4], 4);
                size_t nextP2 = p2 + 8 + scsz;
                if (memcmp(&data[p2], "TEXT", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    size_t tp = p2 + 8, tEnd = p2 + 8 + scsz;
                    while (tp < tEnd) {
                        const char* nm = reinterpret_cast<const char*>(&data[tp]);
                        size_t len = strnlen(nm, tEnd - tp);
                        if (len > 0) {
                            texNames.emplace_back(nm);
                            if (nm[0] == '$') {
                                ensure_vc_gauge_resources();
                                ID3D11ShaderResourceView* vcSrv = nullptr;
                                if (_stricmp(nm, "$C172s_1") == 0) { g_vcKind = VC_KIND_C172; vcSrv = g_vcSrv1; }
                                else if (_stricmp(nm, "$C172s_2") == 0) { g_vcKind = VC_KIND_C172; vcSrv = g_vcSrv2; }
                                else if (_stricmp(nm, "$KINGAIR_1") == 0) { g_vcKind = VC_KIND_KINGAIR; vcSrv = g_vcSrv1; }
                                else if (_stricmp(nm, "$KINGAIR_2") == 0) { g_vcKind = VC_KIND_KINGAIR; vcSrv = g_vcSrv2; }
                                else if (_stricmp(nm, "$KINGAIR_3") == 0) { g_vcKind = VC_KIND_KINGAIR; vcSrv = g_vcSrv3; }
                                else if (_stricmp(nm, "$KINGAIR_4") == 0) { g_vcKind = VC_KIND_KINGAIR; vcSrv = g_vcSrv4; }
                                else if (_stricmp(nm, "$737_1") == 0) { g_vcKind = VC_KIND_B737; vcSrv = g_vcB737Srv; }
                                else {
                                    // Extended fleet AceXML .cab binding (A321, B747_400, CRJ_700, Lear45, Baron, Mooney, Goose, Beaver, Maule, J3Cub, FA-18, C208B)
                                    static const struct { const char* key; const char* relCab; } kFleetCabs[] = {
                                        {"a321",   "Airbus_A321\\panel\\Airbus_A321.cab"},
                                        {"747",    "b747_400\\panel\\Boeing747-400.cab"},
                                        {"crj",    "Bombardier_CRJ_700\\panel\\Bombardier_CRJ_700.cab"},
                                        {"lear",   "Lear45\\panel\\Lear_45_XML.cab"},
                                        {"c208",   "C208B\\panel\\Cessna208B_XML.cab"},
                                        {"goose",  "Grumman_Goose_G21A\\panel\\Grumman_Goose_G21A.cab"},
                                        {"beaver", "DeHavilland_Beaver_DHC2\\panel\\DeHavilland_Beaver_DHC2.cab"},
                                        {"maule",  "Maule_M7_260C\\panel\\Maule_M7_260C.cab"},
                                        {"cub",    "Piper_J3Cub\\panel\\Piper_J3Cub.cab"},
                                        {"dc3",    "Douglas_DC3\\panel\\Douglas_DC3.cab"},
                                        {"extra",  "Extra300\\panel\\Extra_XML.cab"},
                                    };
                                    char lowNm[128] = {};
                                    for (size_t k = 0; k + 1 < sizeof(lowNm) && nm[k]; ++k) lowNm[k] = static_cast<char>(tolower(static_cast<unsigned char>(nm[k])));
                                    for (const auto& fc : kFleetCabs) {
                                        if (strstr(lowNm, fc.key)) {
                                            char tmpRoot[MAX_PATH] = {}, cabDir[MAX_PATH] = {}, cabPath[MAX_PATH] = {};
                                            if (GetTempPathA(sizeof(tmpRoot), tmpRoot) > 0) {
                                                _snprintf_s(cabDir, sizeof(cabDir), _TRUNCATE, "%sopenfsx_cab_%s", tmpRoot, fc.key);
                                                CreateDirectoryA(cabDir, nullptr);
                                                _snprintf_s(cabPath, sizeof(cabPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s", get_fsx_root(), fc.relCab);
                                                char marker[MAX_PATH] = {};
                                                _snprintf_s(marker, sizeof(marker), _TRUNCATE, "%s\\.extracted", cabDir);
                                                if (GetFileAttributesA(marker) == INVALID_FILE_ATTRIBUTES && GetFileAttributesA(cabPath) != INVALID_FILE_ATTRIBUTES) {
                                                    char cmd[1024] = {};
                                                    _snprintf_s(cmd, sizeof(cmd), _TRUNCATE, "expand.exe -F:* \"%s\" \"%s\"", cabPath, cabDir);
                                                    STARTUPINFOA si = {}; si.cb = sizeof(si);
                                                    PROCESS_INFORMATION pi = {};
                                                    if (CreateProcessA(nullptr, cmd, nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
                                                        WaitForSingleObject(pi.hProcess, 15000);
                                                        CloseHandle(pi.hThread);
                                                        CloseHandle(pi.hProcess);
                                                        HANDLE hm = CreateFileA(marker, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
                                                        if (hm != INVALID_HANDLE_VALUE) CloseHandle(hm);
                                                    }
                                                }
                                                g_aceRenderer.setCabDir(cabDir);
                                                g_aceRenderer.loadFsxFonts(get_fsx_root());
                                            }
                                            g_vcKind = VC_KIND_B737;
                                            break;
                                        }
                                    }
                                    // Map numeric suffix (_1.._4) onto VC render targets (Baron, Mooney, FA-18, fleet)
                                    char lastCh = nm[len - 1];
                                    vcSrv = (lastCh == '2') ? g_vcSrv2 : (lastCh == '3') ? g_vcSrv3 : (lastCh == '4') ? g_vcSrv4 : g_vcSrv1;
                                }
                                if (vcSrv) vcSrv->AddRef();
                                outSrvs.push_back(vcSrv);
                            } else if (isStaticScenery) {
                                outSrvs.push_back(load_scenery_tex_cached(nm, texDir.c_str()));
                            } else if (!texDir.empty()) {
                                std::string full = texDir + nm;
                                ID3D11ShaderResourceView* s = load_fsx_texture_srv(full.c_str());
                                if (!s && !g_activeAcFallbackTexDir.empty()) {
                                    std::string fb = g_activeAcFallbackTexDir + nm;
                                    s = load_fsx_texture_srv(fb.c_str());
                                }
                                outSrvs.push_back(s);
                            } else {
                                outSrvs.push_back(nullptr);
                            }
                        }
                        tp += len + 1;
                    }
                } else if (memcmp(&data[p2], "MATE", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    uint32_t mc = scsz / 120;
                    mates.resize(mc, {-1, 1.0f, 1.0f, 1.0f, 1.0f, 2u, 1u, 0u, 1.0f});
                    for (uint32_t mi = 0; mi < mc; ++mi) {
                        const uint8_t* mb = &data[p2 + 8 + mi * 120];
                        memcpy(&mates[mi].matFlags, mb + 0, 4);
                        memcpy(&mates[mi].tidx, mb + 8, 4);
                        memcpy(&mates[mi].r, mb + 36, 16);
                        memcpy(&mates[mi].srcBlend, mb + 100, 4);
                        memcpy(&mates[mi].dstBlend, mb + 104, 4);
                        float fa = 1.0f;
                        memcpy(&fa, mb + 116, 4);
                        if (!(fa >= 0.0f && fa <= 1.0f)) fa = 1.0f;
                        mates[mi].finalAlpha = fa;
                    }
                } else if (memcmp(&data[p2], "INDE", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    indePtr = &data[p2 + 8];
                    indeBytes = scsz;
                } else if (memcmp(&data[p2], "TRAN", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    tranPtr = &data[p2 + 8];
                    tranCount = scsz / 64;
                } else if (memcmp(&data[p2], "SCEN", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    scenPtr = &data[p2 + 8];
                    scenCount = scsz / 8;
                } else if (memcmp(&data[p2], "AMAP", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    amapPtr = &data[p2 + 8];
                    amapBytes = scsz;
                } else if (memcmp(&data[p2], "SGAL", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    sgalPtr = &data[p2 + 8];
                    sgalBytes = scsz;
                } else if (memcmp(&data[p2], "SGVL", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    sgvlPtr = &data[p2 + 8];
                    sgvlBytes = scsz;
                } else if (memcmp(&data[p2], "VISL", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    vislPtr = &data[p2 + 8];
                    vislBytes = scsz;
                } else if (memcmp(&data[p2], "ANIB", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    anibPtr = &data[p2 + 8];
                    anibBytes = scsz;
                } else if (memcmp(&data[p2], "LODT", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    lodtPtr = &data[p2 + 8];
                    lodtBytes = scsz;
                } else if (memcmp(&data[p2], "VERB", 4) == 0 && p2 + 8 + scsz <= mdldEnd) {
                    size_t p3 = p2 + 8;
                    size_t vEnd = p2 + 8 + scsz;
                    while (p3 + 8 <= vEnd) {
                        uint32_t vsz = 0;
                        memcpy(&vsz, &data[p3 + 4], 4);
                        if (memcmp(&data[p3], "VERT", 4) == 0 && p3 + 8 + vsz <= vEnd) {
                            uint32_t vc = vsz / 32;
                            std::vector<RawVert> buf(vc);
                            memcpy(buf.data(), &data[p3 + 8], vc * 32);
                            verbBuffers.push_back(std::move(buf));
                        }
                        p3 += 8 + vsz;
                    }
                }
                p2 = nextP2;
            }

            // Parse VISL visibility conditions
            std::vector<VisCond> visConds;
            if (vislPtr && vislBytes >= 8) {
                size_t vp = 0;
                while (vp + 8 <= vislBytes) {
                    uint32_t vsz = 0;
                    memcpy(&vsz, vislPtr + vp + 4, 4);
                    if (vp + 8 + vsz > vislBytes) break;
                    std::string vtxt(reinterpret_cast<const char*>(vislPtr + vp + 8), vsz);
                    VisCond vc = VIS_ALWAYS;
                    if (vtxt.find("LIGHT LANDING") != std::string::npos) {
                        vc = VIS_HIDDEN;
                    } else if (vtxt.find("PROP MAX RPM") != std::string::npos) {
                        if (vtxt.find("6.25 >") != std::string::npos && vtxt.find("12.5 <") != std::string::npos) vc = VIS_PROP_SLOW;
                        else if (vtxt.find("12.5 >") != std::string::npos) vc = VIS_PROP_BLUR;
                        else if (vtxt.find("6.25 <") != std::string::npos) vc = VIS_PROP_STILL;
                    } else if (vtxt.find("WHEEL RPM") != std::string::npos) {
                        if (vtxt.find("if{ 1 }") != std::string::npos) vc = VIS_WHEEL_BLUR;
                        else if (vtxt.find("if{ 0 }") != std::string::npos) vc = VIS_WHEEL_STILL;
                    }
                    visConds.push_back(vc);
                    vp += 8 + vsz;
                }
            }

            // Parse ANIB (RIFF -> XANL -> XANI -> XAPS + XANS -> XANK)
            outStreams.clear();
            if (anibPtr && anibBytes > 12 && memcmp(anibPtr, "RIFF", 4) == 0) {
                uint32_t rsz = 0;
                memcpy(&rsz, anibPtr + 4, 4);
                size_t ap = 8;
                size_t aEnd = (8 + rsz <= anibBytes) ? (8 + rsz) : anibBytes;
                while (ap + 8 <= aEnd) {
                    uint32_t lsz = 0;
                    memcpy(&lsz, anibPtr + ap + 4, 4);
                    if (memcmp(anibPtr + ap, "XANL", 4) == 0 && ap + 8 + lsz <= aEnd) {
                        size_t ip = ap + 8;
                        size_t iEnd = ap + 8 + lsz;
                        while (ip + 8 <= iEnd) {
                            uint32_t isz = 0;
                            memcpy(&isz, anibPtr + ip + 4, 4);
                            if (memcmp(anibPtr + ip, "XANI", 4) == 0 && ip + 8 + isz <= iEnd && isz > 20) {
                                const uint8_t* xb = anibPtr + ip + 8;
                                float animLen = 100.0f;
                                memcpy(&animLen, xb + 16, 4);
                                AnimChannel ch = ANIM_NONE;
                                std::string xstr(reinterpret_cast<const char*>(xb), isz);
                                if (xstr.find("PROP ROTATION ANGLE") != std::string::npos) ch = ANIM_PROP;
                                else if (xstr.find("ELEVATOR DEFLECTION PCT") != std::string::npos) ch = ANIM_ELEVATOR;
                                else if (xstr.find("AILERON LEFT DEFLECTION PCT") != std::string::npos) ch = ANIM_AILERON_L;
                                else if (xstr.find("AILERON RIGHT DEFLECTION PCT") != std::string::npos) ch = ANIM_AILERON_R;
                                else if (xstr.find("RUDDER DEFLECTION PCT") != std::string::npos) ch = ANIM_RUDDER;
                                else if (xstr.find("TRAILING EDGE FLAPS") != std::string::npos) ch = ANIM_FLAPS;
                                else if (xstr.find("WHEEL ROTATION ANGLE") != std::string::npos) ch = ANIM_WHEEL;
                                else if (xstr.find("GEAR CENTER STEER ANGLE") != std::string::npos) ch = ANIM_STEER;
                                else if (xstr.find("YOKE X POSITION") != std::string::npos) ch = ANIM_YOKE_X;
                                else if (xstr.find("YOKE Y POSITION") != std::string::npos) ch = ANIM_YOKE_Y;
                                else if (xstr.find("RUDDER PEDAL POSITION") != std::string::npos) ch = ANIM_RUDDER_PEDAL;
                                else if (xstr.find("THROTTLE LEVER POSITION") != std::string::npos) ch = ANIM_THROTTLE;
                                else if (xstr.find("FLAPS HANDLE PERCENT") != std::string::npos) ch = ANIM_FLAPS_HANDLE;
                                else if (xstr.find("GEAR HANDLE POSITION") != std::string::npos ||
                                         xstr.find("GEAR CENTER POSITION") != std::string::npos ||
                                         xstr.find("GEAR LEFT POSITION") != std::string::npos ||
                                         xstr.find("GEAR RIGHT POSITION") != std::string::npos ||
                                         xstr.find("GEAR ANIMATION POSITION") != std::string::npos) ch = ANIM_GEAR;
                                else if (xstr.find("MIXTURE LEVER POSITION") != std::string::npos) ch = ANIM_MIXTURE;
                                else if (xstr.find("PROPELLER LEVER POSITION") != std::string::npos) ch = ANIM_PROP_LEVER;
                                else if (xstr.find("ELEVATOR TRIM") != std::string::npos) ch = ANIM_TRIM;
                                else if (xstr.find("SPOILERS HANDLE") != std::string::npos ||
                                         xstr.find("SPOILERS LEFT") != std::string::npos ||
                                         xstr.find("SPOILERS RIGHT") != std::string::npos) ch = ANIM_SPOILERS;
                                else if (xstr.find("ELECTRICAL MASTER BATTERY") != std::string::npos) ch = ANIM_MASTER_BAT;
                                else if (xstr.find("AVIONICS MASTER SWITCH") != std::string::npos) ch = ANIM_AVIONICS;
                                else if (xstr.find("MAGNETO") != std::string::npos || xstr.find("IGNITION") != std::string::npos) ch = ANIM_MAGNETOS;
                                else if (xstr.find("BRAKE PARKING") != std::string::npos) ch = ANIM_PARK_BRAKE;
                                else if (xstr.find("FUEL TANK SELECTOR") != std::string::npos) ch = ANIM_FUEL_SEL;
                                else if (xstr.find("AUTOPILOT THROTTLE ARM") != std::string::npos) ch = ANIM_AT_ARM;
                                else if (xstr.find("FLIGHT DIRECTOR") != std::string::npos) ch = ANIM_FD_SWITCH;
                                else if (xstr.find("LIGHT ") != std::string::npos && xstr.find("FLIGHT ") == std::string::npos) ch = ANIM_LIGHT_SWITCH;
                                else if (xstr.find("PITOT HEAT") != std::string::npos) ch = ANIM_PITOT_HEAT;

                                size_t sp = 20;
                                while (sp + 8 <= isz) {
                                    if (memcmp(xb + sp, "XANS", 4) == 0) {
                                        uint32_t ssz = 0;
                                        memcpy(&ssz, xb + sp + 4, 4);
                                        if (sp + 8 + ssz <= isz && ssz >= 12) {
                                            uint32_t stype = 0, sid = 0;
                                            float slen = animLen;
                                            memcpy(&stype, xb + sp + 8, 4);
                                            memcpy(&sid, xb + sp + 12, 4);
                                            memcpy(&slen, xb + sp + 16, 4);
                                            if (sid < 2048) {
                                                if (sid >= outStreams.size()) outStreams.resize(sid + 1);
                                                auto& st = outStreams[sid];
                                                st.channel = ch;
                                                st.length = (slen > 0.0f) ? slen : 100.0f;
                                                size_t kp = sp + 20;
                                                size_t kEnd = sp + 8 + ssz;
                                                while (kp + 8 <= kEnd) {
                                                    uint32_t ksz = 0;
                                                    memcpy(&ksz, xb + kp + 4, 4);
                                                    if (memcmp(xb + kp, "XANK", 4) == 0 && kp + 8 + ksz <= kEnd && ksz >= 5) {
                                                        uint8_t kt = xb[kp + 8];
                                                        float ktTime = 0.0f;
                                                        memcpy(&ktTime, xb + kp + 9, 4);
                                                        if (kt == 4 && ksz >= 21) {
                                                            MdlRotKey rk = {ktTime, 0, 0, 0, 1};
                                                            memcpy(&rk.qx, xb + kp + 13, 16);
                                                            st.rotKeys.push_back(rk);
                                                        } else if (kt == 3 && ksz >= 17) {
                                                            MdlTransKey tk = {ktTime, 0, 0, 0};
                                                            memcpy(&tk.x, xb + kp + 13, 12);
                                                            st.transKeys.push_back(tk);
                                                        }
                                                    }
                                                    kp += 8 + ksz;
                                                }
                                            }
                                            sp += 8 + ssz;
                                            continue;
                                        }
                                    }
                                    ++sp;
                                }
                            }
                            ip += 8 + isz;
                        }
                    }
                    ap += 8 + lsz;
                }
            }

            // Compute accumulated scenegraph node transforms and store hierarchy
            uint32_t maxNodes = (scenCount > tranCount) ? scenCount : tranCount;
            if (maxNodes == 0) maxNodes = 1;
            std::vector<XMMATRIX> nodeMats(maxNodes, XMMatrixIdentity());
            outBaseTrans.resize(tranCount);
            for (uint32_t i = 0; i < tranCount; ++i) {
                memcpy(&outBaseTrans[i], tranPtr + i * 64, 64);
            }
            outScen.assign(maxNodes, MdlScenNode{});
            outNodeMats.assign(maxNodes, XMMatrixIdentity());
            if (tranPtr && tranCount > 0) {
                auto loadTran = [&](uint32_t idx) -> XMMATRIX {
                    if (idx >= tranCount) return XMMatrixIdentity();
                    return XMLoadFloat4x4(&outBaseTrans[idx]);
                };
                if (scenPtr && scenCount > 0) {
                    struct ScenNode { int16_t child, peer, amap, pad; };
                    std::vector<bool> visited(maxNodes, false);
                    auto walk = [&](auto& self, int32_t idx, XMMATRIX parentMat) -> void {
                        if (idx < 0 || static_cast<uint32_t>(idx) >= scenCount) return;
                        ScenNode sn;
                        memcpy(&sn, scenPtr + idx * 8, 8);
                        XMMATRIX curMat = parentMat;
                        if (static_cast<uint32_t>(idx) < maxNodes && !visited[idx]) {
                            visited[idx] = true;
                            uint32_t tranIdx = static_cast<uint32_t>(idx);
                            if (amapPtr && sn.amap >= 0 && static_cast<uint32_t>(sn.amap) + 8 <= amapBytes) {
                                int32_t mappedIdx = 0;
                                memcpy(&mappedIdx, amapPtr + sn.amap + 4, 4);
                                if (mappedIdx >= 0) tranIdx = static_cast<uint32_t>(mappedIdx);
                            }
                            outScen[idx].child = sn.child;
                            outScen[idx].peer  = sn.peer;
                            outScen[idx].tranIdx = tranIdx;
                            if (sgalPtr && static_cast<uint32_t>(idx) * 2 + 2 <= sgalBytes) {
                                memcpy(&outScen[idx].streamId, sgalPtr + idx * 2, 2);
                            }
                            if (sgvlPtr && static_cast<uint32_t>(idx) * 2 + 2 <= sgvlBytes) {
                                int16_t vidx = -1;
                                memcpy(&vidx, sgvlPtr + idx * 2, 2);
                                if (vidx >= 0 && static_cast<size_t>(vidx) < visConds.size()) {
                                    outScen[idx].vis = visConds[static_cast<size_t>(vidx)];
                                }
                            }
                            curMat = loadTran(tranIdx) * parentMat;
                            nodeMats[idx] = curMat;
                            outNodeMats[idx] = curMat;
                        }
                        self(self, sn.child, curMat);
                        self(self, sn.peer, parentMat);
                    };
                    walk(walk, 0, XMMatrixIdentity());
                } else {
                    for (uint32_t i = 0; i < tranCount; ++i) {
                        nodeMats[i] = loadTran(i);
                        outNodeMats[i] = nodeMats[i];
                    }
                }
            }

            // Find highest-detail LODE in LODT and assemble all its PARTs
            if (lodtPtr && indePtr && !verbBuffers.empty()) {
                const uint8_t* bestLode = nullptr;
                uint32_t bestLodeBytes = 0;
                uint32_t bestLodVal = 0;
                size_t lp = 0;
                while (lp + 8 <= lodtBytes) {
                    uint32_t lsz = 0;
                    memcpy(&lsz, lodtPtr + lp + 4, 4);
                    if (memcmp(lodtPtr + lp, "LODE", 4) == 0 && lp + 8 + lsz <= lodtBytes && lsz >= 40) {
                        uint32_t lodVal = 0;
                        memcpy(&lodVal, lodtPtr + lp + 8, 4);
                        if (!bestLode || lodVal >= bestLodVal) {
                            bestLodVal = lodVal;
                            bestLode = lodtPtr + lp + 12;
                            bestLodeBytes = lsz - 4;
                        }
                    }
                    lp += 8 + lsz;
                }

                if (bestLode) {
                    uint32_t totalInde = indeBytes / 2;
                    size_t pp = 0;
                    while (pp + 8 <= bestLodeBytes) {
                        uint32_t psz = 0;
                        memcpy(&psz, bestLode + pp + 4, 4);
                        if (memcmp(bestLode + pp, "PART", 4) == 0 && psz >= 32 && pp + 8 + psz <= bestLodeBytes) {
                            uint32_t pv[8] = {};
                            memcpy(pv, bestLode + pp + 8, 32);
                            uint32_t type = pv[0], nodeIdx = pv[1], mateIdx = pv[2], verbIdx = pv[3];
                            uint32_t vertOff = pv[4], vertCnt = pv[5], indeOff = pv[6], indeCnt = pv[7];
                            if (type == 1 && verbIdx < verbBuffers.size() && indeOff + indeCnt <= totalInde) {
                                const auto& vb = verbBuffers[verbIdx];
                                XMMATRIX m = (nodeIdx < nodeMats.size()) ? nodeMats[nodeIdx] : XMMatrixIdentity();
                                uint32_t baseVertex = static_cast<uint32_t>(mdlVerts.size());
                                ID3D11ShaderResourceView* partSrv = nullptr;
                                ID3D11ShaderResourceView* partLmSrv = nullptr;
                                float cr = 0.96f, cg = 0.96f, cb = 0.96f, ca = 1.0f;
                                bool partAlpha    = false;
                                bool partClip     = false;
                                bool partAdditive = false;
                                bool partExtGlass = false;
                                ID3D11ShaderResourceView* partSpecSrv = nullptr;
                                ID3D11ShaderResourceView* partBumpSrv = nullptr;
                                if (mateIdx < mates.size()) {
                                    const auto& mi = mates[mateIdx];
                                    std::string upperTex;
                                    if (mi.tidx >= 0 && static_cast<size_t>(mi.tidx) < outSrvs.size()) {
                                        partSrv = outSrvs[static_cast<size_t>(mi.tidx)];
                                    }
                                    if (mi.tidx >= 0 && static_cast<size_t>(mi.tidx) < texNames.size()) {
                                        upperTex = texNames[static_cast<size_t>(mi.tidx)];
                                        for (char& ch : upperTex) ch = static_cast<char>(toupper(static_cast<unsigned char>(ch)));
                                        // Bind dynamic tail-registration decal on NNUMBER / reg-plate materials
                                        if (!isStaticScenery && g_regDecalSrv &&
                                            (upperTex.find("NNUMBER") != std::string::npos ||
                                             upperTex.find("TAILNUM") != std::string::npos ||
                                             upperTex.find("REG_DECAL") != std::string::npos)) {
                                            partSrv = g_regDecalSrv;
                                        }
                                        // Auto-discover companion *_spec.dds / *_bump.dds maps for exterior aircraft
                                        if (!isStaticScenery && !texDir.empty()) {
                                            const std::string& orig = texNames[static_cast<size_t>(mi.tidx)];
                                            const size_t dot = orig.find_last_of('.');
                                            if (dot != std::string::npos && upperTex.find("_SPEC") == std::string::npos &&
                                                upperTex.find("_BUMP") == std::string::npos && upperTex.find("REFLECT") == std::string::npos &&
                                                upperTex.find("PROP") == std::string::npos && upperTex.find("LM") == std::string::npos) {
                                                const std::string stem = orig.substr(0, dot);
                                                auto probe = [&](const char* suffix) -> ID3D11ShaderResourceView* {
                                                    std::string cand = stem + suffix;
                                                    ID3D11ShaderResourceView* s = load_scenery_tex_cached(cand.c_str(), texDir.c_str());
                                                    if (!s && !g_activeAcFallbackTexDir.empty()) {
                                                        s = load_scenery_tex_cached(cand.c_str(), g_activeAcFallbackTexDir.c_str());
                                                    }
                                                    return s;
                                                };
                                                partSpecSrv = probe("_spec.dds");
                                                if (!partSpecSrv) partSpecSrv = probe("_Specular.dds");
                                                partBumpSrv = probe("_bump.dds");
                                                if (!partBumpSrv) partBumpSrv = probe("_Bump.dds");
                                            }
                                        }
                                    }
                                    // True FSX MDLX blend state: 5/6 (SRCALPHA/INVSRCALPHA), 5/4 (SRCALPHA/INVSRCCOLOR), 2/2 or 5/2 = ADDITIVE
                                    const bool hasSrcAlphaBlend = (mi.srcBlend == 5u && (mi.dstBlend == 6u || mi.dstBlend == 4u));
                                    const bool hasAdditiveBlend = ((mi.srcBlend == 2u && mi.dstBlend == 2u) || (mi.srcBlend == 5u && mi.dstBlend == 2u));
                                    const float effAlpha = mi.a * mi.finalAlpha;
                                    const bool isPropOrDecal = (upperTex.find("PROP") != std::string::npos ||
                                                                upperTex.find("ROTOR") != std::string::npos ||
                                                                upperTex.find("DECAL") != std::string::npos ||
                                                                upperTex.find("NNUMBER") != std::string::npos);
                                    const bool isReflectionTex = (upperTex.find("REFLECT") != std::string::npos);
                                    partExtGlass = (!isStaticScenery && !isPropOrDecal && !hasAdditiveBlend &&
                                                    (isReflectionTex || (effAlpha > 0.015f && effAlpha < 0.99f)));
                                    if (!isStaticScenery && hasAdditiveBlend) {
                                        partAlpha = true;
                                        partAdditive = true;
                                        cr = 1.0f; cg = 1.0f; cb = 1.0f; ca = 1.0f;
                                    } else if (!isStaticScenery && (hasSrcAlphaBlend || isPropOrDecal || isReflectionTex || (effAlpha > 0.01f && effAlpha < 0.99f))) {
                                        partAlpha = true;
                                        if (isReflectionTex) {
                                            // Keep FSX *_REFLECTION.DDS glass reflection overlays barely visible
                                            // (many aircraft author diff.a * finalAlpha <= 0.015 which would hide them)
                                            cr = 1.0f; cg = 1.0f; cb = 1.0f;
                                            float reflA = effAlpha * 0.45f;
                                            if (reflA < 0.045f) reflA = 0.045f;
                                            if (reflA > 0.085f) reflA = 0.085f;
                                            ca = reflA;
                                        } else if (effAlpha <= 0.015f) {
                                            // Fully transparent helper/proxy material (e.g. King Air m0)
                                            ca = 0.0f;
                                        } else if (isPropOrDecal) {
                                            // Keep true neutral color so prop blur discs & registration decals render cleanly
                                            cr = 1.0f; cg = 1.0f; cb = 1.0f;
                                            ca = effAlpha;
                                        } else if (effAlpha < 0.99f) {
                                            // Tinted translucent aircraft glass (exterior & VC canopy/HUD using diffuse.a * finalAlpha)
                                            cr = (mi.r * 1.25f > 0.14f) ? mi.r * 1.25f : 0.14f;
                                            cg = (mi.g * 1.25f > 0.20f) ? mi.g * 1.25f : 0.20f;
                                            cb = (mi.b * 1.25f > 0.24f) ? mi.b * 1.25f : 0.24f;
                                            ca = effAlpha * 0.55f;
                                        } else {
                                            // Texture-driven alpha (e.g. PROP_C172.DDS, transparent cut-outs)
                                            cr = 1.0f; cg = 1.0f; cb = 1.0f;
                                            ca = 1.0f;
                                        }
                                    } else if (isStaticScenery && (hasSrcAlphaBlend || (effAlpha > 0.01f && effAlpha < 0.99f))) {
                                        partAlpha = true;
                                        cr = mi.r; cg = mi.g; cb = mi.b; ca = effAlpha;
                                    }
                                    if (isStaticScenery && !upperTex.empty()) {
                                        if (upperTex.find("_ALPHA") != std::string::npos || upperTex.find("FENCE") != std::string::npos) {
                                            partClip = true;
                                        }
                                        const std::string& origNm = texNames[static_cast<size_t>(mi.tidx)];
                                        size_t dotPos = origNm.find_last_of('.');
                                        if (dotPos != std::string::npos && upperTex.find("_LM") == std::string::npos) {
                                            std::string lmNm = origNm.substr(0, dotPos) + "_LM" + origNm.substr(dotPos);
                                            partLmSrv = load_scenery_tex_cached(lmNm.c_str(), texDir.c_str());
                                            if (!partLmSrv) {
                                                std::string lmDds = origNm.substr(0, dotPos) + "_LM.dds";
                                                partLmSrv = load_scenery_tex_cached(lmDds.c_str(), texDir.c_str());
                                            }
                                        }
                                    }
                                }

                                // Use neutral white shading when textured so real C172_T.dds livery shows cleanly
                                if (!partSrv && !partAlpha && !isStaticScenery) {
                                    if (mateIdx == 2 || mateIdx == 5) { cr = 0.16f; cg = 0.22f; cb = 0.30f; }
                                    else if (mateIdx == 4 || mateIdx == 6) { cr = 0.20f; cg = 0.20f; cb = 0.22f; }
                                    else if (mateIdx == 3 || mateIdx == 7) { cr = 0.14f; cg = 0.24f; cb = 0.45f; }
                                } else if (isStaticScenery && !partSrv && mateIdx < mates.size()) {
                                    cr = mates[mateIdx].r; cg = mates[mateIdx].g; cb = mates[mateIdx].b;
                                }

                                for (uint32_t vi = 0; vi < vertCnt && (vertOff + vi) < vb.size(); ++vi) {
                                    const RawVert& rv = vb[vertOff + vi];
                                    XMVECTOR pWorld = XMVector3TransformCoord(XMVectorSet(rv.x, rv.y, rv.z, 1.0f), m);
                                    XMFLOAT3 pfWorld;
                                    XMStoreFloat3(&pfWorld, pWorld);
                                    if (pfWorld.y < mdlMinY) mdlMinY = pfWorld.y;
                                    {
                                        float ax = fabsf(pfWorld.x), az = fabsf(pfWorld.z);
                                        if (ax > mdlMaxAbs) mdlMaxAbs = ax;
                                        if (az > mdlMaxAbs) mdlMaxAbs = az;
                                    }
                                    float vx = rv.x, vy = rv.y, vz = rv.z;
                                    float nx = rv.nx, ny = rv.ny, nz = rv.nz;
                                    if (isStaticScenery) {
                                        vx = pfWorld.x; vy = pfWorld.y; vz = pfWorld.z;
                                        XMVECTOR nWorld = XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(rv.nx, rv.ny, rv.nz, 0.0f), m));
                                        XMFLOAT3 nf; XMStoreFloat3(&nf, nWorld);
                                        nx = nf.x; ny = nf.y; nz = nf.z;
                                    }
                                    float ndotl = nx * 0.4f + ny * 0.8f + nz * 0.4f;
                                    float shade = 0.62f + 0.38f * (ndotl > 0.0f ? ndotl : 0.0f);
                                    mdlVerts.push_back({vx, vy, vz, cr * shade, cg * shade, cb * shade, ca, rv.u, rv.v});
                                }
                                UINT startIdx = static_cast<UINT>(mdlIndices.size());
                                for (uint32_t ii = 0; ii + 2 < indeCnt; ii += 3) {
                                    uint16_t i0 = 0, i1 = 0, i2 = 0;
                                    memcpy(&i0, indePtr + (indeOff + ii) * 2, 2);
                                    memcpy(&i1, indePtr + (indeOff + ii + 1) * 2, 2);
                                    memcpy(&i2, indePtr + (indeOff + ii + 2) * 2, 2);
                                    if (i0 < vertCnt && i1 < vertCnt && i2 < vertCnt) {
                                        mdlIndices.push_back(baseVertex + i0);
                                        mdlIndices.push_back(baseVertex + i1);
                                        mdlIndices.push_back(baseVertex + i2);
                                    }
                                }
                                UINT addedIdx = static_cast<UINT>(mdlIndices.size()) - startIdx;
                                if (addedIdx > 0) {
                                    VisCond vcond = (!isStaticScenery && nodeIdx < outScen.size()) ? outScen[nodeIdx].vis : VIS_ALWAYS;
                                    if (vcond == VIS_PROP_BLUR || vcond == VIS_PROP_SLOW) partAlpha = true;
                                    newBatches.push_back({startIdx, addedIdx, partSrv, isStaticScenery ? 0u : nodeIdx, vcond, partAlpha, partClip, partLmSrv, partAdditive, partExtGlass, partSpecSrv, partBumpSrv});
                                }
                            }
                        }
                        pp += 8 + psz;
                    }
                }
            }
            break;
        }
        pos += 8 + csz;
    }

    if (mdlVerts.empty() || mdlIndices.empty()) return -1;

    if (*outVb) { (*outVb)->Release(); *outVb = nullptr; }
    if (*outIb) { (*outIb)->Release(); *outIb = nullptr; }

    D3D11_BUFFER_DESC vbd = {};
    vbd.ByteWidth = static_cast<UINT>(mdlVerts.size() * sizeof(VertexPosColor));
    vbd.Usage = D3D11_USAGE_IMMUTABLE;
    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA vInit = {mdlVerts.data(), 0, 0};
    if (FAILED(g_dev->CreateBuffer(&vbd, &vInit, outVb))) return -1;

    D3D11_BUFFER_DESC ibd = {};
    ibd.ByteWidth = static_cast<UINT>(mdlIndices.size() * sizeof(uint32_t));
    ibd.Usage = D3D11_USAGE_IMMUTABLE;
    ibd.BindFlags = D3D11_BIND_INDEX_BUFFER;
    D3D11_SUBRESOURCE_DATA iInit = {mdlIndices.data(), 0, 0};
    if (FAILED(g_dev->CreateBuffer(&ibd, &iInit, outIb))) return -1;

    outBatches = std::move(newBatches);
    *outIdxCount = static_cast<UINT>(mdlIndices.size());
    if (outCpuVerts) *outCpuVerts = std::move(mdlVerts);
    if (outCpuIndices) *outCpuIndices = std::move(mdlIndices);
    if (outMinY && mdlMinY < 1e8f) *outMinY = mdlMinY;
    if (outRadius && mdlMaxAbs > 0.5f) *outRadius = mdlMaxAbs;
    return static_cast<int>(*outIdxCount / 3);
}

static bool parse_fsx_fx_file(const char* fxBaseName, FsxFxDef& out) {
    out = {};
    if (!fxBaseName || !*fxBaseName) return false;
    std::string clean(fxBaseName);
    size_t comma = clean.find(',');
    if (comma != std::string::npos) clean = clean.substr(0, comma);
    while (!clean.empty() && isspace(static_cast<unsigned char>(clean.back()))) clean.pop_back();
    while (!clean.empty() && isspace(static_cast<unsigned char>(clean.front()))) clean.erase(clean.begin());
    if (clean.empty()) return false;
    if (clean.size() < 3 || _stricmp(clean.c_str() + clean.size() - 3, ".fx") != 0) clean += ".fx";

    char fxPath[MAX_PATH] = {};
    _snprintf_s(fxPath, sizeof(fxPath), _TRUNCATE, "%s\\Effects\\%s", get_fsx_root(), clean.c_str());
    FILE* f = nullptr;
    if (fopen_s(&f, fxPath, "r") != 0 || !f) return false;

    char line[512];
    std::string sec;
    std::string texName;
    bool gotEmitter0 = false, gotPart0 = false, gotAttr0 = false;
    while (fgets(line, sizeof(line), f)) {
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\r' || *p == '\n' || *p == '\0' || *p == ';') continue;
        if (*p == '[') {
            char* end = strchr(p, ']');
            if (end) sec.assign(p + 1, static_cast<size_t>(end - p - 1));
            continue;
        }
        char* eq = strchr(p, '=');
        if (!eq) continue;
        std::string key(p, static_cast<size_t>(eq - p));
        while (!key.empty() && isspace(static_cast<unsigned char>(key.back()))) key.pop_back();
        const char* val = eq + 1;
        while (*val == ' ' || *val == '\t') ++val;
        if (_stricmp(sec.c_str(), "Emitter.0") == 0) {
            gotEmitter0 = true;
            if (_stricmp(key.c_str(), "Y Particle Velocity") == 0) {
                float a = 0, b = 0;
                if (sscanf_s(val, "%f , %f", &a, &b) >= 1) out.velY = (b > a) ? 0.5f * (a + b) : a;
            } else if (_stricmp(key.c_str(), "Rate") == 0) {
                float a = 0, b = 0;
                if (sscanf_s(val, "%f , %f", &a, &b) >= 1) {
                    int cnt = static_cast<int>((a + (b > a ? b : a)) * 0.08f);
                    out.emitCount = (cnt < 4) ? 4 : (cnt > 24 ? 24 : cnt);
                }
            }
        } else if (_stricmp(sec.c_str(), "Particle.0") == 0) {
            gotPart0 = true;
            if (_stricmp(key.c_str(), "Lifetime") == 0) {
                float a = 1, b = 2;
                if (sscanf_s(val, "%f , %f", &a, &b) >= 1) {
                    out.lifeMin = (a > 0.1f) ? a : 0.1f;
                    out.lifeMax = (b >= out.lifeMin) ? b : out.lifeMin;
                }
            } else if (_stricmp(key.c_str(), "X Scale") == 0) {
                float a = 1, b = 1;
                if (sscanf_s(val, "%f , %f", &a, &b) >= 1) out.scale0 = (a + (b > a ? b : a)) * 0.5f;
            } else if (_stricmp(key.c_str(), "Fade In") == 0) {
                float a = 0;
                if (sscanf_s(val, "%f", &a) == 1) out.fadeIn = a;
            } else if (_stricmp(key.c_str(), "Fade Out") == 0) {
                float a = 0.5f;
                if (sscanf_s(val, "%f", &a) == 1) out.fadeOut = a;
            }
        } else if (_stricmp(sec.c_str(), "ParticleAttributes.0") == 0) {
            gotAttr0 = true;
            if (_stricmp(key.c_str(), "Blend Mode") == 0) {
                out.additive = (atoi(val) == 2);
            } else if (_stricmp(key.c_str(), "Texture") == 0) {
                texName = val;
                while (!texName.empty() && isspace(static_cast<unsigned char>(texName.back()))) texName.pop_back();
            } else if (_stricmp(key.c_str(), "Color Start") == 0) {
                int r=255, g=255, b=255, a=180;
                if (sscanf_s(val, "%d , %d , %d , %d", &r, &g, &b, &a) == 4) {
                    out.r0 = r / 255.0f; out.g0 = g / 255.0f; out.b0 = b / 255.0f; out.a0 = a / 255.0f;
                }
            } else if (_stricmp(key.c_str(), "Color End") == 0) {
                int r=255, g=255, b=255, a=0;
                if (sscanf_s(val, "%d , %d , %d , %d", &r, &g, &b, &a) == 4) {
                    out.r1 = r / 255.0f; out.g1 = g / 255.0f; out.b1 = b / 255.0f; out.a1 = a / 255.0f;
                }
            } else if (_stricmp(key.c_str(), "uv1") == 0) {
                float u=0, v=0;
                if (sscanf_s(val, "%f , %f", &u, &v) == 2) { out.u0 = u; out.v0 = v; }
            } else if (_stricmp(key.c_str(), "uv2") == 0) {
                float u=1, v=1;
                if (sscanf_s(val, "%f , %f", &u, &v) == 2) { out.u1 = u; out.v1 = v; }
            } else if (_stricmp(key.c_str(), "X Scale Goal") == 0) {
                float g = 0;
                if (sscanf_s(val, "%f", &g) == 1 && g > 0.01f) out.scale1 = g;
            }
        }
    }
    fclose(f);
    if (!gotEmitter0 || !gotPart0 || !gotAttr0) return false;
    if (out.scale1 < out.scale0) out.scale1 = out.scale0 * 1.5f;
    if (!texName.empty()) {
        std::string keyLow = texName;
        for (char& ch : keyLow) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
        auto it = g_fxTexCache.find(keyLow);
        if (it != g_fxTexCache.end()) {
            out.srv = it->second;
        } else {
            char tPath[MAX_PATH] = {};
            _snprintf_s(tPath, sizeof(tPath), _TRUNCATE, "%s\\Effects\\Texture\\%s", get_fsx_root(), texName.c_str());
            ID3D11ShaderResourceView* srv = load_fsx_texture_srv(tPath);
            g_fxTexCache[keyLow] = srv;
            out.srv = srv;
        }
    }
    out.loaded = (out.srv != nullptr);
    return out.loaded;
}

static void load_aircraft_effects_cfg(const std::string& aircraftDir) {
    g_fxTouchdown = {};
    g_fxWater = {};
    if (aircraftDir.empty()) return;
    std::string cfgPath = aircraftDir + "aircraft.cfg";
    FILE* f = nullptr;
    if (fopen_s(&f, cfgPath.c_str(), "r") != 0 || !f) return;
    char line[512];
    bool inEffects = false;
    std::string tdFx, waterFx;
    while (fgets(line, sizeof(line), f)) {
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\r' || *p == '\n' || *p == '\0' || *p == ';') continue;
        if (*p == '[') {
            char* end = strchr(p, ']');
            if (end) {
                std::string sec(p + 1, static_cast<size_t>(end - p - 1));
                inEffects = (_stricmp(sec.c_str(), "EFFECTS") == 0);
            }
            continue;
        }
        if (!inEffects) continue;
        char* eq = strchr(p, '=');
        if (!eq) continue;
        std::string key(p, static_cast<size_t>(eq - p));
        while (!key.empty() && isspace(static_cast<unsigned char>(key.back()))) key.pop_back();
        const char* val = eq + 1;
        while (*val == ' ' || *val == '\t') ++val;
        if (_stricmp(key.c_str(), "touchdown") == 0) tdFx = val;
        else if (_stricmp(key.c_str(), "water") == 0) waterFx = val;
    }
    fclose(f);
    if (!tdFx.empty()) parse_fsx_fx_file(tdFx.c_str(), g_fxTouchdown);
    if (!waterFx.empty()) parse_fsx_fx_file(waterFx.c_str(), g_fxWater);
}

static void build_aircraft_reg_decal(const std::string& atcId) {
    if (!g_dev || !g_ctx || atcId.empty()) return;
    if (g_regDecalSrv) { g_regDecalSrv->Release(); g_regDecalSrv = nullptr; }
    if (g_regDecalTex) { g_regDecalTex->Release(); g_regDecalTex = nullptr; }
    D3D11_TEXTURE2D_DESC td = {};
    td.Width = 256; td.Height = 64; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(g_dev->CreateTexture2D(&td, nullptr, &g_regDecalTex))) return;
    D3D11_SHADER_RESOURCE_VIEW_DESC sd = {};
    sd.Format = td.Format; sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D; sd.Texture2D.MipLevels = 1;
    if (FAILED(g_dev->CreateShaderResourceView(g_regDecalTex, &sd, &g_regDecalSrv))) return;

    BITMAPINFO bmi = {};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = 256; bmi.bmiHeader.biHeight = -64;
    bmi.bmiHeader.biPlanes = 1; bmi.bmiHeader.biBitCount = 32; bmi.bmiHeader.biCompression = BI_RGB;
    void* bits = nullptr;
    HDC dc = CreateCompatibleDC(nullptr);
    HBITMAP bmp = CreateDIBSection(dc, &bmi, DIB_RGB_COLORS, &bits, nullptr, 0);
    if (bmp && bits) {
        HGDIOBJ oldB = SelectObject(dc, bmp);
        RECT rc = {0, 0, 256, 64};
        HBRUSH bg = CreateSolidBrush(RGB(0, 0, 0));
        FillRect(dc, &rc, bg); DeleteObject(bg);
        SetBkMode(dc, TRANSPARENT);
        HFONT f = CreateFontA(46, 0, 0, 0, FW_BOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, VARIABLE_PITCH | FF_SWISS, "Arial");
        HGDIOBJ oldF = SelectObject(dc, f);
        SetTextColor(dc, RGB(255, 255, 255));
        DrawTextA(dc, atcId.c_str(), -1, &rc, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        GdiFlush();
        uint8_t* px = static_cast<uint8_t*>(bits);
        for (int i = 0; i < 256 * 64; ++i) {
            const uint8_t lum = px[i * 4 + 2];
            // Dark charcoal registration lettering with smooth anti-aliased alpha
            px[i * 4 + 0] = 28;
            px[i * 4 + 1] = 26;
            px[i * 4 + 2] = 22;
            px[i * 4 + 3] = (lum <= 16) ? 0 : lum;
        }
        g_ctx->UpdateSubresource(g_regDecalTex, 0, nullptr, bits, 256 * 4, 0);
        SelectObject(dc, oldF); DeleteObject(f);
        SelectObject(dc, oldB);
    }
    if (bmp) DeleteObject(bmp);
    DeleteDC(dc);
}

static void parse_aircraft_fltsim0(const std::string& acDir, std::string& outTextureSub, std::string& outAtcId) {
    outTextureSub.clear();
    outAtcId.clear();
    std::string cfgPath = acDir + "aircraft.cfg";
    FILE* f = fopen(cfgPath.c_str(), "rb");
    if (!f) return;
    char line[512];
    bool inFltsim0 = false;
    while (fgets(line, sizeof(line), f)) {
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '[' ) {
            char* end = strchr(p, ']');
            if (end) {
                std::string sec(p + 1, static_cast<size_t>(end - p - 1));
                inFltsim0 = (_stricmp(sec.c_str(), "fltsim.0") == 0);
            }
            continue;
        }
        if (!inFltsim0) continue;
        char* eq = strchr(p, '=');
        if (!eq) continue;
        std::string key(p, static_cast<size_t>(eq - p));
        while (!key.empty() && isspace(static_cast<unsigned char>(key.back()))) key.pop_back();
        std::string val(eq + 1);
        while (!val.empty() && (val.back() == '\r' || val.back() == '\n' || val.back() == ' ' || val.back() == '\t')) val.pop_back();
        while (!val.empty() && (val.front() == ' ' || val.front() == '\t')) val.erase(val.begin());
        if (_stricmp(key.c_str(), "texture") == 0) outTextureSub = val;
        else if (_stricmp(key.c_str(), "atc_id") == 0) outAtcId = val;
    }
    fclose(f);
}

int __cdecl G3D_LoadAircraftMDL(const char* mdlPath) {
    if (!mdlPath) return -1;
    FILE* f = fopen(mdlPath, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END); long fsize = ftell(f); fseek(f, 0, SEEK_SET);
    if (fsize < 24) { fclose(f); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);
    std::string mp(mdlPath), acDir, texDir;
    size_t s1 = mp.find_last_of("\\/");
    if (s1 != std::string::npos) {
        size_t s2 = mp.find_last_of("\\/", s1 - 1);
        if (s2 != std::string::npos) {
            acDir = mp.substr(0, s2 + 1);
            g_activeAcFallbackTexDir = acDir + "texture\\";
            std::string texSub, atcId;
            parse_aircraft_fltsim0(acDir, texSub, atcId);
            if (!texSub.empty()) {
                std::string cand = acDir + "texture." + texSub + "\\";
                if (GetFileAttributesA(cand.c_str()) != INVALID_FILE_ATTRIBUTES) texDir = cand;
            }
            if (texDir.empty()) {
                std::string t1 = acDir + "texture.1\\";
                texDir = (GetFileAttributesA(t1.c_str()) != INVALID_FILE_ATTRIBUTES) ? t1 : g_activeAcFallbackTexDir;
            }
            g_activeAircraftAtcId = atcId.empty() ? "N172SP" : atcId;
            build_aircraft_reg_decal(g_activeAircraftAtcId);
        }
    }
    load_aircraft_effects_cfg(acDir);
    return load_mdl_from_buffer(data.data(), data.size(), texDir.c_str(), false,
                                &g_mdlVb, &g_mdlIb, &g_mdlIdxCount, &g_mdlMinY,
                                g_mdlSrvs, g_mdlBatches, g_mdlScen, g_mdlBaseTrans, g_mdlStreams, g_mdlNodeMats,
                                nullptr, nullptr, &g_mdlRadius);
}

int __cdecl G3D_LoadCockpitMDL(const char* mdlPath) {
    if (!mdlPath) return -1;
    g_vcKind = VC_KIND_GENERIC;
    FILE* f = fopen(mdlPath, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END); long fsize = ftell(f); fseek(f, 0, SEEK_SET);
    if (fsize < 24) { fclose(f); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);
    std::string mp(mdlPath), texDir;
    size_t s1 = mp.find_last_of("\\/");
    if (s1 != std::string::npos) { size_t s2 = mp.find_last_of("\\/", s1 - 1); if (s2 != std::string::npos) texDir = mp.substr(0, s2 + 1) + "texture\\"; }
    return load_mdl_from_buffer(data.data(), data.size(), texDir.c_str(), false,
                                &g_vcVb, &g_vcIb, &g_vcIdxCount, nullptr,
                                g_vcSrvs, g_vcBatches, g_vcScen, g_vcBaseTrans, g_vcStreams, g_vcNodeMats,
                                &g_vcCpuVerts, &g_vcCpuIndices);
}

int __cdecl G3D_RegisterAiMDL(int slot, const char* mdlPath) {
    if (slot < 0 || slot >= kMaxAiMdlSlots || !mdlPath || !*mdlPath || !g_g3dReady || !g_dev) return -1;
    FILE* f = fopen(mdlPath, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END); long fsize = ftell(f); fseek(f, 0, SEEK_SET);
    if (fsize < 24) { fclose(f); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);
    std::string mp(mdlPath), texDir;
    size_t s1 = mp.find_last_of("\\/");
    if (s1 != std::string::npos) {
        size_t s2 = mp.find_last_of("\\/", s1 - 1);
        if (s2 != std::string::npos) texDir = mp.substr(0, s2 + 1) + "texture\\";
    }
    std::vector<MdlScenNode>   tmpScen;
    std::vector<XMFLOAT4X4>    tmpBase;
    std::vector<MdlAnimStream> tmpStreams;
    std::vector<XMMATRIX>      tmpNodeMats;
    StaticMdlAsset& a = g_aiMdlAssets[slot];
    int tris = load_mdl_from_buffer(data.data(), data.size(), texDir.c_str(), true,
                                    &a.vb, &a.ib, &a.idxCount, &a.minY,
                                    a.srvs, a.batches, tmpScen, tmpBase, tmpStreams, tmpNodeMats);
    return (tris > 0) ? 0 : -1;
}

void __cdecl G3D_UpdateAiTraffic(const FSX_AiDrawState* list, int count) {
    g_aiDrawList.clear();
    if (!list || count <= 0) return;
    int take = (count > 96) ? 96 : count;
    g_aiDrawList.assign(list, list + take);
}

void __cdecl G3D_SetJetways(const FSX_JetwayDrawState* list, int count) {
    g_jetwayDrawList.clear();
    if (!list || count <= 0) return;
    int take = (count > 16) ? 16 : count;
    g_jetwayDrawList.assign(list, list + take);
}

bool g_classicFsxClouds = true;

void __cdecl G3D_SetGraphicsOptions(int shadowsOn, int approachLightsOn) {
    g_shadowsOn = (shadowsOn != 0);
    g_approachLightsOn = (approachLightsOn != 0);
}

void __cdecl G3D_SetCloudMode(int classicMode) {
    g_classicFsxClouds = (classicMode != 0);
}

void __cdecl G3D_SetDynamicLighting(int enabled) {
    g_dynLightingOn = (enabled != 0);
}

void __cdecl G3D_SetTreeShadows(int enabled) {
    g_treeShadowsOn = (enabled != 0);
}

void __cdecl G3D_SetCockpitEyepoint(float x, float y, float z) {
    g_vcEyeX = x; g_vcEyeY = y; g_vcEyeZ = z;
}

void __cdecl G3D_SetSystemsAnim(float gearPos01, float mixture01, float propPitch01, float trimNeg1To1,
                                float spoilers01, int bat, int avn, int mag, int lightMask) {
    g_sysGearPos = gearPos01;
    g_sysMixture = mixture01;
    g_sysPropPitch = propPitch01;
    g_sysTrim = trimNeg1To1;
    g_sysSpoilers = spoilers01;
    g_sysBat = bat;
    g_sysAvn = avn;
    g_sysMag = mag;
    g_sysLights = lightMask;
}

int __cdecl G3D_RaycastCockpit(int mouseX, int mouseY, int winW, int winH,
                               int* outAction, float* outU, float* outV) {
    if (!g_g3dReady || g_cockpitMode != 1 || winW <= 0 || winH <= 0 ||
        g_vcCpuVerts.empty() || g_vcCpuIndices.empty() || g_vcBatches.empty()) {
        return -1;
    }
    const float kDegToRad = 3.14159265f / 180.0f;
    XMVECTOR eye = XMVectorSet(g_vcEyeX, g_vcEyeY, g_vcEyeZ, 1.0f);
    XMMATRIX headLook = XMMatrixRotationRollPitchYaw(g_camPitchOffsetDeg * kDegToRad, g_camYawOffsetDeg * kDegToRad, 0.0f);
    XMVECTOR fwd = XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(0.0f, 0.0f, 1.0f, 0.0f), headLook));
    XMVECTOR up  = XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f), headLook));
    XMMATRIX view = XMMatrixLookToLH(eye, fwd, up);
    XMMATRIX proj = XMMatrixPerspectiveFovLH(60.0f * kDegToRad, g_viewportAspect, 0.05f, 25.0f);
    XMMATRIX invVP = XMMatrixInverse(nullptr, view * proj);

    float ndcX = (2.0f * static_cast<float>(mouseX) / static_cast<float>(winW)) - 1.0f;
    float ndcY = 1.0f - (2.0f * static_cast<float>(mouseY) / static_cast<float>(winH));
    XMVECTOR pNear = XMVector3TransformCoord(XMVectorSet(ndcX, ndcY, 0.0f, 1.0f), invVP);
    XMVECTOR pFar  = XMVector3TransformCoord(XMVectorSet(ndcX, ndcY, 1.0f, 1.0f), invVP);
    XMVECTOR rayDir = XMVector3Normalize(pFar - pNear);

    float bestT = 1e9f;
    int bestAction = 0;
    float bestU = 0.0f, bestV = 0.0f;

    for (const auto& b : g_vcBatches) {
        if (b.vis == VIS_HIDDEN) continue;
        int act = 0;
        if (b.srv == g_vcSrv1 && g_vcSrv1 != nullptr) act = 1;
        else if (b.srv == g_vcSrv2 && g_vcSrv2 != nullptr) act = 2;
        else if (b.srv == g_vcB737Srv && g_vcB737Srv != nullptr) act = 3;
        else if (b.nodeIdx < g_vcScen.size()) {
            int16_t sid = g_vcScen[b.nodeIdx].streamId;
            if (sid >= 0 && static_cast<size_t>(sid) < g_vcStreams.size()) {
                switch (g_vcStreams[static_cast<size_t>(sid)].channel) {
                case ANIM_THROTTLE:     act = 100; break;
                case ANIM_FLAPS_HANDLE: act = 101; break;
                case ANIM_GEAR:         act = 102; break;
                case ANIM_MIXTURE:      act = 103; break;
                case ANIM_PROP_LEVER:   act = 104; break;
                case ANIM_TRIM:         act = 105; break;
                case ANIM_MASTER_BAT:   act = 106; break;
                case ANIM_AVIONICS:     act = 107; break;
                case ANIM_MAGNETOS:     act = 108; break;
                case ANIM_PARK_BRAKE:   act = 109; break;
                case ANIM_FUEL_SEL:     act = 110; break;
                case ANIM_LIGHT_SWITCH: act = 111; break;
                case ANIM_PITOT_HEAT:   act = 112; break;
                case ANIM_SPOILERS:     act = 113; break;
                case ANIM_AT_ARM:       act = 114; break;
                case ANIM_FD_SWITCH:    act = 115; break;
                default: break;
                }
            }
        }
        if (act == 0) continue;

        XMMATRIX nodeM = (b.nodeIdx < g_vcNodeMats.size()) ? g_vcNodeMats[b.nodeIdx] : XMMatrixIdentity();
        for (UINT ii = 0; ii + 2 < b.indexCount; ii += 3) {
            uint32_t i0 = g_vcCpuIndices[b.startIndex + ii + 0];
            uint32_t i1 = g_vcCpuIndices[b.startIndex + ii + 1];
            uint32_t i2 = g_vcCpuIndices[b.startIndex + ii + 2];
            if (i0 >= g_vcCpuVerts.size() || i1 >= g_vcCpuVerts.size() || i2 >= g_vcCpuVerts.size()) continue;
            const auto& v0 = g_vcCpuVerts[i0];
            const auto& v1 = g_vcCpuVerts[i1];
            const auto& v2 = g_vcCpuVerts[i2];
            XMVECTOR a = XMVector3TransformCoord(XMVectorSet(v0.x, v0.y, v0.z, 1.0f), nodeM);
            XMVECTOR bPt = XMVector3TransformCoord(XMVectorSet(v1.x, v1.y, v1.z, 1.0f), nodeM);
            XMVECTOR c = XMVector3TransformCoord(XMVectorSet(v2.x, v2.y, v2.z, 1.0f), nodeM);

            XMVECTOR e1 = bPt - a;
            XMVECTOR e2 = c - a;
            XMVECTOR pvec = XMVector3Cross(rayDir, e2);
            float det = XMVectorGetX(XMVector3Dot(e1, pvec));
            if (fabsf(det) < 1e-6f) continue;
            float invDet = 1.0f / det;
            XMVECTOR tvec = pNear - a;
            float uBary = XMVectorGetX(XMVector3Dot(tvec, pvec)) * invDet;
            if (uBary < 0.0f || uBary > 1.0f) continue;
            XMVECTOR qvec = XMVector3Cross(tvec, e1);
            float vBary = XMVectorGetX(XMVector3Dot(rayDir, qvec)) * invDet;
            if (vBary < 0.0f || uBary + vBary > 1.0f) continue;
            float tHit = XMVectorGetX(XMVector3Dot(e2, qvec)) * invDet;
            if (tHit > 0.02f && tHit < bestT) {
                bestT = tHit;
                bestAction = act;
                float wBary = 1.0f - uBary - vBary;
                bestU = wBary * v0.u + uBary * v1.u + vBary * v2.u;
                bestV = wBary * v0.v + uBary * v1.v + vBary * v2.v;
            }
        }
    }
    if (bestAction == 0 && g_vcKind == VC_KIND_B737 && g_vcB737Srv != nullptr) {
        // Locate the lower EICAS screen center in VC-local space from $737_1 UV [0.68..0.95, 0.52..0.79]
        float minEicasY = 1e9f;
        float ex = 0.0f, ey = 0.0f, ez = 0.0f;
        bool foundEicas = false;
        for (const auto& b : g_vcBatches) {
            if (b.vis == VIS_HIDDEN || b.srv != g_vcB737Srv) continue;
            XMMATRIX nodeM = (b.nodeIdx < g_vcNodeMats.size()) ? g_vcNodeMats[b.nodeIdx] : XMMatrixIdentity();
            for (UINT ii = 0; ii + 2 < b.indexCount; ii += 3) {
                uint32_t i0 = g_vcCpuIndices[b.startIndex + ii + 0];
                uint32_t i1 = g_vcCpuIndices[b.startIndex + ii + 1];
                uint32_t i2 = g_vcCpuIndices[b.startIndex + ii + 2];
                if (i0 >= g_vcCpuVerts.size() || i1 >= g_vcCpuVerts.size() || i2 >= g_vcCpuVerts.size()) continue;
                const auto& v0 = g_vcCpuVerts[i0];
                const auto& v1 = g_vcCpuVerts[i1];
                const auto& v2 = g_vcCpuVerts[i2];
                float cu = (v0.u + v1.u + v2.u) / 3.0f;
                float cv = (v0.v + v1.v + v2.v) / 3.0f;
                if (cu >= 0.68f && cu <= 0.95f && cv >= 0.52f && cv <= 0.79f) {
                    XMVECTOR p0 = XMVector3TransformCoord(XMVectorSet(v0.x, v0.y, v0.z, 1.0f), nodeM);
                    XMVECTOR p1 = XMVector3TransformCoord(XMVectorSet(v1.x, v1.y, v1.z, 1.0f), nodeM);
                    XMVECTOR p2 = XMVector3TransformCoord(XMVectorSet(v2.x, v2.y, v2.z, 1.0f), nodeM);
                    XMVECTOR cPt = (p0 + p1 + p2) * (1.0f / 3.0f);
                    float cy = XMVectorGetY(cPt);
                    if (cy < minEicasY) {
                        minEicasY = cy;
                        ex = XMVectorGetX(cPt);
                        ey = cy;
                        ez = XMVectorGetZ(cPt);
                        foundEicas = true;
                    }
                }
            }
        }
        if (foundEicas) {
            // Check ray intersection against the two dummy CDU units flanking the lower EICAS
            for (const auto& b : g_vcBatches) {
                if (b.vis == VIS_HIDDEN || b.srv == g_vcB737Srv) continue;
                XMMATRIX nodeM = (b.nodeIdx < g_vcNodeMats.size()) ? g_vcNodeMats[b.nodeIdx] : XMMatrixIdentity();
                for (UINT ii = 0; ii + 2 < b.indexCount; ii += 3) {
                    uint32_t i0 = g_vcCpuIndices[b.startIndex + ii + 0];
                    uint32_t i1 = g_vcCpuIndices[b.startIndex + ii + 1];
                    uint32_t i2 = g_vcCpuIndices[b.startIndex + ii + 2];
                    if (i0 >= g_vcCpuVerts.size() || i1 >= g_vcCpuVerts.size() || i2 >= g_vcCpuVerts.size()) continue;
                    const auto& v0 = g_vcCpuVerts[i0];
                    const auto& v1 = g_vcCpuVerts[i1];
                    const auto& v2 = g_vcCpuVerts[i2];
                    XMVECTOR a = XMVector3TransformCoord(XMVectorSet(v0.x, v0.y, v0.z, 1.0f), nodeM);
                    XMVECTOR bPt = XMVector3TransformCoord(XMVectorSet(v1.x, v1.y, v1.z, 1.0f), nodeM);
                    XMVECTOR c = XMVector3TransformCoord(XMVectorSet(v2.x, v2.y, v2.z, 1.0f), nodeM);
                    XMVECTOR e1 = bPt - a, e2 = c - a;
                    XMVECTOR pvec = XMVector3Cross(rayDir, e2);
                    float det = XMVectorGetX(XMVector3Dot(e1, pvec));
                    if (fabsf(det) < 1e-6f) continue;
                    float invDet = 1.0f / det;
                    XMVECTOR tvec = pNear - a;
                    float uBary = XMVectorGetX(XMVector3Dot(tvec, pvec)) * invDet;
                    if (uBary < 0.0f || uBary > 1.0f) continue;
                    XMVECTOR qvec = XMVector3Cross(tvec, e1);
                    float vBary = XMVectorGetX(XMVector3Dot(rayDir, qvec)) * invDet;
                    if (vBary < 0.0f || uBary + vBary > 1.0f) continue;
                    float tHit = XMVectorGetX(XMVector3Dot(e2, qvec)) * invDet;
                    if (tHit > 0.02f && tHit < bestT) {
                        XMVECTOR hitPt = pNear + rayDir * tHit;
                        float dx = XMVectorGetX(hitPt) - ex;
                        float dy = XMVectorGetY(hitPt) - ey;
                        float dz = XMVectorGetZ(hitPt) - ez;
                        const bool inLeftCdu  = (dx >= -0.34f && dx <= -0.07f && dy >= -0.15f && dy <= 0.17f && fabsf(dz) <= 0.18f);
                        const bool inRightCdu = (dx >=  0.07f && dx <=  0.34f && dy >= -0.15f && dy <= 0.17f && fabsf(dz) <= 0.18f);
                        if (inLeftCdu || inRightCdu) {
                            bestT = tHit;
                            bestAction = 116; // B737-800 FMC / MCDU dummy clickspot
                            bestU = inRightCdu ? 1.0f : 0.0f;
                            bestV = 0.0f;
                        }
                    }
                }
            }
        }
    }
    if (bestAction == 0) return -1;
    if (outAction) *outAction = bestAction;
    if (outU) *outU = bestU;
    if (outV) *outV = bestV;
    return 0;
}

int __cdecl G3D_RegisterStaticMDL(const uint8_t guid[16], const void* mdlBytes, uint32_t size, const char* primaryTexDir) {
    if (!guid || !mdlBytes || size < 24 || !g_g3dReady || !g_dev) return -1;
    std::string gkey(reinterpret_cast<const char*>(guid), 16);
    if (g_staticMdlAssets.count(gkey)) return 0;

    StaticMdlAsset asset = {};
    std::vector<MdlScenNode>   tmpScen;
    std::vector<XMFLOAT4X4>    tmpBase;
    std::vector<MdlAnimStream> tmpStreams;
    std::vector<XMMATRIX>      tmpNodeMats;
    int tris = load_mdl_from_buffer(static_cast<const uint8_t*>(mdlBytes), size, primaryTexDir, true,
                                    &asset.vb, &asset.ib, &asset.idxCount, nullptr,
                                    asset.srvs, asset.batches, tmpScen, tmpBase, tmpStreams, tmpNodeMats);
    if (tris < 0) return -1;
    g_staticMdlAssets[gkey] = std::move(asset);
    return 0;
}

void __cdecl G3D_AddStaticMDLPlacement(const uint8_t guid[16], float wx, float wy, float wz,
                                       float pitchDeg, float bankDeg, float headingDeg, float scale) {
    if (!guid) return;
    std::string gkey(reinterpret_cast<const char*>(guid), 16);
    if (!g_staticMdlAssets.count(gkey)) return;
    g_staticMdlPlacements.push_back({gkey, wx, wy, wz, pitchDeg, bankDeg, headingDeg, (scale > 0.01f ? scale : 1.0f)});
}

static inline XMMATRIX build_reverse_z_inf_lh(float fovYRad, float aspect, float zNear) {
    float h = 1.0f / tanf(fovYRad * 0.5f);
    float w = h / aspect;
    return XMMATRIX(
        w,    0.0f, 0.0f,  0.0f,
        0.0f, h,    0.0f,  0.0f,
        0.0f, 0.0f, 0.0f,  1.0f,
        0.0f, 0.0f, zNear, 0.0f
    );
}

int __cdecl G3D_RenderFrame(void) {
    if (!g_g3dReady || !g_ctx || !g_terrainVb || !g_terrainIb || !g_cb) return -1;
    {
        D3D11_VIEWPORT vp = {};
        UINT nvp = 1;
        g_ctx->RSGetViewports(&nvp, &vp);
        if (nvp > 0 && vp.Width > 1.0f && vp.Height > 1.0f) {
            g_viewportAspect = vp.Width / vp.Height;
        }
    }
    update_terrain_grid_around_camera();

    float groundH = terrain_height(g_mdlX, g_mdlZ);
    float gearClear = (g_vcKind == VC_KIND_C172) ? 0.48f
                    : (g_vcKind == VC_KIND_B737) ? 0.92f
                    : (g_vcKind == VC_KIND_KINGAIR) ? 0.08f : 0.68f;
    float minDrawY = groundH + gearClear - g_mdlMinY;
    float mdlDrawY = (g_mdlY < minDrawY) ? minDrawY : g_mdlY;

    const float kDegToRad = 3.14159265f / 180.0f;
    const float pitchRad = (-g_pitchDeg + g_camPitchOffsetDeg) * kDegToRad;
    const float yawRad   = (g_headingDeg + g_camYawOffsetDeg) * kDegToRad;
    const float rollRad  = -g_bankDeg * kDegToRad;

    XMMATRIX rot = XMMatrixRotationRollPitchYaw(pitchRad, yawRad, rollRad);
    XMVECTOR fwd = XMVector3TransformNormal(XMVectorSet(0.0f, 0.0f, 1.0f, 0.0f), rot);
    XMVECTOR up  = XMVector3TransformNormal(XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f), rot);
    XMVECTOR eye = XMVectorSet(g_camX, g_camAlt, g_camZ, 1.0f);
    XMMATRIX mdlWorld = XMMatrixRotationRollPitchYaw(-g_mdlPitch * kDegToRad, g_mdlHeading * kDegToRad, -g_mdlBank * kDegToRad)
                      * XMMatrixTranslation(g_mdlX, mdlDrawY, g_mdlZ);
    if (g_cockpitMode == 0 && g_chaseCam && g_mdlVb && g_mdlIb && g_mdlIdxCount > 0) {
        // 3rd-person chase / orbit camera around the user's Cessna 172
        XMMATRIX chaseRot = XMMatrixRotationRollPitchYaw((-g_mdlPitch + g_camPitchOffsetDeg) * kDegToRad,
                                                       (g_mdlHeading + g_camYawOffsetDeg) * kDegToRad, 0.0f);
        XMVECTOR chaseFwd = XMVector3TransformNormal(XMVectorSet(0.0f, 0.0f, 1.0f, 0.0f), chaseRot);
        XMVECTOR planePos = XMVectorSet(g_mdlX, mdlDrawY, g_mdlZ, 1.0f);
        float chaseDist = g_mdlRadius * 2.6f;
        if (chaseDist < 15.0f) chaseDist = 15.0f;
        if (chaseDist > 110.0f) chaseDist = 110.0f;
        float chaseUp = chaseDist * 0.26f;
        eye = planePos - chaseFwd * chaseDist + XMVectorSet(0.0f, chaseUp, 0.0f, 0.0f);
        if (fabsf(g_camYawOffsetDeg) > 0.1f || fabsf(g_camPitchOffsetDeg) > 0.1f) {
            fwd = XMVector3Normalize(planePos + XMVectorSet(0.0f, chaseUp * 0.25f, 0.0f, 0.0f) - eye);
        } else {
            fwd = XMVector3Normalize(planePos + chaseFwd * (chaseDist * 1.33f) - eye);
        }
        up  = XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);
    } else if (g_cockpitMode == 1) {
        // 3D Virtual Cockpit pilot eyepoint from aircraft.cfg [Views]
        eye = XMVector3TransformCoord(XMVectorSet(g_vcEyeX, g_vcEyeY, g_vcEyeZ, 1.0f), mdlWorld);
        XMMATRIX headLook = XMMatrixRotationRollPitchYaw(g_camPitchOffsetDeg * kDegToRad, g_camYawOffsetDeg * kDegToRad, 0.0f) * mdlWorld;
        fwd = XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(0.0f, 0.0f, 1.0f, 0.0f), headLook));
        up  = XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f), headLook));
    }

    XMMATRIX view = XMMatrixLookToLH(eye, fwd, up);
    XMMATRIX proj = build_reverse_z_inf_lh(60.0f * kDegToRad, g_viewportAspect, 2.0f);
    // Publish camera & reprojection matrices to g2d.dll for real DLAA depth+motion-vector pass
    {
        using SetCamMatsFn = void(__cdecl*)(const float*, const float*, const float*, const float*,
                                            const float*, const float*, const float*, const float*);
        static SetCamMatsFn s_setCamMats = nullptr;
        static bool s_resolvedCamMats = false;
        static XMMATRIX s_prevViewProj = XMMatrixIdentity();
        static bool s_havePrevVP = false;
        if (!s_resolvedCamMats && g_hG2d) {
            s_resolvedCamMats = true;
            s_setCamMats = reinterpret_cast<SetCamMatsFn>(
                reinterpret_cast<void*>(GetProcAddress(g_hG2d, MAKEINTRESOURCEA(38))));
        }
        XMMATRIX curVP = XMMatrixMultiply(view, proj);
        if (s_setCamMats) {
            XMMATRIX invP = XMMatrixInverse(nullptr, proj);
            XMMATRIX invVP = XMMatrixInverse(nullptr, curVP);
            XMMATRIX prevVP = s_havePrevVP ? s_prevViewProj : curVP;
            XMMATRIX clipToPrev = XMMatrixMultiply(invVP, prevVP);
            XMMATRIX prevToClip = XMMatrixInverse(nullptr, clipToPrev);
            XMFLOAT4X4 mP, mInvP, mC2P, mP2C;
            XMStoreFloat4x4(&mP, proj);
            XMStoreFloat4x4(&mInvP, invP);
            XMStoreFloat4x4(&mC2P, clipToPrev);
            XMStoreFloat4x4(&mP2C, prevToClip);
            XMVECTOR rgt = XMVector3Normalize(XMVector3Cross(up, fwd));
            XMFLOAT3 fPos, fFwd, fRgt, fUp;
            XMStoreFloat3(&fPos, eye);
            XMStoreFloat3(&fFwd, fwd);
            XMStoreFloat3(&fRgt, rgt);
            XMStoreFloat3(&fUp, up);
            s_setCamMats(&mP._11, &mInvP._11, &mC2P._11, &mP2C._11,
                         &fPos.x, &fFwd.x, &fRgt.x, &fUp.x);
        }
        s_prevViewProj = curVP;
        s_havePrevVP = true;
    }
    {
        static bool s_loggedProj = false;
        if (!s_loggedProj) {
            s_loggedProj = true;
            fprintf(stderr,
                    "[G3D] Projection: Reverse-Z Infinite LH (world zNear=2.0m, VC zNear=0.05m, depthFunc=GREATER_EQUAL, clearDepth=0.0) | samplers: aniso16x MipLODBias=0.0\n");
            fflush(stderr);
        }
    }

    FSX_SkyState skyState = {-0.55, 0.65, -0.52, 22000.0, 0.35, 220.0, 8.0, 15.0, 1500.0, 2600.0, 0, 0.0, 0.05};
    if (g_pGetSky) g_pGetSky(&skyState);

    // Advance world clock for animated water & cloud drift
    static LARGE_INTEGER s_prevClock = {};
    static double        s_clockFreq = 0.0;
    LARGE_INTEGER curClock = {};
    QueryPerformanceCounter(&curClock);
    if (s_clockFreq <= 0.0) {
        LARGE_INTEGER fq = {};
        QueryPerformanceFrequency(&fq);
        s_clockFreq = static_cast<double>(fq.QuadPart);
        s_prevClock = curClock;
    }
    double frameDt = static_cast<double>(curClock.QuadPart - s_prevClock.QuadPart) / s_clockFreq;
    s_prevClock = curClock;
    if (frameDt < 0.0 || frameDt > 0.1) frameDt = 1.0 / 60.0;
    g_worldTimeSec += frameDt;

    float visM = static_cast<float>(skyState.visibilityMeters);
    if (visM < 4000.0f) visM = 4000.0f;
    if (visM > 18500.0f) visM = 18500.0f;
    // Original FSX exponential FogPS scale distance (visM * 2.5 -> ~46 km clear weather).
    float fogStart = visM * 0.36f * 2.5f;
    float fogRange = visM * 2.5f;

    float sunY = static_cast<float>(skyState.sunDirY);
    float dayT = (sunY + 0.12f) / 0.37f;
    if (dayT < 0.0f) dayT = 0.0f; else if (dayT > 1.0f) dayT = 1.0f;
    float duskT = 1.0f - fabsf(sunY - 0.02f) * 6.0f;
    if (duskT < 0.0f) duskT = 0.0f;
    float fogR = 0.025f + (0.55f - 0.025f) * dayT + 0.38f * duskT;
    float fogG = 0.040f + (0.71f - 0.040f) * dayT + 0.10f * duskT;
    float fogB = 0.080f + (0.88f - 0.080f) * dayT - 0.12f * duskT;
    if (fogR > 1.0f) fogR = 1.0f;
    if (fogG > 1.0f) fogG = 1.0f;
    if (fogB < 0.02f) fogB = 0.02f;
    if (skyState.cloudCoverage > 0.65) {
        float ovcMix = static_cast<float>((skyState.cloudCoverage - 0.65) / 0.30);
        if (ovcMix > 1.0f) ovcMix = 1.0f;
        float gray = (0.08f + 0.44f * dayT) * (skyState.precipType > 0 ? 0.85f : 1.0f);
        fogR = fogR + (gray - fogR) * ovcMix * 0.85f;
        fogG = fogG + (gray * 1.02f - fogG) * ovcMix * 0.85f;
        fogB = fogB + (gray * 1.08f - fogB) * ovcMix * 0.85f;
    }

    FrameConstants fc = {};
    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
    XMStoreFloat4(&fc.camPos, eye);
    fc.camPos.w   = static_cast<float>(g_worldTimeSec);
    fc.texFlags   = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
    fc.sunDir     = XMFLOAT4(static_cast<float>(skyState.sunDirX), sunY, static_cast<float>(skyState.sunDirZ), fogRange);
    fc.fogColor   = XMFLOAT4(fogR, fogG, fogB, fogStart);
    fc.windParams = XMFLOAT4(static_cast<float>(skyState.windDirDeg * kDegToRad), static_cast<float>(skyState.windSpeedKts), 0.0f, 0.0f);
    fc.terrainRect = XMFLOAT4(g_terrainBaseX, g_terrainBaseZ, g_terrainInvSpan, g_hasWaterMask ? 1.0f : 0.0f);
    // Exact FSX WaterConstants.Xml / Water40Consts.fxh elevation-bucketed constants (LOW / MID / HIGH)
    {
        const float camAlt = (fc.camPos.y > 0.0f) ? fc.camPos.y : 0.0f;
        const XMFLOAT4 optLow (53.384f, 1.005f, 0.605f, 0.844f);
        const XMFLOAT4 optMid (69.513f, 1.004f, 0.719f, 0.838f);
        const XMFLOAT4 optHigh(69.513f, 1.004f, 0.719f, 0.844f);
        const XMFLOAT4 uvLow (3.847f, 3.563f, 1.822f, 5.0f * 4.21675f);
        const XMFLOAT4 uvMid (2.405f, 2.405f, 1.352f, 5.0f * 16.527f);
        const XMFLOAT4 uvHigh(1.248f, 1.248f, 0.674f, 5.0f * 0.100f);
        const XMFLOAT4 rotLow (141.516f, 331.488f, 62.388f, 156.600f);
        const XMFLOAT4 rotMid (141.516f, 330.804f, 62.388f, 156.024f);
        const XMFLOAT4 rotHigh(141.516f, 328.752f, 62.388f, 0.0f);
        const XMFLOAT4 blLow (0.757f, 0.751f, 0.567f, 0.6158f);
        const XMFLOAT4 blMid (0.751f, 0.746f, 0.723f, 0.0f);
        const XMFLOAT4 blHigh(0.746f, 0.746f, 0.682f, 0.0f);
        const XMFLOAT4 wndLow (1.0f, 1.0f, 0.599f, 0.4972f);
        const XMFLOAT4 wndMid (1.0f, 1.0f, 0.595f, 0.0f);
        const XMFLOAT4 wndHigh(1.0f, 1.0f, 0.595f, 0.023f);
        const XMFLOAT4 txLow (-1.283f, -1.423f, 1.074f, -2.8824f);
        const XMFLOAT4 txMid (-0.869f, -1.006f, 0.727f,  0.659f);
        const XMFLOAT4 txHigh(-0.728f, -0.798f, 0.589f, -1.000f);
        const XMFLOAT4 tyLow (1.004f, 1.838f, -0.036f,  2.7396f);
        const XMFLOAT4 tyMid (0.727f, 1.214f, -0.036f, -2.185f);
        const XMFLOAT4 tyHigh(0.312f, 0.935f, -0.036f,  1.000f);
        const bool isLowMid = (camAlt < 1000.0f);
        float f = isLowMid ? ((camAlt - 150.0f) / 850.0f) : ((camAlt - 1000.0f) / 1400.0f);
        if (f < 0.0f) f = 0.0f; else if (f > 1.0f) f = 1.0f;
        const XMFLOAT4& oA = isLowMid ? optLow : optMid;  const XMFLOAT4& oB = isLowMid ? optMid : optHigh;
        const XMFLOAT4& uA = isLowMid ? uvLow  : uvMid;   const XMFLOAT4& uB = isLowMid ? uvMid  : uvHigh;
        const XMFLOAT4& rA = isLowMid ? rotLow : rotMid;  const XMFLOAT4& rB = isLowMid ? rotMid : rotHigh;
        const XMFLOAT4& bA = isLowMid ? blLow  : blMid;   const XMFLOAT4& bB = isLowMid ? blMid  : blHigh;
        const XMFLOAT4& wA = isLowMid ? wndLow : wndMid;  const XMFLOAT4& wB = isLowMid ? wndMid : wndHigh;
        const XMFLOAT4& xA = isLowMid ? txLow  : txMid;   const XMFLOAT4& xB = isLowMid ? txMid  : txHigh;
        const XMFLOAT4& yA = isLowMid ? tyLow  : tyMid;   const XMFLOAT4& yB = isLowMid ? tyMid  : tyHigh;
        XMStoreFloat4(&fc.waterOpt,     XMVectorLerp(XMLoadFloat4(&oA), XMLoadFloat4(&oB), f));
        XMStoreFloat4(&fc.waterUvScale, XMVectorLerp(XMLoadFloat4(&uA), XMLoadFloat4(&uB), f));
        XMStoreFloat4(&fc.waterRotDeg,  XMVectorLerp(XMLoadFloat4(&rA), XMLoadFloat4(&rB), f));
        XMStoreFloat4(&fc.waterBlend,   XMVectorLerp(XMLoadFloat4(&bA), XMLoadFloat4(&bB), f));
        XMStoreFloat4(&fc.waterWind,    XMVectorLerp(XMLoadFloat4(&wA), XMLoadFloat4(&wB), f));
        XMStoreFloat4(&fc.waterTimeX,   XMVectorLerp(XMLoadFloat4(&xA), XMLoadFloat4(&xB), f));
        XMStoreFloat4(&fc.waterTimeY,   XMVectorLerp(XMLoadFloat4(&yA), XMLoadFloat4(&yB), f));
    }
    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
    fc.terrainRectInner = XMFLOAT4(g_wmInnerBaseX, g_wmInnerBaseZ, g_wmInnerInvSpan, g_hasWaterMaskInner ? 1.0f : 0.0f);
    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);

    UINT stride = sizeof(VertexPosColor);
    UINT offset = 0;
    g_ctx->IASetInputLayout(g_layout);
    g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    g_ctx->VSSetShader(g_vs, nullptr, 0);
    g_ctx->VSSetConstantBuffers(0, 1, &g_cb);
    g_ctx->PSSetShader(g_ps, nullptr, 0);
    g_ctx->PSSetConstantBuffers(0, 1, &g_cb);
    if (g_texSamp) g_ctx->PSSetSamplers(0, 1, &g_texSamp);
    if (g_clampSamp) g_ctx->PSSetSamplers(1, 1, &g_clampSamp);
    if (g_waterBumpSamp) g_ctx->PSSetSamplers(2, 1, &g_waterBumpSamp);
    if (g_shadowCmpSamp) g_ctx->PSSetSamplers(3, 1, &g_shadowCmpSamp);
    ID3D11ShaderResourceView* waterSrvs[7] = {g_waterTexSrv, g_waterTex2Srv, g_waterTex3Srv, g_waterDetSrv, g_waterCapSrv, g_waterMaskSrv, g_detTexSrv};
    g_ctx->PSSetShaderResources(4, 7, waterSrvs);
    g_ctx->PSSetShaderResources(17, 1, &g_waterMaskInnerSrv);
    ID3D11ShaderResourceView* cliffSrv = g_cliffTexSrv ? g_cliffTexSrv : g_cliffFallbackSrv;
    g_ctx->PSSetShaderResources(18, 1, &cliffSrv);

    // Dynamic Lighting & 2-Cascade Texel-Snapped CSM Shadow Pass (skipped completely when disabled)
    if (g_lightingCb) {
        openfsx::rendering::LightingFrameCB lcb = {};
        if (g_dynLightingOn && g_shadowVs && g_shadowCsmSrv && g_shadowCsmDsv[0] && g_shadowCsmDsv[1] && g_shadowCsmDsv[2] && g_dynLightsBuf) {
            // Upload active aircraft dynamic lights (Landing/Taxi spots + Nav/Strobe/Beacon points)
            openfsx::rendering::GpuDynamicLight lights[openfsx::rendering::kMaxDynamicLights] = {};
            uint32_t lCount = 0;
            auto pushLocalLight = [&](float lx, float ly, float lz, float dx, float dy, float dz,
                                      float r, float g, float b, float intensity, float range,
                                      uint32_t kind, float innerDeg, float outerDeg) {
                if (lCount >= openfsx::rendering::kMaxDynamicLights) return;
                auto& L = lights[lCount++];
                XMStoreFloat3(&L.positionWS, XMVector3TransformCoord(XMVectorSet(lx, ly, lz, 1.0f), mdlWorld));
                XMStoreFloat3(&L.directionWS, XMVector3Normalize(XMVector3TransformNormal(XMVectorSet(dx, dy, dz, 0.0f), mdlWorld)));
                L.range = range;
                L.color = XMFLOAT3(r, g, b);
                L.intensity = intensity;
                L.kind = kind;
                L.cosInnerCone = cosf(innerDeg * kDegToRad);
                L.cosOuterCone = cosf(outerDeg * kDegToRad);
                L.flags = 3u;
            };
            // Landing & taxi spot lights illuminate the runway ahead at night/dusk
            if ((g_sysLights & (1 << 2)) || sunY < 0.25f) {
                pushLocalLight( 0.0f, -0.35f,  2.8f, 0.0f, -0.11f, 1.0f, 1.0f, 0.96f, 0.86f, 2.8f, 240.0f, 1u, 11.0f, 26.0f);
                pushLocalLight( 0.0f, -0.55f,  2.4f, 0.0f, -0.18f, 1.0f, 1.0f, 0.92f, 0.78f, 1.8f, 100.0f, 1u, 22.0f, 44.0f);
            }
            if (sunY < 0.30f) {
                // Subtle realistic wingtip nav glows (red left / green right)
                pushLocalLight(-5.4f,  0.72f,  0.25f, 0, -1, 0, 1.0f, 0.12f, 0.10f, 0.55f, 9.0f, 0u, 0, 0);
                pushLocalLight( 5.4f,  0.72f,  0.25f, 0, -1, 0, 0.10f, 1.0f, 0.22f, 0.55f, 9.0f, 0u, 0, 0);
                // Crisp brief tail strobe & top beacon glints (never flood the whole aircraft/screen)
                float strobePulse = (fmod(g_worldTimeSec, 1.35) < 0.08) ? 0.75f : 0.0f;
                if (strobePulse > 0.0f) {
                    pushLocalLight(0.0f, 1.85f, -5.1f, 0, -1, 0, 0.95f, 0.98f, 1.0f, strobePulse, 10.0f, 0u, 0, 0);
                }
                float beaconPulse = (fmod(g_worldTimeSec + 0.5, 1.1) < 0.14) ? 0.65f : 0.0f;
                if (beaconPulse > 0.0f) {
                    pushLocalLight(0.0f, 1.95f, -1.2f, 0, -1, 0, 1.0f, 0.10f, 0.05f, beaconPulse, 8.0f, 0u, 0, 0);
                }
            }
            D3D11_MAPPED_SUBRESOURCE lm = {};
            if (SUCCEEDED(g_ctx->Map(g_dynLightsBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &lm))) {
                memcpy(lm.pData, lights, sizeof(lights));
                g_ctx->Unmap(g_dynLightsBuf, 0);
            }

            // Build 3 true world-space texel-snapped 4096x4096 cascades:
            //   0: 34 m   (aircraft + chase camera: ~1.66 cm/texel, crisp self-shadowing)
            //   1: 850 m  (airport/ramp + nearby buildings & trees: ~41.5 cm/texel)
            //   2: 2600 m (5.2 km diameter autogen buildings & trees: ~1.27 m/texel)
            XMVECTOR focusWS = XMVectorSet(g_mdlX, mdlDrawY, g_mdlZ, 1.0f);
            XMVECTOR sunDirV = XMVector3Normalize(XMVectorSet(
                static_cast<float>(skyState.sunDirX),
                (sunY > 0.06f) ? sunY : 0.06f,
                static_cast<float>(skyState.sunDirZ), 0.0f));
            const float radii[3] = {34.0f, 850.0f, 2600.0f};
            XMMATRIX lvp[3];
            for (UINT ci = 0; ci < 3; ++ci) {
                lvp[ci] = openfsx::rendering::BuildTexelSnappedCascade(focusWS, sunDirV, radii[ci], openfsx::rendering::kShadowMapSize);
                XMStoreFloat4x4(&lcb.lightViewProj[ci], XMMatrixTranspose(lvp[ci]));
            }
            // Keep split distances strictly inside cascade radii and tighten bias for D32_FLOAT
            // so thin rudder/tailplane surfaces don't bleed and distant buildings keep solid shadows.
            lcb.cascadeParams  = XMFLOAT4(30.0f, 800.0f, 1.0f / static_cast<float>(openfsx::rendering::kShadowMapSize), (dayT > 0.02f) ? (0.62f * dayT) : 0.0f);
            lcb.meta           = XMFLOAT4((sunY > -0.05f || lCount > 0) ? 1.0f : 0.0f, static_cast<float>(lCount), 0.00028f, 0.00038f);
            lcb.cascadeParams2 = XMFLOAT4(2500.0f, 0.00032f, 0.0f, 0.0f);

            // Render depth-only CSM slices when sun is above horizon
            if (sunY > 0.02f) {
                ID3D11ShaderResourceView* nullCsm = nullptr;
                g_ctx->PSSetShaderResources(14, 1, &nullCsm);

                ID3D11RenderTargetView* savedRtv = nullptr;
                ID3D11DepthStencilView* savedDsv = nullptr;
                g_ctx->OMGetRenderTargets(1, &savedRtv, &savedDsv);
                D3D11_VIEWPORT savedVp = {};
                UINT numVp = 1;
                g_ctx->RSGetViewports(&numVp, &savedVp);

                D3D11_VIEWPORT svp = {0.0f, 0.0f, static_cast<float>(openfsx::rendering::kShadowMapSize),
                                      static_cast<float>(openfsx::rendering::kShadowMapSize), 0.0f, 1.0f};
                g_ctx->RSSetViewports(1, &svp);
                if (g_rsShadow) g_ctx->RSSetState(g_rsShadow);
                g_ctx->OMSetDepthStencilState(g_dsShadow ? g_dsShadow : g_dsWorld, 0);
                g_ctx->VSSetShader(g_shadowVs, nullptr, 0);
                g_ctx->PSSetShader(nullptr, nullptr, 0);

                for (UINT ci = 0; ci < 3; ++ci) {
                    ID3D11RenderTargetView* noRtv = nullptr;
                    g_ctx->OMSetRenderTargets(1, &noRtv, g_shadowCsmDsv[ci]);
                    g_ctx->ClearDepthStencilView(g_shadowCsmDsv[ci], D3D11_CLEAR_DEPTH, 1.0f, 0);

                    // Exterior aircraft caster (cascades 0 & 1): filter hidden/alpha parts and apply
                    // real node transforms so bind-pose wheels/spinners/glass never cast stray shadow spots.
                    if (ci < 2 && g_mdlVb && g_mdlIb && g_mdlIdxCount > 0) {
                        g_ctx->IASetVertexBuffers(0, 1, &g_mdlVb, &stride, &offset);
                        g_ctx->IASetIndexBuffer(g_mdlIb, DXGI_FORMAT_R32_UINT, 0);
                        if (!g_mdlBatches.empty()) {
                            for (const auto& mb : g_mdlBatches) {
                                if (mb.isAlpha) continue;
                                if (mb.vis == VIS_HIDDEN || mb.vis == VIS_PROP_STILL ||
                                    mb.vis == VIS_PROP_SLOW || mb.vis == VIS_PROP_BLUR) continue;
                                XMMATRIX nm = (mb.nodeIdx < g_mdlNodeMats.size()) ? g_mdlNodeMats[mb.nodeIdx] : XMMatrixIdentity();
                                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(nm * mdlWorld * lvp[ci]));
                                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                                g_ctx->DrawIndexed(mb.indexCount, mb.startIndex, 0);
                            }
                        } else {
                            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(mdlWorld * lvp[ci]));
                            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                            g_ctx->DrawIndexed(g_mdlIdxCount, 0, 0);
                        }
                    }
                    // Autogen buildings & trees casters (cascade 1 mid-range + dedicated cascade 2 4096x4096)
                    if (ci >= 1) {
                        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(lvp[ci]));
                        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                        if (g_agnBldgVb && !g_agnBldgDrawList.empty()) {
                            g_ctx->IASetVertexBuffers(0, 1, &g_agnBldgVb, &stride, &offset);
                            for (const auto& b : g_agnBldgDrawList) {
                                g_ctx->Draw(b.vertexCount, b.startVertex);
                            }
                        }
                        if (g_treeShadowsOn && g_agnTreeVb && !g_agnTreeDrawList.empty()) {
                            g_ctx->IASetVertexBuffers(0, 1, &g_agnTreeVb, &stride, &offset);
                            if (g_shadowAlphaVs && g_shadowAlphaPs) {
                                g_ctx->VSSetShader(g_shadowAlphaVs, nullptr, 0);
                                g_ctx->PSSetShader(g_shadowAlphaPs, nullptr, 0);
                                if (g_texSamp) g_ctx->PSSetSamplers(0, 1, &g_texSamp);
                                for (const auto& b : g_agnTreeDrawList) {
                                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                                    g_ctx->Draw(b.vertexCount, b.startVertex);
                                }
                                g_ctx->VSSetShader(g_shadowVs, nullptr, 0);
                                g_ctx->PSSetShader(nullptr, nullptr, 0);
                            }
                        }
                    }
                }

                // Restore main render target, viewport & shaders
                g_ctx->OMSetRenderTargets(1, &savedRtv, savedDsv);
                if (savedRtv) savedRtv->Release();
                if (savedDsv) savedDsv->Release();
                if (numVp > 0) g_ctx->RSSetViewports(1, &savedVp);
                g_ctx->VSSetShader(g_vs, nullptr, 0);
                g_ctx->PSSetShader(g_ps, nullptr, 0);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            }
            // Dedicated tight 1024x1024 (~4m) VC shadow frustum in camera-relative local space
            // (matches VC rendering at line 9772: fc.worldMat = nm * mdlRotOnly, zero world offset!)
            bool useVcShadow = (g_cockpitMode == 1 && g_vcShadowDsv && g_vcShadowSrv && g_vcVb && g_vcIb && !g_vcBatches.empty() && sunY > 0.02f);
            if (useVcShadow) {
                XMMATRIX vcMdlRot = XMMatrixRotationRollPitchYaw(-g_mdlPitch * kDegToRad, g_mdlHeading * kDegToRad, -g_mdlBank * kDegToRad);
                XMVECTOR vcFocus = XMVector3TransformNormal(XMVectorSet(g_vcEyeX, g_vcEyeY, g_vcEyeZ, 1.0f), vcMdlRot);
                XMMATRIX vcLvp = openfsx::rendering::BuildTexelSnappedCascade(
                    vcFocus, sunDirV, openfsx::rendering::kVcShadowRadiusM, openfsx::rendering::kVcShadowMapSize);
                XMStoreFloat4x4(&lcb.lightViewProj[0], XMMatrixTranspose(vcLvp));
                XMStoreFloat4x4(&lcb.lightViewProj[1], XMMatrixTranspose(vcLvp));
                XMStoreFloat4x4(&lcb.lightViewProj[2], XMMatrixTranspose(vcLvp));
                lcb.cascadeParams  = XMFLOAT4(openfsx::rendering::kVcShadowRadiusM,
                                              openfsx::rendering::kVcShadowRadiusM,
                                              1.0f / static_cast<float>(openfsx::rendering::kVcShadowMapSize),
                                              (dayT > 0.02f) ? (0.58f * dayT) : 0.0f);
                lcb.cascadeParams2 = XMFLOAT4(openfsx::rendering::kVcShadowRadiusM, 0.00055f, 0.0f, 0.0f);

                ID3D11ShaderResourceView* nullCsm = nullptr;
                g_ctx->PSSetShaderResources(14, 1, &nullCsm);
                ID3D11RenderTargetView* savedRtv = nullptr;
                ID3D11DepthStencilView* savedDsv = nullptr;
                g_ctx->OMGetRenderTargets(1, &savedRtv, &savedDsv);
                D3D11_VIEWPORT savedVp = {};
                UINT numVp = 1;
                g_ctx->RSGetViewports(&numVp, &savedVp);

                D3D11_VIEWPORT vsvp = {0.0f, 0.0f, static_cast<float>(openfsx::rendering::kVcShadowMapSize),
                                       static_cast<float>(openfsx::rendering::kVcShadowMapSize), 0.0f, 1.0f};
                g_ctx->RSSetViewports(1, &vsvp);
                if (g_rsShadow) g_ctx->RSSetState(g_rsShadow);
                g_ctx->OMSetDepthStencilState(g_dsShadow ? g_dsShadow : g_dsWorld, 0);
                g_ctx->VSSetShader(g_shadowVs, nullptr, 0);
                g_ctx->PSSetShader(nullptr, nullptr, 0);

                ID3D11RenderTargetView* noRtv = nullptr;
                g_ctx->OMSetRenderTargets(1, &noRtv, g_vcShadowDsv);
                g_ctx->ClearDepthStencilView(g_vcShadowDsv, D3D11_CLEAR_DEPTH, 1.0f, 0);

                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(vcMdlRot * vcLvp));
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                g_ctx->IASetVertexBuffers(0, 1, &g_vcVb, &stride, &offset);
                g_ctx->IASetIndexBuffer(g_vcIb, DXGI_FORMAT_R32_UINT, 0);
                for (const auto& vb : g_vcBatches) {
                    // Only opaque structure (pillars, glare-shield, yokes) casts VC shadows; skip glass & backlit gauges
                    if (vb.isAlpha) continue;
                    if (vb.srv && (vb.srv == g_vcSrv1 || vb.srv == g_vcSrv2 || vb.srv == g_vcSrv3 ||
                                   vb.srv == g_vcSrv4 || vb.srv == g_vcB737Srv)) continue;
                    g_ctx->DrawIndexed(vb.indexCount, vb.startIndex, 0);
                }

                g_ctx->OMSetRenderTargets(1, &savedRtv, savedDsv);
                if (savedRtv) savedRtv->Release();
                if (savedDsv) savedDsv->Release();
                if (numVp > 0) g_ctx->RSSetViewports(1, &savedVp);
                g_ctx->VSSetShader(g_vs, nullptr, 0);
                g_ctx->PSSetShader(g_ps, nullptr, 0);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            }
            g_ctx->UpdateSubresource(g_lightingCb, 0, nullptr, &lcb, 0, 0);
            g_ctx->PSSetConstantBuffers(1, 1, &g_lightingCb);
            g_ctx->PSSetShaderResources(13, 1, &g_dynLightsSrv);
            g_ctx->PSSetShaderResources(14, 1, useVcShadow ? &g_vcShadowSrv : &g_shadowCsmSrv);
        } else {
            lcb.meta = XMFLOAT4(0.0f, 0.0f, 0.0f, 0.0f);
            g_ctx->UpdateSubresource(g_lightingCb, 0, nullptr, &lcb, 0, 0);
            g_ctx->PSSetConstantBuffers(1, 1, &g_lightingCb);
            ID3D11ShaderResourceView* nulls[2] = {nullptr, nullptr};
            g_ctx->PSSetShaderResources(13, 2, nulls);
        }
    }

    // Authentic FSX Water40.fx planar mirror reflection pass (640x360, mipmapped).
    // Mirrors the world across sea level (y = 0) using the exact main camera projection so
    // clouds, sky, and above-water terrain landmasses reflect 1-to-1 beneath their real positions.
    if (g_waterReflSrv && g_waterReflRtv && g_waterReflDsv) {
        ID3D11ShaderResourceView* nullRefl = nullptr;
        g_ctx->PSSetShaderResources(12, 1, &nullRefl);

        ID3D11RenderTargetView* savedRtv = nullptr;
        ID3D11DepthStencilView* savedDsv = nullptr;
        g_ctx->OMGetRenderTargets(1, &savedRtv, &savedDsv);
        D3D11_VIEWPORT savedVp = {};
        UINT numVp = 1;
        g_ctx->RSGetViewports(&numVp, &savedVp);

        D3D11_VIEWPORT reflVp = {0.0f, 0.0f, static_cast<float>(kWaterReflW), static_cast<float>(kWaterReflH), 0.0f, 1.0f};
        g_ctx->RSSetViewports(1, &reflVp);
        const float clearCol[4] = {fogR, fogG, fogB, 1.0f};
        g_ctx->OMSetRenderTargets(1, &g_waterReflRtv, g_waterReflDsv);
        g_ctx->ClearRenderTargetView(g_waterReflRtv, clearCol);
        g_ctx->ClearDepthStencilView(g_waterReflDsv, D3D11_CLEAR_DEPTH, 0.0f, 0);

        const float savedTerrW = fc.terrainRect.w;
        XMMATRIX reflMat = XMMatrixScaling(1.0f, -1.0f, 1.0f);
        XMMATRIX reflVP  = reflMat * view * proj;
        XMFLOAT3 rEyePos = {};
        XMStoreFloat3(&rEyePos, eye);

        // 1. Sky dome + cirrus (mirrored across y = 0)
        if (g_skyVb && g_skyVertCount > 0) {
            float ovcSkyMix = (skyState.cloudCoverage > 0.65) ? static_cast<float>((skyState.cloudCoverage - 0.65) / 0.25) : 0.0f;
            if (ovcSkyMix > 1.0f) ovcSkyMix = 1.0f;
            ID3D11ShaderResourceView* cirSrvR = nullptr;
            if (skyState.cloudCoverage >= 0.52)      cirSrvR = g_cirrusBknSrv ? g_cirrusBknSrv : g_cirrusScatSrv;
            else if (skyState.cloudCoverage > 0.42)  cirSrvR = g_cirrusVar1Srv ? g_cirrusVar1Srv : g_cirrusScatSrv;
            else                                     cirSrvR = g_cirrusScatSrv;
            float cirStrengthR = (skyState.cloudCoverage > 0.12 && skyState.cloudCoverage <= 0.78)
                ? ((skyState.cloudCoverage >= 0.52) ? 0.68f : 0.52f)
                : 0.0f;
            if (cirStrengthR > 0.0f && !cirSrvR) cirStrengthR = -cirStrengthR;

            XMMATRIX skyW = XMMatrixTranslation(rEyePos.x, rEyePos.y - 400.0f, rEyePos.z);
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(skyW * reflVP));
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(skyW));
            fc.texFlags = XMFLOAT4(g_skyTexSrv ? 1.0f : 0.0f, ovcSkyMix, cirStrengthR, 1.0f);
            fc.terrainRect.w = 0.0f;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            g_ctx->OMSetDepthStencilState(g_dsHud, 0);
            g_ctx->RSSetState(g_rsSolid);
            if (g_skyTexSrv) g_ctx->PSSetShaderResources(0, 1, &g_skyTexSrv);
            if (cirSrvR) g_ctx->PSSetShaderResources(1, 1, &cirSrvR);
            g_ctx->IASetVertexBuffers(0, 1, &g_skyVb, &stride, &offset);
            g_ctx->Draw(g_skyVertCount, 0);
            if (cirSrvR) { ID3D11ShaderResourceView* nullS = nullptr; g_ctx->PSSetShaderResources(1, 1, &nullS); }
        }

        // 2. Above-water terrain landmasses only (terrainRect.w = -1 discards y < 3.5m seabed/skirts)
        // Use the active quadtree LOD mesh (down to 34.4 m) instead of the coarse 550 m uniform grid
        // so coastal reflections never bleed out as blocky 550 m dark aprons over open water.
        const bool reflUseQt = (g_qtVb && g_qtIb && !g_qtBatches.empty());
        ID3D11Buffer* reflTerrVb = reflUseQt ? g_qtVb : g_terrainVb;
        ID3D11Buffer* reflTerrIb = reflUseQt ? g_qtIb : g_terrainIb;
        const auto& reflTerrBatches = reflUseQt ? g_qtBatches : g_terrainBatches;
        if (reflTerrVb && reflTerrIb) {
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(reflVP));
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
            fc.terrainRect.w = -1.0f;
            g_ctx->RSSetState(g_rsSolid);
            g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
            g_ctx->IASetVertexBuffers(0, 1, &reflTerrVb, &stride, &offset);
            g_ctx->IASetIndexBuffer(reflTerrIb, DXGI_FORMAT_R32_UINT, 0);
            if (!reflTerrBatches.empty()) {
                bool lastBlended = false;
                fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                for (const auto& b : reflTerrBatches) {
                    if (b.blended != lastBlended) {
                        fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, b.blended ? 1.0f : 0.0f, 0.0f, 0.0f);
                        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                        lastBlended = b.blended;
                    }
                    if (b.blended) g_ctx->PSSetShaderResources(0, 4, b.srv);
                    else if (b.srv[0]) g_ctx->PSSetShaderResources(0, 1, &b.srv[0]);
                    g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
                }
            } else if (g_terrainIdxCount > 0) {
                fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                if (g_terrainSrv) g_ctx->PSSetShaderResources(0, 1, &g_terrainSrv);
                g_ctx->DrawIndexed(g_terrainIdxCount, 0, 0);
            }
        }

        // 3. Clouds (exact FSX mirror-aligned .cld reflections)
        if (g_cldVb && g_lastCldVertCount > 0 && g_lastCldSrv) {
            const float blendF[4] = {0, 0, 0, 0};
            if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, blendF, 0xffffffff);
            if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
            g_ctx->RSSetState(g_rsSolid);
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(reflVP));
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
            fc.texFlags = XMFLOAT4(1.0f, 0.0f, 0.0f, 8.0f);
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            g_ctx->PSSetShaderResources(0, 1, &g_lastCldSrv);
            g_ctx->IASetVertexBuffers(0, 1, &g_cldVb, &stride, &offset);
            g_ctx->Draw(g_lastCldVertCount, 0);
            g_ctx->OMSetBlendState(nullptr, blendF, 0xffffffff);
        }

        g_ctx->OMSetRenderTargets(1, &savedRtv, savedDsv);
        if (savedRtv) savedRtv->Release();
        if (savedDsv) savedDsv->Release();
        if (numVp > 0) g_ctx->RSSetViewports(1, &savedVp);

        g_ctx->GenerateMips(g_waterReflSrv);
        g_ctx->PSSetShaderResources(12, 1, &g_waterReflSrv);

        // Restore main camera transform & flags
        fc.terrainRect.w = savedTerrW;
        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
    }

    // Clear render target to current atmospheric horizon/fog color so pixels past terrain mesh never show a dark navy band
    {
        ID3D11RenderTargetView* curRtv = nullptr;
        g_ctx->OMGetRenderTargets(1, &curRtv, nullptr);
        if (curRtv) {
            const float bgCol[4] = {fogR, fogG, fogB, 1.0f};
            g_ctx->ClearRenderTargetView(curRtv, bgCol);
            curRtv->Release();
        }
    }

    // Bucket 0a: Sky Dome (sun disc, Rayleigh horizon gradient, FSX sky texture)
    if (g_skyVb && g_skyVertCount > 0) {
        XMFLOAT3 eyePos = {};
        XMStoreFloat3(&eyePos, eye);
        XMMATRIX skyWorld = XMMatrixTranslation(eyePos.x, eyePos.y - 400.0f, eyePos.z);
        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(skyWorld * view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(skyWorld));
        float ovcSkyMix = (skyState.cloudCoverage > 0.65) ? static_cast<float>((skyState.cloudCoverage - 0.65) / 0.25) : 0.0f;
        if (ovcSkyMix > 1.0f) ovcSkyMix = 1.0f;
        // One distinct cirrus texture per weather case
        ID3D11ShaderResourceView* cirSrv = nullptr;
        if (skyState.cloudCoverage >= 0.52)      cirSrv = g_cirrusBknSrv ? g_cirrusBknSrv : g_cirrusScatSrv;   // Building Storms: cirrus_few.bmp
        else if (skyState.cloudCoverage > 0.42)  cirSrv = g_cirrusVar1Srv ? g_cirrusVar1Srv : g_cirrusScatSrv; // Scattered: cirrus_few01.bmp
        else                                     cirSrv = g_cirrusScatSrv;                                     // Fair Weather: cirrus_few02.bmp
        float cirStrength = (skyState.cloudCoverage > 0.12 && skyState.cloudCoverage <= 0.78)
            ? ((skyState.cloudCoverage >= 0.52) ? 0.68f : 0.52f)
            : 0.0f;
        if (cirStrength > 0.0f && !cirSrv) cirStrength = -cirStrength;
        fc.texFlags = XMFLOAT4(g_skyTexSrv ? 1.0f : 0.0f, ovcSkyMix, cirStrength, 1.0f);
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        g_ctx->OMSetDepthStencilState(g_dsHud, 0);
        if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
        if (g_skyTexSrv) g_ctx->PSSetShaderResources(0, 1, &g_skyTexSrv);
        if (cirSrv) g_ctx->PSSetShaderResources(1, 1, &cirSrv);
        g_ctx->IASetVertexBuffers(0, 1, &g_skyVb, &stride, &offset);
        g_ctx->Draw(g_skyVertCount, 0);
        if (cirSrv) { ID3D11ShaderResourceView* nullSrv = nullptr; g_ctx->PSSetShaderResources(1, 1, &nullSrv); }

        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
    }

    g_ctx->RSSetState(g_rsSolid);
    g_ctx->OMSetDepthStencilState(g_dsWorld, 0);

    // Bucket 0: 3D Perspective Terrain Mesh (Quadtree LOD 550m -> 34.375m when built, else uniform fallback)
    const bool useQt = (g_qtVb && g_qtIb && !g_qtBatches.empty());
    ID3D11Buffer* activeTerrVb = useQt ? g_qtVb : g_terrainVb;
    ID3D11Buffer* activeTerrIb = useQt ? g_qtIb : g_terrainIb;
    const auto& activeTerrBatches = useQt ? g_qtBatches : g_terrainBatches;
    const float savedWindZ = fc.windParams.z;
    const float savedTerrWindW = fc.windParams.w;
    fc.windParams.z = -1.0f; // Enable detail1.bmp micro-detail + macro anti-tiling for terrain
    fc.windParams.w = 0.0f;
    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
    g_ctx->IASetVertexBuffers(0, 1, &activeTerrVb, &stride, &offset);
    g_ctx->IASetIndexBuffer(activeTerrIb, DXGI_FORMAT_R32_UINT, 0);
    if (!activeTerrBatches.empty()) {
        bool lastBlended = false;
        bool lastHasLm = false;
        for (const auto& b : activeTerrBatches) {
            const bool hasLm = (b.lmSrv != nullptr);
            if (b.blended != lastBlended || hasLm != lastHasLm) {
                fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, b.blended ? 1.0f : 0.0f, 0.0f, 0.0f);
                fc.windParams.w = hasLm ? 1.0f : 0.0f;
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                lastBlended = b.blended;
                lastHasLm = hasLm;
            }
            if (b.blended) {
                g_ctx->PSSetShaderResources(0, 4, b.srv);
            } else if (b.srv[0]) {
                g_ctx->PSSetShaderResources(0, 1, &b.srv[0]);
            }
            if (hasLm) {
                g_ctx->PSSetShaderResources(11, 1, &b.lmSrv);
            }
            g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
            ++g_bucketDraws[BUCKET_TERRAIN];
        }
        if (lastBlended || lastHasLm || fc.terrainRect.w > 0.5f) {
            fc.texFlags = XMFLOAT4(g_terrainSrv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
            fc.windParams.w = savedTerrWindW;
            fc.terrainRect.w = 0.0f;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        }
    } else {
        if (g_terrainSrv) g_ctx->PSSetShaderResources(0, 1, &g_terrainSrv);
        g_ctx->DrawIndexed(g_terrainIdxCount, 0, 0);
        ++g_bucketDraws[BUCKET_TERRAIN];
        if (fc.terrainRect.w > 0.5f) {
            fc.terrainRect.w = 0.0f;
            fc.windParams.w = savedTerrWindW;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        }
    }

    // True FSX Layering Order:
    //   0  (base landclass quadtree) -> 0b (airport background grass) ->
    //   0p (photoreal resample imagery w/ water & blend masks) -> 0c (CVX vector roads/rivers/shores) ->
    //   1  (runways, taxiways, aprons, markings) -> 1b (autogen buildings & trees)

    // Bucket 0b: FSX Airport Background Polygons (lclookup Airport-remapped texture)
    if (!g_apBgVerts.empty() && g_apBgVb) {
        if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
        if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
        if (g_apBgDirty) {
            D3D11_MAPPED_SUBRESOURCE mapped = {};
            if (SUCCEEDED(g_ctx->Map(g_apBgVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                memcpy(mapped.pData, g_apBgVerts.data(), g_apBgVerts.size() * sizeof(VertexPosColor));
                g_ctx->Unmap(g_apBgVb, 0);
                g_apBgDirty = false;
            }
        }
        g_ctx->IASetVertexBuffers(0, 1, &g_apBgVb, &stride, &offset);
        for (const auto& b : g_apBgBatches) {
            if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
            g_ctx->Draw(b.vertexCount, b.startVertex);
            ++g_bucketDraws[BUCKET_TERRAIN];
        }
        if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
    }

    // Bucket 0p: FSX Photoreal Resample Imagery (PTC+MSHM day + _LM night draping)
    // Drawn above base landclass & generic airport background polygons with DepthWriteMask=ZERO (g_dsCloud)
    // so photoreal wins cleanly under runways/taxiways/CVX roads without Z-fighting or clipping wheels.
    if (!g_photoDrawList.empty() && g_photoVb) {
        if (g_rsApBg)   g_ctx->RSSetState(g_rsApBg);
        if (g_dsCloud)  g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
        if (g_bsAlpha)  g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
        g_ctx->IASetVertexBuffers(0, 1, &g_photoVb, &stride, &offset);
        const float pPrevW = fc.windParams.w;
        fc.terrainRect.w = 0.0f;
        fc.windParams.z = -2.0f; // photoreal: clamp edge sampler + subtle detail1.bmp, no macro tint/cliff override
        for (const auto& pd : g_photoDrawList) {
            fc.windParams.w = pd.lmSrv ? 1.0f : 0.0f;
            fc.texFlags = XMFLOAT4(1.0f, 0.0f, 0.0f, 0.0f);
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            if (pd.srv)   g_ctx->PSSetShaderResources(0, 1, &pd.srv);
            if (pd.lmSrv) g_ctx->PSSetShaderResources(11, 1, &pd.lmSrv);
            g_ctx->Draw(pd.vertexCount, pd.startVertex);
            ++g_bucketDraws[BUCKET_TERRAIN];
        }
        if (g_bsAlpha) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        fc.windParams.w = pPrevW;
    }
    fc.windParams.z = savedWindZ;
    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);

    // Bucket 0c: FSX CVX Vector Roads, Highways, Railroads, Flat Beaches & Animated Streams
    if (!g_vecStrips.empty() && g_vecVb) {
        if (g_vecDirty) {
            g_vecDrawList.clear();
            g_vecLmSrvs.clear();
            g_vecIsWater.clear();
            g_vecIsShore.clear();
            const int seaMonth = get_current_season_month();
            const bool isWinter = (seaMonth == 12 || seaMonth == 1 || seaMonth == 2);
            std::vector<VertexPosColor> flatVec;
            for (const auto& kv : g_vecStrips) {
                if (kv.second.empty()) continue;
                UINT startV = static_cast<UINT>(flatVec.size());
                UINT avail = (startV < kMaxVecVerts) ? (kMaxVecVerts - startV) : 0;
                UINT take = static_cast<UINT>(kv.second.size());
                if (take > avail) take = avail;
                if (take == 0) break;
                flatVec.insert(flatVec.end(), kv.second.begin(), kv.second.begin() + take);
                const bool isRiver = (kv.first == "__river_water__");
                const bool isShore = (kv.first == "__shore__");
                ID3D11ShaderResourceView* srv = nullptr;
                ID3D11ShaderResourceView* lmSrv = nullptr;
                if (isShore) {
                    srv = load_scenery_tex_cached("Scenery\\World\\Texture\\shoresu.bmp", nullptr);
                } else if (!isRiver) {
                    std::string texPath = kv.first;
                    if (isWinter) {
                        std::string hwPath = texPath;
                        size_t pos = hwPath.rfind("_su.bmp");
                        if (pos == std::string::npos) pos = hwPath.rfind("_SU.bmp");
                        if (pos != std::string::npos) {
                            hwPath.replace(pos, 7, "_hw.bmp");
                            srv = load_scenery_tex_cached(hwPath.c_str(), nullptr);
                        } else {
                            pos = hwPath.rfind("su.bmp");
                            if (pos != std::string::npos) {
                                hwPath.replace(pos, 6, "hw.bmp");
                                srv = load_scenery_tex_cached(hwPath.c_str(), nullptr);
                            }
                        }
                    }
                    if (!srv) srv = load_scenery_tex_cached(texPath.c_str(), nullptr);
                    if (!srv) srv = g_roadTexSrv;
                    // Resolve matching FSX _lm.bmp night streetlamp overlay if present
                    std::string baseLow = texPath;
                    for (char& ch : baseLow) ch = static_cast<char>(tolower(static_cast<unsigned char>(ch)));
                    const char* lmCandidates[3] = { nullptr, nullptr, nullptr };
                    std::string c1 = texPath, c2 = texPath, c3 = texPath;
                    size_t dot = c1.rfind('.');
                    if (dot != std::string::npos) {
                        c1 = c1.substr(0, dot) + "_lm.bmp";
                        lmCandidates[0] = c1.c_str();
                        if (dot >= 3 && (baseLow.compare(dot - 3, 3, "_su") == 0 || baseLow.compare(dot - 3, 3, "_hw") == 0)) {
                            c2 = texPath.substr(0, dot - 3) + "_lm.bmp";
                            lmCandidates[1] = c2.c_str();
                        }
                        if (dot >= 2 && (baseLow.compare(dot - 2, 2, "su") == 0 || baseLow.compare(dot - 2, 2, "hw") == 0)) {
                            c3 = texPath.substr(0, dot - 2) + "lm.bmp";
                            lmCandidates[2] = c3.c_str();
                        }
                    }
                    for (int ci = 0; ci < 3 && !lmSrv; ++ci) {
                        if (lmCandidates[ci]) lmSrv = load_scenery_tex_cached(lmCandidates[ci], nullptr);
                    }
                }
                g_vecDrawList.push_back({srv, startV, take});
                g_vecLmSrvs.push_back(lmSrv);
                g_vecIsWater.push_back(isRiver);
                g_vecIsShore.push_back(isShore);
            }
            if (!flatVec.empty()) {
                D3D11_MAPPED_SUBRESOURCE mapped = {};
                if (SUCCEEDED(g_ctx->Map(g_vecVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                    memcpy(mapped.pData, flatVec.data(), flatVec.size() * sizeof(VertexPosColor));
                    g_ctx->Unmap(g_vecVb, 0);
                }
            }
            g_vecDirty = false;
        }
        if (!g_vecDrawList.empty()) {
            g_ctx->IASetVertexBuffers(0, 1, &g_vecVb, &stride, &offset);
            const float prevWindZ = fc.windParams.z;
            const float prevWindW = fc.windParams.w;
            // Pass 0: rivers/streams & flat coastal beaches (alpha-blended, depth-write OFF).
            // Pass 1: curved roads/railroads on top with DXT5 alpha shoulders, detail1.bmp grain & _lm night lights.
            for (int pass = 0; pass < 2; ++pass) {
                const bool wantWaterOrShore = (pass == 0);
                if (wantWaterOrShore) {
                    if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
                    if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                    if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                } else {
                    if (g_rsRunway) g_ctx->RSSetState(g_rsRunway);
                    if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                    if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                }
                for (size_t bi = 0; bi < g_vecDrawList.size(); ++bi) {
                    const bool isRiver = (bi < g_vecIsWater.size() && g_vecIsWater[bi]);
                    const bool isShore = (bi < g_vecIsShore.size() && g_vecIsShore[bi]);
                    if ((isRiver || isShore) != wantWaterOrShore) continue;
                    const auto& b = g_vecDrawList[bi];
                    ID3D11ShaderResourceView* lmSrv = (bi < g_vecLmSrvs.size()) ? g_vecLmSrvs[bi] : nullptr;
                    fc.windParams.z = (!isRiver && !isShore) ? -1.0f : 0.0f;
                    fc.windParams.w = (!isRiver && !isShore && lmSrv) ? 1.0f : 0.0f;
                    fc.texFlags = isRiver
                        ? XMFLOAT4(0.0f, 0.0f, 0.0f, 7.0f)
                        : XMFLOAT4(b.srv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                    if (lmSrv) g_ctx->PSSetShaderResources(11, 1, &lmSrv);
                    g_ctx->Draw(b.vertexCount, b.startVertex);
                    ++g_bucketDraws[BUCKET_TERRAIN];
                }
                g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
            }
            fc.windParams.z = prevWindZ;
            fc.windParams.w = prevWindW;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        }
    }

    // Bucket 1: Real BGL Runways, Taxiways, Aprons, Roads, Buildings & Markings
    if ((!g_roadSurfVerts.empty() || !g_rwySurfVerts.empty() || !g_taxiSurfVerts.empty() ||
         !g_apronSurfVerts.empty() || !g_runwayVerts.empty() || !g_bldgSurfVerts.empty() ||
         !g_bldgRoofVerts.empty() || !g_signVerts.empty() || !g_rwyMarkVerts.empty() || !g_taxiMarkVerts.empty() ||
         !g_parkVerts.empty() || !g_lightVerts.empty() || !g_markingVerts.empty()) && g_runwayVb) {
        if (g_runwayDirty) {
            D3D11_MAPPED_SUBRESOURCE mapped = {};
            if (SUCCEEDED(g_ctx->Map(g_runwayVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                auto* dst = static_cast<VertexPosColor*>(mapped.pData);
                UINT posV = 0;
                auto appendV = [&](const std::vector<VertexPosColor>& v) {
                    UINT n = static_cast<UINT>(v.size());
                    if (posV + n > kMaxRunwayVerts) n = (posV < kMaxRunwayVerts) ? (kMaxRunwayVerts - posV) : 0;
                    if (n > 0) memcpy(dst + posV, v.data(), n * sizeof(VertexPosColor));
                    posV += n;
                };
                appendV(g_roadSurfVerts);
                appendV(g_taxiSurfVerts);
                appendV(g_apronSurfVerts);
                appendV(g_rwySurfVerts);
                appendV(g_runwayVerts);
                appendV(g_taxiMarkVerts);
                appendV(g_parkVerts);
                appendV(g_rwyMarkVerts);
                appendV(g_markingVerts);
                appendV(g_bldgSurfVerts);
                appendV(g_bldgRoofVerts);
                appendV(g_signVerts);
                appendV(g_lightVerts);
                g_ctx->Unmap(g_runwayVb, 0);
                g_runwayDirty = false;
            }
        }
        g_ctx->IASetVertexBuffers(0, 1, &g_runwayVb, &stride, &offset);
        UINT curOff = 0;
        auto drawSurf = [&](const std::vector<VertexPosColor>& v, ID3D11ShaderResourceView* srv, ID3D11RasterizerState* rs, float modeW = 0.0f, float bldgWin = 0.0f) {
            UINT n = static_cast<UINT>(v.size());
            if (n == 0) return;
            if (rs) g_ctx->RSSetState(rs);
            fc.texFlags = XMFLOAT4(srv ? 1.0f : 0.0f, 0.0f, 0.0f, modeW);
            fc.windParams.z = bldgWin;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            if (srv) g_ctx->PSSetShaderResources(0, 1, &srv);
            g_ctx->Draw(n, curOff);
            curOff += n;
        };
        auto drawSurfSpans = [&](const std::vector<VertexPosColor>& v, const std::vector<AirportSurfSpan>& spans,
                                 ID3D11ShaderResourceView* fallbackSrv, ID3D11RasterizerState* rs) {
            UINT totalN = static_cast<UINT>(v.size());
            if (totalN == 0) return;
            if (spans.empty()) {
                drawSurf(v, fallbackSrv, rs);
                return;
            }
            if (rs) g_ctx->RSSetState(rs);
            fc.windParams.z = 0.0f;
            UINT baseOff = curOff;
            UINT drawn = 0;
            for (const auto& sp : spans) {
                if (sp.vertCount == 0 || sp.startVert + sp.vertCount > totalN) continue;
                ID3D11ShaderResourceView* srv = get_fsx_surface_srv(sp.surface, fallbackSrv);
                fc.texFlags = XMFLOAT4(srv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                if (srv) g_ctx->PSSetShaderResources(0, 1, &srv);
                g_ctx->Draw(sp.vertCount, baseOff + sp.startVert);
                drawn += sp.vertCount;
            }
            curOff += (drawn > 0) ? totalN : 0;
            if (drawn == 0) {
                drawSurf(v, fallbackSrv, rs);
            }
        };
        // Ground layers use DepthWriteMask=ZERO in strict painter's order (Road -> Taxiway -> Apron -> Runway -> Markings)
        if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
        drawSurf(g_roadSurfVerts,  g_roadTexSrv,  g_rsRunway);
        drawSurfSpans(g_taxiSurfVerts,  g_taxiSurfSpans,  g_taxiTexSrv,  g_rsRunway);
        drawSurfSpans(g_apronSurfVerts, g_apronSurfSpans, g_apronTexSrv, g_rsRunway);
        drawSurfSpans(g_rwySurfVerts,   g_rwySurfSpans,   g_rwyTexSrv,   g_rsRunway);
        drawSurf(g_runwayVerts,    nullptr,       g_rsRunway);
        if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
        drawSurf(g_taxiMarkVerts,  g_taxiMarkTexSrv, g_rsMarkings);
        drawSurf(g_parkVerts,      g_parkTexSrv,     g_rsMarkings);
        drawSurf(g_rwyMarkVerts,   g_rwyMarkTexSrv,  g_rsMarkings);
        drawSurf(g_markingVerts,   nullptr,          g_rsMarkings);
        g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        drawSurf(g_bldgSurfVerts,  g_bldgTexSrv,  g_rsSolid, 0.0f, 1.0f);
        drawSurf(g_bldgRoofVerts,  g_roofTexSrv,  g_rsSolid);
        drawSurf(g_signVerts,      nullptr,       g_rsSolid);
        fc.windParams.z = 0.0f;
        if (g_approachLightsOn || sunY < 0.22f) {
            if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
            if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
            drawSurf(g_lightVerts, nullptr, g_rsApBg, 4.0f);
            g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
            if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        } else {
            curOff += static_cast<UINT>(g_lightVerts.size());
        }
        ++g_bucketDraws[BUCKET_OPAQUE];
    }

    // Bucket 1b-pre: Real FSX OBX GenericBuildings (textured by exact g3d.dll wall/roof tables)
    if (!g_gbBuckets.empty()) {
        if (g_gbDirty) {
            g_gbDrawList.clear();
            std::vector<VertexPosColor> flatVerts;
            for (auto& kv : g_gbBuckets) {
                if (kv.second.empty()) continue;
                g_gbDrawList.push_back({kv.first, kv.second});
                flatVerts.insert(flatVerts.end(), kv.second.begin(), kv.second.end());
            }
            UINT needVerts = static_cast<UINT>(flatVerts.size());
            if (needVerts > 0) {
                if (!g_gbVb || needVerts > g_gbVbCap) {
                    if (g_gbVb) { g_gbVb->Release(); g_gbVb = nullptr; }
                    g_gbVbCap = needVerts + 16384u;
                    D3D11_BUFFER_DESC vbd = {};
                    vbd.ByteWidth = g_gbVbCap * sizeof(VertexPosColor);
                    vbd.Usage = D3D11_USAGE_DYNAMIC;
                    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                    vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                    g_dev->CreateBuffer(&vbd, nullptr, &g_gbVb);
                }
                if (g_gbVb) {
                    D3D11_MAPPED_SUBRESOURCE mapped = {};
                    if (SUCCEEDED(g_ctx->Map(g_gbVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                        memcpy(mapped.pData, flatVerts.data(), needVerts * sizeof(VertexPosColor));
                        g_ctx->Unmap(g_gbVb, 0);
                    }
                }
            }
            g_gbDirty = false;
        }
        if (g_gbVb && !g_gbDrawList.empty()) {
            g_ctx->RSSetState(g_rsSolid);
            g_ctx->IASetVertexBuffers(0, 1, &g_gbVb, &stride, &offset);
            UINT vOff = 0;
            for (const auto& b : g_gbDrawList) {
                UINT n = static_cast<UINT>(b.verts.size());
                fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                g_ctx->Draw(n, vOff);
                vOff += n;
            }
            ++g_bucketDraws[BUCKET_OPAQUE];
        }
    }

    // Bucket 1b-mdl: Real FSX OBX LibraryObject MDLX Scenery Models (control towers, hangars, fuel stations, beacons)
    if (!g_staticMdlPlacements.empty()) {
        g_ctx->RSSetState(g_rsSolid);
        for (int pass = 0; pass < 2; ++pass) {
            bool wantAlpha = (pass == 1);
            if (wantAlpha && g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
            for (const auto& pl : g_staticMdlPlacements) {
                float dx = pl.wx - g_camX, dz = pl.wz - g_camZ;
                if (dx * dx + dz * dz > 17800.0f * 17800.0f) continue;
                auto itA = g_staticMdlAssets.find(pl.guidKey);
                if (itA == g_staticMdlAssets.end()) continue;
                const StaticMdlAsset& a = itA->second;
                if (!a.vb || !a.ib || a.batches.empty()) continue;

                XMMATRIX w = XMMatrixScaling(pl.scale, pl.scale, pl.scale)
                           * XMMatrixRotationRollPitchYaw(pl.pitchDeg * kDegToRad, pl.headingDeg * kDegToRad, pl.bankDeg * kDegToRad)
                           * XMMatrixTranslation(pl.wx, pl.wy, pl.wz);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(w * view * proj));
                XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(w));
                g_ctx->IASetVertexBuffers(0, 1, &a.vb, &stride, &offset);
                g_ctx->IASetIndexBuffer(a.ib, DXGI_FORMAT_R32_UINT, 0);
                for (const auto& b : a.batches) {
                    if (b.isAlpha != wantAlpha) continue;
                    bool useA2C = (b.alphaClip && !wantAlpha && g_bsAlphaToCov != nullptr);
                    if (useA2C) g_ctx->OMSetBlendState(g_bsAlphaToCov, nullptr, 0xffffffff);
                    fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, 0.0f, b.alphaClip ? 1.0f : 0.0f, 0.0f);
                    fc.windParams.w = b.lmSrv ? 1.0f : 0.0f;
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                    if (b.lmSrv) g_ctx->PSSetShaderResources(11, 1, &b.lmSrv);
                    g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
                    if (useA2C) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                }
            }
            if (wantAlpha) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        }
        fc.windParams.w = 0.0f;
        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        ++g_bucketDraws[BUCKET_OPAQUE];
    }

    // Bucket 1b-ai: Live AI Traffic Aircraft (parked, taxiing, taking off, landing)
    if (!g_aiDrawList.empty()) {
        g_ctx->RSSetState(g_rsSolid);
        for (int pass = 0; pass < 2; ++pass) {
            bool wantAlpha = (pass == 1);
            if (wantAlpha && g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
            for (const auto& ai : g_aiDrawList) {
                if (ai.slot < 0 || ai.slot >= kMaxAiMdlSlots) continue;
                const StaticMdlAsset& a = g_aiMdlAssets[ai.slot];
                if (!a.vb || !a.ib || a.batches.empty()) continue;
                float dx = ai.wx - g_camX, dz = ai.wz - g_camZ;
                if (dx * dx + dz * dz > 26000.0f * 26000.0f) continue;

                float drawY = ai.wy - a.minY;
                XMMATRIX w = XMMatrixRotationRollPitchYaw(-ai.pitchDeg * kDegToRad, ai.headingDeg * kDegToRad, -ai.bankDeg * kDegToRad)
                           * XMMatrixTranslation(ai.wx, drawY, ai.wz);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(w * view * proj));
                XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(w));
                g_ctx->IASetVertexBuffers(0, 1, &a.vb, &stride, &offset);
                g_ctx->IASetIndexBuffer(a.ib, DXGI_FORMAT_R32_UINT, 0);
                for (const auto& b : a.batches) {
                    if (b.isAlpha != wantAlpha) continue;
                    bool useA2C = (b.alphaClip && !wantAlpha && g_bsAlphaToCov != nullptr);
                    if (useA2C) g_ctx->OMSetBlendState(g_bsAlphaToCov, nullptr, 0xffffffff);
                    fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, 0.0f, b.alphaClip ? 1.0f : 0.0f, 0.0f);
                    fc.windParams.w = b.lmSrv ? 1.0f : 0.0f;
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                    if (b.lmSrv) g_ctx->PSSetShaderResources(11, 1, &b.lmSrv);
                    g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
                    if (useA2C) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                }
            }
            if (wantAlpha) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        }
        fc.windParams.w = 0.0f;
        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        ++g_bucketDraws[BUCKET_OPAQUE];
    }

    // Bucket 1b-jw: Animated Telescoping Airport Jetway Bridges (Ctrl+J)
    if (!g_jetwayDrawList.empty()) {
        std::vector<VertexPosColor> jwVerts;
        jwVerts.reserve(g_jetwayDrawList.size() * 144);
        auto pushJwBox = [&](float wx, float wy, float wz, float hdgDeg,
                             float lx0, float lx1, float ly0, float ly1, float lz0, float lz1,
                             float r, float g, float b) {
            float rad = hdgDeg * kDegToRad, sn = sinf(rad), cs = cosf(rad);
            auto xf = [&](float lx, float ly, float lz) -> XMFLOAT3 {
                return XMFLOAT3(wx + lx * cs + lz * sn, wy + ly, wz - lx * sn + lz * cs);
            };
            auto q = [&](XMFLOAT3 a, XMFLOAT3 b_, XMFLOAT3 c, XMFLOAT3 d, XMFLOAT3 /*n*/, float shade) {
                float cr = r * shade, cg = g * shade, cb = b * shade;
                jwVerts.push_back({a.x,  a.y,  a.z,  cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
                jwVerts.push_back({b_.x, b_.y, b_.z, cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
                jwVerts.push_back({c.x,  c.y,  c.z,  cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
                jwVerts.push_back({a.x,  a.y,  a.z,  cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
                jwVerts.push_back({c.x,  c.y,  c.z,  cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
                jwVerts.push_back({d.x,  d.y,  d.z,  cr, cg, cb, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
            };
            XMFLOAT3 p000 = xf(lx0, ly0, lz0), p100 = xf(lx1, ly0, lz0);
            XMFLOAT3 p110 = xf(lx1, ly1, lz0), p010 = xf(lx0, ly1, lz0);
            XMFLOAT3 p001 = xf(lx0, ly0, lz1), p101 = xf(lx1, ly0, lz1);
            XMFLOAT3 p111 = xf(lx1, ly1, lz1), p011 = xf(lx0, ly1, lz1);
            q(p001, p101, p111, p011, XMFLOAT3(sn, 0, cs), 0.96f);   // front
            q(p100, p000, p010, p110, XMFLOAT3(-sn, 0, -cs), 0.72f); // back
            q(p000, p001, p011, p010, XMFLOAT3(-cs, 0, sn), 0.85f);  // left
            q(p101, p100, p110, p111, XMFLOAT3(cs, 0, -sn), 0.82f);  // right
            q(p011, p111, p110, p010, XMFLOAT3(0, 1, 0), 1.00f);     // top
        };
        for (const auto& jw : g_jetwayDrawList) {
            float dx = jw.wx - g_camX, dz = jw.wz - g_camZ;
            if (dx * dx + dz * dz > 12000.0f * 12000.0f) continue;
            float ext = jw.progress * 11.0f;
            // Rotunda column
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg, -1.8f, 1.8f, 0.0f, 6.2f, -1.8f, 1.8f, 0.74f, 0.76f, 0.78f);
            // Outer fixed tunnel
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg, -1.55f, 1.55f, 3.2f, 5.9f, 1.2f, 10.5f, 0.80f, 0.82f, 0.84f);
            // Inner telescoping tunnel
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg, -1.35f, 1.35f, 3.35f, 5.75f, 5.0f + ext, 14.5f + ext, 0.70f, 0.73f, 0.76f);
            // Boarding cab + canopy rubber trim
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg, -1.6f, 1.6f, 3.05f, 6.0f, 14.2f + ext, 16.4f + ext, 0.24f, 0.26f, 0.30f);
            // Support legs / wheel bogie
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg, -1.1f, -0.7f, 0.0f, 3.4f, 12.6f + ext, 13.4f + ext, 0.32f, 0.34f, 0.36f);
            pushJwBox(jw.wx, jw.wy, jw.wz, jw.headingDeg,  0.7f,  1.1f, 0.0f, 3.4f, 12.6f + ext, 13.4f + ext, 0.32f, 0.34f, 0.36f);
        }
        if (!jwVerts.empty()) {
            UINT needBytes = static_cast<UINT>(jwVerts.size() * sizeof(VertexPosColor));
            if (!g_jetwayVb || needBytes > 16 * 144 * sizeof(VertexPosColor)) {
                if (g_jetwayVb) g_jetwayVb->Release();
                D3D11_BUFFER_DESC bd = {};
                bd.ByteWidth = (needBytes > 16 * 144 * sizeof(VertexPosColor)) ? needBytes : (16 * 144 * sizeof(VertexPosColor));
                bd.Usage = D3D11_USAGE_DYNAMIC;
                bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                g_dev->CreateBuffer(&bd, nullptr, &g_jetwayVb);
            }
            if (g_jetwayVb) {
                D3D11_MAPPED_SUBRESOURCE ms = {};
                if (SUCCEEDED(g_ctx->Map(g_jetwayVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &ms))) {
                    memcpy(ms.pData, jwVerts.data(), needBytes);
                    g_ctx->Unmap(g_jetwayVb, 0);
                    fc.texFlags = XMFLOAT4(0.0f, 0.0f, 0.0f, 0.0f);
                    fc.windParams.w = 0.0f;
                    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    g_ctx->IASetVertexBuffers(0, 1, &g_jetwayVb, &stride, &offset);
                    g_ctx->RSSetState(g_rsSolid);
                    g_ctx->Draw(static_cast<UINT>(jwVerts.size()), 0);
                }
            }
        }
    }

    // Bucket 1b: Real FSX Textured .agn Autogen Buildings, Roofs, Library Objects & Vegetation Trees
    if (g_apBgVerts.size() != g_agnLastApBgCount) {
        rebuild_autogen_around_camera();
    }
    if (!g_agnBldgBucketsCpu.empty() || !g_agnTreeBucketsCpu.empty()) {
        g_ctx->RSSetState(g_rsSolid);
        if (g_agnDirty) {
            auto rebuildGpuBuckets = [&](const std::vector<AgnTexBucketCpu>& src, ID3D11Buffer* vb,
                                         UINT maxVerts, std::vector<AgnTexBucketGpu>& outGpu,
                                         ID3D11ShaderResourceView* fallbackSrv) {
                outGpu.clear();
                if (!vb || src.empty()) return;
                std::vector<VertexPosColor> flat;
                for (const auto& b : src) {
                    if (b.verts.empty()) continue;
                    UINT startV = static_cast<UINT>(flat.size());
                    UINT avail = (startV < maxVerts) ? (maxVerts - startV) : 0;
                    UINT take = static_cast<UINT>(b.verts.size());
                    if (take > avail) take = avail;
                    if (take == 0) break;
                    flat.insert(flat.end(), b.verts.begin(), b.verts.begin() + take);
                    ID3D11ShaderResourceView* srv = load_scenery_tex_cached(b.texRelPath.c_str(), nullptr);
                    if (!srv) srv = fallbackSrv;
                    outGpu.push_back({srv, startV, take});
                }
                if (!flat.empty()) {
                    D3D11_MAPPED_SUBRESOURCE mapped = {};
                    if (SUCCEEDED(g_ctx->Map(vb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
                        memcpy(mapped.pData, flat.data(), flat.size() * sizeof(VertexPosColor));
                        g_ctx->Unmap(vb, 0);
                    }
                }
            };
            rebuildGpuBuckets(g_agnBldgBucketsCpu, g_agnBldgVb, kMaxAgnBldgVerts, g_agnBldgDrawList, g_bldgTexSrv);
            rebuildGpuBuckets(g_agnTreeBucketsCpu, g_agnTreeVb, kMaxAgnTreeVerts, g_agnTreeDrawList, g_treeTexSrv);
            g_agnDirty = false;
        }
        auto drawGpuBuckets = [&](ID3D11Buffer* vb, const std::vector<AgnTexBucketGpu>& list, float alphaClip, float bldgWin) {
            if (!vb || list.empty()) return;
            g_ctx->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
            for (const auto& b : list) {
                fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, 0.0f, alphaClip, 0.0f);
                fc.windParams.z = bldgWin;
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                g_ctx->Draw(b.vertexCount, b.startVertex);
                ++g_bucketDraws[BUCKET_OPAQUE];
            }
        };
        drawGpuBuckets(g_agnBldgVb, g_agnBldgDrawList, 0.0f, 1.0f);
        if (g_bsAlphaToCov) g_ctx->OMSetBlendState(g_bsAlphaToCov, nullptr, 0xffffffff);
        drawGpuBuckets(g_agnTreeVb, g_agnTreeDrawList, 1.0f, 0.0f);
        if (g_bsAlphaToCov) g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        fc.windParams.z = 0.0f;
    }

    // Advance propeller/wheel/flaps animation timers in all camera modes
    {
        LARGE_INTEGER nowQ = {};
        QueryPerformanceCounter(&nowQ);
        if (g_animQpcFreq <= 0.0) {
            LARGE_INTEGER fq = {};
            QueryPerformanceFrequency(&fq);
            g_animQpcFreq = static_cast<double>(fq.QuadPart);
            g_animPrevQpc = nowQ;
        }
        double animDt = static_cast<double>(nowQ.QuadPart - g_animPrevQpc.QuadPart) / g_animQpcFreq;
        g_animPrevQpc = nowQ;
        if (animDt < 0.0 || animDt > 0.1) animDt = 1.0 / 60.0;

        g_propPhase01 = fmod(g_propPhase01 + (g_animPropRpm / 60.0) * animDt, 1.0);
        if (g_animOnGround && g_animSpeedKts > 0.2) {
            double mps = g_animSpeedKts * 0.514444;
            g_wheelPhase01 = fmod(g_wheelPhase01 + (mps / 1.25) * animDt, 1.0);
        }
        double flapStep = 0.25 * animDt;
        if (g_animFlapsCur < g_animFlaps) {
            g_animFlapsCur = (g_animFlapsCur + flapStep > g_animFlaps) ? g_animFlaps : (g_animFlapsCur + flapStep);
        } else if (g_animFlapsCur > g_animFlaps) {
            g_animFlapsCur = (g_animFlapsCur - flapStep < g_animFlaps) ? g_animFlaps : (g_animFlapsCur - flapStep);
        }
    }
    double propPct = (g_animPropRpm / 2700.0) * 100.0;
    double wheelRpm = g_animOnGround ? (g_animSpeedKts * 25.0) : 0.0;

    // Bucket 1 (cont): Real FSX .mdl User Aircraft Mesh (exterior in Chase mode only)
    if (g_cockpitMode == 0 && g_mdlVb && g_mdlIb && g_mdlIdxCount > 0) {
        g_ctx->RSSetState(g_rsSolid);

        auto sampleStream = [&](const MdlAnimStream& st, float tVal, XMMATRIX baseMat) -> XMMATRIX {
            XMMATRIX rotM = XMMatrixIdentity();
            if (!st.rotKeys.empty()) {
                XMVECTOR q = XMVectorSet(st.rotKeys[0].qx, st.rotKeys[0].qy, st.rotKeys[0].qz, st.rotKeys[0].qw);
                for (size_t k = 1; k < st.rotKeys.size(); ++k) {
                    if (tVal <= st.rotKeys[k].t) {
                        float span = st.rotKeys[k].t - st.rotKeys[k - 1].t;
                        float frac = (span > 1e-5f) ? ((tVal - st.rotKeys[k - 1].t) / span) : 0.0f;
                        XMVECTOR q0 = XMVectorSet(st.rotKeys[k - 1].qx, st.rotKeys[k - 1].qy, st.rotKeys[k - 1].qz, st.rotKeys[k - 1].qw);
                        XMVECTOR q1 = XMVectorSet(st.rotKeys[k].qx, st.rotKeys[k].qy, st.rotKeys[k].qz, st.rotKeys[k].qw);
                        q = XMQuaternionSlerp(q0, q1, frac);
                        break;
                    }
                    q = XMVectorSet(st.rotKeys[k].qx, st.rotKeys[k].qy, st.rotKeys[k].qz, st.rotKeys[k].qw);
                }
                rotM = XMMatrixRotationQuaternion(q);
            }
            XMMATRIX trnM = XMMatrixIdentity();
            if (!st.transKeys.empty()) {
                float tx = st.transKeys[0].x, ty = st.transKeys[0].y, tz = st.transKeys[0].z;
                for (size_t k = 1; k < st.transKeys.size(); ++k) {
                    if (tVal <= st.transKeys[k].t) {
                        float span = st.transKeys[k].t - st.transKeys[k - 1].t;
                        float frac = (span > 1e-5f) ? ((tVal - st.transKeys[k - 1].t) / span) : 0.0f;
                        tx = st.transKeys[k - 1].x + (st.transKeys[k].x - st.transKeys[k - 1].x) * frac;
                        ty = st.transKeys[k - 1].y + (st.transKeys[k].y - st.transKeys[k - 1].y) * frac;
                        tz = st.transKeys[k - 1].z + (st.transKeys[k].z - st.transKeys[k - 1].z) * frac;
                        break;
                    }
                    tx = st.transKeys[k].x; ty = st.transKeys[k].y; tz = st.transKeys[k].z;
                }
                trnM = XMMatrixTranslation(tx, ty, tz);
            }
            return rotM * trnM * baseMat;
        };

        if (!g_mdlScen.empty() && !g_mdlBaseTrans.empty()) {
            std::vector<bool> vis(g_mdlScen.size(), false);
            auto evalNode = [&](auto& self, int32_t idx, XMMATRIX parentMat) -> void {
                if (idx < 0 || static_cast<size_t>(idx) >= g_mdlScen.size()) return;
                const auto& sn = g_mdlScen[static_cast<size_t>(idx)];
                XMMATRIX cur = parentMat;
                if (!vis[static_cast<size_t>(idx)]) {
                    vis[static_cast<size_t>(idx)] = true;
                    XMMATRIX base = (sn.tranIdx < g_mdlBaseTrans.size()) ? XMLoadFloat4x4(&g_mdlBaseTrans[sn.tranIdx]) : XMMatrixIdentity();
                    if (sn.streamId >= 0 && static_cast<size_t>(sn.streamId) < g_mdlStreams.size()) {
                        const auto& st = g_mdlStreams[static_cast<size_t>(sn.streamId)];
                        if (st.channel != ANIM_NONE) {
                            double norm = 0.5;
                            switch (st.channel) {
                            case ANIM_PROP:      norm = g_propPhase01; break;
                            case ANIM_WHEEL:     norm = g_wheelPhase01; break;
                            case ANIM_ELEVATOR:  norm = 0.5 + g_animElev * 0.5; break;
                            case ANIM_AILERON_L: norm = 0.5 - g_animAil  * 0.5; break;
                            case ANIM_AILERON_R: norm = 0.5 + g_animAil  * 0.5; break;
                            case ANIM_RUDDER:    norm = 0.5 + g_animRud  * 0.5; break;
                            case ANIM_STEER:     norm = 0.5 + (g_animOnGround ? g_animRud * 0.5 : 0.0); break;
                            case ANIM_FLAPS:     norm = g_animFlapsCur; break;
                            case ANIM_GEAR:
                                // FSX GEAR ANIMATION POSITION runs 0 (up) -> 100 (down) -> 200 (strut compressed).
                                norm = (st.length >= 150.0f)
                                    ? g_sysGearPos * (g_animOnGround ? 0.56 : 0.50)
                                    : g_sysGearPos;
                                break;
                            case ANIM_SPOILERS:  norm = g_sysSpoilers; break;
                            case ANIM_TRIM:      norm = 0.5 + g_sysTrim * 0.5; break;
                            default: break;
                            }
                            if (norm < 0.0) norm = 0.0; else if (norm > 1.0) norm = 1.0;
                            base = sampleStream(st, static_cast<float>(norm * st.length), base);
                        }
                    }
                    cur = base * parentMat;
                    g_mdlNodeMats[static_cast<size_t>(idx)] = cur;
                }
                self(self, sn.child, cur);
                self(self, sn.peer, parentMat);
            };
            evalNode(evalNode, 0, XMMatrixIdentity());
        }

        XMMATRIX mdlDrawWorld = mdlWorld;
        g_ctx->IASetVertexBuffers(0, 1, &g_mdlVb, &stride, &offset);
        g_ctx->IASetIndexBuffer(g_mdlIb, DXGI_FORMAT_R32_UINT, 0);
        if (!g_mdlBatches.empty()) {
            for (int pass = 0; pass < 2; ++pass) {
                bool wantAlphaPass = (pass == 1);
                if (wantAlphaPass) {
                    if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                    if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                }
                for (const auto& b : g_mdlBatches) {
                    if (b.isAlpha != wantAlphaPass) continue;
                    bool show = true;
                    switch (b.vis) {
                    case VIS_HIDDEN:      show = false; break;
                    case VIS_PROP_STILL:  show = (propPct < 6.25); break;
                    case VIS_PROP_SLOW:   show = (propPct >= 6.25 && propPct < 12.5); break;
                    case VIS_PROP_BLUR:   show = (propPct >= 12.5); break;
                    case VIS_WHEEL_STILL: show = (wheelRpm <= 400.0); break;
                    case VIS_WHEEL_BLUR:  show = (wheelRpm > 400.0); break;
                    default: break;
                    }
                    if (!show) continue;
                    if (wantAlphaPass) {
                        ID3D11BlendState* bs = (b.isAdditive && g_bsAdditive) ? g_bsAdditive : g_bsAlpha;
                        if (bs) g_ctx->OMSetBlendState(bs, nullptr, 0xffffffff);
                    }
                    XMMATRIX nm = (b.nodeIdx < g_mdlNodeMats.size()) ? g_mdlNodeMats[b.nodeIdx] : XMMatrixIdentity();
                    XMMATRIX mw = nm * mdlDrawWorld;
                    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(mw * view * proj));
                    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(mw));
                    // texFlags.y = -1.0f disables terrain waterMask shader on aircraft glass & blue liveries;
                    // texFlags.z = 2.0f enables exterior Fresnel/environment glass reflection pass (never used in VC);
                    // texFlags.w = -2.0f enables exterior specular + bump/normal-map shading (t15 = spec, t16 = bump).
                    const bool hasSpecBump = (!wantAlphaPass && b.specSrv && b.bumpSrv);
                    fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, -1.0f,
                                           (wantAlphaPass && b.isExteriorGlass) ? 2.0f : 0.0f,
                                           hasSpecBump ? -2.0f : 0.0f);
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                    if (hasSpecBump) {
                        ID3D11ShaderResourceView* sbSrvs[2] = {b.specSrv, b.bumpSrv};
                        g_ctx->PSSetShaderResources(15, 2, sbSrvs);
                    }
                    g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
                    if (hasSpecBump) {
                        ID3D11ShaderResourceView* nullSrvs[2] = {nullptr, nullptr};
                        g_ctx->PSSetShaderResources(15, 2, nullSrvs);
                    }
                }
                if (wantAlphaPass) {
                    g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                    if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
                }
            }
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        } else {
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(mdlWorld * view * proj));
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(mdlWorld));
            fc.texFlags = XMFLOAT4(0.0f, 0.0f, 0.0f, 0.0f);
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            g_ctx->DrawIndexed(g_mdlIdxCount, 0, 0);
            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        }
        ++g_bucketDraws[BUCKET_OPAQUE];

        // Dynamic Aircraft Ground Shadow (fades with height AGL, projected onto terrain/runway)
        // Skip legacy planar projected shadow when real 3-cascade CSM shadows are active
        if (g_shadowsOn && !g_dynLightingOn && sunY > 0.02f) {
            float agl = mdlDrawY - groundH;
            if (agl >= -2.0f && agl < 180.0f) {
                if (!g_shadowVb) {
                    D3D11_BUFFER_DESC sbd = {};
                    sbd.ByteWidth = 24u * sizeof(VertexPosColor);
                    sbd.Usage = D3D11_USAGE_DYNAMIC;
                    sbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                    sbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                    g_dev->CreateBuffer(&sbd, nullptr, &g_shadowVb);
                }
                if (g_shadowVb) {
                    float fade = (agl < 0.0f) ? 1.0f : (1.0f - agl / 180.0f);
                    float a = 0.42f * fade * dayT;
                    if (a > 0.02f) {
                        float shX = g_mdlX - static_cast<float>(skyState.sunDirX) * (agl * 0.45f);
                        float shZ = g_mdlZ - static_cast<float>(skyState.sunDirZ) * (agl * 0.45f);
                        float shY = groundH + 0.44f;
                        float spread = 1.0f + (agl > 0.0f ? agl * 0.008f : 0.0f);
                        std::vector<VertexPosColor> sv;
                        sv.reserve(18);
                        auto addBox = [&](float w, float l, float zOff) {
                            sv.push_back({-w * spread, 0.0f, zOff - l * spread, 0.04f, 0.05f, 0.07f, a});
                            sv.push_back({ w * spread, 0.0f, zOff - l * spread, 0.04f, 0.05f, 0.07f, a});
                            sv.push_back({ w * spread, 0.0f, zOff + l * spread, 0.04f, 0.05f, 0.07f, a});
                            sv.push_back({-w * spread, 0.0f, zOff - l * spread, 0.04f, 0.05f, 0.07f, a});
                            sv.push_back({ w * spread, 0.0f, zOff + l * spread, 0.04f, 0.05f, 0.07f, a});
                            sv.push_back({-w * spread, 0.0f, zOff + l * spread, 0.04f, 0.05f, 0.07f, a});
                        };
                        addBox(5.4f, 0.85f,  0.3f); // Wing shadow
                        addBox(0.85f, 4.1f, -0.5f); // Fuselage shadow
                        addBox(2.1f, 0.55f, -4.1f); // Tailplane shadow
                        D3D11_MAPPED_SUBRESOURCE sm = {};
                        if (SUCCEEDED(g_ctx->Map(g_shadowVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &sm))) {
                            memcpy(sm.pData, sv.data(), sv.size() * sizeof(VertexPosColor));
                            g_ctx->Unmap(g_shadowVb, 0);
                            XMMATRIX shW = XMMatrixRotationY(g_mdlHeading * kDegToRad) * XMMatrixTranslation(shX, shY, shZ);
                            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(shW * view * proj));
                            fc.texFlags = XMFLOAT4(0.0f, 0.0f, 0.0f, 4.0f);
                            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                            if (g_rsRunway) g_ctx->RSSetState(g_rsRunway);
                            if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                            if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                            g_ctx->IASetVertexBuffers(0, 1, &g_shadowVb, &stride, &offset);
                            g_ctx->Draw(static_cast<UINT>(sv.size()), 0);
                            g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                            g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
                        }
                    }
                }
            }
        }

        // Authentic FSX Effects\*.fx particles declared in this aircraft's own aircraft.cfg [EFFECTS] section
        if (g_pVfxEmit && g_pVfxTick && g_pVfxCount && g_pVfxGet && (g_fxTouchdown.loaded || g_fxWater.loaded)) {
            double dtVfx = (g_vfxLastTime >= 0.0) ? (g_worldTimeSec - g_vfxLastTime) : 0.0;
            g_vfxLastTime = g_worldTimeSec;
            if (dtVfx > 0.0 && dtVfx < 0.5) {
                float hdgRad = g_mdlHeading * kDegToRad;
                float fwdX = sinf(hdgRad), fwdZ = cosf(hdgRad);
                float rgtX = cosf(hdgRad), rgtZ = -sinf(hdgRad);
                float spanOff = (std::max)(1.6f, g_mdlRadius * 0.28f);
                float aftOff  = (std::max)(2.2f, g_mdlRadius * 0.45f);
                float agl = mdlDrawY - groundH;

                // 1. aircraft.cfg [EFFECTS] touchdown=... (air -> ground transition)
                if (g_fxTouchdown.loaded && !g_vfxWasOnGround && g_animOnGround && g_animSpeedKts > 18.0) {
                    int perSide = (std::max)(2, g_fxTouchdown.emitCount / 2);
                    double life = 0.5 * (g_fxTouchdown.lifeMin + g_fxTouchdown.lifeMax);
                    g_pVfxEmit(0, g_mdlX - rgtX * spanOff - fwdX * 0.5, groundH + 0.35, g_mdlZ - rgtZ * spanOff - fwdZ * 0.5,
                               0.0, g_fxTouchdown.velY, 0.0, perSide, 1.0, life, g_fxTouchdown.scale0, g_fxTouchdown.scale1);
                    g_pVfxEmit(0, g_mdlX + rgtX * spanOff - fwdX * 0.5, groundH + 0.35, g_mdlZ + rgtZ * spanOff - fwdZ * 0.5,
                               0.0, g_fxTouchdown.velY, 0.0, perSide, 1.0, life, g_fxTouchdown.scale0, g_fxTouchdown.scale1);
                }
                g_vfxWasOnGround = g_animOnGround;

                // 2. aircraft.cfg [EFFECTS] water=... (low over CVX water)
                if (g_fxWater.loaded && agl < 14.0f && g_animSpeedKts > 18.0 && g_pTerrIsWater && (g_worldTimeSec - g_vfxLastSpray) >= 0.07) {
                    double mPerDegLon = 111320.0 * cos(g_originLat * kDegToRad);
                    if (mPerDegLon < 1000.0) mPerDegLon = 1000.0;
                    double acLat = g_originLat + static_cast<double>(g_mdlZ) / 111130.55;
                    double acLon = g_originLon + static_cast<double>(g_mdlX) / mPerDegLon;
                    if (g_pTerrIsWater(acLat, acLon)) {
                        g_vfxLastSpray = g_worldTimeSec;
                        double life = 0.5 * (g_fxWater.lifeMin + g_fxWater.lifeMax);
                        g_pVfxEmit(3, g_mdlX - rgtX * (spanOff * 0.8) - fwdX * aftOff, groundH + 0.5, g_mdlZ - rgtZ * (spanOff * 0.8) - fwdZ * aftOff,
                                   -fwdX * 3.0, g_fxWater.velY, -fwdZ * 3.0, 2, 1.4, life, g_fxWater.scale0, g_fxWater.scale1);
                        g_pVfxEmit(3, g_mdlX + rgtX * (spanOff * 0.8) - fwdX * aftOff, groundH + 0.5, g_mdlZ + rgtZ * (spanOff * 0.8) - fwdZ * aftOff,
                                   -fwdX * 3.0, g_fxWater.velY, -fwdZ * 3.0, 2, 1.4, life, g_fxWater.scale0, g_fxWater.scale1);
                    }
                }

                g_pVfxTick(dtVfx);
            }

            int vfxCount = g_pVfxCount();
            if (vfxCount > 0) {
                constexpr int kMaxVfxDraw = 1024;
                if (vfxCount > kMaxVfxDraw) vfxCount = kMaxVfxDraw;
                if (!g_vfxVb) {
                    D3D11_BUFFER_DESC vbd = {};
                    vbd.ByteWidth = static_cast<UINT>(kMaxVfxDraw * 6 * sizeof(VertexPosColor));
                    vbd.Usage = D3D11_USAGE_DYNAMIC;
                    vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                    vbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                    g_dev->CreateBuffer(&vbd, nullptr, &g_vfxVb);
                }
                if (g_vfxVb) {
                    XMFLOAT3 eyeP = {};
                    XMStoreFloat3(&eyeP, eye);
                    // Draw touchdown and water batches with their exact FSX Effects\Texture\fx_*.bmp textures & UV rects
                    for (int kind = 0; kind < 2; ++kind) {
                        const int wantType = (kind == 0) ? 0 : 3;
                        const FsxFxDef& fx = (kind == 0) ? g_fxTouchdown : g_fxWater;
                        if (!fx.loaded || !fx.srv) continue;
                        std::vector<VertexPosColor> pVerts;
                        pVerts.reserve(static_cast<size_t>(vfxCount) * 6);
                        for (int pi = 0; pi < vfxCount; ++pi) {
                            FSX_VfxState vs = {};
                            if (g_pVfxGet(pi, &vs) != 0 || vs.type != wantType || vs.alpha < 0.01) continue;
                            float px = static_cast<float>(vs.x);
                            float py = static_cast<float>(vs.y);
                            float pz = static_cast<float>(vs.z);
                            float vx = px - eyeP.x, vy = py - eyeP.y, vz = pz - eyeP.z;
                            float d = sqrtf(vx * vx + vy * vy + vz * vz);
                            if (d < 0.5f || d > 18000.0f) continue;
                            float invD = 1.0f / d;
                            float fxD = vx * invD, fyD = vy * invD, fzD = vz * invD;
                            float rx = fzD, rz = -fxD;
                            float rlen = sqrtf(rx * rx + rz * rz);
                            if (rlen < 1e-4f) { rx = 1.0f; rz = 0.0f; rlen = 1.0f; }
                            rx /= rlen; rz /= rlen;
                            float ux = fyD * rz, uy = fzD * rx - fxD * rz, uz = -fyD * rx;
                            float h = static_cast<float>(vs.size) * 0.5f;
                            float tLife = 1.0f - static_cast<float>(vs.alpha / 0.62);
                            if (tLife < 0.0f) tLife = 0.0f; else if (tLife > 1.0f) tLife = 1.0f;
                            float cr = fx.r0 + (fx.r1 - fx.r0) * tLife;
                            float cg = fx.g0 + (fx.g1 - fx.g0) * tLife;
                            float cb = fx.b0 + (fx.b1 - fx.b0) * tLife;
                            float ca = (fx.a0 + (fx.a1 - fx.a0) * tLife) * static_cast<float>(vs.alpha / 0.62);
                            VertexPosColor v0 = {px - rx * h - ux * h, py - uy * h, pz - rz * h - uz * h, cr, cg, cb, ca, fx.u0, fx.v1};
                            VertexPosColor v1 = {px + rx * h - ux * h, py - uy * h, pz + rz * h - uz * h, cr, cg, cb, ca, fx.u1, fx.v1};
                            VertexPosColor v2 = {px + rx * h + ux * h, py + uy * h, pz + rz * h + uz * h, cr, cg, cb, ca, fx.u1, fx.v0};
                            VertexPosColor v3 = {px - rx * h + ux * h, py + uy * h, pz - rz * h + uz * h, cr, cg, cb, ca, fx.u0, fx.v0};
                            pVerts.push_back(v0); pVerts.push_back(v1); pVerts.push_back(v2);
                            pVerts.push_back(v0); pVerts.push_back(v2); pVerts.push_back(v3);
                        }
                        D3D11_MAPPED_SUBRESOURCE vMap = {};
                        if (!pVerts.empty() && SUCCEEDED(g_ctx->Map(g_vfxVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &vMap))) {
                            memcpy(vMap.pData, pVerts.data(), pVerts.size() * sizeof(VertexPosColor));
                            g_ctx->Unmap(g_vfxVb, 0);
                            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                            XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
                            fc.texFlags = XMFLOAT4(1.0f, -1.0f, 0.0f, 8.0f);
                            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                            g_ctx->PSSetShaderResources(0, 1, &fx.srv);
                            if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
                            if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                            ID3D11BlendState* bs = (fx.additive && g_bsAdditive) ? g_bsAdditive : g_bsAlpha;
                            if (bs) g_ctx->OMSetBlendState(bs, nullptr, 0xffffffff);
                            g_ctx->IASetVertexBuffers(0, 1, &g_vfxVb, &stride, &offset);
                            g_ctx->Draw(static_cast<UINT>(pVerts.size()), 0);
                            g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                            if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
                            ++g_bucketDraws[BUCKET_ALPHA];
                        }
                    }
                }
            }
        }

        // Aircraft Nav (Red/Green wingtip) & Tail Beacon/Strobe lights at dusk/night
        if (sunY < 0.25f && g_navLightVb) {
            std::vector<VertexPosColor> navV;
            navV.reserve(48);
            pushLightBeacon(navV, -5.4f, 0.72f, 0.25f, 0.22f, 1.0f, 0.12f, 0.12f); // Left Red
            pushLightBeacon(navV,  5.4f, 0.72f, 0.25f, 0.22f, 0.12f, 1.0f, 0.25f); // Right Green
            float strobe = (fmod(g_worldTimeSec, 1.4) < 0.14) ? 1.0f : 0.35f;
            pushLightBeacon(navV,  0.0f, 1.85f, -5.1f, 0.24f * strobe + 0.10f, 1.0f, 0.35f * (1.0f - strobe) + strobe, 0.2f + 0.8f * strobe);
            D3D11_MAPPED_SUBRESOURCE nMap = {};
            if (SUCCEEDED(g_ctx->Map(g_navLightVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &nMap))) {
                memcpy(nMap.pData, navV.data(), navV.size() * sizeof(VertexPosColor));
                g_ctx->Unmap(g_navLightVb, 0);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(mdlWorld * view * proj));
                fc.texFlags = XMFLOAT4(0.0f, 0.0f, 0.0f, 4.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
                if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                g_ctx->IASetVertexBuffers(0, 1, &g_navLightVb, &stride, &offset);
                g_ctx->Draw(static_cast<UINT>(navV.size()), 0);
                g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
            }
        }
    }

    // Bucket 2: Classic FSX Bitmap Clouds (when selected in menu, coverage > 0.65, or dawn/dusk/night fallback) OR 3D Raymarched Volumetric Clouds
    bool useFsxNightClouds = (sunY < 0.14f && skyState.cloudCoverage > 0.05 && g_cloudTexSrv != nullptr);
    bool useClassicClouds = (g_classicFsxClouds && skyState.cloudCoverage > 0.02 && g_cloudTexSrv != nullptr);
    if ((useClassicClouds || skyState.cloudCoverage > 0.65 || useFsxNightClouds) && (g_ovcVb || g_cloudTexSrv)) {
        XMFLOAT3 eyePos = {};
        XMStoreFloat3(&eyePos, eye);
        float cBase = (skyState.cloudBaseM > 100.0) ? static_cast<float>(skyState.cloudBaseM) : 900.0f;
        float wRad = static_cast<float>(skyState.windDirDeg * kDegToRad);
        float drift = static_cast<float>(g_worldTimeSec * (skyState.windSpeedKts * 0.4));
        float dx = sinf(wRad) * drift, dz = cosf(wRad) * drift;
        if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
        if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
        if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
        if (skyState.cloudCoverage > 0.65 && g_ovcVb && g_ovcVertCount > 0 && (g_ovcTexSrv || g_stormTexSrv || g_cloudTexSrv)) {
            XMMATRIX ovcWorld = XMMatrixTranslation(eyePos.x + fmodf(dx, 4500.0f), cBase + 520.0f, eyePos.z + fmodf(dz, 4500.0f));
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(ovcWorld * view * proj));
            fc.texFlags = XMFLOAT4(1.0f, 0.0f, 0.0f, 0.0f);
            fc.terrainRect.w = 0.0f;
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            ID3D11ShaderResourceView* srv = (eyePos.y > cBase + 570.0f && g_ovcAboveTexSrv)
                ? g_ovcAboveTexSrv
                : ((skyState.precipType > 0 && g_stormTexSrv) ? g_stormTexSrv : (g_ovcTexSrv ? g_ovcTexSrv : g_cloudTexSrv));
            if (srv) g_ctx->PSSetShaderResources(0, 1, &srv);
            g_ctx->IASetVertexBuffers(0, 1, &g_ovcVb, &stride, &offset);
            g_ctx->Draw(g_ovcVertCount, 0);

            // Second lower broken/cumulonimbus stratus layer for rich overcast texture depth
            if (g_stormTexSrv && eyePos.y < cBase + 220.0f) {
                XMMATRIX ovcLow = XMMatrixRotationY(0.85f) * XMMatrixTranslation(eyePos.x + fmodf(dx * 0.7f, 4500.0f), cBase + 160.0f, eyePos.z + fmodf(dz * 0.7f, 4500.0f));
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(ovcLow * view * proj));
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                g_ctx->PSSetShaderResources(0, 1, &g_stormTexSrv);
                g_ctx->Draw(g_ovcVertCount, 0);
            }
        }

        // Multi-altitude randomized 3D FSX bitmap cloud puffs (1024x1024 cumulus_few / cumulus_scattered 4x4 atlas)
        constexpr int kMaxPuffs = 240;
        int kNumPuffs = (skyState.cloudCoverage > 0.65) ? kMaxPuffs : static_cast<int>(skyState.cloudCoverage * 220.0);
        if (kNumPuffs < 25) kNumPuffs = 25;
        if (kNumPuffs > kMaxPuffs) kNumPuffs = kMaxPuffs;
        constexpr UINT kMaxOvcPuffVerts = kMaxPuffs * 6;
        if (!g_ovcPuffVb) {
            D3D11_BUFFER_DESC pbd = {};
            pbd.ByteWidth = kMaxOvcPuffVerts * sizeof(VertexPosColor);
            pbd.Usage = D3D11_USAGE_DYNAMIC;
            pbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            pbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            g_dev->CreateBuffer(&pbd, nullptr, &g_ovcPuffVb);
        }
        const bool classicDayCumulus = (g_classicFsxClouds && skyState.cloudCoverage <= 0.65 && !useFsxNightClouds);
        const bool isBuildingStorms = (classicDayCumulus && skyState.cloudCoverage >= 0.55 && (skyState.cloudTopM - skyState.cloudBaseM) >= 1800.0);
        const auto* activeCldList = isBuildingStorms ? &g_cldCongestus
                                  : ((skyState.cloudCoverage > 0.42) ? &g_cldMediocris : &g_cldHumilis);
        if (classicDayCumulus && activeCldList && !activeCldList->empty() && g_cloudTexSrv) {
            constexpr int kMaxCldSprites = 6000;
            constexpr UINT kMaxCldVerts = kMaxCldSprites * 6;
            if (!g_cldVb) {
                D3D11_BUFFER_DESC cbd = {};
                cbd.ByteWidth = kMaxCldVerts * sizeof(VertexPosColor);
                cbd.Usage = D3D11_USAGE_DYNAMIC;
                cbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
                g_dev->CreateBuffer(&cbd, nullptr, &g_cldVb);
            }
            if (g_cldVb) {
                struct CldItem { float dist; VertexPosColor v[4]; };
                std::vector<CldItem> items;
                items.reserve(2400);
                const float kDomain = isBuildingStorms ? 88000.0f : 72000.0f;
                const float kHalfD = kDomain * 0.5f;
                const int kNumCells = isBuildingStorms ? 14 : (skyState.cloudCoverage > 0.42 ? 16 : 14);
                auto wrapRel = [&](float worldCoord, float camCoord) -> float {
                    float d = fmodf(worldCoord - camCoord, kDomain);
                    if (d > kHalfD) d -= kDomain;
                    if (d < -kHalfD) d += kDomain;
                    return camCoord + d;
                };
                float sunX = static_cast<float>(skyState.sunDirX);
                float sunYf = static_cast<float>(skyState.sunDirY);
                float sunZ = static_cast<float>(skyState.sunDirZ);
                float sunLen = sqrtf(sunX * sunX + sunYf * sunYf + sunZ * sunZ);
                if (sunLen > 1e-4f) { sunX /= sunLen; sunYf /= sunLen; sunZ /= sunLen; }
                // SwarmCloud40.fx terminator defaults (bright airy sunlit cumulus matching FSX)
                const float g_fMedianLine = 0.18f, g_fMinI = 0.62f, g_fMedI = 0.86f;
                auto evalBandColor = [](const FsxCldGroup& grp, float localY, float& cr, float& cg, float& cb, float& ca) {
                    if (grp.levels.empty()) { cr = cg = cb = 1.0f; ca = 0.7f; return; }
                    float hp = ((localY - grp.minY) / (grp.maxY - grp.minY)) * 100.0f;
                    if (hp <= grp.levels.front().heightPct) {
                        const auto& l = grp.levels.front(); cr = l.r; cg = l.g; cb = l.b; ca = l.a; return;
                    }
                    for (size_t li = 1; li < grp.levels.size(); ++li) {
                        if (hp <= grp.levels[li].heightPct) {
                            const auto& l0 = grp.levels[li - 1];
                            const auto& l1 = grp.levels[li];
                            float s = (hp - l0.heightPct) / (std::max)(l1.heightPct - l0.heightPct, 0.001f);
                            cr = l0.r + (l1.r - l0.r) * s;
                            cg = l0.g + (l1.g - l0.g) * s;
                            cb = l0.b + (l1.b - l0.b) * s;
                            ca = l0.a + (l1.a - l0.a) * s;
                            return;
                        }
                    }
                    const auto& l = grp.levels.back(); cr = l.r; cg = l.g; cb = l.b; ca = l.a;
                };
                for (int ci = 0; ci < kNumCells && items.size() < kMaxCldSprites; ++ci) {
                    const FsxCldGroup& grp = (*activeCldList)[static_cast<size_t>(ci) % activeCldList->size()];
                    uint32_t s0 = static_cast<uint32_t>(ci * 2654435761u) ^ 0x9e3779b9u;
                    float r0 = static_cast<float>(s0 & 1023u) / 1023.0f;
                    float r1 = static_cast<float>((s0 >> 10) & 1023u) / 1023.0f;
                    float r2 = static_cast<float>((s0 >> 20) & 1023u) / 1023.0f;
                    float cellX = wrapRel(r0 * kDomain + dx, eyePos.x);
                    float cellZ = wrapRel(r1 * kDomain + dz, eyePos.z);
                    float cellY = cBase + r2 * 180.0f;
                    float yaw = r2 * 6.2831853f;
                    float cy = cosf(yaw), sy = sinf(yaw);
                    for (size_t si = 0; si < grp.sprites.size(); ++si) {
                        const auto& sp = grp.sprites[si];
                        if (items.size() >= kMaxCldSprites) break;
                        float lx = sp.x * cy - sp.z * sy;
                        float lz = sp.x * sy + sp.z * cy;
                        float wx = cellX + lx, wy = cellY + sp.y, wz = cellZ + lz;
                        float vx = wx - eyePos.x, vy = wy - eyePos.y, vz = wz - eyePos.z;
                        float dist = sqrtf(vx * vx + vy * vy + vz * vz);
                        if (dist < 140.0f || dist > 44000.0f) continue;
                        float invD = 1.0f / dist;
                        // SwarmCloud40.fx cylindrical Y-up viewpoint-oriented billboard
                        float fx = vx * invD, fy = vy * invD, fz = vz * invD;
                        float rx = fz, rz = -fx;
                        float rlen = sqrtf(rx * rx + rz * rz);
                        if (rlen < 1e-4f) { rx = 1.0f; rz = 0.0f; rlen = 1.0f; }
                        rx /= rlen; rz /= rlen;
                        float ux = fy * rz;
                        float uy = fz * rx - fx * rz;
                        float uz = -fy * rx;
                        // Deterministic per-sprite flip + gentle in-plane roll so nearby puffs never look cloned
                        uint32_t sh = static_cast<uint32_t>(ci * 73856093u) ^ static_cast<uint32_t>(si * 19349663u);
                        bool flipU = ((sh & 1u) != 0u);
                        float roll = (static_cast<float>((sh >> 1) & 255u) / 255.0f - 0.5f) * 0.78f; // +/-22 deg
                        float crl = cosf(roll), srl = sinf(roll);
                        float rrx = rx * crl + ux * srl;
                        float rry = uy * srl;
                        float rrz = rz * crl + uz * srl;
                        float uux = ux * crl - rx * srl;
                        float uuy = uy * crl;
                        float uuz = uz * crl - rz * srl;
                        // Inset 4x4 atlas UVs slightly to eliminate adjacent-cell edge bleeding / doubled borders
                        constexpr float kUvInset = 0.008f;
                        float u0 = sp.u0 + kUvInset, u1 = sp.u1 - kUvInset;
                        float v0 = sp.v0 + kUvInset, v1 = sp.v1 - kUvInset;
                        if (flipU) { float tmp = u0; u0 = u1; u1 = tmp; }
                        float hw = sp.w * 0.5f, hh = sp.h * 0.5f;
                        // Group center in world space for SwarmCloud40.fx normal lighting
                        XMFLOAT3 gc = (sp.groupId < grp.groupCenters.size()) ? grp.groupCenters[sp.groupId] : XMFLOAT3(0, 0, 0);
                        float gcx = cellX + (gc.x * cy - gc.z * sy);
                        float gcy = cellY + gc.y;
                        float gcz = cellZ + (gc.x * sy + gc.z * cy);
                        float fadeDist = (dist > 32000.0f) ? (1.0f - (dist - 32000.0f) / 12000.0f) : 1.0f;
                        auto makeCorner = [&](float cxOff, float cyOff, float u, float v) -> VertexPosColor {
                            float px = wx + rrx * cxOff + uux * cyOff;
                            float py = wy + rry * cxOff + uuy * cyOff;
                            float pz = wz + rrz * cxOff + uuz * cyOff;
                            float nx = px - gcx, ny = py - gcy, nz = pz - gcz;
                            float nlen = sqrtf(nx * nx + ny * ny + nz * nz);
                            if (nlen > 1e-4f) { nx /= nlen; ny /= nlen; nz /= nlen; } else { nx = 0; ny = 1; nz = 0; }
                            float fI = nx * sunX + ny * sunYf + nz * sunZ;
                            if (fI < -g_fMedianLine)
                                fI = g_fMinI + (g_fMedI - g_fMinI) * ((1.0f + fI) / (1.0001f - g_fMedianLine));
                            else
                                fI = g_fMedI + (1.0f - g_fMedI) * ((fI + g_fMedianLine) / (1.0f + g_fMedianLine));
                            float cr, cg, cb, ca;
                            evalBandColor(grp, sp.y + uuy * cyOff, cr, cg, cb, ca);
                            float rr = (std::min)(1.0f, fI * 0.62f + 0.42f) * cr;
                            float gg = (std::min)(1.0f, fI * 0.62f + 0.42f) * cg;
                            float bb = (std::min)(1.0f, fI * 0.60f + 0.45f) * cb;
                            return {px, py, pz, rr, gg, bb, ca * fadeDist, u, v, 0, 0, 0, 0};
                        };
                        CldItem it;
                        it.dist = dist;
                        it.v[0] = makeCorner(-hw, -hh, u0, v1);
                        it.v[1] = makeCorner( hw, -hh, u1, v1);
                        it.v[2] = makeCorner( hw,  hh, u1, v0);
                        it.v[3] = makeCorner(-hw,  hh, u0, v0);
                        items.push_back(it);
                    }
                }
                std::sort(items.begin(), items.end(),
                          [](const CldItem& a, const CldItem& b) { return a.dist > b.dist; });
                std::vector<VertexPosColor> verts;
                verts.reserve(items.size() * 6);
                for (const auto& it : items) {
                    verts.push_back(it.v[0]); verts.push_back(it.v[1]); verts.push_back(it.v[2]);
                    verts.push_back(it.v[0]); verts.push_back(it.v[2]); verts.push_back(it.v[3]);
                }
                D3D11_MAPPED_SUBRESOURCE cm = {};
                if (!verts.empty() && SUCCEEDED(g_ctx->Map(g_cldVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &cm))) {
                    memcpy(cm.pData, verts.data(), verts.size() * sizeof(VertexPosColor));
                    g_ctx->Unmap(g_cldVb, 0);
                    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
                    fc.texFlags = XMFLOAT4(1.0f, 0.0f, 0.0f, 8.0f);
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    ID3D11ShaderResourceView* srv = ((*activeCldList)[0].useTex02 && g_cloudTex2Srv) ? g_cloudTex2Srv : g_cloudTexSrv;
                    g_lastCldVertCount = static_cast<UINT>(verts.size());
                    g_lastCldSrv = srv;
                    g_ctx->PSSetShaderResources(0, 1, &srv);
                    g_ctx->IASetVertexBuffers(0, 1, &g_cldVb, &stride, &offset);
                    g_ctx->Draw(static_cast<UINT>(verts.size()), 0);
                }
            }
        } else if (g_ovcPuffVb && g_cloudTexSrv) {
            const float kDomain = isBuildingStorms ? 46000.0f : (classicDayCumulus ? 42000.0f : 28000.0f);
            const float kHalfD = kDomain * 0.5f;
            struct PuffItem { float dist; VertexPosColor v[4]; };
            std::vector<PuffItem> puffItems;
            puffItems.reserve(kNumPuffs);
            std::vector<VertexPosColor> puffs;
            puffs.reserve(kMaxOvcPuffVerts);
            auto wrapRel = [&](float worldCoord, float camCoord) -> float {
                float d = fmodf(worldCoord - camCoord, kDomain);
                if (d > kHalfD) d -= kDomain;
                if (d < -kHalfD) d += kDomain;
                return camCoord + d;
            };
            float dark = (skyState.precipType > 0) ? 0.68f : (classicDayCumulus ? 0.96f : 0.84f);
            for (int pi = 0; pi < kNumPuffs; ++pi) {
                int clusterSize = isBuildingStorms ? 8 : (classicDayCumulus ? 5 : 1);
                int clusterIdx = pi / clusterSize;
                int subIdx     = pi % clusterSize;
                uint32_t s0 = static_cast<uint32_t>(clusterIdx * 2654435761u) ^ 0x517cc1b7u;
                uint32_t s1 = s0 * 1597334677u ^ static_cast<uint32_t>(subIdx * 2246822519u);
                uint32_t s2 = s1 * 2246822519u;
                float r0 = static_cast<float>(s0 & 1023u) / 1023.0f;
                float r1 = static_cast<float>((s0 >> 10) & 1023u) / 1023.0f;
                float rc = static_cast<float>((s0 >> 20) & 1023u) / 1023.0f;
                float r2 = static_cast<float>(s1 & 1023u) / 1023.0f;
                float r3 = static_cast<float>((s1 >> 10) & 1023u) / 1023.0f;
                float r4 = static_cast<float>(s2 & 1023u) / 1023.0f;

                // Flat-bottomed cumulus / towering cumulus (Building Storms) clusters
                float offX = 0.0f, offZ = 0.0f, wy = 0.0f, hw = 0.0f, hh = 0.0f;
                float clusterBaseY = cBase + rc * 140.0f;
                if (isBuildingStorms) {
                    const bool isTower = (subIdx >= 5); // upper billowing cauliflower domes
                    const bool isHero  = (clusterIdx % 3 == 0);
                    float spread = isTower ? 680.0f : 1550.0f;
                    offX = (r2 - 0.5f) * spread;
                    offZ = (r3 - 0.5f) * spread;
                    float yBoost = isTower ? ((isHero ? 520.0f : 310.0f) + r4 * (isHero ? 580.0f : 340.0f)) : 0.0f;
                    wy = clusterBaseY + yBoost;
                    hw = isTower ? ((isHero ? 820.0f : 620.0f) + r3 * 420.0f) : ((isHero ? 960.0f : 680.0f) + r3 * 460.0f);
                    hh = isTower ? ((isHero ? 860.0f : 620.0f) + r4 * 460.0f) : ((isHero ? 560.0f : 380.0f) + r4 * 260.0f);
                } else if (classicDayCumulus) {
                    offX = (r2 - 0.5f) * 1150.0f;
                    offZ = (r3 - 0.5f) * 1150.0f;
                    wy = clusterBaseY + (subIdx == 0 ? 90.0f : 0.0f);
                    hw = (subIdx == 0 ? 640.0f : 420.0f) + r3 * 380.0f;
                    hh = (subIdx == 0 ? 440.0f : 260.0f) + r4 * 240.0f;
                } else {
                    wy = cBase - 160.0f + r2 * 640.0f;
                    hw = 550.0f + r3 * 950.0f;
                    hh = 240.0f + r4 * 460.0f;
                }
                float wx = wrapRel(r0 * kDomain + dx + offX, eyePos.x);
                float wz = wrapRel(r1 * kDomain + dz + offZ, eyePos.z);

                int cell = static_cast<int>((s2 >> 20) & 15u);
                float u0 = static_cast<float>(cell & 3) * 0.25f + 0.01f;
                float v0 = static_cast<float>((cell >> 2) & 3) * 0.25f + 0.01f;
                float u1 = u0 + 0.23f, v1 = v0 + 0.23f;

                float dist = hypotf(wx - eyePos.x, wz - eyePos.z);
                float fadeStart = isBuildingStorms ? 17000.0f : (classicDayCumulus ? 15000.0f : 9000.0f);
                float fadeSpan  = isBuildingStorms ? 6500.0f  : (classicDayCumulus ? 6000.0f  : 5000.0f);
                float alpha = (dist > fadeStart) ? (1.0f - (dist - fadeStart) / fadeSpan) : 1.0f;
                if (alpha <= 0.05f || dist < 120.0f) continue;
                alpha *= isBuildingStorms ? 0.96f : (classicDayCumulus ? 0.94f : 0.88f);
                float topR = classicDayCumulus ? 1.00f : (dark + 0.10f);
                float topG = classicDayCumulus ? 1.00f : (dark + 0.10f);
                float topB = classicDayCumulus ? 1.00f : ((dark + 0.10f) * 1.02f);
                // Soft cool slate-blue-grey flat undersides for Building Storms towering cumulus
                float botR = isBuildingStorms ? (subIdx >= 5 ? 0.82f : 0.66f) : (classicDayCumulus ? 0.74f : (dark - 0.14f));
                float botG = isBuildingStorms ? (subIdx >= 5 ? 0.86f : 0.71f) : (classicDayCumulus ? 0.78f : (dark - 0.14f));
                float botB = isBuildingStorms ? (subIdx >= 5 ? 0.92f : 0.80f) : (classicDayCumulus ? 0.86f : ((dark - 0.14f) * 1.04f));

                // Camera-facing XZ billboard so no edge-on flat cards ever appear
                float invD = 1.0f / dist;
                float bx = -(wz - eyePos.z) * invD;
                float bz =  (wx - eyePos.x) * invD;
                PuffItem item;
                item.dist = dist;
                item.v[0] = {wx - bx * hw, wy,      wz - bz * hw, botR, botG, botB, alpha, u0, v1, 0.0f, 1.0f, 0, 0};
                item.v[1] = {wx + bx * hw, wy,      wz + bz * hw, botR, botG, botB, alpha, u1, v1, 1.0f, 1.0f, 0, 0};
                item.v[2] = {wx + bx * hw, wy + hh, wz + bz * hw, topR, topG, topB, alpha, u1, v0, 1.0f, 0.0f, 0, 0};
                item.v[3] = {wx - bx * hw, wy + hh, wz - bz * hw, topR, topG, topB, alpha, u0, v0, 0.0f, 0.0f, 0, 0};
                puffItems.push_back(item);
            }
            std::sort(puffItems.begin(), puffItems.end(),
                      [](const PuffItem& a, const PuffItem& b) { return a.dist > b.dist; });
            for (const auto& item : puffItems) {
                puffs.push_back(item.v[0]); puffs.push_back(item.v[1]); puffs.push_back(item.v[2]);
                puffs.push_back(item.v[0]); puffs.push_back(item.v[2]); puffs.push_back(item.v[3]);
            }
            D3D11_MAPPED_SUBRESOURCE pm = {};
            if (!puffs.empty() && SUCCEEDED(g_ctx->Map(g_ovcPuffVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &pm))) {
                memcpy(pm.pData, puffs.data(), puffs.size() * sizeof(VertexPosColor));
                g_ctx->Unmap(g_ovcPuffVb, 0);
                XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(view * proj));
                fc.texFlags = XMFLOAT4(1.0f, 0.0f, 0.0f, 5.0f);
                g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                ID3D11ShaderResourceView* puffSrv = g_cloudTexSrv;
                if (classicDayCumulus) {
                    if (isBuildingStorms && g_cbScatSrv) puffSrv = g_cbScatSrv;
                    else if (isBuildingStorms && g_cumulusBknSrv) puffSrv = g_cumulusBknSrv;
                    else if (skyState.cloudCoverage <= 0.45 && g_cumulusFewSrv) puffSrv = g_cumulusFewSrv;
                    else if (g_cumulusScatSrv) puffSrv = g_cumulusScatSrv;
                    else if (g_cumulusFewSrv) puffSrv = g_cumulusFewSrv;
                }
                g_ctx->PSSetShaderResources(0, 1, &puffSrv);
                g_ctx->IASetVertexBuffers(0, 1, &g_ovcPuffVb, &stride, &offset);
                g_ctx->Draw(static_cast<UINT>(puffs.size()), 0);
            }
        }
        g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        ++g_bucketDraws[BUCKET_ALPHA];
    } else if (g_cloudVb && g_cloudVertCount > 0 && skyState.cloudCoverage > 0.05) {
        XMFLOAT3 eyePos = {};
        XMStoreFloat3(&eyePos, eye);
        float cBase = (skyState.cloudBaseM > 100.0) ? static_cast<float>(skyState.cloudBaseM) : 1500.0f;
        float cTop  = (skyState.cloudTopM > cBase + 200.0) ? static_cast<float>(skyState.cloudTopM) : (cBase + 1100.0f);
        XMMATRIX cloudWorld = XMMatrixTranslation(eyePos.x, cBase - 1500.0f, eyePos.z);
        XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(cloudWorld * view * proj));
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(cloudWorld));
        float cov = static_cast<float>(skyState.cloudCoverage);
        if (cov > 1.0f) cov = 1.0f;
        fc.terrainRect = XMFLOAT4(cBase, cTop, 0.0f, 0.0f);
        fc.texFlags = XMFLOAT4(cov, 0.0f, 0.0f, 2.0f);
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        if (g_rsCloud) g_ctx->RSSetState(g_rsCloud);
        if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
        if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
        g_ctx->IASetVertexBuffers(0, 1, &g_cloudVb, &stride, &offset);
        g_ctx->Draw(g_cloudVertCount, 0);
        XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(XMMatrixIdentity()));
        g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        ++g_bucketDraws[BUCKET_ALPHA];
    }

    // Bucket 2b: Original FSX RainA.bmp / SnowA.bmp Precipitation Cylinder around camera
    if (skyState.precipType > 0 && skyState.precipIntensity > 0.02) {
        XMFLOAT3 eyePos = {};
        XMStoreFloat3(&eyePos, eye);
        float cBase = (skyState.cloudBaseM > 100.0) ? static_cast<float>(skyState.cloudBaseM) : 1500.0f;
        ID3D11ShaderResourceView* pTex = (skyState.precipType == 2) ? g_snowTexSrv : g_rainTexSrv;
        if (g_precipCylVb && g_precipCylVertCount > 0 && pTex && eyePos.y < cBase + 200.0f) {
            bool isSnow = (skyState.precipType == 2);
            float scrollSpd = isSnow ? 0.55f : 3.2f;
            float inten = static_cast<float>(skyState.precipIntensity);
            if (inten > 1.0f) inten = 1.0f;
            float wRad = static_cast<float>(skyState.windDirDeg * kDegToRad);
            float tiltAmt = isSnow ? 0.14f : 0.08f;
            XMMATRIX cylWorld = XMMatrixRotationX(cosf(wRad) * tiltAmt)
                              * XMMatrixRotationZ(-sinf(wRad) * tiltAmt)
                              * XMMatrixTranslation(eyePos.x, eyePos.y, eyePos.z);
            XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(cylWorld * view * proj));
            fc.texFlags = XMFLOAT4(1.0f, scrollSpd, inten, 6.0f);
            g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
            if (g_rsApBg) g_ctx->RSSetState(g_rsApBg);
            // Disable depth test so the camera-centered rain cylinder never slices a semicircle into the runway/ground
            if (g_dsHud) g_ctx->OMSetDepthStencilState(g_dsHud, 0);
            if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
            g_ctx->PSSetShaderResources(0, 1, &pTex);
            g_ctx->IASetVertexBuffers(0, 1, &g_precipCylVb, &stride, &offset);
            g_ctx->Draw(g_precipCylVertCount, 0);
            g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
            g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
            ++g_bucketDraws[BUCKET_ALPHA];
        }
    }

    // Bucket 3: 3D Virtual Cockpit (Cessna172SP_interior.mdl) rendered with nearZ=0.05m
    if (g_cockpitMode == 1 && g_vcVb && g_vcIb && g_vcIdxCount > 0) {
        ID3D11RenderTargetView* curRtv = nullptr;
        ID3D11DepthStencilView* curDsv = nullptr;
        D3D11_VIEWPORT curVp = {};
        UINT numVps = 1;
        g_ctx->OMGetRenderTargets(1, &curRtv, &curDsv);
        g_ctx->RSGetViewports(&numVps, &curVp);

        // Render live gauges into $C172s_1 and $C172s_2 dynamic VC textures
        render_vc_cockpit_textures();

        // Restore main render target, depth buffer, viewport, and 3D shader state
        g_ctx->OMSetRenderTargets(1, &curRtv, curDsv);
        if (numVps > 0) g_ctx->RSSetViewports(1, &curVp);
        if (curDsv) {
            g_ctx->ClearDepthStencilView(curDsv, D3D11_CLEAR_DEPTH, 0.0f, 0);
            curDsv->Release();
        }
        if (curRtv) curRtv->Release();

        // Evaluate 3D VC scenegraph animations (yoke pitch/roll, rudder pedals, throttle, flaps)
        if (!g_vcScen.empty() && !g_vcBaseTrans.empty()) {
            auto sampleVcStream = [&](const MdlAnimStream& st, float tVal, XMMATRIX baseMat) -> XMMATRIX {
                XMMATRIX rotM = XMMatrixIdentity();
                if (!st.rotKeys.empty()) {
                    XMVECTOR q = XMVectorSet(st.rotKeys[0].qx, st.rotKeys[0].qy, st.rotKeys[0].qz, st.rotKeys[0].qw);
                    for (size_t k = 1; k < st.rotKeys.size(); ++k) {
                        if (tVal <= st.rotKeys[k].t) {
                            float span = st.rotKeys[k].t - st.rotKeys[k - 1].t;
                            float frac = (span > 1e-5f) ? ((tVal - st.rotKeys[k - 1].t) / span) : 0.0f;
                            XMVECTOR q0 = XMVectorSet(st.rotKeys[k - 1].qx, st.rotKeys[k - 1].qy, st.rotKeys[k - 1].qz, st.rotKeys[k - 1].qw);
                            XMVECTOR q1 = XMVectorSet(st.rotKeys[k].qx, st.rotKeys[k].qy, st.rotKeys[k].qz, st.rotKeys[k].qw);
                            q = XMQuaternionSlerp(q0, q1, frac);
                            break;
                        }
                        q = XMVectorSet(st.rotKeys[k].qx, st.rotKeys[k].qy, st.rotKeys[k].qz, st.rotKeys[k].qw);
                    }
                    rotM = XMMatrixRotationQuaternion(q);
                }
                XMMATRIX trnM = XMMatrixIdentity();
                if (!st.transKeys.empty()) {
                    float tx = st.transKeys[0].x, ty = st.transKeys[0].y, tz = st.transKeys[0].z;
                    for (size_t k = 1; k < st.transKeys.size(); ++k) {
                        if (tVal <= st.transKeys[k].t) {
                            float span = st.transKeys[k].t - st.transKeys[k - 1].t;
                            float frac = (span > 1e-5f) ? ((tVal - st.transKeys[k - 1].t) / span) : 0.0f;
                            tx = st.transKeys[k - 1].x + (st.transKeys[k].x - st.transKeys[k - 1].x) * frac;
                            ty = st.transKeys[k - 1].y + (st.transKeys[k].y - st.transKeys[k - 1].y) * frac;
                            tz = st.transKeys[k - 1].z + (st.transKeys[k].z - st.transKeys[k - 1].z) * frac;
                            break;
                        }
                        tx = st.transKeys[k].x; ty = st.transKeys[k].y; tz = st.transKeys[k].z;
                    }
                    trnM = XMMatrixTranslation(tx, ty, tz);
                }
                return rotM * trnM * baseMat;
            };
            std::vector<bool> vis(g_vcScen.size(), false);
            auto evalVcNode = [&](auto& self, int32_t idx, XMMATRIX parentMat) -> void {
                if (idx < 0 || static_cast<size_t>(idx) >= g_vcScen.size()) return;
                const auto& sn = g_vcScen[static_cast<size_t>(idx)];
                XMMATRIX cur = parentMat;
                if (!vis[static_cast<size_t>(idx)]) {
                    vis[static_cast<size_t>(idx)] = true;
                    XMMATRIX base = (sn.tranIdx < g_vcBaseTrans.size()) ? XMLoadFloat4x4(&g_vcBaseTrans[sn.tranIdx]) : XMMatrixIdentity();
                    if (sn.streamId >= 0 && static_cast<size_t>(sn.streamId) < g_vcStreams.size()) {
                        const auto& st = g_vcStreams[static_cast<size_t>(sn.streamId)];
                        if (st.channel != ANIM_NONE) {
                            double norm = 0.5;
                            switch (st.channel) {
                            case ANIM_PROP:         norm = g_propPhase01; break;
                            case ANIM_ELEVATOR:
                            case ANIM_YOKE_Y:       norm = 0.5 + g_animElev * 0.5; break;
                            case ANIM_AILERON_L:    norm = 0.5 - g_animAil  * 0.5; break;
                            case ANIM_AILERON_R:
                            case ANIM_YOKE_X:       norm = 0.5 + g_animAil  * 0.5; break;
                            case ANIM_RUDDER:
                            case ANIM_RUDDER_PEDAL: norm = 0.5 + g_animRud  * 0.5; break;
                            case ANIM_THROTTLE:     norm = g_vcTel.throttle; break;
                            case ANIM_FLAPS:
                            case ANIM_FLAPS_HANDLE: norm = g_vcTel.flaps; break;
                            case ANIM_GEAR:
                                norm = (st.length >= 150.0f)
                                    ? g_sysGearPos * (g_animOnGround ? 0.56 : 0.50)
                                    : g_sysGearPos;
                                break;
                            case ANIM_MIXTURE:      norm = g_sysMixture; break;
                            case ANIM_PROP_LEVER:   norm = g_sysPropPitch; break;
                            case ANIM_TRIM:         norm = 0.5 + g_sysTrim * 0.5; break;
                            case ANIM_SPOILERS:     norm = g_sysSpoilers; break;
                            case ANIM_MASTER_BAT:   norm = g_sysBat ? 1.0 : 0.0; break;
                            case ANIM_AVIONICS:     norm = g_sysAvn ? 1.0 : 0.0; break;
                            case ANIM_MAGNETOS:     norm = static_cast<double>(g_sysMag) / 3.0; break;
                            case ANIM_PARK_BRAKE:   norm = g_vcTel.brakesOn ? 1.0 : 0.0; break;
                            case ANIM_LIGHT_SWITCH: norm = (g_sysLights & 4) ? 1.0 : 0.0; break;
                            case ANIM_AT_ARM:       norm = g_apAtArm ? 1.0 : 0.0; break;
                            case ANIM_FD_SWITCH:    norm = g_apFdActive ? 1.0 : 0.0; break;
                            default: break;
                            }
                            if (norm < 0.0) norm = 0.0; else if (norm > 1.0) norm = 1.0;
                            base = sampleVcStream(st, static_cast<float>(norm * st.length), base);
                        }
                    }
                    cur = base * parentMat;
                    g_vcNodeMats[static_cast<size_t>(idx)] = cur;
                }
                self(self, sn.child, cur);
                self(self, sn.peer, parentMat);
            };
            evalVcNode(evalVcNode, 0, XMMatrixIdentity());
        }

        // Camera-relative VC rendering eliminates 32-bit float jitter/shaking when
        // the aircraft is far from the world origin (avoids translating +X and back -X).
        XMMATRIX mdlRotOnly = XMMatrixRotationRollPitchYaw(-g_mdlPitch * kDegToRad, g_mdlHeading * kDegToRad, -g_mdlBank * kDegToRad);
        XMVECTOR vcEyeLocal = XMVector3TransformNormal(XMVectorSet(g_vcEyeX, g_vcEyeY, g_vcEyeZ, 1.0f), mdlRotOnly);
        XMMATRIX viewVc     = XMMatrixLookToLH(vcEyeLocal, fwd, up);
        XMMATRIX projVc     = build_reverse_z_inf_lh(60.0f * kDegToRad, g_viewportAspect, 0.05f);
        // Inside the VC, depth was cleared and rendered with zNear=0.05 in camera-relative space.
        // Publish VC projection + identity clipToPrevClip so DLAA never smears the cockpit floor
        // or ghosts terrain/sky through pillars using the exterior zNear=2.0 camera motion vectors.
        if (g_hG2d) {
            using SetCamMatsFn = void(__cdecl*)(const float*, const float*, const float*, const float*,
                                                const float*, const float*, const float*, const float*);
            static SetCamMatsFn s_vcSetCamMats = nullptr;
            static bool s_vcResolved = false;
            if (!s_vcResolved) {
                s_vcResolved = true;
                s_vcSetCamMats = reinterpret_cast<SetCamMatsFn>(
                    reinterpret_cast<void*>(GetProcAddress(g_hG2d, MAKEINTRESOURCEA(38))));
            }
            if (s_vcSetCamMats) {
                XMMATRIX invPVc = XMMatrixInverse(nullptr, projVc);
                XMMATRIX idM = XMMatrixIdentity();
                XMFLOAT4X4 mP, mInvP, mId;
                XMStoreFloat4x4(&mP, projVc);
                XMStoreFloat4x4(&mInvP, invPVc);
                XMStoreFloat4x4(&mId, idM);
                XMVECTOR rgt = XMVector3Normalize(XMVector3Cross(up, fwd));
                XMFLOAT3 fPos, fFwd, fRgt, fUp;
                XMStoreFloat3(&fPos, vcEyeLocal);
                XMStoreFloat3(&fFwd, fwd);
                XMStoreFloat3(&fRgt, rgt);
                XMStoreFloat3(&fUp, up);
                s_vcSetCamMats(&mP._11, &mInvP._11, &mId._11, &mId._11,
                               &fPos.x, &fFwd.x, &fRgt.x, &fUp.x);
            }
        }
        g_ctx->IASetInputLayout(g_layout);
        g_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        g_ctx->VSSetShader(g_vs, nullptr, 0);
        g_ctx->VSSetConstantBuffers(0, 1, &g_cb);
        g_ctx->PSSetShader(g_ps, nullptr, 0);
        g_ctx->PSSetConstantBuffers(0, 1, &g_cb);
        if (g_texSamp) g_ctx->PSSetSamplers(0, 1, &g_texSamp);
        g_ctx->RSSetState(g_rsSolid);
        g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
        g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
        g_ctx->IASetVertexBuffers(0, 1, &g_vcVb, &stride, &offset);
        g_ctx->IASetIndexBuffer(g_vcIb, DXGI_FORMAT_R32_UINT, 0);
        if (!g_vcBatches.empty()) {
            for (int pass = 0; pass < 2; ++pass) {
                bool wantAlphaPass = (pass == 1);
                if (wantAlphaPass) {
                    if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                    if (g_dsCloud) g_ctx->OMSetDepthStencilState(g_dsCloud, 0);
                }
                for (const auto& b : g_vcBatches) {
                    if (b.isAlpha != wantAlphaPass) continue;
                    bool show = true;
                    switch (b.vis) {
                    case VIS_HIDDEN:      show = false; break;
                    case VIS_PROP_STILL:  show = (propPct < 6.25); break;
                    case VIS_PROP_SLOW:   show = (propPct >= 6.25 && propPct < 12.5); break;
                    case VIS_PROP_BLUR:   show = (propPct >= 12.5); break;
                    default: break;
                    }
                    if (!show) continue;
                    if (wantAlphaPass) {
                        ID3D11BlendState* bs = (b.isAdditive && g_bsAdditive) ? g_bsAdditive : g_bsAlpha;
                        if (bs) g_ctx->OMSetBlendState(bs, nullptr, 0xffffffff);
                    }
                    XMMATRIX nm = (b.nodeIdx < g_vcNodeMats.size()) ? g_vcNodeMats[b.nodeIdx] : XMMatrixIdentity();
                    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(nm * mdlRotOnly * viewVc * projVc));
                    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(nm * mdlRotOnly));
                    fc.fogColor.w = 1e9f;
                    // texFlags.y = -1.0f disables terrain waterMask & fog on VC geometry;
                    // texFlags.z = -1.0f marks backlit VC gauge screens (PFD/ND/EICAS) immune to shadows & dimming.
                    bool isVcGauge = (b.srv != nullptr) &&
                                     (b.srv == g_vcSrv1 || b.srv == g_vcSrv2 || b.srv == g_vcSrv3 ||
                                      b.srv == g_vcSrv4 || b.srv == g_vcB737Srv);
                    fc.texFlags = XMFLOAT4(b.srv ? 1.0f : 0.0f, -1.0f, isVcGauge ? -1.0f : 0.0f, 0.0f);
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (b.srv) g_ctx->PSSetShaderResources(0, 1, &b.srv);
                    g_ctx->DrawIndexed(b.indexCount, b.startIndex, 0);
                }
                if (wantAlphaPass) {
                    g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                    if (g_dsWorld) g_ctx->OMSetDepthStencilState(g_dsWorld, 0);
                }
            }
            // Project live 256x256 FMS display texture (g_vcFmcSrv) onto two oriented 3D quads
            // ~2.5 mm in front of the left and right dummy B737-800 CDU screen faces.
            if (g_vcKind == VC_KIND_B737 && g_vcB737Srv != nullptr) {
                if (!g_vcFmcQuadsBuilt) {
                    g_vcFmcQuadsBuilt = true;
                    XMVECTOR eCenter = XMVectorZero();
                    XMVECTOR eNormal = XMVectorSet(0.0f, 0.35f, -0.93f, 0.0f);
                    bool found = false;
                    // Collect lower EICAS triangles (separated from upper EICAS by Y midpoint)
                    struct TriInfo { XMVECTOR c; XMVECTOR n; };
                    std::vector<TriInfo> eTris;
                    float ySumAll = 0.0f;
                    for (const auto& b : g_vcBatches) {
                        if (b.vis == VIS_HIDDEN || b.srv != g_vcB737Srv) continue;
                        XMMATRIX nm = (b.nodeIdx < g_vcNodeMats.size()) ? g_vcNodeMats[b.nodeIdx] : XMMatrixIdentity();
                        for (UINT ii = 0; ii + 2 < b.indexCount; ii += 3) {
                            uint32_t i0 = g_vcCpuIndices[b.startIndex + ii + 0];
                            uint32_t i1 = g_vcCpuIndices[b.startIndex + ii + 1];
                            uint32_t i2 = g_vcCpuIndices[b.startIndex + ii + 2];
                            if (i0 >= g_vcCpuVerts.size() || i1 >= g_vcCpuVerts.size() || i2 >= g_vcCpuVerts.size()) continue;
                            const auto& v0 = g_vcCpuVerts[i0];
                            const auto& v1 = g_vcCpuVerts[i1];
                            const auto& v2 = g_vcCpuVerts[i2];
                            float cu = (v0.u + v1.u + v2.u) / 3.0f;
                            float cv = (v0.v + v1.v + v2.v) / 3.0f;
                            if (cu >= 0.68f && cu <= 0.95f && cv >= 0.52f && cv <= 0.79f) {
                                XMVECTOR p0 = XMVector3TransformCoord(XMVectorSet(v0.x, v0.y, v0.z, 1.0f), nm);
                                XMVECTOR p1 = XMVector3TransformCoord(XMVectorSet(v1.x, v1.y, v1.z, 1.0f), nm);
                                XMVECTOR p2 = XMVector3TransformCoord(XMVectorSet(v2.x, v2.y, v2.z, 1.0f), nm);
                                XMVECTOR cPt = (p0 + p1 + p2) * (1.0f / 3.0f);
                                XMVECTOR nrm = XMVector3Normalize(XMVector3Cross(p1 - p0, p2 - p0));
                                if (XMVectorGetZ(nrm) > 0.0f) nrm = -nrm; // face pilot (-Z)
                                eTris.push_back({cPt, nrm});
                                ySumAll += XMVectorGetY(cPt);
                            }
                        }
                    }
                    if (!eTris.empty()) {
                        const float yMid = ySumAll / static_cast<float>(eTris.size());
                        XMVECTOR cSum = XMVectorZero(), nSum = XMVectorZero();
                        int cnt = 0;
                        for (const auto& t : eTris) {
                            if (XMVectorGetY(t.c) <= yMid + 0.01f) {
                                cSum += t.c;
                                nSum += t.n;
                                ++cnt;
                            }
                        }
                        if (cnt > 0) {
                            eCenter = cSum * (1.0f / static_cast<float>(cnt));
                            eNormal = XMVector3Normalize(nSum);
                            found = true;
                        }
                    }
                    if (found && g_dev) {
                        XMVECTOR rightV = XMVectorSet(1.0f, 0.0f, 0.0f, 0.0f);
                        XMVECTOR upV    = XMVector3Normalize(XMVector3Cross(eNormal, rightV));
                        if (XMVectorGetY(upV) < 0.0f) upV = -upV;
                        const float hw = 0.044f, hh = 0.039f;
                        const float offsets[2] = {-0.172f, +0.172f};
                        VertexPosColor qv[24]; // Double-sided (front + back) so culling never hides it
                        int vi = 0;
                        for (int qi = 0; qi < 2; ++qi) {
                            XMVECTOR ctr = eCenter + rightV * offsets[qi] + upV * 0.056f + eNormal * 0.009f;
                            XMVECTOR bl = ctr - rightV * hw - upV * hh;
                            XMVECTOR br = ctr + rightV * hw - upV * hh;
                            XMVECTOR tl = ctr - rightV * hw + upV * hh;
                            XMVECTOR tr = ctr + rightV * hw + upV * hh;
                            auto setV = [&](VertexPosColor& v, XMVECTOR p, float u, float tv) {
                                v = {};
                                v.x = XMVectorGetX(p); v.y = XMVectorGetY(p); v.z = XMVectorGetZ(p);
                                v.u = u; v.v = tv;
                                v.r = 1.0f; v.g = 1.0f; v.b = 1.0f; v.a = 1.0f;
                            };
                            // Front winding
                            setV(qv[vi++], bl, 0.0f, 1.0f);
                            setV(qv[vi++], tl, 0.0f, 0.0f);
                            setV(qv[vi++], tr, 1.0f, 0.0f);
                            setV(qv[vi++], bl, 0.0f, 1.0f);
                            setV(qv[vi++], tr, 1.0f, 0.0f);
                            setV(qv[vi++], br, 1.0f, 1.0f);
                            // Back winding
                            setV(qv[vi++], bl, 0.0f, 1.0f);
                            setV(qv[vi++], tr, 1.0f, 0.0f);
                            setV(qv[vi++], tl, 0.0f, 0.0f);
                            setV(qv[vi++], bl, 0.0f, 1.0f);
                            setV(qv[vi++], br, 1.0f, 1.0f);
                            setV(qv[vi++], tr, 1.0f, 0.0f);
                        }
                        D3D11_BUFFER_DESC bd = {};
                        bd.ByteWidth = sizeof(qv);
                        bd.Usage = D3D11_USAGE_DEFAULT;
                        bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
                        D3D11_SUBRESOURCE_DATA sd = {}; sd.pSysMem = qv;
                        g_dev->CreateBuffer(&bd, &sd, &g_vcFmcVb);
                    }
                    {
                        char msg[160];
                        _snprintf_s(msg, sizeof(msg), _TRUNCATE,
                                    "[FMC-3D] found=%d eCenter=(%.3f,%.3f,%.3f) eNormal=(%.3f,%.3f,%.3f) vb=%p\n",
                                    found ? 1 : 0,
                                    XMVectorGetX(eCenter), XMVectorGetY(eCenter), XMVectorGetZ(eCenter),
                                    XMVectorGetX(eNormal), XMVectorGetY(eNormal), XMVectorGetZ(eNormal),
                                    g_vcFmcVb);
                        OutputDebugStringA(msg);
                    }
                }
                update_vc_fmc_texture();
                if (g_vcFmcVb && g_vcFmcSrv) {
                    XMStoreFloat4x4(&fc.transform, XMMatrixTranspose(mdlRotOnly * viewVc * projVc));
                    XMStoreFloat4x4(&fc.worldMat, XMMatrixTranspose(mdlRotOnly));
                    fc.fogColor.w = 1e9f;
                    fc.texFlags = XMFLOAT4(1.0f, -1.0f, -1.0f, 0.0f); // backlit unshadowed CRT
                    g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
                    if (g_bsAlpha) g_ctx->OMSetBlendState(g_bsAlpha, nullptr, 0xffffffff);
                    g_ctx->IASetVertexBuffers(0, 1, &g_vcFmcVb, &stride, &offset);
                    g_ctx->PSSetShaderResources(0, 1, &g_vcFmcSrv);
                    g_ctx->Draw(24, 0);
                    g_ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
                }
            }
        }
        ++g_bucketDraws[BUCKET_OPAQUE];
    }

    // Bucket 4: Fixed Screen-Space Aircraft Reticle (HUD-only view)
    if (g_cockpitMode == 0 && !(g_chaseCam && g_mdlVb && g_mdlIb && g_mdlIdxCount > 0)) {
        XMStoreFloat4x4(&fc.transform, XMMatrixIdentity());
        fc.camPos = XMFLOAT4(0.0f, 0.0f, 0.0f, 0.0f); // HUD stays fog-free
        fc.texFlags = XMFLOAT4(0.0f, 0.0f, 0.0f, 3.0f);
        g_ctx->UpdateSubresource(g_cb, 0, nullptr, &fc, 0, 0);
        g_ctx->OMSetDepthStencilState(g_dsHud, 0);
        g_ctx->IASetVertexBuffers(0, 1, &g_hudVb, &stride, &offset);
        g_ctx->Draw(6, 0);
        ++g_bucketDraws[BUCKET_UI];
    }

    return 0;
}

void __cdecl G3D_SetFmcDisplay(const char* origin, const char* dest,
                               const char* activeLeg, int cruiseAltFt,
                               int lnavOn, int vnavOn, double distNm) {
    _snprintf_s(g_fmcState.origin, sizeof(g_fmcState.origin), _TRUNCATE, "%s", origin ? origin : "----");
    _snprintf_s(g_fmcState.dest, sizeof(g_fmcState.dest), _TRUNCATE, "%s", dest ? dest : "----");
    _snprintf_s(g_fmcState.activeLeg, sizeof(g_fmcState.activeLeg), _TRUNCATE, "%s", activeLeg ? activeLeg : "---");
    g_fmcState.cruiseAltFt = cruiseAltFt;
    g_fmcState.lnavOn = lnavOn ? 1 : 0;
    g_fmcState.vnavOn = vnavOn ? 1 : 0;
    g_fmcState.distNm = distNm;
    g_vcFmcDirty = true;
}

uint32_t __cdecl G3D_GetRenderQueueCount(void) {
    return BUCKET_COUNT;
}

} // extern "C"
