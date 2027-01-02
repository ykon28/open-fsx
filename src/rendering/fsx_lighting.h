#pragma once
// Shared DX11 Dynamic Lighting & Cascaded Shadow Map (CSM) helpers for open-fsx.
// Follows the FSX DX9-inspired lighting model + two-tier CSM/VC shadow pipeline.
#include <cstdint>
#include <cmath>
#include <string>
#include <sstream>
#include <vector>
#include <DirectXMath.h>

namespace openfsx::rendering {

using namespace DirectX;

constexpr uint32_t kNumShadowCascades = 3;
constexpr uint32_t kShadowMapSize     = 4096;
constexpr uint32_t kVcShadowMapSize   = 1024;
constexpr float    kVcShadowRadiusM   = 4.0f;
constexpr uint32_t kMaxDynamicLights  = 32;

// Matches FSX aircraft.cfg [LIGHTS] type codes (1..10)
enum class FsxLightCategory : uint32_t {
    Beacon      = 1,
    Strobe      = 2,
    Navigation  = 3,
    Cockpit     = 4,
    Landing     = 5,
    Taxi        = 6,
    Recognition = 7,
    Wing        = 8,
    Logo        = 9,
    Cabin       = 10
};

enum class GpuLightKind : uint32_t {
    Point = 0,
    Spot  = 1
};

// 64-byte aligned GPU structured buffer element (matches HLSL DynamicLight)
struct alignas(16) GpuDynamicLight {
    XMFLOAT3 positionWS;      // World-space position (meters)
    float    range;           // Maximum effective range (meters)
    XMFLOAT3 directionWS;     // Normalized spot direction (unused for point)
    float    cosOuterCone;    // cos(outerHalfAngle)
    XMFLOAT3 color;           // RGB radiance
    float    intensity;       // Luminous intensity scalar
    float    cosInnerCone;    // cos(innerHalfAngle)
    uint32_t kind;            // 0 = Point, 1 = Spot
    uint32_t flags;           // Bit 0: affects VC, Bit 1: affects Exterior
    uint32_t pad;
};

// Matches HLSL cbuffer LightingCB : register(b1)
struct alignas(16) LightingFrameCB {
    XMFLOAT4X4 lightViewProj[kNumShadowCascades];
    XMFLOAT4   cascadeParams;  // x = split0 (m), y = split1 (m), z = 1/shadowMapSize, w = shadowStrength
    XMFLOAT4   meta;           // x = enabled (0/1), y = activeLightCount, z = bias0, w = bias1
    XMFLOAT4   cascadeParams2; // x = split2 (m, autogen buildings & trees), y = bias2, z = 0, w = 0
};

struct AircraftLightDef {
    FsxLightCategory category;
    XMFLOAT3         localPosMeters;
    XMFLOAT3         localDir;
    XMFLOAT3         color;
    float            range;
    float            intensity;
    float            innerConeDeg;
    float            outerConeDeg;
    GpuLightKind     kind;
    float            blinkHz;
};

// Computes a texel-snapped orthographic LightViewProj matrix to stop shadow edge swimming
inline XMMATRIX BuildTexelSnappedCascade(
    XMVECTOR focusPointWS,
    XMVECTOR dirTowardSunWS,
    float    cascadeRadiusMeters,
    uint32_t shadowMapResolution)
{
    XMVECTOR sunDir = XMVector3Normalize(dirTowardSunWS);
    XMVECTOR upVec  = (std::fabs(XMVectorGetY(sunDir)) > 0.98f)
                        ? XMVectorSet(0.0f, 0.0f, 1.0f, 0.0f)
                        : XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);

    float backOff = (cascadeRadiusMeters * 1.25f > 220.0f) ? (cascadeRadiusMeters * 1.25f) : 220.0f;
    XMVECTOR lightEye  = XMVectorAdd(focusPointWS, XMVectorScale(sunDir, backOff));
    XMMATRIX lightView = XMMatrixLookAtLH(lightEye, focusPointWS, upVec);

    // True world-space texel snapping: keep lightView centered on focusPointWS for depth
    // precision, and shift the ortho bounds by the world origin's fractional texel offset so
    // every static shadow caster (buildings, trees, runway, terrain) locks to fixed texels.
    XMVECTOR worldOriginLS = XMVector3TransformCoord(XMVectorZero(), lightView);
    float texelSize   = (2.0f * cascadeRadiusMeters) / static_cast<float>(shadowMapResolution);
    float ox          = XMVectorGetX(worldOriginLS);
    float oy          = XMVectorGetY(worldOriginLS);
    float snapOffsetX = (std::round(ox / texelSize) * texelSize) - ox;
    float snapOffsetY = (std::round(oy / texelSize) * texelSize) - oy;

    XMMATRIX lightProj = XMMatrixOrthographicOffCenterLH(
        -cascadeRadiusMeters - snapOffsetX,
         cascadeRadiusMeters - snapOffsetX,
        -cascadeRadiusMeters - snapOffsetY,
         cascadeRadiusMeters - snapOffsetY,
        0.0f,
        2.0f * backOff
    );

    return XMMatrixMultiply(lightView, lightProj);
}

// Converts a single FSX aircraft.cfg [LIGHTS] entry: "type, lon_ft, lat_ft, vert_ft, fx_name"
inline bool ParseAircraftCfgLightEntry(const std::string& rhsValue, AircraftLightDef& out) {
    std::stringstream ss(rhsValue);
    std::string token;
    std::vector<std::string> parts;
    while (std::getline(ss, token, ',')) {
        parts.push_back(token);
    }
    if (parts.size() < 4) return false;

    constexpr float kFeetToMeters = 0.3048f;
    int typeCode = std::stoi(parts[0]);
    float lonFt  = std::stof(parts[1]); // +Forward
    float latFt  = std::stof(parts[2]); // +Right
    float vertFt = std::stof(parts[3]); // +Up

    out.category       = static_cast<FsxLightCategory>(typeCode);
    out.localPosMeters = XMFLOAT3(latFt * kFeetToMeters, vertFt * kFeetToMeters, lonFt * kFeetToMeters);
    out.localDir       = XMFLOAT3(0.0f, -0.09f, 1.0f);
    out.blinkHz        = 0.0f;

    switch (out.category) {
        case FsxLightCategory::Landing:
            out.kind = GpuLightKind::Spot;  out.color = {1.0f, 0.96f, 0.88f};
            out.range = 240.0f; out.intensity = 2.4f; out.innerConeDeg = 12.0f; out.outerConeDeg = 28.0f;
            break;
        case FsxLightCategory::Taxi:
            out.kind = GpuLightKind::Spot;  out.color = {1.0f, 0.92f, 0.78f};
            out.range = 100.0f; out.intensity = 1.6f; out.innerConeDeg = 20.0f; out.outerConeDeg = 44.0f;
            break;
        case FsxLightCategory::Cockpit:
            out.kind = GpuLightKind::Point; out.color = {1.0f, 0.82f, 0.62f};
            out.range = 4.0f;   out.intensity = 0.8f; out.innerConeDeg = 0.0f;  out.outerConeDeg = 0.0f;
            break;
        case FsxLightCategory::Beacon:
            out.kind = GpuLightKind::Point; out.color = {1.0f, 0.12f, 0.06f};
            out.range = 28.0f;  out.intensity = 1.4f; out.blinkHz = 0.9f;
            break;
        case FsxLightCategory::Strobe:
            out.kind = GpuLightKind::Point; out.color = {0.95f, 0.98f, 1.0f};
            out.range = 45.0f;  out.intensity = 2.0f; out.blinkHz = 1.2f;
            break;
        case FsxLightCategory::Navigation:
            out.kind = GpuLightKind::Point;
            if (latFt < -0.5f)      out.color = {1.0f, 0.10f, 0.08f};
            else if (latFt > 0.5f)  out.color = {0.10f, 1.0f, 0.22f};
            else                    out.color = {1.0f, 1.0f, 0.95f};
            out.range = 20.0f; out.intensity = 1.1f;
            break;
        default:
            out.kind = GpuLightKind::Point; out.color = {1.0f, 0.95f, 0.85f};
            out.range = 14.0f; out.intensity = 0.8f;
            break;
    }
    return true;
}

} // namespace openfsx::rendering
