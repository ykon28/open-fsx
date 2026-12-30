#pragma once
// NVIDIA HBAO+ (GFSDK_SSAO_D3D11) runtime wrapper for open-fsx.
// Supports both rendering pipelines cleanly:
//   - MSAA 4x path: consumes native Texture2DMS depth SRV (m_depthMsSrv)
//   - DLAA path:    consumes single-sampled R32_FLOAT depth SRV (m_dlaaDepthSrv) before DLAA evaluate
// Dynamically loads GFSDK_SSAO_D3D11.win64.dll so builds and tests remain safe if absent.

#include <windows.h>
#include <d3d11.h>
#include <cstdint>
#include <cstdio>
#include <string>

#ifdef OPENFSX_HAS_HBAOPLUS
#include <GFSDK_SSAO.h>
#endif

namespace openfsx::rendering {

class FsxHbaoPlus {
public:
    bool init(ID3D11Device* dev) {
        if (m_initAttempted) return m_available;
        m_initAttempted = true;
#ifndef OPENFSX_HAS_HBAOPLUS
        (void)dev;
        m_status = "HBAO+ headers not enabled at build time";
        return false;
#else
        if (!dev) {
            m_status = "Null D3D11 device";
            return false;
        }
        m_dll = LoadLibraryA("GFSDK_SSAO_D3D11.win64.dll");
        if (!m_dll) {
            m_dll = LoadLibraryA("third_party\\hbaoplus\\lib\\GFSDK_SSAO_D3D11.win64.dll");
        }
        if (!m_dll) {
            m_status = "GFSDK_SSAO_D3D11.win64.dll not found";
            fprintf(stderr, "[HBAO+] %s; ambient occlusion disabled.\n", m_status.c_str());
            fflush(stderr);
            return false;
        }

        using CreateCtxFn = GFSDK_SSAO_Status(*)(ID3D11Device*, GFSDK_SSAO_Context_D3D11**, const GFSDK_SSAO_CustomHeap*, GFSDK_SSAO_Version);
        auto fnCreate = reinterpret_cast<CreateCtxFn>(GetProcAddress(m_dll, "GFSDK_SSAO_CreateContext_D3D11"));
        if (!fnCreate) {
            m_status = "GFSDK_SSAO_CreateContext_D3D11 export missing";
            return false;
        }

        GFSDK_SSAO_CustomHeap heap{};
        heap.new_ = ::operator new;
        heap.delete_ = ::operator delete;
        GFSDK_SSAO_Version ver{};
        GFSDK_SSAO_Status st = fnCreate(dev, &m_ctx, &heap, ver);
        if (st != GFSDK_SSAO_OK || !m_ctx) {
            char buf[96] = {};
            _snprintf_s(buf, sizeof(buf), _TRUNCATE, "CreateContext failed (status=%d)", static_cast<int>(st));
            m_status = buf;
            fprintf(stderr, "[HBAO+] %s\n", m_status.c_str());
            fflush(stderr);
            return false;
        }

        m_available = true;
        m_status = "NVIDIA HBAO+ D3D11 active";
        fprintf(stderr, "[HBAO+] %s\n", m_status.c_str());
        fflush(stderr);
        return true;
#endif
    }

    void setEnabled(bool enabled) { m_enabled = enabled; }
    bool isEnabled() const { return m_enabled; }
    bool isAvailable() const { return m_available; }
    const char* statusText() const { return m_status.c_str(); }

    // Dual-pipeline AO entry points (MSAA 4x uses Texture2DMS SRV; DLAA uses resolved 1x SRV)
    bool renderForMsaa(ID3D11DeviceContext* ctx,
                       ID3D11ShaderResourceView* depthMsSrv,
                       ID3D11RenderTargetView* targetRtv,
                       const float projRowMajor16[16],
                       bool isCockpit) {
        return renderInternal(ctx, depthMsSrv, targetRtv, projRowMajor16, isCockpit);
    }

    bool renderForDlaa(ID3D11DeviceContext* ctx,
                       ID3D11ShaderResourceView* depth1xSrv,
                       ID3D11RenderTargetView* targetRtv,
                       const float projRowMajor16[16],
                       bool isCockpit) {
        return renderInternal(ctx, depth1xSrv, targetRtv, projRowMajor16, isCockpit);
    }

    void shutdown() {
#ifdef OPENFSX_HAS_HBAOPLUS
        if (m_ctx) {
            m_ctx->Release();
            m_ctx = nullptr;
        }
#endif
        m_available = false;
        m_initAttempted = false;
        if (m_dll) {
            FreeLibrary(m_dll);
            m_dll = nullptr;
        }
    }

private:
    bool renderInternal(ID3D11DeviceContext* ctx,
                        ID3D11ShaderResourceView* depthSrv,
                        ID3D11RenderTargetView* targetRtv,
                        const float projRowMajor16[16],
                        bool isCockpit) {
#ifndef OPENFSX_HAS_HBAOPLUS
        (void)ctx; (void)depthSrv; (void)targetRtv; (void)projRowMajor16; (void)isCockpit;
        return false;
#else
        if (!m_enabled || !m_available || !m_ctx || !ctx || !depthSrv || !targetRtv || !projRowMajor16) {
            return false;
        }
        // Skip legacy HBAO+ inside the Virtual Cockpit: GFSDK_SSAO_D3D11 v3.x predates
        // Reverse-Z infinite projection (zNear=0.05) and swims badly during head-look.
        // The camera-relative 1024x1024 VC shadow frustum handles cockpit depth cleanly.
        if (isCockpit) {
            return false;
        }
        GFSDK_SSAO_InputData_D3D11 input{};
        input.DepthData.DepthTextureType = GFSDK_SSAO_HARDWARE_DEPTHS;
        input.DepthData.pFullResDepthTextureSRV = depthSrv;
        input.DepthData.ProjectionMatrix.Data = GFSDK_SSAO_Float4x4(projRowMajor16);
        input.DepthData.ProjectionMatrix.Layout = GFSDK_SSAO_ROW_MAJOR_ORDER;
        input.DepthData.MetersToViewSpaceUnits = 1.0f;

        GFSDK_SSAO_Parameters params{};
        params.DepthClampMode = GFSDK_SSAO_CLAMP_TO_EDGE;
        params.Radius = 1.8f;
        params.Bias = 0.16f;
        params.PowerExponent = 1.4f;
        params.SmallScaleAO = 1.0f;
        params.LargeScaleAO = 1.0f;
        params.Blur.Enable = true;
        params.Blur.Radius = GFSDK_SSAO_BLUR_RADIUS_4;
        params.Blur.Sharpness = 16.0f;

        GFSDK_SSAO_Output_D3D11 output{};
        output.pRenderTargetView = targetRtv;
        output.Blend.Mode = GFSDK_SSAO_MULTIPLY_RGB;

        GFSDK_SSAO_Status st = m_ctx->RenderAO(ctx, input, params, output);
        return (st == GFSDK_SSAO_OK);
#endif
    }

    HMODULE m_dll = nullptr;
    bool m_initAttempted = false;
    bool m_available = false;
    bool m_enabled = false;
    std::string m_status = "Uninitialized";
#ifdef OPENFSX_HAS_HBAOPLUS
    GFSDK_SSAO_Context_D3D11* m_ctx = nullptr;
#endif
};

} // namespace openfsx::rendering
