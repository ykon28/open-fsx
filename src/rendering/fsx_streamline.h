#pragma once
// NVIDIA Streamline + DLSS Super Resolution / DLAA (D3D11) runtime bridge.
// Dynamically loads sl.interposer.dll at runtime so builds and tests succeed cleanly
// on both RTX and non-RTX machines, falling back transparently to HDR MSAA 4x if
// Streamline binaries or compatible NVIDIA RTX hardware are unavailable.

#include <windows.h>
#include <d3d11.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#ifdef OPENFSX_HAS_STREAMLINE
#include <sl.h>
#include <sl_consts.h>
#include <sl_dlss.h>
#endif

namespace openfsx::rendering {

enum class AntiAliasingMode : int {
    Msaa4x = 0,
    Dlaa   = 1
};

class FsxStreamline {
public:
    // Halton (base 2, 3) sub-pixel jitter in [-0.5, +0.5] px for DLAA temporal accumulation.
    static float halton(uint32_t index, uint32_t base) {
        float f = 1.0f;
        float r = 0.0f;
        while (index > 0) {
            f /= static_cast<float>(base);
            r += f * static_cast<float>(index % base);
            index /= base;
        }
        return r;
    }

    static void computeHaltonJitter(uint32_t frameIdx, float& outJx, float& outJy) {
        uint32_t i = (frameIdx % 16u) + 1u;
        outJx = halton(i, 2u) - 0.5f;
        outJy = halton(i, 3u) - 0.5f;
    }

    bool init(ID3D11Device* dev, uint32_t width, uint32_t height) {
        if (m_initAttempted) return m_available;
        m_initAttempted = true;
        m_width = width;
        m_height = height;

#ifndef OPENFSX_HAS_STREAMLINE
        m_status = "Streamline headers not enabled at build time";
        return false;
#else
        if (!dev) {
            m_status = "Null D3D11 device";
            return false;
        }

        // Probe exe directory first, then third_party/streamline/bin/x64
        m_interposer = LoadLibraryA("sl.interposer.dll");
        if (!m_interposer) {
            m_interposer = LoadLibraryA("third_party\\streamline\\bin\\x64\\sl.interposer.dll");
        }
        if (!m_interposer) {
            m_status = "sl.interposer.dll not found (download from NVIDIA-RTX/Streamline releases)";
            fprintf(stderr, "[Streamline] %s; using MSAA 4x fallback.\n", m_status.c_str());
            fflush(stderr);
            return false;
        }

        m_slInit               = reinterpret_cast<PFun_slInit*>(GetProcAddress(m_interposer, "slInit"));
        m_slShutdown           = reinterpret_cast<PFun_slShutdown*>(GetProcAddress(m_interposer, "slShutdown"));
        m_slIsFeatureSupported = reinterpret_cast<PFun_slIsFeatureSupported*>(GetProcAddress(m_interposer, "slIsFeatureSupported"));
        m_slGetFeatureFunction = reinterpret_cast<PFun_slGetFeatureFunction*>(GetProcAddress(m_interposer, "slGetFeatureFunction"));
        m_slSetTag             = reinterpret_cast<PFun_slSetTag*>(GetProcAddress(m_interposer, "slSetTag"));
        m_slSetConstants       = reinterpret_cast<PFun_slSetConstants*>(GetProcAddress(m_interposer, "slSetConstants"));
        m_slEvaluateFeature    = reinterpret_cast<PFun_slEvaluateFeature*>(GetProcAddress(m_interposer, "slEvaluateFeature"));
        m_slSetD3DDevice       = reinterpret_cast<PFun_slSetD3DDevice*>(GetProcAddress(m_interposer, "slSetD3DDevice"));
        m_slGetNewFrameToken   = reinterpret_cast<PFun_slGetNewFrameToken*>(GetProcAddress(m_interposer, "slGetNewFrameToken"));

        if (!m_slInit || !m_slShutdown || !m_slIsFeatureSupported || !m_slGetFeatureFunction ||
            !m_slSetTag || !m_slSetConstants || !m_slEvaluateFeature || !m_slGetNewFrameToken) {
            m_status = "sl.interposer.dll missing required exports";
            fprintf(stderr, "[Streamline] %s\n", m_status.c_str());
            fflush(stderr);
            return false;
        }

        sl::Preferences pref{};
        pref.showConsole = false;
        pref.logLevel = sl::LogLevel::eVerbose;
        pref.logMessageCallback = [](sl::LogType type, const char* msg) {
            if (type == sl::LogType::eError || type == sl::LogType::eWarn) {
                fprintf(stderr, "[SL-%s] %s", (type == sl::LogType::eError) ? "ERR" : "WARN", msg ? msg : "");
                fflush(stderr);
            }
        };
        pref.flags = sl::PreferenceFlags::eAllowOTA | sl::PreferenceFlags::eUseManualHooking;
        pref.renderAPI = sl::RenderAPI::eD3D11;
        pref.engine = sl::EngineType::eCustom;
        // NVIDIA Streamline sample/dev applicationId (replace with registered NVIDIA App ID for shipping)
        pref.applicationId = 231313132u;
        sl::Feature features[] = { sl::kFeatureDLSS };
        pref.featuresToLoad = features;
        pref.numFeaturesToLoad = 1;

        sl::Result res = m_slInit(pref, sl::kSDKVersion);
        if (SL_FAILED(r, res)) {
            char buf[96] = {};
            _snprintf_s(buf, sizeof(buf), _TRUNCATE, "slInit failed (result=%u)", static_cast<unsigned>(res));
            m_status = buf;
            fprintf(stderr, "[Streamline] %s\n", m_status.c_str());
            fflush(stderr);
            return false;
        }

        if (m_slSetD3DDevice) {
            m_slSetD3DDevice(dev);
        }

        sl::AdapterInfo adapterInfo{};
        IDXGIDevice* dxgiDev = nullptr;
        if (SUCCEEDED(dev->QueryInterface(__uuidof(IDXGIDevice), reinterpret_cast<void**>(&dxgiDev))) && dxgiDev) {
            IDXGIAdapter* adapter = nullptr;
            if (SUCCEEDED(dxgiDev->GetAdapter(&adapter)) && adapter) {
                DXGI_ADAPTER_DESC ad = {};
                if (SUCCEEDED(adapter->GetDesc(&ad))) {
                    adapterInfo.deviceLUID = reinterpret_cast<uint8_t*>(&ad.AdapterLuid);
                    adapterInfo.deviceLUIDSizeInBytes = sizeof(LUID);
                    adapterInfo.vkPhysicalDevice = nullptr;
                }
                sl::Result sup = m_slIsFeatureSupported(sl::kFeatureDLSS, adapterInfo);
                adapter->Release();
                dxgiDev->Release();
                if (SL_FAILED(s, sup)) {
                    char buf[160] = {};
                    _snprintf_s(buf, sizeof(buf), _TRUNCATE, "DLSS unsupported on '%S' (result=%u)",
                                ad.Description, static_cast<unsigned>(sup));
                    m_status = buf;
                    fprintf(stderr, "[Streamline] %s\n", m_status.c_str());
                    fflush(stderr);
                    return false;
                }
                goto dlss_supported;
            }
            dxgiDev->Release();
        }
        {
            sl::Result sup = m_slIsFeatureSupported(sl::kFeatureDLSS, adapterInfo);
            if (SL_FAILED(s, sup)) {
                char buf[96] = {};
                _snprintf_s(buf, sizeof(buf), _TRUNCATE, "DLSS unsupported on this GPU/driver (result=%u)", static_cast<unsigned>(sup));
                m_status = buf;
                fprintf(stderr, "[Streamline] %s\n", m_status.c_str());
                fflush(stderr);
                return false;
            }
        }
dlss_supported:

        m_slGetFeatureFunction(sl::kFeatureDLSS, "slDLSSSetOptions", reinterpret_cast<void*&>(m_slDLSSSetOptions));
        m_slGetFeatureFunction(sl::kFeatureDLSS, "slDLSSGetOptimalSettings", reinterpret_cast<void*&>(m_slDLSSGetOptimalSettings));
        if (!m_slDLSSSetOptions) {
            m_status = "slDLSSSetOptions export missing";
            return false;
        }

        m_available = true;
        m_status = "NVIDIA Streamline DLSS/DLAA active (Preset K)";
        fprintf(stderr, "[Streamline] %s (%ux%u)\n", m_status.c_str(), width, height);
        fflush(stderr);
        return true;
#endif
    }

    void setMode(AntiAliasingMode mode) { m_mode = mode; }
    AntiAliasingMode mode() const { return m_mode; }
    bool isAvailable() const { return m_available; }
    bool isDlaaActive() const { return m_available && m_mode == AntiAliasingMode::Dlaa; }
    const char* statusText() const { return m_status.c_str(); }

    struct CameraMatrices {
        float viewToClip[16];
        float clipToView[16];
        float clipToPrevClip[16];
        float prevClipToClip[16];
        float camPos[3];
        float camFwd[3];
        float camRight[3];
        float camUp[3];
        bool  valid = false;
    };

    bool evaluateDlaa(ID3D11DeviceContext* ctx,
                      ID3D11Texture2D* colorIn,
                      ID3D11Texture2D* colorOut,
                      ID3D11Texture2D* depthTex,
                      ID3D11Texture2D* mvecTex,
                      uint32_t width, uint32_t height,
                      uint32_t frameIdx, bool resetHistory,
                      const CameraMatrices* cam = nullptr) {
#ifndef OPENFSX_HAS_STREAMLINE
        (void)ctx; (void)colorIn; (void)colorOut; (void)depthTex; (void)mvecTex;
        (void)width; (void)height; (void)frameIdx; (void)resetHistory;
        return false;
#else
        if (!isDlaaActive() || !ctx || !colorIn || !colorOut || !depthTex || !mvecTex) return false;
        if (!m_slDLSSSetOptions || !m_slGetNewFrameToken || !m_slSetTag || !m_slSetConstants || !m_slEvaluateFeature) {
            return false;
        }

        sl::ViewportHandle viewport(0);
        sl::FrameToken* frame = nullptr;
        if (SL_FAILED(ft, m_slGetNewFrameToken(frame, &frameIdx)) || !frame) return false;

        // Configure 1:1 native-resolution DLAA using transformer Preset K (per ProgrammingGuideDLSS.md)
        sl::DLSSOptions opts{};
        opts.mode = sl::DLSSMode::eDLAA;
        opts.outputWidth = width;
        opts.outputHeight = height;
        opts.colorBuffersHDR = sl::Boolean::eTrue;
        opts.useAutoExposure = sl::Boolean::eFalse;
        opts.dlaaPreset = sl::DLSSPreset::ePresetK;
        if (SL_FAILED(os, m_slDLSSSetOptions(viewport, opts))) return false;

        float jx = 0.0f, jy = 0.0f;
        computeHaltonJitter(frameIdx, jx, jy);

        sl::Constants consts{};
        auto setIdentity = [](sl::float4x4& m) {
            m[0] = {1,0,0,0}; m[1] = {0,1,0,0}; m[2] = {0,0,1,0}; m[3] = {0,0,0,1};
        };
        auto copyMat = [](sl::float4x4& dst, const float* src) {
            for (int r = 0; r < 4; ++r) {
                dst[r] = { src[r * 4 + 0], src[r * 4 + 1], src[r * 4 + 2], src[r * 4 + 3] };
            }
        };
        if (cam && cam->valid) {
            copyMat(consts.cameraViewToClip, cam->viewToClip);
            copyMat(consts.clipToCameraView, cam->clipToView);
            copyMat(consts.clipToPrevClip,   cam->clipToPrevClip);
            copyMat(consts.prevClipToClip,   cam->prevClipToClip);
            consts.cameraPos   = { cam->camPos[0],   cam->camPos[1],   cam->camPos[2] };
            consts.cameraUp    = { cam->camUp[0],    cam->camUp[1],    cam->camUp[2] };
            consts.cameraRight = { cam->camRight[0], cam->camRight[1], cam->camRight[2] };
            consts.cameraFwd   = { cam->camFwd[0],   cam->camFwd[1],   cam->camFwd[2] };
        } else {
            setIdentity(consts.cameraViewToClip);
            setIdentity(consts.clipToCameraView);
            setIdentity(consts.clipToPrevClip);
            setIdentity(consts.prevClipToClip);
            consts.cameraPos   = { 0.0f, 0.0f, 0.0f };
            consts.cameraUp    = { 0.0f, 1.0f, 0.0f };
            consts.cameraRight = { 1.0f, 0.0f, 0.0f };
            consts.cameraFwd   = { 0.0f, 0.0f, 1.0f };
        }
        consts.motionVectorsInvalidValue = -1e10f;
        // Match un-jittered 3D projection: passing non-zero Halton jitter without jittering
        // the projection matrix makes DLAA counter-shift identical frames and blur the image.
        (void)jx; (void)jy;
        consts.jitterOffset = { 0.0f, 0.0f };
        consts.cameraPinholeOffset = { 0.0f, 0.0f };
        consts.mvecScale = { 1.0f, 1.0f };
        consts.cameraNear = 2.0f;
        consts.cameraFar = 120000.0f;
        consts.cameraFOV = 1.04719755f; // 60 deg
        consts.cameraAspectRatio = (height > 0) ? (static_cast<float>(width) / static_cast<float>(height)) : (16.0f / 9.0f);
        consts.depthInverted = sl::Boolean::eTrue; // Reverse-Z infinite projection
        consts.cameraMotionIncluded = (cam && cam->valid) ? sl::Boolean::eTrue : sl::Boolean::eFalse;
        consts.motionVectors3D = sl::Boolean::eFalse;
        consts.reset = resetHistory ? sl::Boolean::eTrue : sl::Boolean::eFalse;
        m_slSetConstants(consts, *frame, viewport);

        sl::Extent fullExtent{ 0, 0, width, height };
        sl::Resource rIn{ sl::ResourceType::eTex2d, colorIn };
        sl::Resource rOut{ sl::ResourceType::eTex2d, colorOut };
        sl::Resource rDepth{ sl::ResourceType::eTex2d, depthTex };
        sl::Resource rMvec{ sl::ResourceType::eTex2d, mvecTex };
        sl::ResourceTag tags[] = {
            sl::ResourceTag{ &rIn,    sl::kBufferTypeScalingInputColor,  sl::ResourceLifecycle::eValidUntilEvaluate, &fullExtent },
            sl::ResourceTag{ &rOut,   sl::kBufferTypeScalingOutputColor, sl::ResourceLifecycle::eValidUntilEvaluate, &fullExtent },
            sl::ResourceTag{ &rDepth, sl::kBufferTypeDepth,              sl::ResourceLifecycle::eValidUntilEvaluate, &fullExtent },
            sl::ResourceTag{ &rMvec,  sl::kBufferTypeMotionVectors,      sl::ResourceLifecycle::eValidUntilEvaluate, &fullExtent }
        };
        m_slSetTag(viewport, tags, _countof(tags), ctx);

        const sl::BaseStructure* inputs[] = { &viewport };
        return m_slEvaluateFeature(sl::kFeatureDLSS, *frame, inputs, 1, ctx) == sl::Result::eOk;
#endif
    }

    void shutdown() {
#ifdef OPENFSX_HAS_STREAMLINE
        if (m_available && m_slShutdown) {
            m_slShutdown();
        }
#endif
        m_available = false;
        m_initAttempted = false;
        if (m_interposer) {
            FreeLibrary(m_interposer);
            m_interposer = nullptr;
        }
    }

private:
    HMODULE m_interposer = nullptr;
    bool m_initAttempted = false;
    bool m_available = false;
    AntiAliasingMode m_mode = AntiAliasingMode::Msaa4x;
    uint32_t m_width = 0;
    uint32_t m_height = 0;
    std::string m_status = "Uninitialized";

#ifdef OPENFSX_HAS_STREAMLINE
    PFun_slInit*               m_slInit = nullptr;
    PFun_slShutdown*           m_slShutdown = nullptr;
    PFun_slIsFeatureSupported* m_slIsFeatureSupported = nullptr;
    PFun_slGetFeatureFunction* m_slGetFeatureFunction = nullptr;
    PFun_slSetTag*             m_slSetTag = nullptr;
    PFun_slSetConstants*       m_slSetConstants = nullptr;
    PFun_slEvaluateFeature*    m_slEvaluateFeature = nullptr;
    PFun_slSetD3DDevice*       m_slSetD3DDevice = nullptr;
    PFun_slGetNewFrameToken*   m_slGetNewFrameToken = nullptr;
    PFun_slDLSSSetOptions*     m_slDLSSSetOptions = nullptr;
    PFun_slDLSSGetOptimalSettings* m_slDLSSGetOptimalSettings = nullptr;
#endif
};

} // namespace openfsx::rendering
