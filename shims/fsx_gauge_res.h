#pragma once

#include <d3d11.h>
#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

struct FSXGaugeTex {
    ID3D11ShaderResourceView* srv = nullptr;
    int w = 0;
    int h = 0;

    void release() {
        if (srv) { srv->Release(); srv = nullptr; }
        w = 0;
        h = 0;
    }
};

namespace fsx_gauge_detail {

inline FSXGaugeTex load_pe_bitmap_srv(ID3D11Device* dev, HMODULE hMod, WORD resId, bool blackTransparent) {
    FSXGaugeTex out;
    if (!dev || !hMod) return out;

    HRSRC hRes = FindResourceA(hMod, MAKEINTRESOURCEA(resId), RT_BITMAP);
    if (!hRes) return out;
    DWORD resSize = SizeofResource(hMod, hRes);
    HGLOBAL hMem = LoadResource(hMod, hRes);
    if (!hMem || resSize < sizeof(BITMAPINFOHEADER)) return out;
    const uint8_t* raw = static_cast<const uint8_t*>(LockResource(hMem));
    if (!raw) return out;

    BITMAPINFOHEADER bih;
    std::memcpy(&bih, raw, sizeof(bih));
    if (bih.biSize < sizeof(BITMAPINFOHEADER) || bih.biSize > resSize) return out;
    int w = bih.biWidth;
    int h = bih.biHeight < 0 ? -bih.biHeight : bih.biHeight;
    bool topDown = (bih.biHeight < 0);
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) return out;

    uint16_t bpp = bih.biBitCount;
    DWORD comp = bih.biCompression;
    if (comp != BI_RGB && comp != BI_BITFIELDS) return out;

    const uint8_t* palPtr = raw + bih.biSize;
    uint32_t maskR = 0x00FF0000, maskG = 0x0000FF00, maskB = 0x000000FF;
    DWORD palEntries = 0;
    if (bpp == 4) {
        palEntries = bih.biClrUsed ? bih.biClrUsed : 16;
    } else if (bpp == 8) {
        palEntries = bih.biClrUsed ? bih.biClrUsed : 256;
    } else if (comp == BI_BITFIELDS && (bpp == 16 || bpp == 32) && bih.biSize == sizeof(BITMAPINFOHEADER)) {
        if (bih.biSize + 12 <= resSize) {
            std::memcpy(&maskR, palPtr + 0, 4);
            std::memcpy(&maskG, palPtr + 4, 4);
            std::memcpy(&maskB, palPtr + 8, 4);
        }
        palPtr += 12;
    }

    size_t headerBytes = static_cast<size_t>(palPtr - raw) + static_cast<size_t>(palEntries) * 4;
    if (headerBytes > resSize) return out;

    const uint8_t* pixels = raw + headerBytes;
    size_t rowBytes = ((static_cast<size_t>(w) * bpp + 31) / 32) * 4;
    if (headerBytes + rowBytes * static_cast<size_t>(h) > resSize) return out;

    std::vector<uint8_t> rgba(static_cast<size_t>(w) * static_cast<size_t>(h) * 4, 255);
    bool hasNonZeroAlpha32 = false;
    if (bpp == 32) {
        for (int y = 0; y < h && !hasNonZeroAlpha32; ++y) {
            const uint8_t* src = pixels + static_cast<size_t>(y) * rowBytes;
            for (int x = 0; x < w; ++x) {
                if (src[x * 4 + 3] != 0) { hasNonZeroAlpha32 = true; break; }
            }
        }
    }

    auto extractMask = [](uint32_t v, uint32_t m) -> uint8_t {
        if (!m) return 0;
        int shift = 0;
        uint32_t tmp = m;
        while ((tmp & 1u) == 0u) { tmp >>= 1; ++shift; }
        int bits = 0;
        while (tmp & 1u) { tmp >>= 1; ++bits; }
        uint32_t val = (v & m) >> shift;
        if (bits >= 8) return static_cast<uint8_t>(val >> (bits - 8));
        if (bits <= 0) return 0;
        return static_cast<uint8_t>((val * 255u) / ((1u << bits) - 1u));
    };

    for (int y = 0; y < h; ++y) {
        int srcY = topDown ? y : (h - 1 - y);
        const uint8_t* src = pixels + static_cast<size_t>(srcY) * rowBytes;
        uint8_t* dst = rgba.data() + static_cast<size_t>(y) * static_cast<size_t>(w) * 4;
        for (int x = 0; x < w; ++x) {
            uint8_t r = 0, g = 0, b = 0, a = 255;
            if (bpp == 4) {
                uint8_t idx = (x & 1) ? (src[x / 2] & 0x0F) : ((src[x / 2] >> 4) & 0x0F);
                if (idx < palEntries) {
                    const uint8_t* q = palPtr + idx * 4;
                    b = q[0]; g = q[1]; r = q[2];
                }
            } else if (bpp == 8) {
                uint8_t idx = src[x];
                if (idx < palEntries) {
                    const uint8_t* q = palPtr + idx * 4;
                    b = q[0]; g = q[1]; r = q[2];
                }
            } else if (bpp == 16) {
                uint16_t v = static_cast<uint16_t>(src[x * 2]) | (static_cast<uint16_t>(src[x * 2 + 1]) << 8);
                if (comp == BI_BITFIELDS) {
                    r = extractMask(v, maskR);
                    g = extractMask(v, maskG);
                    b = extractMask(v, maskB);
                } else {
                    r = static_cast<uint8_t>((((v >> 10) & 0x1F) * 255) / 31);
                    g = static_cast<uint8_t>((((v >>  5) & 0x1F) * 255) / 31);
                    b = static_cast<uint8_t>((( v        & 0x1F) * 255) / 31);
                }
            } else if (bpp == 24) {
                b = src[x * 3 + 0];
                g = src[x * 3 + 1];
                r = src[x * 3 + 2];
            } else if (bpp == 32) {
                b = src[x * 4 + 0];
                g = src[x * 4 + 1];
                r = src[x * 4 + 2];
                a = hasNonZeroAlpha32 ? src[x * 4 + 3] : 255;
            } else {
                return out;
            }
            if (blackTransparent && r <= 2 && g <= 2 && b <= 2) {
                a = 0;
            }
            dst[x * 4 + 0] = r;
            dst[x * 4 + 1] = g;
            dst[x * 4 + 2] = b;
            dst[x * 4 + 3] = a;
        }
    }

    D3D11_TEXTURE2D_DESC td = {};
    td.Width = static_cast<UINT>(w);
    td.Height = static_cast<UINT>(h);
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_IMMUTABLE;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA sd = {};
    sd.pSysMem = rgba.data();
    sd.SysMemPitch = static_cast<UINT>(w * 4);

    ID3D11Texture2D* tex = nullptr;
    if (SUCCEEDED(dev->CreateTexture2D(&td, &sd, &tex)) && tex) {
        if (SUCCEEDED(dev->CreateShaderResourceView(tex, nullptr, &out.srv))) {
            out.w = w;
            out.h = h;
        }
        tex->Release();
    }
    return out;
}

inline HMODULE load_gauge_datafile(const char* fsxRoot, const char* dllName) {
    char path[MAX_PATH];
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Gauges\\%s", fsxRoot, dllName);
    return LoadLibraryExA(path, nullptr, LOAD_LIBRARY_AS_DATAFILE);
}

} // namespace fsx_gauge_detail

struct FSXGaugeTextureSet {
    bool loaded = false;

    // Six-Pack Dial Faces & Needles
    FSXGaugeTex airspeedDial;
    FSXGaugeTex airspeedNeedle;
    FSXGaugeTex attitudeBezel;
    FSXGaugeTex attitudeCard;
    FSXGaugeTex attitudePlane;
    FSXGaugeTex bellAttBezel;
    FSXGaugeTex bellAttCard;
    FSXGaugeTex bellAttOverlay;
    FSXGaugeTex whiskeyTape;
    FSXGaugeTex altimeterDial;
    FSXGaugeTex altimeterDialNight;
    FSXGaugeTex altNeedle100;
    FSXGaugeTex altNeedle1k;
    FSXGaugeTex altNeedle10k;
    FSXGaugeTex turnDial;
    FSXGaugeTex turnDialNight;
    FSXGaugeTex turnPlane;
    FSXGaugeTex hdgBezel;
    FSXGaugeTex hdgBezelNight;
    FSXGaugeTex hdgCompass;
    FSXGaugeTex hdgBug;
    FSXGaugeTex hdgBugIcon;
    FSXGaugeTex vsiDial;
    FSXGaugeTex vsiDialNight;
    FSXGaugeTex vsiNeedle;

    // Tachometer & Flaps & Engine/Nav Dials
    FSXGaugeTex tachDial;
    FSXGaugeTex tachNeedle;
    FSXGaugeTex flapsBg;
    FSXGaugeTex vor1Dial;
    FSXGaugeTex vor1Card;
    FSXGaugeTex vor1Needle;
    FSXGaugeTex vor2Dial;
    FSXGaugeTex vor2Card;
    FSXGaugeTex vor2Needle;
    FSXGaugeTex adfDial;
    FSXGaugeTex adfCard;
    FSXGaugeTex adfNeedle;
    FSXGaugeTex fuelDial;
    FSXGaugeTex egtDial;
    FSXGaugeTex egtNeedle;
    FSXGaugeTex clockDial;
    FSXGaugeTex vacDial;
    FSXGaugeTex vacNeedle;
    FSXGaugeTex oilDial;
    FSXGaugeTex oilNeedle;
    FSXGaugeTex annunciatorBg;
    FSXGaugeTex omiLightsBg;

    // Bendix-King Radio Stack
    FSXGaugeTex bkAudio;
    FSXGaugeTex bkNavCom1;
    FSXGaugeTex bkNavCom2;
    FSXGaugeTex bkAdf;
    FSXGaugeTex bkDme;
    FSXGaugeTex bkXpndr;
    FSXGaugeTex bkAp;

    void load(ID3D11Device* dev, const char* fsxRoot) {
        if (loaded || !dev || !fsxRoot || !fsxRoot[0]) return;
        loaded = true;

        if (HMODULE hCessna172 = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "Cessna172.dll")) {
            airspeedDial   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 1500, true);
            airspeedNeedle = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 1501, true);
            tachDial       = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 5516, true);
            tachNeedle     = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 5523, true);
            clockDial      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 2521, true);
            egtDial        = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 2545, true);
            egtNeedle      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 2546, true);
            fuelDial       = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 2547, true);
            vacDial        = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 7504, true);
            vacNeedle      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 7506, true);
            whiskeyTape    = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna172, 8505, false);
            FreeLibrary(hCessna172);
        }

        if (HMODULE hCessna = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "Cessna.dll")) {
            altimeterDial      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  1530, true);
            altimeterDialNight = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna, 41530, true);
            altNeedle100       = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  1531, true);
            altNeedle1k        = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  1532, true);
            altNeedle10k       = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  1533, true);
            hdgBezel           = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  4500, true);
            hdgBezelNight      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna, 44500, true);
            hdgCompass         = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  4501, true);
            hdgBug             = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  4502, true);
            hdgBugIcon         = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  4504, true);
            turnDial           = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  5537, true);
            turnDialNight      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna, 45537, true);
            turnPlane          = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  5540, true);
            vsiDial            = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  5546, true);
            vsiDialNight       = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna, 45546, true);
            vsiNeedle          = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  5547, true);
            flapsBg            = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  2527, false);
            vor1Dial           = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7518, true);
            vor1Card           = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7527, true);
            vor1Needle         = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7519, true);
            adfDial            = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7511, true);
            adfCard            = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7517, true);
            adfNeedle          = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7515, true);
            annunciatorBg      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  7542, false);
            omiLightsBg        = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna,  6521, false);
            FreeLibrary(hCessna);
        }

        if (HMODULE hCessna182 = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "Cessna182s.dll")) {
            vor2Dial   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna182, 7530, true);
            vor2Card   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna182, 7539, true);
            vor2Needle = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna182, 7532, true);
            oilDial    = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna182, 6547, true);
            oilNeedle  = fsx_gauge_detail::load_pe_bitmap_srv(dev, hCessna182, 6549, true);
            FreeLibrary(hCessna182);
        }

        if (HMODULE hWAlpha = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "CessnaWAlpha.dll")) {
            attitudeBezel = fsx_gauge_detail::load_pe_bitmap_srv(dev, hWAlpha, 2500, true);
            attitudeCard  = fsx_gauge_detail::load_pe_bitmap_srv(dev, hWAlpha, 2504, false);
            attitudePlane = fsx_gauge_detail::load_pe_bitmap_srv(dev, hWAlpha, 2513, true);
            FreeLibrary(hWAlpha);
        }

        if (HMODULE hBell = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "Bell_206B.dll")) {
            bellAttBezel   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBell, 2500, true);
            bellAttCard    = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBell, 2504, false);
            bellAttOverlay = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBell, 2502, true);
            FreeLibrary(hBell);
        }

        if (HMODULE hBk = fsx_gauge_detail::load_gauge_datafile(fsxRoot, "Bendix_King_Radio.dll")) {
            bkAudio   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11538, false);
            bkNavCom1 = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11500, false);
            bkNavCom2 = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11504, false);
            bkAdf     = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11518, false);
            bkDme     = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11523, false);
            bkXpndr   = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11526, false);
            bkAp      = fsx_gauge_detail::load_pe_bitmap_srv(dev, hBk, 11531, false);
            FreeLibrary(hBk);
        }
    }

    void release() {
        loaded = false;
        airspeedDial.release(); airspeedNeedle.release();
        attitudeBezel.release(); attitudeCard.release(); attitudePlane.release();
        bellAttBezel.release(); bellAttCard.release(); bellAttOverlay.release(); whiskeyTape.release();
        altimeterDial.release(); altimeterDialNight.release();
        altNeedle100.release(); altNeedle1k.release(); altNeedle10k.release();
        turnDial.release(); turnDialNight.release(); turnPlane.release();
        hdgBezel.release(); hdgBezelNight.release(); hdgCompass.release(); hdgBug.release(); hdgBugIcon.release();
        vsiDial.release(); vsiDialNight.release(); vsiNeedle.release();
        tachDial.release(); tachNeedle.release(); flapsBg.release();
        vor1Dial.release(); vor1Card.release(); vor1Needle.release();
        vor2Dial.release(); vor2Card.release(); vor2Needle.release();
        adfDial.release(); adfCard.release(); adfNeedle.release();
        fuelDial.release(); egtDial.release(); egtNeedle.release();
        clockDial.release(); vacDial.release(); vacNeedle.release();
        oilDial.release(); oilNeedle.release();
        annunciatorBg.release(); omiLightsBg.release();
        bkAudio.release(); bkNavCom1.release(); bkNavCom2.release();
        bkAdf.release(); bkDme.release(); bkXpndr.release(); bkAp.release();
    }
};
