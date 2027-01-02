// Clean-room FSX Resample Photoreal Imagery BGL parser, QMID indexer,
// and TRQ1 tile decoders:
//   - compType == 10: PTC+MSHM (RLGR + 4x4 Integer PCT + YCoCg; q0==0 uses mh[0x40]=8)
//   - compType == 1:  DS\0\1 (LZ1 bitstream + 256x256 ARGB1555)
//   - compType == 3:  DS\0\1 (LZ1 bitstream + delta-ARGB1555 with 0x80 literal escape)
//   - Trailing water/blend masks (trq[11]): 1 (DS raw 8-bit), 3 (DS delta-u16), 6 (bitpack8), 7 (DS+bitpack8)
//
// Parses FSX 0x0201 imagery BGLs containing:
//   - Section 0x6E: TRQ1 quadtree imagery index
//   - Sections 0x8C..0x97: 12 monthly daytime imagery tiles (20-byte QMID sub-records)
//   - Section 0x98: Night (_LM) imagery tiles
//
// Verified pixel-exact against Las Vegas (KLAS), Rio, St. Maarten (TNCM),
// Edwards AFB (KEDW), Istanbul, Reno, Berlin, and Longleat.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

namespace openfsx::terrain {

struct PhotorealTileEntry {
    uint64_t qmid       = 0;
    int32_t  level      = 0;
    uint32_t u          = 0;
    uint32_t v          = 0;
    double   lat0       = 0.0; // South
    double   lat1       = 0.0; // North
    double   lon0       = 0.0; // West
    double   lon1       = 0.0; // East
    uint32_t fileOffset = 0;
    uint32_t dataSize   = 0;
    uint16_t monthBits  = 0;   // Bit (m-1) set for months 1..12 where this record applies
    bool     isNight    = false;
    uint16_t width      = 256;
    uint16_t height     = 256;
    uint8_t  compType   = 0;
    uint32_t bglIndex   = 0;
};

struct PhotorealBglInfo {
    std::string path;
    double minLat =  90.0, maxLat = -90.0;
    double minLon = 180.0, maxLon = -180.0;
    uint32_t dayTileCount   = 0;
    uint32_t nightTileCount = 0;
};

namespace detail {

inline uint16_t pr_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
inline uint32_t pr_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0])
         | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16)
         | (static_cast<uint32_t>(p[3]) << 24);
}
inline uint64_t pr_le64(const uint8_t* p) {
    return static_cast<uint64_t>(pr_le32(p))
         | (static_cast<uint64_t>(pr_le32(p + 4)) << 32);
}

inline int highest_bit_pos(uint64_t v) {
    int p = -1;
    while (v != 0) { v >>= 1; ++p; }
    return p;
}

inline int img_rlgr_decode(const uint8_t* src, int srcLen, int32_t* dst, int maxOut, int param6) {
    if (srcLen <= 0 || maxOut <= 0) return 0;
    int v = param6 + 1;
    int u8 = 0, u5 = 0;
    if (v < 3) { u8 = 1; u5 = 2; }
    else { while (v > 1) { v >>= 1; ++u5; } }
    int p1_2 = u8, p1_3 = u8 * 8, p1_4 = u5, p1_5 = u5 * 8;
    int pos = 0, bitcnt = 0;
    uint32_t bitbuf = 0;

    auto get_bit = [&]() -> int {
        if (bitcnt == 0) {
            if (pos >= srcLen) return -1;
            bitbuf = src[pos++];
            bitcnt = 8;
        }
        --bitcnt;
        int b = static_cast<int>((bitbuf >> bitcnt) & 1u);
        bitbuf &= (1u << bitcnt) - 1u;
        return b;
    };
    auto get_bits = [&](int n) -> int32_t {
        uint32_t val = 0, acc = 0;
        if (n >= 8) {
            int cnt = n >> 3;
            n -= cnt * 8;
            while (cnt-- > 0) {
                if (pos < srcLen) {
                    uint32_t b = src[pos++];
                    uint32_t prev = bitbuf;
                    bitbuf = b & ((1u << bitcnt) - 1u);
                    val = (prev << (8 - bitcnt)) | (b >> bitcnt);
                } else {
                    val = 0xffffffffu;
                }
                val = (acc << 8) | val;
                acc = val;
            }
        }
        if (n > 0) {
            if (bitcnt < n) {
                if (pos >= srcLen) return -1;
                bitbuf = (bitbuf << 8) | src[pos++];
                bitcnt += 8;
            }
            bitcnt -= n;
            uint32_t prev = bitbuf;
            bitbuf = prev & ((1u << bitcnt) - 1u);
            val = (val << n) | (prev >> bitcnt);
        }
        return static_cast<int32_t>(val);
    };
    auto read_unary_ones = [&]() -> int {
        int cnt = 0;
        while (get_bit() == 1) ++cnt;
        return cnt;
    };

    int outIdx = 0;
    while (outIdx < maxOut) {
        if (pos >= srcLen && bitcnt == 0) break;
        if (p1_2 == 0) {
            p1_4 = p1_5 >> 3;
            int ones = read_unary_ones();
            int32_t rem = (p1_4 > 0) ? get_bits(p1_4) : 0;
            uint32_t uval = static_cast<uint32_t>((ones << p1_4) + rem);
            if (ones != 1) {
                if (ones == 0) { p1_5 -= 2; if (p1_5 < 0) p1_5 = 0; }
                else { p1_5 += ones; if (p1_5 > 0x78) p1_5 = 0x78; }
            }
            int32_t mag = static_cast<int32_t>((uval + 1u) >> 1);
            if (mag == 0) { p1_3 += 3; if (p1_3 > 0x78) p1_3 = 0x78; }
            else { p1_3 -= 3; if (p1_3 < 0) p1_3 = 0; }
            p1_2 = p1_3 >> 3;
            if (uval & 1u) mag = -mag;
            dst[outIdx++] = mag;
        } else {
            int runMax = 1 << p1_2;
            if (get_bit() == 0) {
                for (int i = 0; i < runMax && outIdx < maxOut; ++i) dst[outIdx++] = 0;
                if (outIdx >= maxOut) break;
                p1_3 += 4; if (p1_3 > 0x78) p1_3 = 0x78;
                p1_2 = p1_3 >> 3;
                continue;
            }
            int32_t zrun = get_bits(p1_2);
            int sign = get_bit();
            p1_4 = p1_5 >> 3;
            int ones = read_unary_ones();
            int32_t rem = (p1_4 > 0) ? get_bits(p1_4) : 0;
            int32_t mag = (ones << p1_4) + rem;
            if (ones != 1) {
                if (ones == 0) { p1_5 -= 2; if (p1_5 < 0) p1_5 = 0; }
                else { p1_5 += ones; if (p1_5 > 0x78) p1_5 = 0x78; }
            }
            while (zrun > 0) {
                if (outIdx >= maxOut) return pos;
                dst[outIdx++] = 0;
                --zrun;
            }
            if (outIdx >= maxOut) break;
            dst[outIdx++] = (sign == 0) ? (mag + 1) : -(mag + 1);
            p1_3 -= 6; if (p1_3 < 0) p1_3 = 0;
            p1_2 = p1_3 >> 3;
        }
    }
    return pos;
}

inline void img_inv_pct4x4_s1(int32_t a[16]) {
    int32_t t;
    t = a[1]; a[1] = a[2]; a[2] = t;
    t = a[4]; a[4] = a[8]; a[8] = t;
    t = a[7]; a[7] = a[11]; a[11] = t;
    t = a[5]; a[5] = a[10]; a[10] = t;
    t = a[6]; a[6] = a[9]; a[9] = t;
    t = a[13]; a[13] = a[14]; a[14] = t;

    a[4] -= a[5]; a[0] += a[1];
    int32_t t1 = (a[0] - a[4]) >> 1;
    int32_t t2 = t1 - a[1]; t1 -= a[5];
    a[5] = t2; a[1] = a[4] + t2; a[4] = t1; a[0] -= t1;

    t2 = ((a[6] + 1) >> 1) + a[7]; t1 = a[2] - ((a[3] + 1) >> 1);
    a[2] = a[6] - ((t2 * 5 + 2) >> 2);
    int32_t t3 = ((t1 * 5 + 2) >> 2) + a[3];
    a[7] = t3; a[3] = (a[7] >> 1) + ((a[2] + 1) >> 1) + t2;
    a[6] = (t1 - ((t3 + 1) >> 1)) - (a[2] >> 1); a[7] -= a[3]; a[2] += a[6];

    t2 = ((a[9] + 1) >> 1) + a[13]; t1 = a[8] - ((a[12] + 1) >> 1);
    a[8] = a[9] - ((t2 * 5 + 2) >> 2);
    t3 = ((t1 * 5 + 2) >> 2) + a[12];
    a[13] = t3; a[12] = (a[13] >> 1) + ((a[8] + 1) >> 1) + t2;
    a[9] = (t1 - ((t3 + 1) >> 1)) - (a[8] >> 1); a[13] -= a[12]; a[8] += a[9];

    int32_t v1 = a[15]; t2 = (a[10] - v1) >> 1; a[15] += t2;
    t2 -= (a[11] + a[14]); a[11] -= ((a[11] + a[14]) >> 1); a[14] = t2;
    t2 -= (a[10] - v1); a[10] = t2;
    a[14] -= (t2 >> 1); a[11] += (a[14] >> 1); a[14] -= a[11];
    a[15] -= (a[10] >> 1); a[10] += a[15];

    auto bf = [&](int i0, int i1, int i2, int i3) {
        a[i2] -= a[i3]; a[i0] += a[i1];
        int32_t x1 = (a[i0] - a[i2]) >> 1;
        int32_t x2 = x1 - a[i1]; x1 -= a[i3];
        a[i3] = x2; a[i1] = a[i2] + x2; a[i2] = x1; a[i0] -= x1;
    };
    bf(0, 3, 12, 15); bf(1, 2, 13, 14); bf(4, 7, 8, 11); bf(5, 6, 9, 10);
}

inline void img_inv_pct4x4_s2(int32_t a[16]) {
    auto fwd = [&](int i0, int i1, int i2, int i3) {
        a[i0] += a[i2]; a[i1] -= a[i3];
        int32_t t1 = (a[i0] - a[i1]) >> 1; int32_t t2 = t1 - a[i2];
        a[i2] = a[i1] + t2; t1 -= a[i3]; a[i1] = t1; a[i0] -= t1; a[i3] = t2;
    };
    fwd(0, 3, 12, 15); fwd(1, 2, 13, 14); fwd(4, 7, 8, 11); fwd(5, 6, 9, 10);
    for (int i = 0; i < 4; ++i) {
        a[12 + i] -= (a[8 + i] + 1) >> 1; a[8 + i] -= (a[12 + i] * 3 + 2) >> 2;
        a[12 + i] += (a[8 + i] + 1) >> 1; a[8 + i] >>= 1;
    }
    for (int i = 0; i < 16; i += 4) {
        a[i + 3] -= (a[i + 2] + 1) >> 1; a[i + 2] -= (a[i + 3] * 3 + 2) >> 2;
        a[i + 3] += (a[i + 2] + 1) >> 1; a[i + 2] >>= 1;
    }
    auto rev = [&](int i0, int i1, int i2, int i3) {
        a[i2] -= a[i3]; a[i0] += a[i1];
        int32_t t1 = (a[i0] - a[i2]) >> 1; int32_t t2 = t1 - a[i1]; t1 -= a[i3];
        a[i3] = t2; a[i1] = a[i2] + t2; a[i2] = t1; a[i0] -= t1;
    };
    rev(0, 3, 12, 15); rev(1, 2, 13, 14); rev(4, 7, 8, 11); rev(5, 6, 9, 10);
}

inline void img_overlap4(int32_t& v0, int32_t& v1, int32_t& v2, int32_t& v3) {
    int32_t o3 = v3, o2 = v2;
    v3 = v0 - o3; v0 -= (v0 - o3) >> 1;
    v2 = v1 - o2; v1 -= (v1 - o2) >> 1;
    v3 -= (v2 + 1) >> 1; v2 -= (v3 * 3 + 2) >> 2; v3 += (v2 + 1) >> 1; v2 >>= 1;
    v1 += v2 >> 1; v2 = v1 - v2;
    v0 += v3 >> 1; v3 = v0 - v3;
}

inline void img_reorder_strip(const int32_t* src, int32_t* out) {
    static const uint8_t kTbl1154[16] = {
        0x00,0x04,0x44,0x40, 0x80,0xc0,0xc4,0x84, 0x88,0xc8,0xcc,0x8c, 0x4c,0x48,0x08,0x0c
    };
    static const uint8_t kTbl1164[16] = {
        0x04,0x44,0x40,0x80, 0x84,0x48,0x08,0x0c, 0x4c,0x88,0xc4,0xc0, 0xc8,0xcc,0x8c,0x00
    };
    const int w = 256;
    const int iv = w >> 4;
    int idx8 = 0;
    for (int i = 0; i < w; i += 16) out[i] = src[idx8++];
    const int32_t* p8 = src + w;
    const int32_t* p5 = src + w * 4;
    const int32_t* p4 = src + w * 8;
    const int32_t* p7 = src + w * 13;

    for (int off18 = 0; off18 < w; off18 += 16) {
        int pi2 = idx8++;
        for (int lc = 0; lc < 15; lc += 5) {
            for (int k = 0; k < 5; ++k) {
                uint8_t b = kTbl1164[lc + k];
                out[(b & 0xf) + (b >> 4) * w + off18] = src[pi2];
                pi2 += iv;
            }
            pi2 += iv;
        }
        for (int lc = 0; lc < 16; lc += 4) {
            auto put15 = [&](uint8_t b, int s8, int s5, int s4, int s7) {
                int32_t* o = out + 1 + (b & 0xf) + (b >> 4) * w + off18;
                o[0]         = p8[s8];     o[1]         = p5[s5];     o[2]         = p4[s4];
                o[w - 1]     = p8[s8 + 1]; o[w]         = p8[s8 + 2]; o[w + 1]     = p5[s5 + 1]; o[w + 2]     = p4[s4 + 1];
                o[2 * w - 1] = p5[s5 + 2]; o[2 * w]     = p5[s5 + 3]; o[2 * w + 1] = p4[s4 + 2]; o[2 * w + 2] = p7[s7];
                o[3 * w - 1] = p4[s4 + 3]; o[3 * w]     = p4[s4 + 4]; o[3 * w + 1] = p7[s7 + 1]; o[3 * w + 2] = p7[s7 + 2];
            };
            put15(kTbl1154[lc],     0,  0,  0, 0);
            put15(kTbl1154[lc + 1], 3,  4,  5, 3);
            put15(kTbl1154[lc + 2], 6,  8, 10, 6);
            put15(kTbl1154[lc + 3], 9, 12, 15, 9);
            p8 += 12; p5 += 16; p4 += 20; p7 += 12;
        }
    }
}

struct ImgChSlice {
    int            nCoeff = 0;
    const uint8_t* ptr    = nullptr;
    int            len    = 0;
};

struct LsbBitReaderPr {
    const uint8_t* data;
    size_t         size;
    size_t         pos = 0;
    int            cnt = 8;

    uint32_t read_bit() {
        if (pos >= size) return 0;
        uint32_t v = (static_cast<uint32_t>(data[pos]) >> (8 - cnt)) & 1u;
        if (--cnt == 0) { ++pos; cnt = 8; }
        return v;
    }

    uint32_t read_bits(int n) {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) v |= read_bit() << i;
        return v;
    }
};

// Decompress an FSX TRQ1 "DS\0\1" LZ1 bitstream into outLen bytes.
inline bool decompress_ds_lz1_pr(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, size_t outLen) {
    if (!src || srcLen < 5 || src[0] != 'D' || src[1] != 'S') return false;
    out.clear();
    out.reserve(outLen);
    LsbBitReaderPr br{src + 4, srcLen - 4};
    while (out.size() < outLen && br.pos < br.size) {
        uint32_t flag = br.read_bits(2);
        if (flag == 1) {
            out.push_back(static_cast<uint8_t>(br.read_bits(7) | 0x80u));
        } else if (flag == 2) {
            out.push_back(static_cast<uint8_t>(br.read_bits(7)));
        } else {
            uint32_t dist = 0;
            if (flag == 0) {
                dist = br.read_bits(6);
            } else {
                if (br.read_bit() == 0) dist = br.read_bits(8) + 0x40u;
                else                    dist = br.read_bits(12) + 0x140u;
            }
            if (dist == 0x113fu) continue;
            int zeros = 0;
            while (br.read_bit() == 0) {
                if (++zeros > 15) return out.size() == outLen;
            }
            uint32_t length = (zeros == 0) ? 2u : (br.read_bits(zeros) + 1u + (1u << zeros));
            if (dist == 0 || dist > out.size()) return false;
            for (uint32_t i = 0; i < length && out.size() < outLen; ++i) {
                out.push_back(out[out.size() - dist]);
            }
        }
    }
    return out.size() == outLen;
}

// Decode a 256x256 FSX TRQ1 compType==1 ("DS\0\1" LZ1 + ARGB1555) aerial imagery record into RGBA8.
inline bool decode_trq1_ds_rgba(const uint8_t* trq, size_t trqLen, uint8_t* outRgba) {
    if (!trq || !outRgba || trqLen < 45) return false;
    const uint32_t imgSz = pr_le32(trq + 32);
    if (imgSz < 5 || 40u + static_cast<size_t>(imgSz) > trqLen) return false;
    const uint8_t* ds = trq + 40;
    if (ds[0] != 'D' || ds[1] != 'S' || ds[2] != 0 || ds[3] != 1) return false;

    const uint16_t w = pr_le16(trq + 24);
    const uint16_t h = pr_le16(trq + 28);
    if (w != 256 || h != 256) return false;

    constexpr size_t kPixCount = 256u * 256u;
    std::vector<uint8_t> raw;
    if (!decompress_ds_lz1_pr(ds, imgSz, raw, kPixCount * 2u)) return false;

    for (size_t i = 0; i < kPixCount; ++i) {
        const uint16_t v = static_cast<uint16_t>(raw[i * 2u] | (raw[i * 2u + 1u] << 8));
        outRgba[i * 4u + 0u] = static_cast<uint8_t>(((v >> 10) & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 1u] = static_cast<uint8_t>(((v >> 5)  & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 2u] = static_cast<uint8_t>((v & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 3u] = 255u;
    }
    return true;
}

// Decode a 256x256 FSX TRQ1 compType==3 ("DS\0\1" LZ1 + delta-ARGB1555) aerial imagery record into RGBA8.
inline bool decode_trq1_ds_delta_rgba(const uint8_t* trq, size_t trqLen, uint8_t* outRgba) {
    if (!trq || !outRgba || trqLen < 49) return false;
    const uint32_t imgSz = pr_le32(trq + 32);
    if (imgSz < 9 || 40u + static_cast<size_t>(imgSz) > trqLen) return false;
    const uint16_t pLen = pr_le16(trq + 40);
    const uint8_t* ds   = trq + 44;
    if (ds[0] != 'D' || ds[1] != 'S' || ds[2] != 0 || ds[3] != 1) return false;

    const uint16_t w = pr_le16(trq + 24);
    const uint16_t h = pr_le16(trq + 28);
    if (w != 256 || h != 256) return false;

    constexpr size_t kPixCount = 256u * 256u;
    const size_t expectedLen = kPixCount + static_cast<size_t>(pLen);
    std::vector<uint8_t> raw;
    if (!decompress_ds_lz1_pr(ds, static_cast<size_t>(imgSz) - 4u, raw, expectedLen)) return false;
    if (raw.size() < 2u) return false;

    uint16_t cur = static_cast<uint16_t>(raw[0] | (raw[1] << 8));
    size_t pos = 2u;
    for (size_t i = 0; i < kPixCount; ++i) {
        if (i > 0u) {
            if (pos >= raw.size()) return false;
            const uint8_t b = raw[pos++];
            if (b == 0x80u) {
                if (pos + 2u > raw.size()) return false;
                cur = static_cast<uint16_t>(raw[pos] | (raw[pos + 1u] << 8));
                pos += 2u;
            } else {
                const int8_t db = static_cast<int8_t>(b);
                cur = static_cast<uint16_t>(static_cast<int32_t>(cur) + static_cast<int32_t>(db));
            }
        }
        outRgba[i * 4u + 0u] = static_cast<uint8_t>(((cur >> 10) & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 1u] = static_cast<uint8_t>(((cur >> 5)  & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 2u] = static_cast<uint8_t>((cur & 0x1fu) * 255u / 31u);
        outRgba[i * 4u + 3u] = 255u;
    }
    return true;
}

struct BitpackReaderPr {
    const uint8_t* data;
    size_t         size;
    size_t         pos = 0;
    int            cnt = 8;

    uint32_t read_bits(int n) {
        if (n <= 0 || pos >= size) return 0;
        uint32_t b = static_cast<uint32_t>(data[pos]) >> (8 - cnt);
        if (n < cnt) {
            cnt -= n;
            return b & ((1u << n) - 1u);
        }
        uint32_t v = b;
        int shift = cnt;
        ++pos;
        cnt = 8;
        int rem = n - shift;
        while (rem > 0) {
            if (pos >= size) return v;
            uint32_t nb = static_cast<uint32_t>(data[pos]) >> (8 - cnt);
            if (rem < 8) {
                v |= (nb & ((1u << rem) - 1u)) << shift;
                cnt -= rem;
                break;
            }
            v |= nb << shift;
            shift += 8;
            ++pos;
            cnt = 8;
            rem -= 8;
        }
        return v;
    }
};

inline void decode_bitpack8_rec_pr(BitpackReaderPr& br, uint8_t* out, int stride,
                                   int x0, int y0, int w, int h,
                                   int32_t pbase, uint32_t pnbits, uint32_t shift, uint32_t maxbits) {
    const uint32_t vb = (pnbits < 8u) ? pnbits : 8u;
    const uint32_t val = br.read_bits(static_cast<int>(vb));
    const uint32_t c7 = (pnbits < 9u) ? 0u : (pnbits - 8u);
    const int32_t cur = static_cast<int32_t>((val << ((c7 + shift) & 31u)) + static_cast<uint32_t>(pbase));
    const uint32_t c_nbits = br.read_bits(4);
    if (c_nbits == 0u) {
        const uint8_t fill = static_cast<uint8_t>(cur & 0xff);
        for (int yy = y0; yy < y0 + h; ++yy) {
            memset(out + yy * stride + x0, fill, static_cast<size_t>(w));
        }
        return;
    }
    if (w > 7 && h > 7) {
        const int cw = w >> 2;
        const int ch = h >> 2;
        for (int r = 0; r < 4; ++r) {
            const int rh = (r == 3) ? (h - ch * 3) : ch;
            for (int c = 0; c < 4; ++c) {
                const int rw = (c == 3) ? (w - cw * 3) : cw;
                decode_bitpack8_rec_pr(br, out, stride, x0 + c * cw, y0 + r * ch, rw, rh,
                                       cur, c_nbits, shift, maxbits);
            }
        }
    } else {
        const uint32_t lb = (c_nbits < maxbits) ? c_nbits : maxbits;
        for (int yy = y0; yy < y0 + h; ++yy) {
            for (int xx = x0; xx < x0 + w; ++xx) {
                const uint32_t d = br.read_bits(static_cast<int>(lb));
                out[yy * stride + xx] = static_cast<uint8_t>(((d << (shift & 31u)) + static_cast<uint32_t>(cur)) & 0xffu);
            }
        }
    }
}

inline bool decode_bitpack8_pr(const uint8_t* src, size_t srcLen, uint8_t* out256x256) {
    if (!src || !out256x256 || srcLen < 4u) return false;
    BitpackReaderPr br{src, srcLen};
    const uint32_t nbytes  = br.read_bits(8);
    const uint32_t shift   = br.read_bits(8);
    const uint32_t baseRaw = br.read_bits(static_cast<int>(nbytes * 8u));
    int32_t base = static_cast<int32_t>(baseRaw);
    if (nbytes > 0u && nbytes < 4u) {
        const uint32_t sbit = (4u - nbytes) * 8u;
        base = static_cast<int32_t>(baseRaw << sbit) >> sbit;
    }
    const uint32_t nbits   = br.read_bits(4);
    uint32_t maxbits = br.read_bits(4);
    if (maxbits == 0u) maxbits = 16u;

    constexpr int kDim = 256;
    const int cw = kDim >> 2;
    const int ch = kDim >> 2;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            decode_bitpack8_rec_pr(br, out256x256, kDim, c * cw, r * ch, cw, ch, base, nbits, shift, maxbits);
        }
    }
    return true;
}

// Decode the optional embedded FSX TRQ1 trailing water/blend mask (trq[11] = 1, 3, 6, 7)
// into 256x256 8-bit alpha values (0 = transparent/show underlying landclass/water, 255 = opaque photo).
inline bool decode_trq1_trailing_mask(const uint8_t* trq, size_t trqLen, uint8_t* outMask256x256) {
    if (!trq || !outMask256x256 || trqLen < 44u || memcmp(trq, "TRQ1", 4) != 0) return false;
    const uint8_t  mct    = trq[11];
    const uint32_t imgSz  = pr_le32(trq + 32);
    const uint32_t maskSz = pr_le32(trq + 36);
    if (mct == 0u || maskSz == 0u) return false;
    const size_t maskOff = 40u + static_cast<size_t>(imgSz);
    if (maskOff + static_cast<size_t>(maskSz) > trqLen) return false;
    const uint8_t* msk = trq + maskOff;
    constexpr size_t kPixCount = 256u * 256u;

    if (mct == 1u) {
        std::vector<uint8_t> raw;
        if (!decompress_ds_lz1_pr(msk, maskSz, raw, kPixCount)) return false;
        memcpy(outMask256x256, raw.data(), kPixCount);
        return true;
    }
    if (mct == 3u) {
        if (maskSz < 9u) return false;
        const uint32_t plen = pr_le32(msk);
        if (plen < 2u || plen > 262144u) return false;
        std::vector<uint8_t> raw;
        if (!decompress_ds_lz1_pr(msk + 4u, static_cast<size_t>(maskSz) - 4u, raw, plen)) return false;
        uint16_t cur = static_cast<uint16_t>(raw[0] | (raw[1] << 8));
        size_t pos = 2u;
        for (size_t k = 0; k < (kPixCount / 2u); ++k) {
            if (k > 0u) {
                if (pos >= raw.size()) return false;
                const uint8_t b = raw[pos++];
                if (b == 0x80u) {
                    if (pos + 2u > raw.size()) return false;
                    cur = static_cast<uint16_t>(raw[pos] | (raw[pos + 1u] << 8));
                    pos += 2u;
                } else {
                    const int8_t db = static_cast<int8_t>(b);
                    cur = static_cast<uint16_t>(static_cast<int32_t>(cur) + static_cast<int32_t>(db));
                }
            }
            outMask256x256[k * 2u]      = static_cast<uint8_t>(cur & 0xffu);
            outMask256x256[k * 2u + 1u] = static_cast<uint8_t>((cur >> 8) & 0xffu);
        }
        return true;
    }
    if (mct == 6u) {
        return decode_bitpack8_pr(msk, maskSz, outMask256x256);
    }
    if (mct == 7u) {
        if (maskSz < 9u) return false;
        const uint32_t plen = pr_le32(msk);
        if (plen < 4u || plen > 262144u) return false;
        std::vector<uint8_t> raw;
        if (!decompress_ds_lz1_pr(msk + 4u, static_cast<size_t>(maskSz) - 4u, raw, plen)) return false;
        return decode_bitpack8_pr(raw.data(), raw.size(), outMask256x256);
    }
    return false;
}

// Decode a full 256x256 FSX TRQ1 aerial imagery record (compType 10 PTC+MSHM, 1 DS\0\1, or 3 delta-DS\0\1) into RGBA8.
inline bool decode_trq1_imagery_rgba(const uint8_t* trq, size_t trqLen, uint8_t* outRgba) {
    if (!trq || !outRgba || trqLen < 45) return false;
    if (memcmp(trq, "TRQ1", 4) != 0) return false;
    const uint8_t compType = trq[10];
    if (compType == 1) return decode_trq1_ds_rgba(trq, trqLen, outRgba);
    if (compType == 3) return decode_trq1_ds_delta_rgba(trq, trqLen, outRgba);
    if (compType != 10 || trqLen < 96) return false; // PTC+MSHM imagery (compType==10)

    const uint32_t hdrSz = pr_le32(trq + 4);
    const size_t ptcPos = static_cast<size_t>(hdrSz) + 4;
    if (ptcPos + 44 > trqLen || memcmp(trq + ptcPos, "PTC\0", 4) != 0) return false;
    const uint32_t mshmRel = pr_le32(trq + ptcPos + 0x1c);
    const size_t mshmPos = ptcPos + mshmRel;
    if (mshmPos + 0x80 > trqLen || memcmp(trq + mshmPos, "PTC+MSHM", 8) != 0) return false;

    const uint8_t* buf = trq + mshmPos;
    const size_t   len = trqLen - mshmPos;
    const uint32_t nstrips = pr_le32(buf + 0x14);
    if (nstrips != 1) return false;

    const uint32_t stripH = pr_le32(buf + 0x34);
    const int32_t  q0     = static_cast<int32_t>(pr_le32(buf + 0x44));
    const uint32_t h      = pr_le32(buf + 0x4c);
    const uint32_t w      = pr_le32(buf + 0x50);
    const uint16_t f5a    = pr_le16(buf + 0x5e);
    const uint16_t nChan  = pr_le16(buf + 0x60);
    if (stripH != 16 || w != 256 || h != 256 || (nChan != 3 && nChan != 4)) return false;

    size_t metaOff = 0x78;
    if (metaOff + 5 <= len && memcmp(buf + metaOff, "\xffMETA", 5) == 0) metaOff += 5;
    if (metaOff + 64 > len) return false;
    uint32_t stripSizes[16] = {};
    for (int i = 0; i < 16; ++i) stripSizes[i] = pr_le32(buf + metaOff + i * 4);
    size_t curOff = metaOff + 64;

    ImgChSlice chSlices[3][16] = {};
    for (int si = 0; si < 16; ++si) {
        if (curOff + stripSizes[si] > len) return false;
        const uint8_t* s = buf + curOff;
        const size_t slen = stripSizes[si];
        curOff += slen;

        size_t p = 0;
        for (int ch = 0; ch < 3; ++ch) {
            if (p >= slen) break;
            const size_t start = p;
            int nc = 0;
            if ((s[p] & 1u) == 0) {
                nc = static_cast<int>(s[p]) * 4;
                p += 1;
            } else {
                if (p + 2 > slen) break;
                nc = static_cast<int>(pr_le16(s + p) & 0xfffeu) * 4;
                p += 2;
            }
            if (nc == 0) continue;
            if (p + 2 > slen) break;
            const uint16_t blen = pr_le16(s + p);
            p += 2;
            size_t end = start + static_cast<size_t>(blen);
            if (end > slen) end = slen;
            if (end >= p) {
                chSlices[ch][si].nCoeff = nc;
                chSlices[ch][si].ptr    = s + p;
                chSlices[ch][si].len    = static_cast<int>(end - p);
            }
            p = end;
        }
    }

    const uint16_t f40    = pr_le16(buf + 0x40);
    const int32_t  qEff   = (q0 != 0) ? q0 : ((f40 != 0) ? static_cast<int32_t>(f40) : 8);
    int32_t p6_dc = 0x4e20000 >> ((0x18u - f5a) & 0x1fu);
    int32_t p6_ac = 0x5f0000  >> ((0x18u - f5a) & 0x1fu);
    if (q0 != 0) {
        int32_t div = (q0 >> 3) + 1;
        p6_dc = p6_dc / div + 1;
        p6_ac = p6_ac / div + 1;
    }

    std::vector<int32_t> planes[3];
    std::vector<int32_t> ring(32 * 256, 0);
    std::vector<int32_t> dst(4096, 0);
    auto rowPtr = [&](int r) -> int32_t* { return &ring[(r & 31) * 256]; };

    auto do_pct_s1 = [&](int r0, int r1, int r2, int r3, int c, int stride) {
        int32_t* p[4] = { rowPtr(r0), rowPtr(r1), rowPtr(r2), rowPtr(r3) };
        int32_t a[16];
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) a[r * 4 + k] = p[r][c + k * stride];
        img_inv_pct4x4_s1(a);
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) p[r][c + k * stride] = a[r * 4 + k];
    };
    auto do_pct_s2 = [&](int r0, int r1, int r2, int r3, int c, int stride) {
        int32_t* p[4] = { rowPtr(r0), rowPtr(r1), rowPtr(r2), rowPtr(r3) };
        int32_t a[16];
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) a[r * 4 + k] = p[r][c + k * stride];
        img_inv_pct4x4_s2(a);
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) p[r][c + k * stride] = a[r * 4 + k];
    };
    auto do_top = [&](int baseRow) {
        do_pct_s1(baseRow, baseRow + 4, baseRow + 8, baseRow + 12, 0, 4);
        for (int c = 16; c < 256; c += 16) {
            do_pct_s1(baseRow, baseRow + 4, baseRow + 8, baseRow + 12, c, 4);
            int32_t* p0 = rowPtr(baseRow); int32_t* p1 = rowPtr(baseRow + 4);
            img_overlap4(p0[c - 8], p0[c - 4], p0[c], p0[c + 4]);
            img_overlap4(p1[c - 8], p1[c - 4], p1[c], p1[c + 4]);
        }
        do_pct_s1(baseRow, baseRow + 1, baseRow + 2, baseRow + 3, 0, 1);
        for (int c = 4; c < 256; c += 4) {
            do_pct_s1(baseRow, baseRow + 1, baseRow + 2, baseRow + 3, c, 1);
            int32_t* p0 = rowPtr(baseRow); int32_t* p1 = rowPtr(baseRow + 1);
            img_overlap4(p0[c - 2], p0[c - 1], p0[c], p0[c + 1]);
            img_overlap4(p1[c - 2], p1[c - 1], p1[c], p1[c + 1]);
        }
    };
    auto do_vert16 = [&](int prevBase, int curBase, bool isLast) {
        int rp0 = prevBase + 8, rp1 = prevBase + 12, rc0 = curBase, rc1 = curBase + 4, rc2 = curBase + 8, rc3 = curBase + 12;
        do_pct_s1(rc0, rc1, rc2, rc3, 0, 4);
        img_overlap4(rowPtr(rp0)[0], rowPtr(rp1)[0], rowPtr(rc0)[0], rowPtr(rc1)[0]);
        img_overlap4(rowPtr(rp0)[4], rowPtr(rp1)[4], rowPtr(rc0)[4], rowPtr(rc1)[4]);
        for (int c = 16; c < 256; c += 16) {
            do_pct_s1(rc0, rc1, rc2, rc3, c, 4);
            do_pct_s2(rp0, rp1, rc0, rc1, c - 8, 4);
            if (!isLast) {
                int32_t* p2 = rowPtr(rc2); int32_t* p3 = rowPtr(rc3);
                img_overlap4(p2[c - 8], p2[c - 4], p2[c], p2[c + 4]);
                img_overlap4(p3[c - 8], p3[c - 4], p3[c], p3[c + 4]);
            }
        }
        img_overlap4(rowPtr(rp0)[248], rowPtr(rp1)[248], rowPtr(rc0)[248], rowPtr(rc1)[248]);
        img_overlap4(rowPtr(rp0)[252], rowPtr(rp1)[252], rowPtr(rc0)[252], rowPtr(rc1)[252]);
    };
    auto do_row4 = [&](int baseRow, int rOff, bool isLast4) {
        int rp0 = baseRow + rOff, rp1 = baseRow + rOff + 1;
        int r0 = baseRow + rOff + 2, r1 = baseRow + rOff + 3, r2 = baseRow + rOff + 4, r3 = baseRow + rOff + 5;
        do_pct_s1(r0, r1, r2, r3, 0, 1);
        img_overlap4(rowPtr(rp0)[0], rowPtr(rp1)[0], rowPtr(r0)[0], rowPtr(r1)[0]);
        img_overlap4(rowPtr(rp0)[1], rowPtr(rp1)[1], rowPtr(r0)[1], rowPtr(r1)[1]);
        for (int c = 4; c < 256; c += 4) {
            do_pct_s1(r0, r1, r2, r3, c, 1);
            do_pct_s2(rp0, rp1, r0, r1, c - 2, 1);
            if (!isLast4) {
                int32_t* p2 = rowPtr(r2); int32_t* p3 = rowPtr(r3);
                img_overlap4(p2[c - 2], p2[c - 1], p2[c], p2[c + 1]);
                img_overlap4(p3[c - 2], p3[c - 1], p3[c], p3[c + 1]);
            }
        }
        img_overlap4(rowPtr(rp0)[254], rowPtr(rp1)[254], rowPtr(r0)[254], rowPtr(r1)[254]);
        img_overlap4(rowPtr(rp0)[255], rowPtr(rp1)[255], rowPtr(r0)[255], rowPtr(r1)[255]);
    };

    for (int ch = 0; ch < 3; ++ch) {
        std::fill(ring.begin(), ring.end(), 0);
        planes[ch].resize(256 * 256);
        auto load_s = [&](int si, int dstBaseRow) {
            std::fill(dst.begin(), dst.end(), 0);
            const auto& sl = chSlices[ch][si];
            if (sl.nCoeff > 0 && sl.ptr && sl.len > 0) {
                int n = (sl.nCoeff < 4096) ? sl.nCoeff : 4096;
                if (n <= 256) {
                    img_rlgr_decode(sl.ptr, sl.len, dst.data(), n, p6_dc);
                } else {
                    int used = img_rlgr_decode(sl.ptr, sl.len, dst.data(), 256, p6_dc);
                    if (used < sl.len) {
                        img_rlgr_decode(sl.ptr + used, sl.len - used, dst.data() + 256, n - 256, p6_ac);
                    }
                }
                int dcCnt = (n < 16) ? n : 16;
                for (int i = 1; i < dcCnt; ++i) dst[i] += dst[i - 1];
                if (qEff != 0) {
                    for (int i = 0; i < n; ++i) dst[i] *= qEff;
                }
            }
            img_reorder_strip(dst.data(), rowPtr(dstBaseRow));
        };

        int ringBase = 0, l140 = 16, l11c = 0, l118 = 2;
        for (int row = 0; row < 256; ++row) {
            if (row == 0) { load_s(l11c++, 16); do_top(16); }
            if (l140 == 16) {
                ringBase = (ringBase + 16) & 31;
                l140 = 0;
                if (row != 240) {
                    int nextBase = (ringBase + 16) & 31;
                    load_s(l11c++, nextBase);
                    do_vert16(ringBase, nextBase, row == 224);
                }
            }
            if (l118 == 4 && row != 254) {
                do_row4(ringBase, l140, row == 250);
                l118 = 0;
            }
            const int32_t* r = rowPtr(ringBase + l140);
            memcpy(&planes[ch][static_cast<size_t>(row) * 256u], r, 256 * sizeof(int32_t));
            ++l118;
            ++l140;
        }
    }

    auto clamp8 = [](int32_t x) -> uint8_t {
        return static_cast<uint8_t>(x < 0 ? 0 : (x > 255 ? 255 : x));
    };
    for (size_t i = 0; i < 256u * 256u; ++i) {
        int32_t yy = planes[0][i] + 128;
        int32_t co = planes[1][i];
        int32_t cg = planes[2][i];
        int32_t t  = yy - cg;
        outRgba[i * 4 + 0] = clamp8(t + co);
        outRgba[i * 4 + 1] = clamp8(yy + cg);
        outRgba[i * 4 + 2] = clamp8(t - co);
        outRgba[i * 4 + 3] = 255;
    }
    return true;
}

} // namespace detail

// Decode FSX packed 64-bit QMID key into (level, u, v) and exact WGS84 bounds.
inline bool photoreal_qmid_to_bounds(uint64_t qmid, int32_t& outLevel, uint32_t& outU, uint32_t& outV,
                                     double& outLat0, double& outLat1, double& outLon0, double& outLon1) {
    // FSX packs QMID at level L with sentinel prefix 0b10 (msb = 2*L + 1) followed by
    // L interleaved (v, u) 2-bit quadrant digits from MSB to LSB (root = 480 deg x 360 deg).
    int msb = detail::highest_bit_pos(qmid);
    if (msb < 3) return false;
    int32_t lvl = msb >> 1;
    if (lvl <= 0 || lvl > 24) return false;
    uint64_t prefix = qmid >> (lvl * 2);
    if (prefix != 2ULL && prefix != 3ULL) return false;

    uint64_t bits = qmid & ((1ULL << (lvl * 2)) - 1ULL);
    uint32_t u = 0, v = 0;
    for (int i = lvl - 1; i >= 0; --i) {
        uint32_t d = static_cast<uint32_t>((bits >> (i * 2)) & 3ULL);
        u = (u << 1) | (d & 1u);
        v = (v << 1) | ((d >> 1) & 1u);
    }
    const double n = static_cast<double>(1u << lvl);
    const double dLat = 360.0 / n;
    const double dLon = 480.0 / n;
    outLevel = lvl;
    outU = u;
    outV = v;
    outLat1 =   90.0 - static_cast<double>(v) * dLat;
    outLat0 = outLat1 - dLat;
    outLon0 = -180.0 + static_cast<double>(u) * dLon;
    outLon1 = outLon0 + dLon;
    return true;
}

class PhotorealDatabase {
public:
    void clear() {
        m_bgls.clear();
        m_tiles.clear();
        m_loaded.clear();
    }

    size_t tileCount() const { return m_tiles.size(); }
    size_t bglCount()  const { return m_bgls.size(); }

    const std::vector<PhotorealTileEntry>& tiles() const { return m_tiles; }
    const std::vector<PhotorealBglInfo>&   bgls()  const { return m_bgls; }

    // Header-only index scan of an FSX Resample photoreal imagery BGL.
    int loadBgl(const char* bglPath) {
        if (!bglPath || !*bglPath) return -1;
        std::string key(bglPath);
        if (m_loaded.count(key)) return 0;

        FILE* fp = nullptr;
        if (fopen_s(&fp, bglPath, "rb") != 0 || !fp) return -1;
        _fseeki64(fp, 0, SEEK_END);
        int64_t fsize = _ftelli64(fp);
        _fseeki64(fp, 0, SEEK_SET);
        if (fsize < 0x38) { fclose(fp); return -1; }

        uint8_t hdr[0x38] = {};
        if (fread(hdr, 1, sizeof(hdr), fp) != sizeof(hdr)) { fclose(fp); return -1; }
        if (detail::pr_le16(hdr) != 0x0201) { fclose(fp); return -1; }

        uint32_t hdrSz    = detail::pr_le32(hdr + 0x04);
        uint32_t secCount = detail::pr_le32(hdr + 0x14);
        if (secCount == 0 || secCount > 512 || static_cast<int64_t>(hdrSz) + secCount * 20LL > fsize) {
            fclose(fp);
            return -1;
        }

        std::vector<uint8_t> secBuf(static_cast<size_t>(secCount) * 20u);
        _fseeki64(fp, hdrSz, SEEK_SET);
        if (fread(secBuf.data(), 1, secBuf.size(), fp) != secBuf.size()) {
            fclose(fp);
            return -1;
        }

        bool hasImagery = false;
        for (uint32_t s = 0; s < secCount; ++s) {
            uint32_t secType = detail::pr_le32(&secBuf[s * 20u]);
            if (secType >= 0x8C && secType <= 0x98) { hasImagery = true; break; }
        }
        if (!hasImagery) { fclose(fp); return -1; }

        uint32_t bglIdx = static_cast<uint32_t>(m_bgls.size());
        PhotorealBglInfo info;
        info.path = key;

        std::unordered_map<uint64_t, size_t> dedup;
        int added = 0;

        for (uint32_t s = 0; s < secCount; ++s) {
            const uint8_t* sp = &secBuf[s * 20u];
            uint32_t secType  = detail::pr_le32(sp);
            uint32_t subCount = detail::pr_le32(sp + 8);
            uint32_t subOff   = detail::pr_le32(sp + 12);
            if (secType < 0x8C || secType > 0x98) continue;
            if (subCount == 0 || subCount > 2000000u) continue;
            if (static_cast<int64_t>(subOff) + static_cast<int64_t>(subCount) * 20LL > fsize) continue;

            const bool isNight = (secType == 0x98);
            const uint16_t monthBit = isNight ? 0u : static_cast<uint16_t>(1u << (secType - 0x8C));

            std::vector<uint8_t> idxBuf(static_cast<size_t>(subCount) * 20u);
            _fseeki64(fp, subOff, SEEK_SET);
            if (fread(idxBuf.data(), 1, idxBuf.size(), fp) != idxBuf.size()) continue;

            for (uint32_t i = 0; i < subCount; ++i) {
                const uint8_t* rp = &idxBuf[static_cast<size_t>(i) * 20u];
                uint64_t qmid = detail::pr_le64(rp);
                uint32_t off  = detail::pr_le32(rp + 12);
                uint32_t sz   = detail::pr_le32(rp + 16);
                if (sz < 40 || static_cast<int64_t>(off) + sz > fsize) continue;

                uint64_t dk = qmid ^ (static_cast<uint64_t>(off) << 1) ^ (isNight ? 0x9e3779b97f4a7c15ULL : 0ULL);
                auto it = dedup.find(dk);
                if (it != dedup.end()) {
                    m_tiles[it->second].monthBits |= monthBit;
                    continue;
                }

                int32_t lvl = 0;
                uint32_t u = 0, v = 0;
                double lat0 = 0, lat1 = 0, lon0 = 0, lon1 = 0;
                if (!photoreal_qmid_to_bounds(qmid, lvl, u, v, lat0, lat1, lon0, lon1)) continue;

                PhotorealTileEntry te;
                te.qmid       = qmid;
                te.level      = lvl;
                te.u          = u;
                te.v          = v;
                te.lat0       = lat0;
                te.lat1       = lat1;
                te.lon0       = lon0;
                te.lon1       = lon1;
                te.fileOffset = off;
                te.dataSize   = sz;
                te.monthBits  = monthBit;
                te.isNight    = isNight;
                te.bglIndex   = bglIdx;

                if (added < 16) {
                    uint8_t th[36] = {};
                    _fseeki64(fp, off, SEEK_SET);
                    if (fread(th, 1, sizeof(th), fp) == sizeof(th) && memcmp(th, "TRQ1", 4) == 0) {
                        te.compType = th[10];
                        te.width    = detail::pr_le16(th + 24);
                        te.height   = detail::pr_le16(th + 28);
                    }
                }

                if (lat0 < info.minLat) info.minLat = lat0;
                if (lat1 > info.maxLat) info.maxLat = lat1;
                if (lon0 < info.minLon) info.minLon = lon0;
                if (lon1 > info.maxLon) info.maxLon = lon1;
                if (isNight) ++info.nightTileCount;
                else         ++info.dayTileCount;

                size_t idx = m_tiles.size();
                m_tiles.push_back(te);
                dedup[dk] = idx;
                ++added;
            }
        }

        fclose(fp);
        if (added == 0) return -1;
        m_bgls.push_back(std::move(info));
        m_loaded[key] = true;
        return added;
    }

    const PhotorealTileEntry* findBestTileAt(double latDeg, double lonDeg, int month1to12, bool wantNight = false) const {
        if (m_tiles.empty()) return nullptr;
        const int mIdx = (month1to12 >= 1 && month1to12 <= 12) ? (month1to12 - 1) : 5;
        const uint16_t mBit = static_cast<uint16_t>(1u << mIdx);

        const PhotorealTileEntry* best = nullptr;
        for (const auto& t : m_tiles) {
            if (t.isNight != wantNight) continue;
            if (!wantNight && t.monthBits != 0 && (t.monthBits & mBit) == 0) continue;
            if (latDeg < t.lat0 || latDeg > t.lat1 || lonDeg < t.lon0 || lonDeg > t.lon1) continue;
            if (!best || t.level > best->level) best = &t;
        }
        return best;
    }

    bool readTilePayload(const PhotorealTileEntry& tile, std::vector<uint8_t>& outBytes) const {
        if (tile.bglIndex >= m_bgls.size() || tile.dataSize == 0) return false;
        FILE* fp = nullptr;
        if (fopen_s(&fp, m_bgls[tile.bglIndex].path.c_str(), "rb") != 0 || !fp) return false;
        outBytes.resize(tile.dataSize);
        _fseeki64(fp, tile.fileOffset, SEEK_SET);
        size_t got = fread(outBytes.data(), 1, tile.dataSize, fp);
        fclose(fp);
        return got == tile.dataSize;
    }

    // Mask outer black nodata borders (and narrow PCT ringing halo) on daytime Resample imagery
    // so BGL footprint edges blend seamlessly into underlying landclass instead of drawing a black band.
    static void mask_photoreal_nodata_border(uint8_t* rgba) {
        constexpr int W = 256, H = 256, N = W * H;
        uint8_t isBlack[N];
        int blackCnt = 0;
        for (int i = 0; i < N; ++i) {
            uint8_t r = rgba[i * 4 + 0];
            uint8_t g = rgba[i * 4 + 1];
            uint8_t b = rgba[i * 4 + 2];
            uint8_t mx = (r > g) ? ((r > b) ? r : b) : ((g > b) ? g : b);
            uint8_t mk = (mx <= 12) ? 1u : 0u;
            isBlack[i] = mk;
            blackCnt += mk;
        }
        // Skip interior tiles (only trigger when genuine nodata padding exists, e.g. >= 2% of tile)
        if (blackCnt < 1200) return;

        // Compute fast 2-pass Manhattan distance from black nodata pixels (clamped to 24 px)
        uint8_t dist[N];
        for (int i = 0; i < N; ++i) dist[i] = isBlack[i] ? 0u : 24u;
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                int i = y * W + x;
                uint8_t d = dist[i];
                if (x > 0 && dist[i - 1] + 1 < d) d = static_cast<uint8_t>(dist[i - 1] + 1);
                if (y > 0 && dist[i - W] + 1 < d) d = static_cast<uint8_t>(dist[i - W] + 1);
                dist[i] = d;
            }
        }
        for (int y = H - 1; y >= 0; --y) {
            for (int x = W - 1; x >= 0; --x) {
                int i = y * W + x;
                uint8_t d = dist[i];
                if (x + 1 < W && dist[i + 1] + 1 < d) d = static_cast<uint8_t>(dist[i + 1] + 1);
                if (y + 1 < H && dist[i + W] + 1 < d) d = static_cast<uint8_t>(dist[i + W] + 1);
                dist[i] = d;
            }
        }
        // Fully transparent within 12 px of nodata (removes PCT boundary dots), feathered 12..22 px
        for (int i = 0; i < N; ++i) {
            uint8_t d = dist[i];
            if (d <= 12) {
                rgba[i * 4 + 3] = 0;
            } else if (d < 22) {
                rgba[i * 4 + 3] = static_cast<uint8_t>(((d - 12) * 255) / 10);
            }
        }
    }

    // Decode a tile's TRQ1 payload (compType 1/3/10) + optional real trailing blend/water mask into 256x256 RGBA8.
    bool decodeTileRGBA(const PhotorealTileEntry& tile, uint8_t* outRgba256x256) const {
        std::vector<uint8_t> raw;
        if (!readTilePayload(tile, raw)) return false;
        if (!detail::decode_trq1_imagery_rgba(raw.data(), raw.size(), outRgba256x256)) return false;
        if (!tile.isNight) {
            uint8_t mask256[256 * 256];
            if (detail::decode_trq1_trailing_mask(raw.data(), raw.size(), mask256)) {
                for (size_t i = 0; i < 256u * 256u; ++i) {
                    outRgba256x256[i * 4u + 3u] = mask256[i];
                }
            } else {
                mask_photoreal_nodata_border(outRgba256x256);
            }
        }
        return true;
    }

    bool decodeTileByIndex(int32_t tileIndex, uint8_t* outRgba256x256) const {
        if (tileIndex < 0 || static_cast<size_t>(tileIndex) >= m_tiles.size()) return false;
        return decodeTileRGBA(m_tiles[static_cast<size_t>(tileIndex)], outRgba256x256);
    }

    // Find matching night (_LM) tile index for exact same QMID (or -1 if none).
    int32_t findNightIndexForQmid(uint64_t qmid) const {
        for (size_t i = 0; i < m_tiles.size(); ++i) {
            if (m_tiles[i].isNight && m_tiles[i].qmid == qmid) return static_cast<int32_t>(i);
        }
        return -1;
    }

    struct LeafRef {
        int32_t  dayIndex   = -1;
        int32_t  nightIndex = -1;
        int32_t  level      = 0;
        uint64_t qmid       = 0;
        double   lat0 = 0, lat1 = 0, lon0 = 0, lon1 = 0;
    };

    // Collect a mathematically GAP-FREE, NON-OVERLAPPING quadtree LOD partition of
    // photoreal tiles covering [centerLat, centerLon] +/- radiusM.
    // Selects higher QMID levels close to the camera and coarser levels toward the horizon.
    void collectQuadtreeLeaves(double centerLat, double centerLon, double radiusM,
                               int month1to12, std::vector<LeafRef>& outLeaves,
                               int32_t maxLeaves = 640) const {
        outLeaves.clear();
        if (m_tiles.empty() || maxLeaves <= 0) return;

        const double cosLat = cos(centerLat * 0.017453292519943295);
        const double mPerLon = 111319.49 * ((cosLat > 0.05) ? cosLat : 0.05);
        const double dLatR = radiusM / 111130.55;
        const double dLonR = radiusM / mPerLon;
        const double minLat = centerLat - dLatR;
        const double maxLat = centerLat + dLatR;
        const double minLon = centerLon - dLonR;
        const double maxLon = centerLon + dLonR;

        const int mIdx = (month1to12 >= 1 && month1to12 <= 12) ? (month1to12 - 1) : 5;
        const uint16_t mBit = static_cast<uint16_t>(1u << mIdx);

        auto splitRadiusForLevel = [](int32_t level) -> double {
            switch (level) {
                case 17: return  1200.0; // split L17 -> L18 (~155 m) inside 1.2 km
                case 16: return  2600.0; // split L16 -> L17 (~310 m) inside 2.6 km
                case 15: return  5600.0; // split L15 -> L16 (~620 m) inside 5.6 km
                case 14: return 11500.0; // split L14 -> L15 (~1.24 km) inside 11.5 km
                default: return 1e9;     // always split coarser than L14
            }
        };

        auto bboxDistM = [&](const PhotorealTileEntry& t) -> double {
            double cLat = (centerLat < t.lat0) ? t.lat0 : ((centerLat > t.lat1) ? t.lat1 : centerLat);
            double cLon = (centerLon < t.lon0) ? t.lon0 : ((centerLon > t.lon1) ? t.lon1 : centerLon);
            double dy = (cLat - centerLat) * 111130.55;
            double dx = (cLon - centerLon) * mPerLon;
            return std::sqrt(dx * dx + dy * dy);
        };

        // Pass 1: index all seasonal daytime tiles (and night map) overlapping search radius.
        // Skip continent-scale preview levels (< L14) so sparse FSX Resample pyramids always
        // descend to real imagery tiles (L14..L18) instead of locking onto an L5/L6 root.
        constexpr int32_t kMinRenderLevel = 14;
        std::unordered_map<uint64_t, size_t>  dayMap;
        std::unordered_map<uint64_t, uint8_t> childMask;
        std::unordered_map<uint64_t, int32_t> nightMap;
        std::vector<size_t>                   inRange;
        inRange.reserve(4096);

        for (size_t i = 0; i < m_tiles.size(); ++i) {
            const auto& t = m_tiles[i];
            if (t.lat1 < minLat || t.lat0 > maxLat || t.lon1 < minLon || t.lon0 > maxLon) continue;
            if (t.isNight) {
                nightMap[t.qmid] = static_cast<int32_t>(i);
                continue;
            }
            if (t.level < kMinRenderLevel) continue;
            if (t.monthBits != 0 && (t.monthBits & mBit) == 0) continue;
            auto it = dayMap.find(t.qmid);
            if (it == dayMap.end()) {
                dayMap[t.qmid] = i;
                inRange.push_back(i);
            }
            if (t.qmid >= 4ULL) {
                uint64_t parent = t.qmid >> 2;
                childMask[parent] |= static_cast<uint8_t>(1u << (t.qmid & 3ULL));
            }
        }

        // Pass 2: strictly disjoint top-down quadtree LOD cut.
        // A node is a root if NO ancestor (>= kMinRenderLevel) exists in dayMap.
        // When wantSplit is true and childMask is non-zero, descend into existing children
        // (all 4 for interior tiles -> gap-free; partial subset at BGL edge -> exact footprint).
        std::vector<size_t> emitted;
        emitted.reserve(1024);

        auto emitSubtree = [&](auto&& self, size_t idx) -> void {
            const auto& t = m_tiles[idx];
            const bool wantSplit = (t.level < 18) && (bboxDistM(t) < splitRadiusForLevel(t.level));
            if (wantSplit) {
                auto cmIt = childMask.find(t.qmid);
                if (cmIt != childMask.end() && cmIt->second == 0x0Fu) {
                    const uint64_t base = t.qmid << 2;
                    for (uint64_t c = 0; c < 4ULL; ++c) {
                        if ((cmIt->second & (1u << c)) == 0u) continue;
                        auto cit = dayMap.find(base | c);
                        if (cit != dayMap.end()) self(self, cit->second);
                    }
                    return;
                }
            }
            emitted.push_back(idx);
        };

        for (size_t idx : inRange) {
            const auto& t = m_tiles[idx];
            bool hasAncestor = false;
            uint64_t anc = t.qmid >> 2;
            for (int32_t lv = t.level - 1; lv >= kMinRenderLevel && anc >= 4ULL; --lv, anc >>= 2) {
                if (dayMap.count(anc)) { hasAncestor = true; break; }
            }
            if (hasAncestor) continue;
            emitSubtree(emitSubtree, idx);
        }

        // Sort nearest-first so if maxLeaves trims, only distant horizon tiles trim.
        struct Scored {
            size_t idx;
            double distSq;
        };
        std::vector<Scored> leaves;
        leaves.reserve(emitted.size());
        for (size_t idx : emitted) {
            const auto& t = m_tiles[idx];
            double dy = (0.5 * (t.lat0 + t.lat1) - centerLat) * 111130.55;
            double dx = (0.5 * (t.lon0 + t.lon1) - centerLon) * mPerLon;
            leaves.push_back({idx, dx * dx + dy * dy});
        }
        std::sort(leaves.begin(), leaves.end(), [](const Scored& a, const Scored& b) {
            return a.distSq < b.distSq;
        });

        const size_t take = (leaves.size() < static_cast<size_t>(maxLeaves)) ? leaves.size() : static_cast<size_t>(maxLeaves);
        outLeaves.reserve(take);
        for (size_t k = 0; k < take; ++k) {
            const auto& t = m_tiles[leaves[k].idx];
            LeafRef lr;
            lr.dayIndex = static_cast<int32_t>(leaves[k].idx);
            auto nit = nightMap.find(t.qmid);
            lr.nightIndex = (nit != nightMap.end()) ? nit->second : -1;
            lr.level = t.level;
            lr.qmid  = t.qmid;
            lr.lat0 = t.lat0; lr.lat1 = t.lat1;
            lr.lon0 = t.lon0; lr.lon1 = t.lon1;
            outLeaves.push_back(lr);
        }
    }

private:
    std::vector<PhotorealBglInfo>        m_bgls;
    std::vector<PhotorealTileEntry>      m_tiles;
    std::unordered_map<std::string,bool> m_loaded;
};

} // namespace openfsx::terrain
