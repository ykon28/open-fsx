// Clean-room Quadtree LOD Terrain Engine for Open-FSX.
// Subdivides a 140.8 x 140.8 km world centered on a camera-snapped grid from
// 550 m horizon quads down to 8.59375 m ultra-detail quads near the aircraft
// (64x higher linear density / 4096x area density than the legacy uniform 550 m grid).
//
// Guarantees watertight, crack-free transitions via:
//   1. 2:1 restricted quadtree balancing across a 32x32 root forest
//   2. Per-edge midpoint snapping for odd boundary vertices facing coarser leaves
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace openfsx::rendering {

struct QuadtreeConfig {
    static constexpr int   kRootGrid    = 32;        // 32x32 root tiles
    static constexpr int   kPatchQuads  = 8;         // 8x8 quads (9x9 verts) per leaf
    static constexpr int   kPatchVerts  = kPatchQuads + 1;
    static constexpr int   kMaxLevel    = 6;         // Levels 0..6 (550m -> 8.59375m)
    static constexpr float kRootTileM   = 4400.0f;   // 8 * 550 m
    static constexpr float kWorldSpanM  = kRootGrid * kRootTileM; // 140,800 m
    static constexpr float kHalfSpanM   = 0.5f * kWorldSpanM;     //  70,400 m
    // Distance from camera (XZ meters) below which a tile at [level] splits
    static constexpr float kSplitDistM[kMaxLevel] = {
        20000.0f, // Level 0 (550 m)     -> Level 1 (275 m)
         9500.0f, // Level 1 (275 m)     -> Level 2 (137.5 m)
         4200.0f, // Level 2 (137.5 m)   -> Level 3 (68.75 m)
         1800.0f, // Level 3 (68.75 m)   -> Level 4 (34.375 m)
          850.0f, // Level 4 (34.375 m)  -> Level 5 (17.1875 m)
          380.0f  // Level 5 (17.1875 m) -> Level 6 (8.59375 m)
    };
};

// Bitmask for coarser neighbors requiring edge midpoint snapping
enum StitchEdge : uint8_t {
    STITCH_NONE  = 0,
    STITCH_SOUTH = 1 << 0, // gz == 0 (neighbor at -Z is coarser)
    STITCH_NORTH = 1 << 1, // gz == kPatchQuads (neighbor at +Z is coarser)
    STITCH_WEST  = 1 << 2, // gx == 0 (neighbor at -X is coarser)
    STITCH_EAST  = 1 << 3  // gx == kPatchQuads (neighbor at +X is coarser)
};

struct QuadtreeLeaf {
    int     level      = 0;
    int     ix         = 0; // Grid index X in [0 .. kRootGrid * (1 << level) - 1]
    int     iz         = 0; // Grid index Z in [0 .. kRootGrid * (1 << level) - 1]
    float   minX       = 0.0f;
    float   minZ       = 0.0f;
    float   tileSizeM  = QuadtreeConfig::kRootTileM;
    float   cellSizeM  = 550.0f;
    uint8_t stitchMask = STITCH_NONE;
};

struct QuadtreeKey {
    uint64_t v = 0;
    bool operator==(const QuadtreeKey& o) const { return v == o.v; }
};

struct QuadtreeKeyHash {
    size_t operator()(const QuadtreeKey& k) const {
        uint64_t x = k.v;
        x ^= x >> 33; x *= 0xff51afd7ed558ccdULL;
        x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL;
        x ^= x >> 33;
        return static_cast<size_t>(x);
    }
};

inline QuadtreeKey make_qt_key(int level, int ix, int iz) {
    return QuadtreeKey{
        (static_cast<uint64_t>(level & 0xF) << 40) |
        (static_cast<uint64_t>(ix & 0xFFFFF) << 20) |
        (static_cast<uint64_t>(iz & 0xFFFFF))
    };
}

// Build a 2:1 balanced, crack-free list of quadtree leaves covering
// [baseX, baseX + kWorldSpanM] x [baseZ, baseZ + kWorldSpanM].
// (baseX, baseZ) should be snapped to a multiple of kRootTileM (4400 m) or 550 m.
inline void build_terrain_quadtree(float baseX, float baseZ,
                                   float camX, float camZ,
                                   std::vector<QuadtreeLeaf>& outLeaves,
                                   int maxLevelOverride = QuadtreeConfig::kMaxLevel) {
    const int maxLvl = (maxLevelOverride < 0) ? 0
                     : ((maxLevelOverride > QuadtreeConfig::kMaxLevel) ? QuadtreeConfig::kMaxLevel : maxLevelOverride);
    // Track which nodes are SPLIT (internal nodes), not leaves.
    // All 32x32 root nodes exist implicitly.
    std::unordered_set<QuadtreeKey, QuadtreeKeyHash> splitSet;
    splitSet.reserve(2048);

    auto tileSizeAt = [](int lvl) -> float {
        return QuadtreeConfig::kRootTileM / static_cast<float>(1 << lvl);
    };
    auto inBounds = [](int lvl, int ix, int iz) -> bool {
        const int dim = QuadtreeConfig::kRootGrid << lvl;
        return ix >= 0 && ix < dim && iz >= 0 && iz < dim;
    };
    auto isActiveLeaf = [&](int lvl, int ix, int iz) -> bool {
        if (!inBounds(lvl, ix, iz)) return false;
        if (splitSet.count(make_qt_key(lvl, ix, iz)) != 0) return false;
        if (lvl == 0) return true;
        return splitSet.count(make_qt_key(lvl - 1, ix >> 1, iz >> 1)) != 0;
    };

    // 1. Recursive distance-driven top-down split
    auto visitSplit = [&](auto&& self, int lvl, int ix, int iz) -> void {
        if (lvl >= maxLvl) return;
        const float ts = tileSizeAt(lvl);
        const float cx = baseX + (static_cast<float>(ix) + 0.5f) * ts;
        const float cz = baseZ + (static_cast<float>(iz) + 0.5f) * ts;
        const float dx = camX - cx;
        const float dz = camZ - cz;
        const float dist = std::sqrt(dx * dx + dz * dz);
        // Include tile half-diagonal so large tiles split before the camera reaches their edge
        const float effDist = (dist - ts * 0.7071f > 0.0f) ? (dist - ts * 0.7071f) : 0.0f;
        if (effDist < QuadtreeConfig::kSplitDistM[lvl]) {
            splitSet.insert(make_qt_key(lvl, ix, iz));
            self(self, lvl + 1, ix * 2 + 0, iz * 2 + 0);
            self(self, lvl + 1, ix * 2 + 1, iz * 2 + 0);
            self(self, lvl + 1, ix * 2 + 0, iz * 2 + 1);
            self(self, lvl + 1, ix * 2 + 1, iz * 2 + 1);
        }
    };
    for (int rz = 0; rz < QuadtreeConfig::kRootGrid; ++rz) {
        for (int rx = 0; rx < QuadtreeConfig::kRootGrid; ++rx) {
            visitSplit(visitSplit, 0, rx, rz);
        }
    }

    // 2. Enforce 2:1 neighbor balance (propagate splits from fine -> coarse)
    // Guaranteed to terminate because each split lowers level strictly by 1.
    for (int lvl = maxLvl; lvl >= 2; --lvl) {
        std::vector<QuadtreeKey> toSplit;
        auto checkForceSplit = [&](int nLvl, int nix, int niz) {
            if (!inBounds(nLvl, nix, niz)) return;
            if (isActiveLeaf(nLvl, nix, niz)) {
                toSplit.push_back(make_qt_key(nLvl, nix, niz));
            }
        };
        for (const auto& sk : splitSet) {
            const int sLvl = static_cast<int>((sk.v >> 40) & 0xF);
            if (sLvl != lvl - 1) continue;
            const int sx = static_cast<int>((sk.v >> 20) & 0xFFFFF);
            const int sz = static_cast<int>(sk.v & 0xFFFFF);
            // Any child of (sLvl, sx, sz) lives at `lvl`.
            // Its parent neighbor at `lvl - 1` must be split (not a leaf of `lvl - 2`).
            const int px = sx >> 1;
            const int pz = sz >> 1;
            if ((sx & 1) == 0) checkForceSplit(lvl - 2, px - 1, pz);
            else               checkForceSplit(lvl - 2, px + 1, pz);
            if ((sz & 1) == 0) checkForceSplit(lvl - 2, px, pz - 1);
            else               checkForceSplit(lvl - 2, px, pz + 1);
        }
        for (const auto& k : toSplit) splitSet.insert(k);
    }

    // 3. Collect all leaves & compute exact per-edge stitch bitmasks
    outLeaves.clear();
    outLeaves.reserve(QuadtreeConfig::kRootGrid * QuadtreeConfig::kRootGrid + splitSet.size() * 3);

    auto collect = [&](auto&& self, int lvl, int ix, int iz) -> void {
        if (splitSet.count(make_qt_key(lvl, ix, iz)) != 0) {
            self(self, lvl + 1, ix * 2 + 0, iz * 2 + 0);
            self(self, lvl + 1, ix * 2 + 1, iz * 2 + 0);
            self(self, lvl + 1, ix * 2 + 0, iz * 2 + 1);
            self(self, lvl + 1, ix * 2 + 1, iz * 2 + 1);
            return;
        }
        QuadtreeLeaf leaf;
        leaf.level     = lvl;
        leaf.ix        = ix;
        leaf.iz        = iz;
        leaf.tileSizeM = tileSizeAt(lvl);
        leaf.cellSizeM = leaf.tileSizeM / static_cast<float>(QuadtreeConfig::kPatchQuads);
        leaf.minX      = baseX + static_cast<float>(ix) * leaf.tileSizeM;
        leaf.minZ      = baseZ + static_cast<float>(iz) * leaf.tileSizeM;
        leaf.stitchMask = STITCH_NONE;
        if (lvl > 0) {
            // A neighbor is strictly coarser iff its parent cell at (lvl - 1) is an active leaf
            if (isActiveLeaf(lvl - 1, (ix - 1) >> 1, iz >> 1) && (ix & 1) == 0)
                leaf.stitchMask |= STITCH_WEST;
            if (isActiveLeaf(lvl - 1, (ix + 1) >> 1, iz >> 1) && (ix & 1) == 1)
                leaf.stitchMask |= STITCH_EAST;
            if (isActiveLeaf(lvl - 1, ix >> 1, (iz - 1) >> 1) && (iz & 1) == 0)
                leaf.stitchMask |= STITCH_SOUTH;
            if (isActiveLeaf(lvl - 1, ix >> 1, (iz + 1) >> 1) && (iz & 1) == 1)
                leaf.stitchMask |= STITCH_NORTH;
        }
        outLeaves.push_back(leaf);
    };

    for (int rz = 0; rz < QuadtreeConfig::kRootGrid; ++rz) {
        for (int rx = 0; rx < QuadtreeConfig::kRootGrid; ++rx) {
            collect(collect, 0, rx, rz);
        }
    }
}

// Helper to snap odd edge vertices to their even neighbors' midpoint so
// zero T-junction cracks appear between fine and coarse leaves.
template <typename VertT, typename LerpFn>
inline void stitch_quadtree_patch_edges(VertT* patchGrid9x9, uint8_t stitchMask, LerpFn&& lerpMid) {
    constexpr int N = QuadtreeConfig::kPatchVerts; // 9
    if (stitchMask & STITCH_SOUTH) {
        for (int gx = 1; gx < N - 1; gx += 2) {
            patchGrid9x9[gx] = lerpMid(patchGrid9x9[gx - 1], patchGrid9x9[gx + 1]);
        }
    }
    if (stitchMask & STITCH_NORTH) {
        const int row = (N - 1) * N;
        for (int gx = 1; gx < N - 1; gx += 2) {
            patchGrid9x9[row + gx] = lerpMid(patchGrid9x9[row + gx - 1], patchGrid9x9[row + gx + 1]);
        }
    }
    if (stitchMask & STITCH_WEST) {
        for (int gz = 1; gz < N - 1; gz += 2) {
            patchGrid9x9[gz * N] = lerpMid(patchGrid9x9[(gz - 1) * N], patchGrid9x9[(gz + 1) * N]);
        }
    }
    if (stitchMask & STITCH_EAST) {
        for (int gz = 1; gz < N - 1; gz += 2) {
            patchGrid9x9[gz * N + (N - 1)] = lerpMid(patchGrid9x9[(gz - 1) * N + (N - 1)],
                                                     patchGrid9x9[(gz + 1) * N + (N - 1)]);
        }
    }
}

} // namespace openfsx::rendering
