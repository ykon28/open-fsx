#pragma once
#include <stdint.h>

// Statistics from reading back one composited frame out of the g2d swapchain.
//
// The rendering tests used to pass on "Present() returned S_OK", which a renderer
// that draws nothing also satisfies. These numbers let a test assert that the
// frame actually contains sky, terrain and non-uniform content. Values are
// derived from the final render target (after the optional SSAA resolve), so they
// describe what would have been shown.
typedef struct FSX_FrameStats {
    uint32_t width;             // render target width, pixels
    uint32_t height;            // render target height, pixels
    uint32_t sampledPixels;     // pixels actually inspected (subsampled)

    uint32_t distinctColors;    // distinct 5:5:5 quantized colors, capped at 32768
    float    meanR;             // whole-frame mean, 0..1
    float    meanG;
    float    meanB;

    float    skyR;              // mean of the top 20% band (horizon-up)
    float    skyG;
    float    skyB;

    float    groundR;           // mean of the bottom 40% band (horizon-down)
    float    groundG;
    float    groundB;

    float    nonBlackFraction;  // fraction of samples with any channel > 8/255
    uint64_t checksum;          // FNV-1a over sampled RGB bytes; 0 only if no samples
} FSX_FrameStats;
