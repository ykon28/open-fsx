// Host side of the 32-bit gauge rendering session.
#pragma once

#include <windows.h>

#include <string>

// Must match the layout in tools/gauge_host32.cpp.
struct GaugeCanvasBlock {
    volatile LONG magic;
    volatile LONG seq;
    volatile LONG ackSeq;
    volatile LONG quit;
    volatile LONG status;
    double value;
    int width;
    int height;
    int strideBytes;
    int exportCount;
    int hasRenderEntry;
    int hasGaugeEntry;
    int legacyDispatch;
    char entryName[64];
    char arch[16];
    char modulePath[512];
    char message[160];
};

class FsxGaugeRenderSession {
public:
    ~FsxGaugeRenderSession();

    // Spawns the 32-bit surrogate and waits for it to report ready.
    bool start(const char* surrogateExe, const char* modulePath,
               int width = 256, int height = 256, int timeoutMs = 8000,
               bool legacyDispatch = false);
    void stop();

    bool ready() const;
    void update(double value);           // request a render at this value
    const void* pixels() const;          // BGRA, width*height*4 bytes
    int width() const { return m_width; }
    int height() const { return m_height; }
    long seq() const;
    std::string message() const;
    bool hasRenderEntry() const;
    bool hasGaugeEntry() const;
    int exportCount() const;
    std::string entryName() const;
    std::string arch() const;
    unsigned long long checksum() const;

private:
    HANDLE m_map = nullptr;
    GaugeCanvasBlock* m_block = nullptr;
    PROCESS_INFORMATION m_pi = {};
    int m_width = 0;
    int m_height = 0;
    bool m_running = false;
};
