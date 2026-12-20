// Host side of the 32-bit gauge rendering session.
//
// Owns the shared canvas, spawns gauge_host32.exe with the gauge module,
// drives it with a value and reads back rendered BGRA pixels for the renderer.
#include "fsx_gauge_render.h"

#include <stdio.h>
#include <string.h>

FsxGaugeRenderSession::~FsxGaugeRenderSession() {
    stop();
}

bool FsxGaugeRenderSession::start(const char* surrogateExe, const char* modulePath,
                                  int width, int height, int timeoutMs, bool legacyDispatch) {
    if (m_running) return true;
    if (!surrogateExe || !modulePath || width <= 0 || height <= 0) return false;

    m_width = width;
    m_height = height;
    const size_t pixels = static_cast<size_t>(width) * height * 4;
    const size_t total = sizeof(GaugeCanvasBlock) + pixels;

    char mapName[128] = {};
    _snprintf_s(mapName, sizeof(mapName), _TRUNCATE, "Local\\FSXGaugeRender_%lu_%llu",
                GetCurrentProcessId(),
                static_cast<unsigned long long>(GetTickCount64()));

    m_map = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE,
                               0, static_cast<DWORD>(total), mapName);
    if (!m_map) return false;
    m_block = static_cast<GaugeCanvasBlock*>(MapViewOfFile(m_map, FILE_MAP_ALL_ACCESS, 0, 0, 0));
    if (!m_block) {
        CloseHandle(m_map);
        m_map = nullptr;
        return false;
    }
    ZeroMemory(m_block, sizeof(GaugeCanvasBlock));
    m_block->magic = 0x47534232;   // 'GSB2'
    m_block->width = width;
    m_block->height = height;
    m_block->strideBytes = width * 4;
    _snprintf_s(m_block->modulePath, sizeof(m_block->modulePath), _TRUNCATE, "%s", modulePath);
    m_block->legacyDispatch = legacyDispatch ? 1 : 0;

    char cmdLine[MAX_PATH * 2] = {};
    _snprintf_s(cmdLine, sizeof(cmdLine), _TRUNCATE, "\"%s\" \"%s\"", surrogateExe, mapName);
    STARTUPINFOA si = {};
    si.cb = sizeof(si);
    if (!CreateProcessA(nullptr, cmdLine, nullptr, nullptr, FALSE, CREATE_NO_WINDOW,
                        nullptr, nullptr, &si, &m_pi)) {
        UnmapViewOfFile(m_block);
        m_block = nullptr;
        CloseHandle(m_map);
        m_map = nullptr;
        return false;
    }
    m_running = true;

    // Wait for the surrogate to load the module.
    int waited = 0;
    while (waited < timeoutMs && m_block->status == 0) {
        Sleep(25);
        waited += 25;
    }
    return m_block->status == 1;
}

void FsxGaugeRenderSession::stop() {
    if (!m_running) return;
    if (m_block) {
        m_block->quit = 1;
        WaitForSingleObject(m_pi.hProcess, 2000);
    }
    if (m_pi.hProcess) CloseHandle(m_pi.hProcess);
    if (m_pi.hThread) CloseHandle(m_pi.hThread);
    m_pi = {};
    if (m_block) {
        UnmapViewOfFile(m_block);
        m_block = nullptr;
    }
    if (m_map) {
        CloseHandle(m_map);
        m_map = nullptr;
    }
    m_running = false;
}

bool FsxGaugeRenderSession::ready() const {
    return m_running && m_block && m_block->status == 1;
}

void FsxGaugeRenderSession::update(double value) {
    if (!m_block) return;
    m_block->value = value;
    ++m_block->seq;
}

const void* FsxGaugeRenderSession::pixels() const {
    if (!m_block) return nullptr;
    return reinterpret_cast<const unsigned char*>(m_block) + sizeof(GaugeCanvasBlock);
}

long FsxGaugeRenderSession::seq() const {
    return m_block ? m_block->ackSeq : 0;
}

std::string FsxGaugeRenderSession::message() const {
    return m_block ? std::string(m_block->message) : std::string();
}

bool FsxGaugeRenderSession::hasRenderEntry() const {
    return m_block && m_block->hasRenderEntry != 0;
}

bool FsxGaugeRenderSession::hasGaugeEntry() const {
    return m_block && m_block->hasGaugeEntry != 0;
}

int FsxGaugeRenderSession::exportCount() const {
    return m_block ? m_block->exportCount : 0;
}

std::string FsxGaugeRenderSession::arch() const {
    return m_block ? std::string(m_block->arch) : std::string();
}

std::string FsxGaugeRenderSession::entryName() const {
    return m_block ? std::string(m_block->entryName) : std::string();
}

unsigned long long FsxGaugeRenderSession::checksum() const {
    const unsigned char* p = static_cast<const unsigned char*>(pixels());
    if (!p) return 0;
    const size_t n = static_cast<size_t>(m_width) * m_height * 4;
    unsigned long long h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i += 7) {
        h ^= p[i];
        h *= 1099511628211ull;
    }
    return h;
}
