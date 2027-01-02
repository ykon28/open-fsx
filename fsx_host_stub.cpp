// Clean-room Win32 host stub reconstructing fsx.exe (10.0.62615.0)
// Decoupled from MFC80.DLL; supports --headless-ticks=N, --d3d11-frames=N, --vertical-slice=N, and interactive 3D flight.
#include "shims/simconnect_server.h"
#include "fsx_frame_stats.h"
#include "fsx_gauge_bridge.h"
#include "fsx_gauge_render.h"
#include "fsx_multi_gauge.h"
#include "fsx_glass_avionics.h"
#include "fsx_living_world.h"
#include "AFDSController.hpp"
#include "src/aircraft/AircraftRegistry.hpp"
#include "NavDatabase.hpp"
#include "McduWindow.hpp"
#include "ATCController.hpp"
#include "fsx_traffic_engine.h"
#include <windows.h>
#include <commctrl.h>
#include <shlobj.h>
#include <mmsystem.h>
#include <xinput.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <vector>

typedef DWORD (__cdecl *ErrorCallbackFn)(UINT msgId, const char* detail, const char* title,
                                         UINT mbFlags, UINT helpId, HINSTANCE langInst);

struct IApplication {
    virtual int __stdcall Init(HINSTANCE hInstance, int nCmdShow, int flag1,
                               ErrorCallbackFn errCb, void* cmdLineOrParam) = 0;
    virtual void* __stdcall StepTick() = 0;
    virtual void* __stdcall Shutdown() = 0;
    virtual HWND __stdcall GetMainWnd(int index) = 0;
};

typedef IApplication* (__cdecl *GetApplicationFn)(void);

struct FSX_AircraftState {
    double latDeg, lonDeg, altMeters;
    double airspeedKts, headingDeg, pitchDeg, bankDeg, verticalSpeedFpm, rpm;
};

struct FSX_Atmosphere {
    double temperatureC, pressureHpa, windDirDeg, windSpeedKts, visibilityMeters;
};

struct FSX_BGLRunway {
    double latDeg, lonDeg;
    float  altMeters, lengthMeters, widthMeters, headingDeg;
    uint8_t rwyNumber;
    uint8_t surface;
};

struct FSX_BGLAirport {
    char   icao[8];
    double latDeg, lonDeg;
    float  altMeters;
    int32_t runwayCount;
    FSX_BGLRunway runways[4];
};

struct FSX_BGLTaxiPath {
    double startLatDeg, startLonDeg;
    double endLatDeg, endLonDeg;
    float  altMeters, widthMeters;
    uint8_t surface;
};

struct FSX_BGLApron {
    float   altMeters;
    int32_t vertexCount;
    double  latDeg[128];
    double  lonDeg[128];
    uint8_t surface;
};

struct FSX_BGLParking {
    double latDeg;
    double lonDeg;
    float  altMeters;
    float  headingDeg;
    float  radiusMeters;
};

struct FSX_BGLObject {
    double   latDeg, lonDeg;
    float    altMeters, headingDeg, scale;
    uint16_t typeId;
};

struct FSX_BGLObjectDetail {
    double   latDeg, lonDeg;
    float    altMeters, headingDeg, pitchDeg, bankDeg, scale;
    uint16_t typeId, flags;
    uint8_t  guid[16];
    uint16_t gbShape, sizeX, sizeZ;
    uint16_t botTex, sizeBotY, texBotX, texBotZ;
    uint16_t winTex, sizeWinY, texWinX, texWinY, texWinZ;
    uint16_t topTex, sizeTopY, texTopX, texTopZ;
    uint16_t roofTex, texRoofX, texRoofZ, sizeRoofY, texRoofY;
    uint16_t gableTex, texGable;
    float    poleHeight, sockLength;
};

struct FSX_GenericBldgDesc {
    float    wx, wy, wz, headingDeg, scale;
    uint16_t gbShape, sizeX, sizeZ;
    uint16_t botTex, sizeBotY, texBotX, texBotZ;
    uint16_t winTex, sizeWinY, texWinX, texWinY, texWinZ;
    uint16_t topTex, sizeTopY, texTopX, texTopZ;
    uint16_t roofTex, texRoofX, texRoofZ, sizeRoofY, texRoofY;
    uint16_t gableTex, texGable;
};

static bool g_headlessMode = false;
using G2DResizeFn = int(__cdecl*)(uint32_t, uint32_t);
static G2DResizeFn g_pG2dResize = nullptr;
static bool g_lBtnDown = false;
static bool g_lBtnClicked = false;
static bool g_rBtnDown = false;
static bool g_rBtnClicked = false;
static int  g_mouseWheelDelta = 0;
static int  g_mouseX = 0, g_mouseY = 0;
static int  g_prevRMouseX = 0, g_prevRMouseY = 0;
static int  g_dragDeltaX = 0, g_dragDeltaY = 0;

static int parse_flag_int(const char* cmdLine, const char* prefix, int defaultVal) {
    if (!cmdLine) return 0;
    const char* p = strstr(cmdLine, prefix);
    if (!p) return 0;
    const char* val = p + strlen(prefix);
    if (*val >= '0' && *val <= '9') return atoi(val);
    return defaultVal;
}

static bool parse_flag_str(const char* cmdLine, const char* prefix, char* outBuf, size_t outSize) {
    if (!cmdLine || !prefix || !outBuf || outSize == 0) return false;
    const char* p = strstr(cmdLine, prefix);
    if (!p) return false;
    const char* val = p + strlen(prefix);
    bool quoted = (*val == '"');
    if (quoted) ++val;
    size_t i = 0;
    while (*val && i + 1 < outSize) {
        if (quoted && *val == '"') break;
        if (!quoted && (*val == ' ' || *val == '\t')) break;
        outBuf[i++] = *val++;
    }
    outBuf[i] = '\0';
    return (i > 0);
}

static DWORD __cdecl HostErrorCallback(UINT msgId, const char* detail, const char* title,
                                       UINT mbFlags, UINT helpId, HINSTANCE langInst) {
    (void)helpId;
    char buf[1024] = {0};
    if (langInst && msgId != 0) {
        char fmt[512] = {0};
        if (LoadStringA(langInst, msgId, fmt, sizeof(fmt)) > 0) {
            _snprintf_s(buf, sizeof(buf), _TRUNCATE, fmt, detail ? detail : "");
        }
    }
    if (buf[0] == '\0') {
        _snprintf_s(buf, sizeof(buf), _TRUNCATE, "Error ID = %u\r\n%s",
                    msgId, detail ? detail : "");
    }
    if (g_headlessMode) {
        fprintf(stderr, "[FSX Host Error] %s: %s\n", (title && *title) ? title : "Flight Simulator X", buf);
        return 0;
    }
    return (DWORD)MessageBoxA(nullptr, buf, (title && *title) ? title : "Flight Simulator X",
                              (mbFlags & 0xFFFFFF7F) | MB_ICONERROR | MB_TASKMODAL);
}

static bool g_isFullscreen = false;
static int  g_resPresetIdx = 0; // 0=Windowed 1280x720, 1=Native FS, 2=1080p, 3=1440p, 4=3440x1440, 5=4K
static RECT g_savedWindowRect = { 100, 100, 1380, 820 };
static DWORD g_savedWindowStyle = WS_OVERLAPPEDWINDOW;

static void ApplyDisplayPreset(HWND hwnd, int presetIdx) {
    if (!hwnd) return;
    g_resPresetIdx = presetIdx;
    HMONITOR hMon = MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST);
    MONITORINFO mi = {};
    mi.cbSize = sizeof(mi);
    GetMonitorInfoA(hMon, &mi);
    int monW = mi.rcMonitor.right - mi.rcMonitor.left;
    int monH = mi.rcMonitor.bottom - mi.rcMonitor.top;

    if (presetIdx == 0) {
        // Windowed 1280x720
        if (g_isFullscreen) {
            SetWindowLongA(hwnd, GWL_STYLE, g_savedWindowStyle);
            SetWindowPos(hwnd, HWND_NOTOPMOST,
                         g_savedWindowRect.left, g_savedWindowRect.top,
                         g_savedWindowRect.right - g_savedWindowRect.left,
                         g_savedWindowRect.bottom - g_savedWindowRect.top,
                         SWP_FRAMECHANGED | SWP_SHOWWINDOW);
            g_isFullscreen = false;
        } else {
            SetWindowPos(hwnd, HWND_NOTOPMOST, 100, 100, 1296, 759, SWP_SHOWWINDOW);
        }
        if (g_pG2dResize) g_pG2dResize(1280, 720);
        SetWindowTextA(hwnd, "Open-FSX (Windowed 1280x720 | Alt+Enter: Fullscreen | Alt+R: Resolution)");
        return;
    }

    int targetW = monW, targetH = monH;
    const char* label = "Native Fullscreen";
    switch (presetIdx) {
    case 1: targetW = monW; targetH = monH; label = "Native Fullscreen"; break;
    case 2: targetW = 1920; targetH = 1080; label = "1080p Fullscreen"; break;
    case 3: targetW = 2560; targetH = 1440; label = "1440p Fullscreen"; break;
    case 4: targetW = 3440; targetH = 1440; label = "3440x1440 Fullscreen"; break;
    case 5: targetW = 3840; targetH = 2160; label = "4K Fullscreen"; break;
    default: break;
    }
    if (!g_isFullscreen) {
        g_savedWindowStyle = static_cast<DWORD>(GetWindowLongA(hwnd, GWL_STYLE));
        GetWindowRect(hwnd, &g_savedWindowRect);
        g_isFullscreen = true;
    }
    SetWindowLongA(hwnd, GWL_STYLE, WS_POPUP | WS_VISIBLE);
    SetWindowPos(hwnd, HWND_TOP, mi.rcMonitor.left, mi.rcMonitor.top, monW, monH,
                 SWP_FRAMECHANGED | SWP_SHOWWINDOW);
    if (g_pG2dResize) g_pG2dResize(static_cast<uint32_t>(targetW), static_cast<uint32_t>(targetH));
    char title[160] = {};
    _snprintf_s(title, sizeof(title), _TRUNCATE,
                "Open-FSX (%s %dx%d | Alt+Enter: Windowed | Alt+R: Cycle Res)", label, targetW, targetH);
    SetWindowTextA(hwnd, title);
}

static LRESULT CALLBACK FS98MainWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
    case WM_SYSKEYDOWN:
        if (wParam == VK_RETURN && (lParam & (1 << 29))) {
            ApplyDisplayPreset(hwnd, g_isFullscreen ? 0 : 1);
            return 0;
        }
        if (wParam == 'R' && (lParam & (1 << 29))) {
            ApplyDisplayPreset(hwnd, (g_resPresetIdx + 1) % 6);
            return 0;
        }
        break;
    case WM_SIZE:
        if (g_pG2dResize && wParam != SIZE_MINIMIZED) {
            g_pG2dResize(LOWORD(lParam), HIWORD(lParam));
        }
        return 0;
    case WM_LBUTTONDOWN:
        g_lBtnDown = true;
        g_lBtnClicked = true;
        g_mouseX = static_cast<int>(static_cast<short>(LOWORD(lParam)));
        g_mouseY = static_cast<int>(static_cast<short>(HIWORD(lParam)));
        return 0;
    case WM_LBUTTONUP:
        g_lBtnDown = false;
        return 0;
    case WM_RBUTTONDOWN:
        g_rBtnDown = true;
        g_rBtnClicked = true;
        g_prevRMouseX = static_cast<int>(static_cast<short>(LOWORD(lParam)));
        g_prevRMouseY = static_cast<int>(static_cast<short>(HIWORD(lParam)));
        return 0;
    case WM_RBUTTONUP:
        g_rBtnDown = false;
        return 0;
    case WM_MOUSEWHEEL:
        g_mouseWheelDelta += GET_WHEEL_DELTA_WPARAM(wParam);
        return 0;
    case WM_MOUSEMOVE:
        g_mouseX = static_cast<int>(static_cast<short>(LOWORD(lParam)));
        g_mouseY = static_cast<int>(static_cast<short>(HIWORD(lParam)));
        if (g_rBtnDown) {
            g_dragDeltaX += (g_mouseX - g_prevRMouseX);
            g_dragDeltaY += (g_mouseY - g_prevRMouseY);
            g_prevRMouseX = g_mouseX;
            g_prevRMouseY = g_mouseY;
        }
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcA(hwnd, msg, wParam, lParam);
    }
}

static HWND create_fs98main_window(HINSTANCE hInstance, int width, int height, bool showWindow) {
    WNDCLASSEXA wc = {};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = FS98MainWndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    wc.lpszClassName = "FS98MAIN";
    RegisterClassExA(&wc);

    RECT rc = {0, 0, width, height};
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowExA(
        0, "FS98MAIN", "Microsoft Flight Simulator X (Clean-Room D3D11)",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
        rc.right - rc.left, rc.bottom - rc.top,
        nullptr, nullptr, hInstance, nullptr);
    if (hwnd && showWindow) {
        ShowWindow(hwnd, SW_SHOW);
        UpdateWindow(hwnd);
    }
    return hwnd;
}

static char g_fsxRoot[MAX_PATH] = "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX";

static bool is_valid_fsx_root(const char* dir) {
    if (!dir || !*dir) return false;
    char probe[MAX_PATH] = {0};
    _snprintf_s(probe, sizeof(probe), _TRUNCATE, "%s\\Scenery", dir);
    DWORD attr = GetFileAttributesA(probe);
    if (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY)) return true;
    _snprintf_s(probe, sizeof(probe), _TRUNCATE, "%s\\Texture", dir);
    attr = GetFileAttributesA(probe);
    return (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY));
}

static void trim_trailing_slashes(char* s) {
    size_t n = strlen(s);
    while (n > 3 && (s[n - 1] == '\\' || s[n - 1] == '/')) {
        s[--n] = '\0';
    }
}

static void resolve_fsx_root(const char* exeDir, const char* lpCmdLine, bool interactive) {
    char cand[MAX_PATH] = {0};

    // 1. --fsx-dir=<path>
    if (lpCmdLine) {
        const char* flag = strstr(lpCmdLine, "--fsx-dir=");
        if (flag) {
            const char* p = flag + 10;
            bool quoted = (*p == '"');
            if (quoted) ++p;
            size_t i = 0;
            while (*p && i + 1 < sizeof(cand)) {
                if (quoted && *p == '"') break;
                if (!quoted && (*p == ' ' || *p == '\t')) break;
                cand[i++] = *p++;
            }
            cand[i] = '\0';
            trim_trailing_slashes(cand);
            if (is_valid_fsx_root(cand)) {
                _snprintf_s(g_fsxRoot, sizeof(g_fsxRoot), _TRUNCATE, "%s", cand);
                SetEnvironmentVariableA("FSX_ROOT", g_fsxRoot);
                return;
            }
        }
    }

    // 2. Existing FSX_ROOT environment variable
    if (GetEnvironmentVariableA("FSX_ROOT", cand, sizeof(cand)) > 0) {
        trim_trailing_slashes(cand);
        if (is_valid_fsx_root(cand)) {
            _snprintf_s(g_fsxRoot, sizeof(g_fsxRoot), _TRUNCATE, "%s", cand);
            return;
        }
    }

    // 3. Saved fsx_path.cfg next to exe
    char cfgPath[MAX_PATH] = {0};
    _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%sfsx_path.cfg", exeDir);
    FILE* fcfg = nullptr;
    if (fopen_s(&fcfg, cfgPath, "r") == 0 && fcfg) {
        if (fgets(cand, sizeof(cand), fcfg)) {
            size_t n = strlen(cand);
            while (n > 0 && (cand[n - 1] == '\r' || cand[n - 1] == '\n' || cand[n - 1] == ' ')) cand[--n] = '\0';
            trim_trailing_slashes(cand);
            if (is_valid_fsx_root(cand)) {
                fclose(fcfg);
                _snprintf_s(g_fsxRoot, sizeof(g_fsxRoot), _TRUNCATE, "%s", cand);
                SetEnvironmentVariableA("FSX_ROOT", g_fsxRoot);
                return;
            }
        }
        fclose(fcfg);
    }

    // 4. Default Steam path
    if (is_valid_fsx_root(g_fsxRoot)) {
        SetEnvironmentVariableA("FSX_ROOT", g_fsxRoot);
        return;
    }

    // 5. Windows Registry (FSX Steam / FSX Boxed)
    const char* regKeys[2] = {
        "Software\\Microsoft\\Microsoft Games\\Flight Simulator - Steam Edition",
        "Software\\Microsoft\\Microsoft Games\\Flight Simulator\\10.0"
    };
    const char* regVals[2] = {"AppPath", "SetupPath"};
    HKEY roots[2] = {HKEY_CURRENT_USER, HKEY_LOCAL_MACHINE};
    for (int r = 0; r < 2; ++r) {
        for (int k = 0; k < 2; ++k) {
            HKEY hk = nullptr;
            if (RegOpenKeyExA(roots[r], regKeys[k], 0, KEY_READ, &hk) == ERROR_SUCCESS) {
                DWORD sz = sizeof(cand), type = 0;
                if (RegQueryValueExA(hk, regVals[k], nullptr, &type, reinterpret_cast<LPBYTE>(cand), &sz) == ERROR_SUCCESS) {
                    cand[sizeof(cand) - 1] = '\0';
                    trim_trailing_slashes(cand);
                    if (is_valid_fsx_root(cand)) {
                        RegCloseKey(hk);
                        _snprintf_s(g_fsxRoot, sizeof(g_fsxRoot), _TRUNCATE, "%s", cand);
                        SetEnvironmentVariableA("FSX_ROOT", g_fsxRoot);
                        return;
                    }
                }
                RegCloseKey(hk);
            }
        }
    }

    // 6. Ask the user via Windows Folder Picker in interactive mode
    if (interactive) {
        HMODULE hShell = LoadLibraryA("shell32.dll");
        HMODULE hOle   = LoadLibraryA("ole32.dll");
        using CoInitFn     = HRESULT(WINAPI*)(LPVOID, DWORD);
        using CoUninitFn   = void(WINAPI*)(void);
        using BrowseFn     = PIDLIST_ABSOLUTE(WINAPI*)(LPBROWSEINFOA);
        using GetPathFn    = BOOL(WINAPI*)(PCIDLIST_ABSOLUTE, LPSTR);
        using CoTaskFreeFn = void(WINAPI*)(LPVOID);
        auto pCoInit     = hOle   ? reinterpret_cast<CoInitFn>(reinterpret_cast<void*>(GetProcAddress(hOle, "CoInitializeEx"))) : nullptr;
        auto pCoUninit   = hOle   ? reinterpret_cast<CoUninitFn>(reinterpret_cast<void*>(GetProcAddress(hOle, "CoUninitialize"))) : nullptr;
        auto pCoTaskFree = hOle   ? reinterpret_cast<CoTaskFreeFn>(reinterpret_cast<void*>(GetProcAddress(hOle, "CoTaskMemFree"))) : nullptr;
        auto pBrowse     = hShell ? reinterpret_cast<BrowseFn>(reinterpret_cast<void*>(GetProcAddress(hShell, "SHBrowseForFolderA"))) : nullptr;
        auto pGetPath    = hShell ? reinterpret_cast<GetPathFn>(reinterpret_cast<void*>(GetProcAddress(hShell, "SHGetPathFromIDListA"))) : nullptr;
        if (pBrowse && pGetPath) {
            if (pCoInit) pCoInit(nullptr, COINIT_APARTMENTTHREADED);
            BROWSEINFOA bi = {};
            bi.lpszTitle = "FSX folder not found at default location.\nSelect your Microsoft Flight Simulator X (FSX) main folder:";
            bi.ulFlags   = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
            PIDLIST_ABSOLUTE pidl = pBrowse(&bi);
            if (pidl) {
                if (pGetPath(pidl, cand)) {
                    trim_trailing_slashes(cand);
                    if (is_valid_fsx_root(cand)) {
                        _snprintf_s(g_fsxRoot, sizeof(g_fsxRoot), _TRUNCATE, "%s", cand);
                        SetEnvironmentVariableA("FSX_ROOT", g_fsxRoot);
                        FILE* fout = nullptr;
                        if (fopen_s(&fout, cfgPath, "w") == 0 && fout) {
                            fprintf(fout, "%s\n", g_fsxRoot);
                            fclose(fout);
                        }
                    }
                }
                if (pCoTaskFree) pCoTaskFree(pidl);
            }
            if (pCoUninit) pCoUninit();
        }
        if (hShell) FreeLibrary(hShell);
        if (hOle)   FreeLibrary(hOle);
    }
}

static const char* fsx_path(char* buf, size_t bufSz, const char* relPath) {
    _snprintf_s(buf, bufSz, _TRUNCATE, "%s\\%s", g_fsxRoot, relPath);
    return buf;
}

static bool prompt_airport_icao(HWND parent, char* outIcao, size_t maxSz) {
    struct DlgState { bool done = false, ok = false; HWND edit = nullptr; char buf[16] = {}; };
    DlgState st;
    _snprintf_s(st.buf, sizeof(st.buf), _TRUNCATE, "%s", (outIcao && *outIcao) ? outIcao : "LGAD");

    static bool reg = false;
    if (!reg) {
        WNDCLASSA wc = {};
        wc.lpfnWndProc = [](HWND hw, UINT msg, WPARAM wp, LPARAM lp) -> LRESULT {
            auto* s = reinterpret_cast<DlgState*>(GetWindowLongPtrA(hw, GWLP_USERDATA));
            if (msg == WM_CREATE) {
                auto* cs = reinterpret_cast<CREATESTRUCTA*>(lp);
                SetWindowLongPtrA(hw, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
                return 0;
            }
            if (msg == WM_COMMAND) {
                if (LOWORD(wp) == 1 && s) {
                    GetWindowTextA(s->edit, s->buf, sizeof(s->buf));
                    s->ok = true;
                    s->done = true;
                    DestroyWindow(hw);
                    return 0;
                }
                if (LOWORD(wp) == 2 && s) {
                    s->done = true;
                    DestroyWindow(hw);
                    return 0;
                }
            }
            if (msg == WM_CLOSE && s) {
                s->done = true;
                DestroyWindow(hw);
                return 0;
            }
            return DefWindowProcA(hw, msg, wp, lp);
        };
        wc.hInstance = GetModuleHandleA(nullptr);
        wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_BTNFACE + 1);
        wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
        wc.lpszClassName = "FSXAirportDlg";
        RegisterClassA(&wc);
        reg = true;
    }

    HWND dlg = CreateWindowExA(WS_EX_DLGMODALFRAME, "FSXAirportDlg", "Go to Airport (Worldwide ICAO)",
                               WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
                               CW_USEDEFAULT, CW_USEDEFAULT, 360, 150, parent, nullptr, GetModuleHandleA(nullptr), &st);
    if (!dlg) return false;
    RECT pr = {}, dr = {};
    GetWindowRect(parent, &pr);
    GetWindowRect(dlg, &dr);
    SetWindowPos(dlg, nullptr, pr.left + (pr.right - pr.left - (dr.right - dr.left)) / 2,
                 pr.top + (pr.bottom - pr.top - (dr.bottom - dr.top)) / 2, 0, 0, SWP_NOSIZE | SWP_NOZORDER);
    CreateWindowA("STATIC", "Enter ICAO (e.g. LGAD, LGAV, LGZA, KSEA, EGLL, KJFK, RJTT):",
                  WS_CHILD | WS_VISIBLE, 14, 12, 324, 34, dlg, nullptr, nullptr, nullptr);
    st.edit = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", st.buf,
                              WS_CHILD | WS_VISIBLE | ES_UPPERCASE | WS_TABSTOP,
                              14, 48, 180, 24, dlg, nullptr, nullptr, nullptr);
    CreateWindowA("BUTTON", "Go", WS_CHILD | WS_VISIBLE | BS_DEFPUSHBUTTON,
                  204, 48, 62, 24, dlg, reinterpret_cast<HMENU>(static_cast<INT_PTR>(1)), nullptr, nullptr);
    CreateWindowA("BUTTON", "Cancel", WS_CHILD | WS_VISIBLE,
                  274, 48, 64, 24, dlg, reinterpret_cast<HMENU>(static_cast<INT_PTR>(2)), nullptr, nullptr);
    SetFocus(st.edit);
    SendMessageA(st.edit, EM_SETSEL, 0, -1);

    EnableWindow(parent, FALSE);
    MSG msg = {};
    while (!st.done && GetMessageA(&msg, nullptr, 0, 0) > 0) {
        if (msg.message == WM_KEYDOWN && msg.wParam == VK_RETURN) {
            SendMessageA(dlg, WM_COMMAND, 1, 0);
            continue;
        }
        if (msg.message == WM_KEYDOWN && msg.wParam == VK_ESCAPE) {
            SendMessageA(dlg, WM_COMMAND, 2, 0);
            continue;
        }
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }
    EnableWindow(parent, TRUE);
    SetForegroundWindow(parent);

    if (st.ok && st.buf[0]) {
        _snprintf_s(outIcao, maxSz, _TRUNCATE, "%s", st.buf);
        return true;
    }
    return false;
}

struct FreeFlightDialogResult {
    int  acIdx = 0;
    char icao[16] = {};
    char destIcao[16] = {};
    int  wxIdx = 3; // Fair Weather
    int  todIdx = 4; // Noon (12:00)
    bool showAtc = false;
    bool shadowsOn = true;
    bool approachLightsOn = true;
    bool showHud = false;
    int  cloudMode = 1; // 0 = Volumetric 3D, 1 = Classic FSX
    bool dynLighting = true; // Tab 2: Dynamic Lighting & Real-Time CSM Shadows
    bool treeShadows = true; // Tab 2: Alpha-tested tree shadows in CSM
    bool hbaoPlus = false;   // Tab 2: NVIDIA HBAO+ Ambient Occlusion (MSAA & DLAA)
    int  aaMode = 0;         // Tab 2: 0 = MSAA 4x (HDR + Karis), 1 = NVIDIA DLAA (Streamline DLSS)
    int  displayPreset = 0;  // Tab 2: 0=Windowed 720p, 1=Native FS, 2=1080p, 3=1440p, 4=3440x1440, 5=4K
};

static bool show_free_flight_dialog(const std::vector<const char*>& acTitles, FreeFlightDialogResult& res) {
    INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_TAB_CLASSES};
    InitCommonControlsEx(&icc);

    struct State {
        bool done = false;
        bool flyNow = false;
        FreeFlightDialogResult* r = nullptr;
        HWND tab = nullptr;
        std::vector<HWND> tab0Ctrls;
        std::vector<HWND> tab1Ctrls;
        HWND cbAc = nullptr, edIcao = nullptr, edDest = nullptr, cbWx = nullptr, cbTod = nullptr;
        HWND chkAtc = nullptr, chkShad = nullptr, chkPapi = nullptr, chkHud = nullptr, cbClouds = nullptr;
        HWND chkDynLight = nullptr;
        HWND chkTreeShadows = nullptr;
        HWND chkHbao = nullptr;
        HWND cmbAaMode = nullptr;
        HWND cmbDisplayPreset = nullptr;
    };
    State st;
    st.r = &res;

    static bool reg = false;
    if (!reg) {
        WNDCLASSA wc = {};
        wc.lpfnWndProc = [](HWND hw, UINT msg, WPARAM wp, LPARAM lp) -> LRESULT {
            auto* s = reinterpret_cast<State*>(GetWindowLongPtrA(hw, GWLP_USERDATA));
            if (msg == WM_CREATE) {
                auto* cs = reinterpret_cast<CREATESTRUCTA*>(lp);
                SetWindowLongPtrA(hw, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
                return 0;
            }
            if (msg == WM_NOTIFY && s && lp) {
                auto* nm = reinterpret_cast<NMHDR*>(lp);
                if (nm->hwndFrom == s->tab && nm->code == TCN_SELCHANGE) {
                    int sel = static_cast<int>(SendMessageA(s->tab, TCM_GETCURSEL, 0, 0));
                    for (HWND c : s->tab0Ctrls) ShowWindow(c, (sel == 0) ? SW_SHOW : SW_HIDE);
                    for (HWND c : s->tab1Ctrls) ShowWindow(c, (sel == 1) ? SW_SHOW : SW_HIDE);
                    return 0;
                }
            }
            if (msg == WM_COMMAND && s) {
                if (LOWORD(wp) == 100) {
                    s->r->acIdx = static_cast<int>(SendMessageA(s->cbAc, CB_GETCURSEL, 0, 0));
                    if (s->r->acIdx < 0) s->r->acIdx = 0;
                    GetWindowTextA(s->edIcao, s->r->icao, sizeof(s->r->icao));
                    GetWindowTextA(s->edDest, s->r->destIcao, sizeof(s->r->destIcao));
                    s->r->wxIdx = static_cast<int>(SendMessageA(s->cbWx, CB_GETCURSEL, 0, 0));
                    if (s->r->wxIdx < 0) s->r->wxIdx = 0;
                    s->r->todIdx = static_cast<int>(SendMessageA(s->cbTod, CB_GETCURSEL, 0, 0));
                    if (s->r->todIdx < 0) s->r->todIdx = 0;
                    s->r->showAtc = (SendMessageA(s->chkAtc, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    s->r->shadowsOn = (SendMessageA(s->chkShad, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    s->r->approachLightsOn = (SendMessageA(s->chkPapi, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    s->r->showHud = (SendMessageA(s->chkHud, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    s->r->cloudMode = static_cast<int>(SendMessageA(s->cbClouds, CB_GETCURSEL, 0, 0));
                    if (s->r->cloudMode < 0) s->r->cloudMode = 0;
                    s->r->dynLighting = (SendMessageA(s->chkDynLight, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    s->r->treeShadows = (SendMessageA(s->chkTreeShadows, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    if (s->chkHbao) s->r->hbaoPlus = (SendMessageA(s->chkHbao, BM_GETCHECK, 0, 0) == BST_CHECKED);
                    if (s->cmbAaMode) s->r->aaMode = static_cast<int>(SendMessageA(s->cmbAaMode, CB_GETCURSEL, 0, 0));
                    if (s->cmbDisplayPreset) s->r->displayPreset = static_cast<int>(SendMessageA(s->cmbDisplayPreset, CB_GETCURSEL, 0, 0));
                    s->flyNow = true;
                    s->done = true;
                    DestroyWindow(hw);
                    return 0;
                }
                if (LOWORD(wp) == 101) {
                    s->flyNow = false;
                    s->done = true;
                    DestroyWindow(hw);
                    return 0;
                }
            }
            if (msg == WM_CLOSE && s) {
                s->flyNow = false;
                s->done = true;
                DestroyWindow(hw);
                return 0;
            }
            return DefWindowProcA(hw, msg, wp, lp);
        };
        wc.hInstance = GetModuleHandleA(nullptr);
        wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_BTNFACE + 1);
        wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
        wc.lpszClassName = "FSXFreeFlightDlg";
        RegisterClassA(&wc);
        reg = true;
    }

    HDC scrDc = GetDC(nullptr);
    int dpiX = scrDc ? GetDeviceCaps(scrDc, LOGPIXELSX) : 96;
    if (scrDc) ReleaseDC(nullptr, scrDc);
    if (dpiX < 96) dpiX = 96;
    auto S = [&](int px) -> int { return MulDiv(px, dpiX, 96); };

    const int W = S(544), H = S(445);
    int sx = (GetSystemMetrics(SM_CXSCREEN) - W) / 2;
    int sy = (GetSystemMetrics(SM_CYSCREEN) - H) / 2;
    HWND dlg = CreateWindowExA(WS_EX_DLGMODALFRAME, "FSXFreeFlightDlg",
                               "Microsoft Flight Simulator X - Free Flight",
                               WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
                               sx, sy, W, H, nullptr, nullptr, GetModuleHandleA(nullptr), &st);
    if (!dlg) return true;

    HFONT hFont = CreateFontA(-S(12), 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                              DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                              CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_SWISS, "Segoe UI");
    if (!hFont) hFont = reinterpret_cast<HFONT>(GetStockObject(DEFAULT_GUI_FONT));
    auto addCtrl = [&](const char* cls, const char* txt, DWORD style, DWORD exStyle,
                       int x, int y, int w, int h, int id) -> HWND {
        HWND cw = CreateWindowExA(exStyle, cls, txt, WS_CHILD | WS_VISIBLE | style,
                                  S(x), S(y), S(w), S(h), dlg, reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),
                                  GetModuleHandleA(nullptr), nullptr);
        if (cw) SendMessageA(cw, WM_SETFONT, reinterpret_cast<WPARAM>(hFont), TRUE);
        return cw;
    };
    auto addTab0 = [&](const char* cls, const char* txt, DWORD style, DWORD exStyle,
                       int x, int y, int w, int h, int id) -> HWND {
        HWND cw = addCtrl(cls, txt, style, exStyle, x, y, w, h, id);
        if (cw) st.tab0Ctrls.push_back(cw);
        return cw;
    };
    auto addTab1 = [&](const char* cls, const char* txt, DWORD style, DWORD exStyle,
                       int x, int y, int w, int h, int id) -> HWND {
        HWND cw = addCtrl(cls, txt, style, exStyle, x, y, w, h, id);
        if (cw) {
            ShowWindow(cw, SW_HIDE);
            st.tab1Ctrls.push_back(cw);
        }
        return cw;
    };

    st.tab = addCtrl(WC_TABCONTROLA, "", WS_CLIPSIBLINGS, 0, 8, 6, 514, 348, 200);
    {
        TCITEMA ti = {};
        ti.mask = TCIF_TEXT;
        char t0[] = "Flight Setup";
        char t1[] = "Graphics && Performance";
        ti.pszText = t0; SendMessageA(st.tab, TCM_INSERTITEMA, 0, reinterpret_cast<LPARAM>(&ti));
        ti.pszText = t1; SendMessageA(st.tab, TCM_INSERTITEMA, 1, reinterpret_cast<LPARAM>(&ti));
    }

    // Tab 0: Flight Setup
    addTab0("BUTTON", "1. Current Aircraft", BS_GROUPBOX, 0, 18, 36, 492, 56, 0);
    st.cbAc = addTab0("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 30, 56, 468, 220, 1);
    for (const char* t : acTitles) {
        SendMessageA(st.cbAc, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(t));
    }
    SendMessageA(st.cbAc, CB_SETCURSEL, res.acIdx, 0);

    addTab0("BUTTON", "2. Departure && Flight Plan", BS_GROUPBOX, 0, 18, 100, 240, 82, 0);
    addTab0("STATIC", "Departure ICAO:", 0, 0, 30, 122, 102, 18, 0);
    st.edIcao = addTab0("EDIT", res.icao, ES_UPPERCASE | WS_TABSTOP, WS_EX_CLIENTEDGE, 138, 119, 106, 22, 2);
    addTab0("STATIC", "Dest ICAO (Opt):", 0, 0, 30, 152, 102, 18, 0);
    st.edDest = addTab0("EDIT", res.destIcao, ES_UPPERCASE | WS_TABSTOP, WS_EX_CLIENTEDGE, 138, 149, 106, 22, 3);

    addTab0("BUTTON", "3. Weather && Time of Day", BS_GROUPBOX, 0, 270, 100, 240, 82, 0);
    addTab0("STATIC", "Weather:", 0, 0, 282, 122, 60, 18, 0);
    st.cbWx = addTab0("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 346, 119, 152, 180, 4);
    const char* kWxItems[11] = {
        "Clear Skies", "Building Storms", "Cold Fronts", "Fair Weather", "Fogged In",
        "Gray and Rainy", "Heavy Snows", "Major Thunderstorm", "Stormy Weather", "Winter Wonderland",
        "Live Weather (METAR)"
    };
    for (int i = 0; i < 11; ++i) SendMessageA(st.cbWx, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(kWxItems[i]));
    SendMessageA(st.cbWx, CB_SETCURSEL, ((res.wxIdx % 11) + 11) % 11, 0);

    addTab0("STATIC", "Time:", 0, 0, 282, 152, 60, 18, 0);
    st.cbTod = addTab0("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 346, 149, 152, 160, 5);
    const char* kTodItems[5] = {"Afternoon (15:00)", "Dusk (18:24)", "Night (22:00)", "Dawn (06:12)", "Noon (12:00)"};
    for (int i = 0; i < 5; ++i) SendMessageA(st.cbTod, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(kTodItems[i]));
    SendMessageA(st.cbTod, CB_SETCURSEL, res.todIdx % 5, 0);

    addTab0("BUTTON", "4. Flight && Cockpit Options", BS_GROUPBOX, 0, 18, 192, 492, 118, 0);
    st.chkAtc  = addTab0("BUTTON", "Launch flight with ATC window open", BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 214, 248, 20, 6);
    st.chkShad = addTab0("BUTTON", "Aircraft Ground Shadows", BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 240, 220, 20, 7);
    st.chkPapi = addTab0("BUTTON", "PAPI && Approach Lights (Daytime)", BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 266, 248, 20, 8);
    st.chkHud  = addTab0("BUTTON", "Show Flight HUD", BS_AUTOCHECKBOX | WS_TABSTOP, 0, 294, 214, 200, 20, 9);
    addTab0("STATIC", "Clouds:", 0, 0, 294, 243, 50, 18, 0);
    st.cbClouds = addTab0("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 348, 240, 150, 120, 10);
    SendMessageA(st.cbClouds, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Volumetric 3D"));
    SendMessageA(st.cbClouds, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Classic FSX"));
    SendMessageA(st.cbClouds, CB_SETCURSEL, res.cloudMode % 2, 0);
    SendMessageA(st.chkAtc,  BM_SETCHECK, res.showAtc ? BST_CHECKED : BST_UNCHECKED, 0);
    SendMessageA(st.chkShad, BM_SETCHECK, res.shadowsOn ? BST_CHECKED : BST_UNCHECKED, 0);
    SendMessageA(st.chkPapi, BM_SETCHECK, res.approachLightsOn ? BST_CHECKED : BST_UNCHECKED, 0);
    SendMessageA(st.chkHud,  BM_SETCHECK, res.showHud ? BST_CHECKED : BST_UNCHECKED, 0);

    addTab0("STATIC", "Keys: Arrows/Numpad Pitch-Roll | F1-F4 Thr | F5-F8 Flaps | G Gear | . Brakes | S/F9-F11",
            SS_CENTER, 0, 16, 320, 496, 26, 0);

    // Tab 1: Graphics & Performance
    addTab1("BUTTON", "Dynamic Lighting & Real-Time Shadows (DX11)", BS_GROUPBOX, 0, 18, 42, 492, 162, 0);
    st.chkDynLight = addTab1("BUTTON", "Enable Dynamic Lighting && Shadows (3-Cascade 4096x4096 CSM)",
                             BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 70, 464, 22, 11);
    SendMessageA(st.chkDynLight, BM_SETCHECK, res.dynLighting ? BST_CHECKED : BST_UNCHECKED, 0);
    st.chkTreeShadows = addTab1("BUTTON", "Enable Alpha-Tested Tree Shadows (Leaf Silhouettes)",
                                BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 96, 464, 22, 12);
    SendMessageA(st.chkTreeShadows, BM_SETCHECK, res.treeShadows ? BST_CHECKED : BST_UNCHECKED, 0);
    st.chkHbao = addTab1("BUTTON", "Enable NVIDIA HBAO+ Ambient Occlusion (MSAA && DLAA)",
                         BS_AUTOCHECKBOX | WS_TABSTOP, 0, 32, 122, 464, 22, 15);
    SendMessageA(st.chkHbao, BM_SETCHECK, res.hbaoPlus ? BST_CHECKED : BST_UNCHECKED, 0);
    addTab1("STATIC",
            "3x 4096x4096 CSM (18m aircraft, 650m airport, 4.5km autogen) + dynamic lights.\r\n"
            "Disable tree shadows/HBAO+/lighting on lower-spec PCs for higher FPS.\r\n"
            "(CLI: --no-dyn-light  --no-tree-shadows  --hbao  --dlaa)",
            0, 0, 32, 150, 462, 46, 0);

    addTab1("BUTTON", "Anti-Aliasing / Upscaling", BS_GROUPBOX, 0, 18, 214, 492, 92, 0);
    addTab1("STATIC", "Mode:", 0, 0, 32, 244, 52, 20, 0);
    st.cmbAaMode = addTab1("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 88, 240, 268, 120, 13);
    SendMessageA(st.cmbAaMode, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("MSAA 4x (HDR + Karis Resolve)"));
    SendMessageA(st.cmbAaMode, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("NVIDIA DLAA (Streamline DLSS Preset K)"));
    SendMessageA(st.cmbAaMode, CB_SETCURSEL, res.aaMode, 0);
    addTab1("STATIC",
            "DLAA uses NVIDIA Streamline (sl.interposer.dll + nvngx_dlss.dll).\r\n"
            "Automatically falls back to MSAA 4x if Streamline/RTX is unavailable. (--dlaa)",
            0, 0, 32, 270, 462, 32, 0);

    addTab1("STATIC", "Display:", 0, 0, 32, 314, 54, 20, 0);
    st.cmbDisplayPreset = addTab1("COMBOBOX", "", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP, 0, 88, 310, 268, 160, 14);
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Windowed 1280x720"));
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Fullscreen Native Monitor"));
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Fullscreen 1080p (1920x1080)"));
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Fullscreen 1440p (2560x1440)"));
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Fullscreen UWQHD (3440x1440)"));
    SendMessageA(st.cmbDisplayPreset, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Fullscreen 4K (3840x2160)"));
    SendMessageA(st.cmbDisplayPreset, CB_SETCURSEL, res.displayPreset, 0);
    addTab1("STATIC", "Alt+Enter = Toggle Fullscreen   |   Alt+R = Cycle Res", 0, 0, 364, 314, 150, 30, 0);

    addCtrl("BUTTON", "FLY NOW!", BS_DEFPUSHBUTTON | WS_TABSTOP, 0, 316, 364, 112, 32, 100);
    addCtrl("BUTTON", "Exit", WS_TABSTOP, 0, 438, 364, 78, 32, 101);

    MSG msg = {};
    while (!st.done && GetMessageA(&msg, nullptr, 0, 0) > 0) {
        if (msg.message == WM_KEYDOWN && msg.wParam == VK_RETURN) {
            SendMessageA(dlg, WM_COMMAND, 100, 0);
            continue;
        }
        if (msg.message == WM_KEYDOWN && msg.wParam == VK_ESCAPE) {
            SendMessageA(dlg, WM_COMMAND, 101, 0);
            continue;
        }
        if (!IsDialogMessageA(dlg, &msg)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
    }
    return st.flyNow;
}

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR lpCmdLine, int nCmdShow) {
    // Ensure 1:1 native pixel resolution on high-DPI / ultrawide (e.g. 3440x1440) monitors
    SetProcessDPIAware();
    int headlessTicks = parse_flag_int(lpCmdLine, "--headless-ticks=", 10);
    if (lpCmdLine && strstr(lpCmdLine, "--headless") != nullptr) {
        g_headlessMode = true;
    }
    int d3d11Frames = parse_flag_int(lpCmdLine, "--d3d11-frames=", 5);
    int verticalSliceFrames = parse_flag_int(lpCmdLine, "--vertical-slice=", 10);
    if (verticalSliceFrames > 0) {
        d3d11Frames = verticalSliceFrames;
    }
    int verifyRenderFrames = parse_flag_int(lpCmdLine, "--verify-render=", 8);
    const bool verifyRender = (verifyRenderFrames > 0);
    if (verifyRender && verifyRenderFrames > d3d11Frames) {
        d3d11Frames = verifyRenderFrames;
    }
    char dumpFramePath[MAX_PATH] = {0};
    const bool hasDumpFrame = parse_flag_str(lpCmdLine, "--dump-frame=", dumpFramePath, sizeof(dumpFramePath));
    const bool automatedD3D11 = (d3d11Frames > 0);
    if (automatedD3D11) {
        g_headlessMode = false;
    }

    char exeDir[MAX_PATH] = {0};
    GetModuleFileNameA(nullptr, exeDir, MAX_PATH);
    if (char* slash = strrchr(exeDir, '\\')) {
        *(slash + 1) = '\0';
    }
    resolve_fsx_root(exeDir, lpCmdLine, !g_headlessMode && !automatedD3D11);

    char apiPath[MAX_PATH] = {0};
    _snprintf_s(apiPath, sizeof(apiPath), _TRUNCATE, "%sAPI.DLL", exeDir);
    HMODULE hApi = LoadLibraryA(apiPath);
    auto pGetApp = hApi ? reinterpret_cast<GetApplicationFn>(
                              reinterpret_cast<void*>(GetProcAddress(hApi, "GetApplication")))
                        : nullptr;
    if (!pGetApp) {
        HostErrorCallback(0x18, nullptr, "", 0, 0x65, nullptr);
        return 1;
    }

    IApplication* app = pGetApp();
    if (!app || !app->Init(hInstance, nCmdShow, 1, HostErrorCallback, lpCmdLine)) {
        if (hApi) FreeLibrary(hApi);
        return 1;
    }

    if (g_headlessMode) {
        const int targetTicks = (headlessTicks > 0) ? headlessTicks : 10;
        uintptr_t completed = 0;
        for (int i = 0; i < targetTicks; ++i) {
            completed = reinterpret_cast<uintptr_t>(app->StepTick());
        }
        app->Shutdown();
        FreeLibrary(hApi);
        return (completed == static_cast<uintptr_t>(targetTicks)) ? 0 : 2;
    }

    bool useExternalMenu = (!automatedD3D11 && !g_headlessMode && (!lpCmdLine || strstr(lpCmdLine, "--no-menu") == nullptr));
    HWND hwnd = app->GetMainWnd(0);
    if (!hwnd) {
        hwnd = create_fs98main_window(hInstance, 1280, 720, !automatedD3D11 && !useExternalMenu);
    }
    if (!hwnd) {
        app->Shutdown();
        FreeLibrary(hApi);
        return 3;
    }

    char g2dPath[MAX_PATH] = {0}, g3dPath[MAX_PATH] = {0};
    char sim1Path[MAX_PATH] = {0}, wxPath[MAX_PATH] = {0}, panelsPath[MAX_PATH] = {0}, terrPath[MAX_PATH] = {0}, sndPath[MAX_PATH] = {0};
    _snprintf_s(g2dPath, sizeof(g2dPath), _TRUNCATE, "%sg2d.dll", exeDir);
    _snprintf_s(g3dPath, sizeof(g3dPath), _TRUNCATE, "%sg3d.dll", exeDir);
    _snprintf_s(sim1Path, sizeof(sim1Path), _TRUNCATE, "%ssim1.dll", exeDir);
    _snprintf_s(wxPath, sizeof(wxPath), _TRUNCATE, "%sweather.dll", exeDir);
    _snprintf_s(panelsPath, sizeof(panelsPath), _TRUNCATE, "%spanels.dll", exeDir);
    _snprintf_s(terrPath, sizeof(terrPath), _TRUNCATE, "%sterrain.dll", exeDir);
    _snprintf_s(sndPath, sizeof(sndPath), _TRUNCATE, "%ssound.dll", exeDir);

    HMODULE hG2d    = LoadLibraryA(g2dPath);
    HMODULE hG3d    = LoadLibraryA(g3dPath);
    HMODULE hSim1   = LoadLibraryA(sim1Path);
    HMODULE hWx     = LoadLibraryA(wxPath);
    HMODULE hPanels = LoadLibraryA(panelsPath);
    HMODULE hTerr   = LoadLibraryA(terrPath);
    HMODULE hSound  = LoadLibraryA(sndPath);
    if (!hG2d || !hG3d) {
        DestroyWindow(hwnd);
        if (hTerr) FreeLibrary(hTerr);
        if (hPanels) FreeLibrary(hPanels);
        if (hWx) FreeLibrary(hWx);
        if (hSim1) FreeLibrary(hSim1);
        if (hG3d) FreeLibrary(hG3d);
        if (hG2d) FreeLibrary(hG2d);
        app->Shutdown();
        FreeLibrary(hApi);
        return 4;
    }

    struct FSX_BGLNavaid {
        char    ident[8];
        char    name[32];
        uint8_t type;
        uint8_t hasDme;
        uint8_t hasGs;
        uint8_t reserved;
        double  latDeg;
        double  lonDeg;
        float   altMeters;
        float   freqKhz;
        float   rangeNm;
        float   magVarDeg;
        float   locHeadingDeg;
        float   locWidthDeg;
        double  gsLatDeg;
        double  gsLonDeg;
        float   gsAltMeters;
        float   gsPitchDeg;
    };

    struct FSX_BGLComFreq {
        char     airportIcao[8];
        char     name[32];
        uint16_t comType;
        uint16_t reserved;
        float    freqMhz;
    };

    struct FSX_NavRadioState {
        int   tuned;
        int   hasDme;
        int   hasGs;
        int   toFrom;
        char  ident[8];
        char  name[32];
        float radialDeg;
        float bearingDeg;
        float cdiDeflection;
        float gsDeflection;
        float dmeNm;
    };

    struct FSX_CockpitGaugeState {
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

    struct FSX_GpsMapSymbol {
        float   xNm, zNm;
        uint8_t kind;
        char    ident[8];
    };

    struct FSX_GpsNearestAirport {
        char  ident[8];
        float distNm;
        float brgDeg;
    };

    struct FSX_GpsMapState {
        double acLatDeg, acLonDeg;
        float  headingDeg, airspeedKts, rangeNm;
        int    navGpsMode;
        int    apMaster, apHdgHold, apNavHold, apAprHold, apAltHold;
        float  apAltTargetFt;
        char   activeWptIdent[8];
        float  activeWptDistNm, activeWptBrgDeg, activeWptDtkDeg, activeWptXteNm;
        int    routeCount, activeLegIdx, symbolCount;
        float  routeXNm[16], routeZNm[16];
        char   routeIdent[16][8];
        FSX_GpsMapSymbol symbols[64];
        int    pageMode; // 0 = MAP, 1 = FPL, 2 = NRST
        int    trackUp;  // 0 = North-Up, 1 = Track-Up
        int    nearestCount;
        FSX_GpsNearestAirport nearest[6];
    };

    using G2DInitFn       = void(__cdecl*)(void);
    using G2DDeinitFn     = void(__cdecl*)(void);
    using G2DAttachFn     = int(__cdecl*)(HWND, uint32_t, uint32_t);
    using G2DBeginFrameFn = int(__cdecl*)(float, float, float, float);
    using G2DPresentFn    = int(__cdecl*)(uint32_t);
    using G2DDrawHudFn    = int(__cdecl*)(float, float, float, float, float, float);
    using G2DLoadPanelFn  = int(__cdecl*)(const char*, const char*);
    using G2DDrawPanelFn  = int(__cdecl*)(const FSX_CockpitGaugeState*);
    using G2DMapPanelFn   = int(__cdecl*)(int, int, float*, float*);
    using G2DDrawGpsFn    = int(__cdecl*)(const FSX_GpsMapState*);
    using G2DHitGpsFn     = int(__cdecl*)(int, int, int, int*, int*);
    using G2DBlitBgraFn   = int(__cdecl*)(float, float, float, float, const void*, int, int);
    using G2DDrawTextFn   = int(__cdecl*)(float, float, const char*, float, float, float, float, float);
    using G2DDrawLineFn   = int(__cdecl*)(float, float, float, float, float, float, float, float, float);
    using G2DDrawRectFn   = int(__cdecl*)(float, float, float, float, float, float, float, float);
    struct FSX_AtcDisplayState {
        char stationTitle[48];
        char lastAtcMsg[128];
        char lastPilotMsg[128];
        char options[6][64];
        int  optionCount;
        int  aiTrafficCount;
        char taxiInfo[64];
    };
    using G2DDrawAtcFn    = int(__cdecl*)(const FSX_AtcDisplayState*);
    struct FSX_LauncherState {
        char aircraftTitle[64];
        char aircraftFolder[32];
        char airportIcao[16];
        char weatherName[32];
        char todLabel[24];
        int  shadowsOn;
        int  approachLightsOn;
        int  hudOn;
    };
    using G2DDrawSetupFn  = int(__cdecl*)(const FSX_LauncherState*);
    using G2DHitSetupFn   = int(__cdecl*)(int, int, int*);
    using G2DReqCapFn     = int(__cdecl*)(void);
    using G2DGetStatsFn   = int(__cdecl*)(FSX_FrameStats*);
    using G2DReqBmpFn     = int(__cdecl*)(const char*);
    using G3DInitFn       = int(__cdecl*)(void);
    using G3DDeinitFn     = void(__cdecl*)(void);
    using G3DRenderFn     = int(__cdecl*)(void);
    using G3DSetAttFn     = void(__cdecl*)(float, float, float);
    using G3DSetPosFn     = void(__cdecl*)(float, float, float);
    using G3DAddRwyFn     = void(__cdecl*)(float, float, float, float, float, float);
    using G3DClearRwyFn   = void(__cdecl*)(void);
    using G3DSetOriginFn  = void(__cdecl*)(double, double);
    using G3DAddTaxiFn    = void(__cdecl*)(float, float, float, float, float, float);
    using G3DAddApronFn   = void(__cdecl*)(const float*, int, float);
    using G3DAddBldgFn    = void(__cdecl*)(float, float, float, float, float, float, float, uint16_t);
    using G3DLoadMdlFn    = int(__cdecl*)(const char*);
    using G3DSetMdlPoseFn = void(__cdecl*)(float, float, float, float, float, float);
    using G3DAddShoreFn   = void(__cdecl*)(float, float, float, float, float, float);
    using G3DChaseCamFn   = void(__cdecl*)(int);
    using G3DAddApBgFn    = void(__cdecl*)(const float*, int, float, double, double);
    using G3DCamLookFn    = void(__cdecl*)(float, float);
    using G3DAnimFn       = void(__cdecl*)(double, double, double, double, double, double, int);
    using G3DAddParkFn    = void(__cdecl*)(float, float, float, float, float);
    using G3DLoadVcFn       = int(__cdecl*)(const char*);
    using G3DCockpitFn      = void(__cdecl*)(int);
    using G3DVcTelFn        = void(__cdecl*)(const FSX_CockpitGaugeState*);
    using G3DApExtraFn      = void(__cdecl*)(int, int, float, float, int);
    using G3DRegStaticMdlFn = int(__cdecl*)(const uint8_t[16], const void*, uint32_t, const char*);
    using G3DAddStaticMdlFn = void(__cdecl*)(const uint8_t[16], float, float, float, float, float, float, float);
    using G3DAddGenBldgFn   = void(__cdecl*)(const FSX_GenericBldgDesc*);
    using G3DAddWindsockFn  = void(__cdecl*)(float, float, float, float, float);
    using G3DAddVecStripFn  = void(__cdecl*)(const float*, int, float, const char*, float);
    using G3DRaycastVcFn    = int(__cdecl*)(int, int, int, int, int*, float*, float*);
    using G3DVcEyeFn        = void(__cdecl*)(float, float, float);
    using G3DSysAnimFn      = void(__cdecl*)(float, float, float, float, float, int, int, int, int);
    using G3DSetCloudModeFn = void(__cdecl*)(int);
    struct FSX_AiDrawState {
        int   slot;
        float wx, wy, wz, pitchDeg, bankDeg, headingDeg;
    };
    using G3DRegAiMdlFn     = int(__cdecl*)(int, const char*);
    using G3DUpdateAiFn     = void(__cdecl*)(const FSX_AiDrawState*, int);
    using G3DSetGfxFn       = void(__cdecl*)(int, int);

    struct FSX_SystemsInput {
        double mixture, propPitch, trim, spoilers;
        int    gearDownCmd, magnetos, masterBattery, alternatorOn, avionicsMaster, fuelSelector, pitotHeat, lightMask;
    };
    struct FSX_SystemsState {
        double gearPos;
        int    gearRetractable, gearWarning;
        double fuelLeftGal, fuelRightGal, fuelCapGal, fuelFlowGph;
        double busVolts, batteryAmps, oilTempC, oilPressPsi, egtDegC, vacuumInHg;
        double trimPos, spoilerPos, mixturePos, propPos;
        int    engineRunning, isJet, isGlider, hasConstantSpeedProp;
        double eyeX, eyeY, eyeZ;
    };

    using SimInitFn       = int(__cdecl*)(void);
    using SimDeinitFn     = void(__cdecl*)(void);
    using SimStepFn       = int(__cdecl*)(double);
    using SimGetStateFn   = int(__cdecl*)(FSX_AircraftState*);
    using SimSetCtrlFn    = void(__cdecl*)(double, double, double, double);
    using SimSetSysFn     = void(__cdecl*)(const FSX_SystemsInput*);
    using SimGetSysFn     = int(__cdecl*)(FSX_SystemsState*);
    using SimSetWindFn    = void(__cdecl*)(double, double, double);
    using SimSetPosFn     = void(__cdecl*)(double, double, double, double);
    using SimLoadCfgFn    = int(__cdecl*)(const char*);
    using SimSetGndFn     = void(__cdecl*)(double);
    using SimGetIntFn     = int(__cdecl*)(void);
    using SimSetFlapsFn   = void(__cdecl*)(double);
    using SimSetIntFn     = void(__cdecl*)(int);
    using SimSetDblFn     = void(__cdecl*)(double);
    using SndInitFn       = int(__cdecl*)(void);
    using SndDeinitFn     = void(__cdecl*)(void);
    using SndListenFn     = void(__cdecl*)(double, double, double, int);
    using SndEngFn        = void(__cdecl*)(double, double);
    using SndWarnFn       = void(__cdecl*)(int, int, int);
    struct FSX_SpatialSoundSource {
        int    kind;
        double x, y, z;
        double speedKts;
    };
    using SndLoadSetFn    = int(__cdecl*)(const char*);
    using SndSpatialFn    = void(__cdecl*)(const FSX_SpatialSoundSource*, int, double);
    using SndEnvFn        = void(__cdecl*)(double, int, int, int, int, int);
    using WxInitFn        = void(__cdecl*)(void);
    using WxDeinitFn      = void(__cdecl*)(void);
    using WxAtAltFn       = int(__cdecl*)(double, FSX_Atmosphere*);
    using WxSetTodFn      = int(__cdecl*)(double);
    using WxSetPresetFn   = int(__cdecl*)(int);
    struct FSX_SkyStateHost {
        double sunDirX, sunDirY, sunDirZ, visibilityMeters, cloudCoverage, windDirDeg, windSpeedKts, timeOfDayHours;
        double cloudBaseM, cloudTopM;
        int    precipType;
        double precipIntensity, turbulence;
    };
    using WxGetSkyFn      = int(__cdecl*)(FSX_SkyStateHost*);
    using PanelsSyncFn    = void(__cdecl*)(double, double, double, double, double, double);
    using PanelsCockpitFn = void(__cdecl*)(double, double, double, int, int, int, int, double, double, int, int);
    using TerrLoadBglFn   = int(__cdecl*)(const char*);
    using TerrGetCountFn  = int32_t(__cdecl*)(void);
    using TerrGetApFn     = int(__cdecl*)(int32_t, FSX_BGLAirport*);
    using TerrGetTaxiFn   = int(__cdecl*)(int32_t, FSX_BGLTaxiPath*);
    using TerrGetApronFn  = int(__cdecl*)(int32_t, FSX_BGLApron*);
    using TerrGetParkFn   = int(__cdecl*)(int32_t, FSX_BGLParking*);
    using TerrLoadRegFn   = int(__cdecl*)(const char*, double, double);
    using TerrFindApFn    = int(__cdecl*)(const char*, const char*, FSX_BGLAirport*);
    using TerrGetObjFn    = int(__cdecl*)(int32_t, FSX_BGLObject*);
    using TerrGetObjDetFn = int(__cdecl*)(int32_t, FSX_BGLObjectDetail*);
    using TerrGetMdlFn    = int(__cdecl*)(const char*, const uint8_t[16], uint8_t*, uint32_t, uint32_t*, char*, int);
    using TerrGetShPtCtFn = int32_t(__cdecl*)(int32_t);
    using TerrGetShPtFn   = int(__cdecl*)(int32_t, int32_t, double*, double*);
    using TerrGetAbInfoFn = int(__cdecl*)(int32_t, double*, int32_t*, int32_t*);
    using TerrGetVecInfoFn= int(__cdecl*)(int32_t, int32_t*, float*, char*, int32_t, int32_t*);
    using TerrGetVecPtFn  = int(__cdecl*)(int32_t, int32_t, double*, double*, float*);
    using TerrGetNavFn    = int(__cdecl*)(int32_t, FSX_BGLNavaid*);
    using TerrGetComFn    = int(__cdecl*)(int32_t, FSX_BGLComFreq*);
    using TerrCompNavFn   = int(__cdecl*)(double, double, double, float, float, int, FSX_NavRadioState*);

    auto pG2dInit   = reinterpret_cast<G2DInitFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(1))));
    auto pG2dDeinit = reinterpret_cast<G2DDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(2))));
    auto pG2dAttach = reinterpret_cast<G2DAttachFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(14))));
    auto pG2dBegin  = reinterpret_cast<G2DBeginFrameFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(15))));
    auto pG2dPres   = reinterpret_cast<G2DPresentFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(16))));
    g_pG2dResize    = reinterpret_cast<G2DResizeFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(17))));
    auto pG2dHud    = reinterpret_cast<G2DDrawHudFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(20))));
    auto pG2dLoadPn = reinterpret_cast<G2DLoadPanelFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(21))));
    auto pG2dDrawPn = reinterpret_cast<G2DDrawPanelFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(22))));
    auto pG2dMapPn  = reinterpret_cast<G2DMapPanelFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(23))));
    auto pG2dGpsMap = reinterpret_cast<G2DDrawGpsFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(24))));
    auto pG2dHitGps = reinterpret_cast<G2DHitGpsFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(25))));
    auto pG2dBlit   = reinterpret_cast<G2DBlitBgraFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(32))));
    auto pG2dText   = reinterpret_cast<G2DDrawTextFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(33))));
    auto pG2dLine   = reinterpret_cast<G2DDrawLineFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(35))));
    auto pG2dRect   = reinterpret_cast<G2DDrawRectFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(36))));
    auto pG2dAtc    = reinterpret_cast<G2DDrawAtcFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(26))));
    auto pG2dDrawSetup = reinterpret_cast<G2DDrawSetupFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(27))));
    auto pG2dHitSetup  = reinterpret_cast<G2DHitSetupFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(28))));
    auto pG2dReqCap    = reinterpret_cast<G2DReqCapFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(29))));
    auto pG2dGetStats  = reinterpret_cast<G2DGetStatsFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(30))));
    auto pG2dReqBmp    = reinterpret_cast<G2DReqBmpFn>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(31))));

    auto pG3dInit   = reinterpret_cast<G3DInitFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(1))));
    auto pG3dDeinit = reinterpret_cast<G3DDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(2))));
    auto pG3dRender = reinterpret_cast<G3DRenderFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(3))));
    auto pG3dSetAtt   = reinterpret_cast<G3DSetAttFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(5))));
    auto pG3dSetPos   = reinterpret_cast<G3DSetPosFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(6))));
    auto pG3dAddRwy   = reinterpret_cast<G3DAddRwyFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(7))));
    auto pG3dClearRwy = reinterpret_cast<G3DClearRwyFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(8))));
    auto pG3dSetOrig  = reinterpret_cast<G3DSetOriginFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(9))));
    auto pG3dAddTaxi  = reinterpret_cast<G3DAddTaxiFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(10))));
    auto pG3dAddApron = reinterpret_cast<G3DAddApronFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(11))));
    using G3DSetNextSurfFn = void(__cdecl*)(uint8_t);
    auto pG3dSetNextSurf = reinterpret_cast<G3DSetNextSurfFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(41))));
    auto pG3dAddBldg  = reinterpret_cast<G3DAddBldgFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(12))));
    auto pG3dLoadMdl  = reinterpret_cast<G3DLoadMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(13))));
    auto pG3dMdlPose  = reinterpret_cast<G3DSetMdlPoseFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(14))));
    auto pG3dAddShore = reinterpret_cast<G3DAddShoreFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(15))));
    auto pG3dChase    = reinterpret_cast<G3DChaseCamFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(16))));
    auto pG3dAddApBg  = reinterpret_cast<G3DAddApBgFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(17))));
    auto pG3dCamLook  = reinterpret_cast<G3DCamLookFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(18))));
    auto pG3dAnim     = reinterpret_cast<G3DAnimFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(19))));
    auto pG3dAddPark  = reinterpret_cast<G3DAddParkFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(20))));
    auto pG3dLoadVc   = reinterpret_cast<G3DLoadVcFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(21))));
    auto pG3dCockpit  = reinterpret_cast<G3DCockpitFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(22))));
    auto pG3dVcTel    = reinterpret_cast<G3DVcTelFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(23))));
    auto pG3dApExtra  = reinterpret_cast<G3DApExtraFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(37))));
    auto pG3dRegSMdl  = reinterpret_cast<G3DRegStaticMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(24))));
    auto pG3dAddSMdl  = reinterpret_cast<G3DAddStaticMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(25))));
    auto pG3dAddGenB  = reinterpret_cast<G3DAddGenBldgFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(26))));
    auto pG3dAddSock  = reinterpret_cast<G3DAddWindsockFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(27))));
    auto pG3dAddVec   = reinterpret_cast<G3DAddVecStripFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(28))));
    auto pG3dRayVc    = reinterpret_cast<G3DRaycastVcFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(29))));
    auto pG3dVcEye    = reinterpret_cast<G3DVcEyeFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(30))));
    auto pG3dSysAnim  = reinterpret_cast<G3DSysAnimFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(31))));
    auto pG3dRegAiMdl = reinterpret_cast<G3DRegAiMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(32))));
    auto pG3dUpdAi    = reinterpret_cast<G3DUpdateAiFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(33))));
    auto pG3dGfx      = reinterpret_cast<G3DSetGfxFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(34))));
    auto pG3dCloudMode = reinterpret_cast<G3DSetCloudModeFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(35))));
    auto pG3dDynLight  = reinterpret_cast<G3DSetCloudModeFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(38))));
    auto pG3dTreeShad  = reinterpret_cast<G3DSetCloudModeFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(39))));
    using G3DSetFmcFn = void(__cdecl*)(const char*, const char*, const char*, int, int, int, double);
    auto pG3dSetFmc    = reinterpret_cast<G3DSetFmcFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(40))));
    auto pG2dSetAaMode = reinterpret_cast<int(__cdecl*)(int)>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(37))));
    auto pG2dSetHbao   = reinterpret_cast<int(__cdecl*)(int)>(reinterpret_cast<void*>(GetProcAddress(hG2d, MAKEINTRESOURCEA(39))));
    struct FSX_JetwayDrawStateHost { float wx, wy, wz, headingDeg, progress; };
    using G3DSetJetwaysFn = void(__cdecl*)(const FSX_JetwayDrawStateHost*, int);
    auto pG3dJetways   = reinterpret_cast<G3DSetJetwaysFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(36))));
    FsxLivingWorld livingWorld;
    FsxTrafficEngine trafficEngine;
    bool jwKeyWasDown = false;

    auto pSimInit   = hSim1 ? reinterpret_cast<SimInitFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pSimDeinit = hSim1 ? reinterpret_cast<SimDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pSimStep   = hSim1 ? reinterpret_cast<SimStepFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(3)))) : nullptr;
    auto pSimState  = hSim1 ? reinterpret_cast<SimGetStateFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(4)))) : nullptr;
    auto pSimCtrl   = hSim1 ? reinterpret_cast<SimSetCtrlFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(5)))) : nullptr;
    auto pSimSetSys = hSim1 ? reinterpret_cast<SimSetSysFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(17)))) : nullptr;
    auto pSimGetSys = hSim1 ? reinterpret_cast<SimGetSysFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(18)))) : nullptr;
    auto pSimWind   = hSim1 ? reinterpret_cast<SimSetWindFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(19)))) : nullptr;
    auto pSimSetPos = hSim1 ? reinterpret_cast<SimSetPosFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(6)))) : nullptr;
    auto pSimCfg    = hSim1 ? reinterpret_cast<SimLoadCfgFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(7)))) : nullptr;
    auto pSimSetGnd = hSim1 ? reinterpret_cast<SimSetGndFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(9)))) : nullptr;
    auto pSimOnGnd  = hSim1 ? reinterpret_cast<SimGetIntFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(10)))) : nullptr;
    auto pSimFlaps  = hSim1 ? reinterpret_cast<SimSetFlapsFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(11)))) : nullptr;
    auto pSimStall  = hSim1 ? reinterpret_cast<SimGetIntFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(13)))) : nullptr;
    auto pSimTd     = hSim1 ? reinterpret_cast<SimGetIntFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(14)))) : nullptr;
    auto pSimBrakes = hSim1 ? reinterpret_cast<SimSetIntFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(15)))) : nullptr;
    auto pSimSetKts = hSim1 ? reinterpret_cast<SimSetDblFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(16)))) : nullptr;

    auto pSndInit   = hSound ? reinterpret_cast<SndInitFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(3)))) : nullptr;
    auto pSndDeinit = hSound ? reinterpret_cast<SndDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(4)))) : nullptr;
    auto pSndListen = hSound ? reinterpret_cast<SndListenFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(5)))) : nullptr;
    auto pSndEng    = hSound ? reinterpret_cast<SndEngFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(7)))) : nullptr;
    auto pSndWarn   = hSound ? reinterpret_cast<SndWarnFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(8)))) : nullptr;
    auto pSndLoadSet= hSound ? reinterpret_cast<SndLoadSetFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(9)))) : nullptr;
    auto pSndSpat   = hSound ? reinterpret_cast<SndSpatialFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(10)))) : nullptr;
    auto pSndEnv    = hSound ? reinterpret_cast<SndEnvFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(11)))) : nullptr;
    using SndSpeakAtcFn = int(__cdecl*)(const char*, double);
    auto pSndSpeakAtc = hSound ? reinterpret_cast<SndSpeakAtcFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(12)))) : nullptr;
    using SndApDiscFn = int(__cdecl*)(void);
    auto pSndApDisc   = hSound ? reinterpret_cast<SndApDiscFn>(reinterpret_cast<void*>(GetProcAddress(hSound, MAKEINTRESOURCEA(13)))) : nullptr;

    auto pWxInit     = hWx ? reinterpret_cast<WxInitFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pWxDeinit   = hWx ? reinterpret_cast<WxDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pWxAtAlt    = hWx ? reinterpret_cast<WxAtAltFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(39)))) : nullptr;
    auto pWxSetTod   = hWx ? reinterpret_cast<WxSetTodFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(40)))) : nullptr;
    auto pWxGetSky   = hWx ? reinterpret_cast<WxGetSkyFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(41)))) : nullptr;
    auto pWxPreset   = hWx ? reinterpret_cast<WxSetPresetFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(42)))) : nullptr;
    using WxFetchMetarFn = int(__cdecl*)(const char*);
    auto pWxLiveMetar = hWx ? reinterpret_cast<WxFetchMetarFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(43)))) : nullptr;
    auto pPanInit    = hPanels ? reinterpret_cast<WxInitFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pPanDeinit  = hPanels ? reinterpret_cast<WxDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pPanSync    = hPanels ? reinterpret_cast<PanelsSyncFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(94)))) : nullptr;
    auto pPanCockpit = hPanels ? reinterpret_cast<PanelsCockpitFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(95)))) : nullptr;

    using TerrGetElevFn   = int(__cdecl*)(double, double, double*);
    auto pTerrElev   = hTerr ? reinterpret_cast<TerrGetElevFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(10)))) : nullptr;
    auto pTerrInit   = hTerr ? reinterpret_cast<WxInitFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pTerrDeinit = hTerr ? reinterpret_cast<WxDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pTerrBgl    = hTerr ? reinterpret_cast<TerrLoadBglFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(23)))) : nullptr;
    auto pTerrCnt    = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(24)))) : nullptr;
    auto pTerrAp     = hTerr ? reinterpret_cast<TerrGetApFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(25)))) : nullptr;
    auto pTerrTaxiCt = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(26)))) : nullptr;
    auto pTerrTaxi   = hTerr ? reinterpret_cast<TerrGetTaxiFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(27)))) : nullptr;
    auto pTerrAprCt  = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(28)))) : nullptr;
    auto pTerrApr    = hTerr ? reinterpret_cast<TerrGetApronFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(29)))) : nullptr;
    auto pTerrObx    = hTerr ? reinterpret_cast<TerrLoadBglFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(30)))) : nullptr;
    auto pTerrObjCt  = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(31)))) : nullptr;
    auto pTerrObj    = hTerr ? reinterpret_cast<TerrGetObjFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(32)))) : nullptr;
    auto pTerrCvx    = hTerr ? reinterpret_cast<TerrLoadBglFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(33)))) : nullptr;
    auto pTerrShCt   = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(35)))) : nullptr;
    auto pTerrShPtCt = hTerr ? reinterpret_cast<TerrGetShPtCtFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(36)))) : nullptr;
    auto pTerrShPt   = hTerr ? reinterpret_cast<TerrGetShPtFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(37)))) : nullptr;
    auto pTerrTrq1   = hTerr ? reinterpret_cast<TerrLoadBglFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(39)))) : nullptr;
    using TerrLoadLcFn = int(__cdecl*)(const char*, const char*, const char*, const char*);
    auto pTerrLc     = hTerr ? reinterpret_cast<TerrLoadLcFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(41)))) : nullptr;
    auto pTerrParkCt = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(44)))) : nullptr;
    auto pTerrPark   = hTerr ? reinterpret_cast<TerrGetParkFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(45)))) : nullptr;
    auto pTerrLoadReg= hTerr ? reinterpret_cast<TerrLoadRegFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(46)))) : nullptr;
    auto pTerrFindAp = hTerr ? reinterpret_cast<TerrFindApFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(47)))) : nullptr;
    auto pTerrObjDet = hTerr ? reinterpret_cast<TerrGetObjDetFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(48)))) : nullptr;
    auto pTerrGetMdl = hTerr ? reinterpret_cast<TerrGetMdlFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(49)))) : nullptr;
    auto pTerrAbCt   = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(51)))) : nullptr;
    auto pTerrAbInfo = hTerr ? reinterpret_cast<TerrGetAbInfoFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(52)))) : nullptr;
    auto pTerrAbPt   = hTerr ? reinterpret_cast<TerrGetShPtFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(53)))) : nullptr;
    auto pTerrVecCt  = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(54)))) : nullptr;
    auto pTerrVecInfo= hTerr ? reinterpret_cast<TerrGetVecInfoFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(55)))) : nullptr;
    auto pTerrVecPt  = hTerr ? reinterpret_cast<TerrGetVecPtFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(56)))) : nullptr;
    auto pTerrNavCt  = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(59)))) : nullptr;
    auto pTerrNav    = hTerr ? reinterpret_cast<TerrGetNavFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(60)))) : nullptr;
    auto pTerrComCt  = hTerr ? reinterpret_cast<TerrGetCountFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(61)))) : nullptr;
    auto pTerrCom    = hTerr ? reinterpret_cast<TerrGetComFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(62)))) : nullptr;
    auto pTerrCompNav= hTerr ? reinterpret_cast<TerrCompNavFn>(reinterpret_cast<void*>(GetProcAddress(hTerr, MAKEINTRESOURCEA(64)))) : nullptr;

    pG2dInit();
    if (pG2dAttach(hwnd, 1280, 720) != 0 || pG3dInit() != 0) {
        if (pG3dDeinit) pG3dDeinit();
        if (pG2dDeinit) pG2dDeinit();
        DestroyWindow(hwnd);
        if (hPanels) FreeLibrary(hPanels);
        if (hWx) FreeLibrary(hWx);
        if (hSim1) FreeLibrary(hSim1);
        FreeLibrary(hG3d);
        FreeLibrary(hG2d);
        app->Shutdown();
        FreeLibrary(hApi);
        return 5;
    }

    if (pSimInit) {
        pSimInit();
        char c172Cfg[MAX_PATH] = {0};
        fsx_path(c172Cfg, sizeof(c172Cfg), "SimObjects\\Airplanes\\C172\\aircraft.cfg");
        if (pSimCfg) pSimCfg(c172Cfg);
    }
    if (pWxInit)  pWxInit();
    if (pPanInit) pPanInit();
    if (pTerrInit) pTerrInit();
    if (pSndInit) {
        pSndInit();
        if (pSndListen) pSndListen(0.0, 0.0, 0.0, automatedD3D11 ? 1 : 0);
    }
    CleanSimConnectServer simConnectSrv;
    CleanMultiplayerNode  mpNode;
    std::vector<FSX_MultiplayerPacket> mpPeers;
    if (!automatedD3D11) {
        simConnectSrv.start(5050);
        uint16_t mpPort = static_cast<uint16_t>(parse_flag_int(lpCmdLine, "--mp-port=", 5051));
        char mpPeerHost[64] = {};
        uint16_t mpPeerPort = 0;
        if (lpCmdLine) {
            if (const char* mpArg = strstr(lpCmdLine, "--mp-peer=")) {
                const char* v = mpArg + 10;
                const char* colon = strchr(v, ':');
                if (colon && colon > v) {
                    size_t hlen = static_cast<size_t>(colon - v);
                    if (hlen >= sizeof(mpPeerHost)) hlen = sizeof(mpPeerHost) - 1;
                    memcpy(mpPeerHost, v, hlen);
                    mpPeerHost[hlen] = '\0';
                    mpPeerPort = static_cast<uint16_t>(atoi(colon + 1));
                }
            }
        }
        mpNode.start(mpPort, mpPeerHost[0] ? mpPeerHost : nullptr, mpPeerPort);
    }

    // Worldwide FSX Scenery Loader (defaults to LGAD Andravida, or --icao=XXXX)
    double rwySpawnLat = 47.4502, rwySpawnLon = -122.3088, rwySpawnAlt = 10.0, rwySpawnHdg = 360.0;
    double originLat = 47.4502;
    double originLon = -122.3088;
    char activeIcao[16] = "LGAD";
    int lastStreamCc = -1, lastStreamRr = -1;

    if (lpCmdLine) {
        if (const char* pIcao = strstr(lpCmdLine, "--icao=")) {
            const char* v = pIcao + 7;
            size_t k = 0;
            while (*v && *v != ' ' && *v != '\t' && k + 1 < sizeof(activeIcao)) {
                activeIcao[k++] = static_cast<char>(toupper(static_cast<unsigned char>(*v++)));
            }
            activeIcao[k] = '\0';
        } else if (strstr(lpCmdLine, "LGZA")) {
            _snprintf_s(activeIcao, sizeof(activeIcao), _TRUNCATE, "LGZA");
        }
    }

    auto populate_g3d_from_terrain = [&](double apAlt, double apRwyHdg) {
        if (pG3dClearRwy) pG3dClearRwy();
        const double mPerLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);
        int32_t apCount = pTerrCnt ? pTerrCnt() : 0;
        for (int32_t i = 0; i < apCount; ++i) {
            FSX_BGLAirport ap = {};
            if (pTerrAp && pTerrAp(i, &ap) == 0) {
                float apX = static_cast<float>((ap.lonDeg - originLon) * mPerLon);
                float apZ = static_cast<float>((ap.latDeg - originLat) * 111130.55);
                if (apX * apX + apZ * apZ < 60000.0f * 60000.0f) {
                    for (int r = 0; r < ap.runwayCount; ++r) {
                        float rx = static_cast<float>((ap.runways[r].lonDeg - originLon) * mPerLon);
                        float rz = static_cast<float>((ap.runways[r].latDeg - originLat) * 111130.55);
                        if (pG3dAddRwy) {
                            if (pG3dSetNextSurf) pG3dSetNextSurf(ap.runways[r].surface);
                            pG3dAddRwy(rx, rz, ap.runways[r].altMeters,
                                       ap.runways[r].lengthMeters, ap.runways[r].widthMeters,
                                       ap.runways[r].headingDeg);
                        }
                    }
                }
            }
        }
        if (pTerrAprCt && pTerrApr && pG3dAddApron) {
            int32_t aprCt = pTerrAprCt();
            for (int32_t i = 0; i < aprCt; ++i) {
                FSX_BGLApron apr = {};
                if (pTerrApr(i, &apr) == 0 && apr.vertexCount >= 3) {
                    float xz[256];
                    int32_t vc = (apr.vertexCount <= 128) ? apr.vertexCount : 128;
                    for (int32_t v = 0; v < vc; ++v) {
                        xz[v * 2]     = static_cast<float>((apr.lonDeg[v] - originLon) * mPerLon);
                        xz[v * 2 + 1] = static_cast<float>((apr.latDeg[v] - originLat) * 111130.55);
                    }
                    if (xz[0] * xz[0] + xz[1] * xz[1] < 60000.0f * 60000.0f) {
                        if (pG3dSetNextSurf) pG3dSetNextSurf(apr.surface);
                        pG3dAddApron(xz, vc, apr.altMeters);
                    }
                }
            }
        }
        if (pTerrTaxiCt && pTerrTaxi && pG3dAddTaxi) {
            int32_t txCt = pTerrTaxiCt();
            for (int32_t i = 0; i < txCt; ++i) {
                FSX_BGLTaxiPath tp = {};
                if (pTerrTaxi(i, &tp) == 0) {
                    float x0 = static_cast<float>((tp.startLonDeg - originLon) * mPerLon);
                    float z0 = static_cast<float>((tp.startLatDeg - originLat) * 111130.55);
                    float x1 = static_cast<float>((tp.endLonDeg - originLon) * mPerLon);
                    float z1 = static_cast<float>((tp.endLatDeg - originLat) * 111130.55);
                    if (x0 * x0 + z0 * z0 < 60000.0f * 60000.0f) {
                        if (pG3dSetNextSurf) pG3dSetNextSurf(tp.surface);
                        pG3dAddTaxi(x0, z0, x1, z1, tp.altMeters, tp.widthMeters);
                    }
                }
            }
        }
        if (pTerrParkCt && pTerrPark && pG3dAddPark) {
            int32_t pkCt = pTerrParkCt();
            for (int32_t i = 0; i < pkCt; ++i) {
                FSX_BGLParking pk = {};
                if (pTerrPark(i, &pk) == 0) {
                    float px = static_cast<float>((pk.lonDeg - originLon) * mPerLon);
                    float pz = static_cast<float>((pk.latDeg - originLat) * 111130.55);
                    if (px * px + pz * pz < 60000.0f * 60000.0f) {
                        pG3dAddPark(px, pz, pk.altMeters, pk.radiusMeters, pk.headingDeg);
                    }
                }
            }
        }
        if (pTerrObjCt && pTerrObjDet && (pG3dRegSMdl || pG3dAddGenB || pG3dAddBldg)) {
            int32_t objCt = pTerrObjCt();
            std::vector<uint8_t> mdlScratch;
            for (int32_t i = 0; i < objCt; ++i) {
                FSX_BGLObjectDetail det = {};
                if (pTerrObjDet(i, &det) != 0) continue;
                float ox = static_cast<float>((det.lonDeg - originLon) * mPerLon);
                float oz = static_cast<float>((det.latDeg - originLat) * 111130.55);
                if (ox * ox + oz * oz >= 60000.0f * 60000.0f) continue;

                double gndElev = apAlt;
                if ((det.flags & 1u) != 0 && pTerrElev) {
                    double e = 0.0;
                    if (pTerrElev(det.latDeg, det.lonDeg, &e) == 0) gndElev = e;
                }
                float oy = ((det.flags & 1u) != 0) ? (static_cast<float>(gndElev) + det.altMeters) : det.altMeters;

                if (det.typeId == 0x000b && pTerrGetMdl && pG3dRegSMdl && pG3dAddSMdl) {
                    uint32_t mSize = 0;
                    char mTexDir[MAX_PATH] = {};
                    int q = pTerrGetMdl(g_fsxRoot, det.guid, nullptr, 0, &mSize, mTexDir, sizeof(mTexDir));
                    if ((q == 1 || q == 0) && mSize >= 24 && mSize <= 32u * 1024u * 1024u) {
                        mdlScratch.resize(mSize);
                        if (pTerrGetMdl(g_fsxRoot, det.guid, mdlScratch.data(), mSize, &mSize, mTexDir, sizeof(mTexDir)) == 0) {
                            if (pG3dRegSMdl(det.guid, mdlScratch.data(), mSize, mTexDir) == 0) {
                                pG3dAddSMdl(det.guid, ox, oy, oz, det.pitchDeg, det.bankDeg, det.headingDeg, det.scale);
                                continue;
                            }
                        }
                    }
                    if (pG3dAddBldg) {
                        float s = det.scale;
                        pG3dAddBldg(ox, oz, oy, 24.0f * s, 18.0f * s, 12.0f * s, det.headingDeg, det.typeId);
                    }
                } else if (det.typeId == 0x000a && pG3dAddGenB && det.sizeX > 0 && det.sizeZ > 0) {
                    FSX_GenericBldgDesc gd = {};
                    gd.wx = ox; gd.wy = oy; gd.wz = oz;
                    gd.headingDeg = det.headingDeg; gd.scale = det.scale;
                    gd.gbShape = det.gbShape; gd.sizeX = det.sizeX; gd.sizeZ = det.sizeZ;
                    gd.botTex = det.botTex; gd.sizeBotY = det.sizeBotY; gd.texBotX = det.texBotX; gd.texBotZ = det.texBotZ;
                    gd.winTex = det.winTex; gd.sizeWinY = det.sizeWinY; gd.texWinX = det.texWinX; gd.texWinY = det.texWinY; gd.texWinZ = det.texWinZ;
                    gd.topTex = det.topTex; gd.sizeTopY = det.sizeTopY; gd.texTopX = det.texTopX; gd.texTopZ = det.texTopZ;
                    gd.roofTex = det.roofTex; gd.texRoofX = det.texRoofX; gd.texRoofZ = det.texRoofZ;
                    gd.sizeRoofY = det.sizeRoofY; gd.texRoofY = det.texRoofY;
                    gd.gableTex = det.gableTex; gd.texGable = det.texGable;
                    pG3dAddGenB(&gd);
                } else if (det.typeId == 0x000c && pG3dAddSock) {
                    pG3dAddSock(ox, oy, oz, det.poleHeight, det.sockLength);
                }
            }
        }
        std::vector<double> abCentroidsLat, abCentroidsLon;
        if (pG3dAddApBg && pTerrAbCt && pTerrAbInfo && pTerrAbPt) {
            int32_t abCt = pTerrAbCt();
            for (int32_t i = 0; i < abCt; ++i) {
                double abAlt = 0.0;
                int32_t abFlags = 0, ptCt = 0;
                if (pTerrAbInfo(i, &abAlt, &abFlags, &ptCt) != 0 || ptCt < 3) continue;
                std::vector<float> xz;
                xz.reserve(static_cast<size_t>(ptCt) * 2u);
                double sumLat = 0.0, sumLon = 0.0;
                bool inRange = false;
                for (int32_t p = 0; p < ptCt; ++p) {
                    double lat = 0.0, lon = 0.0;
                    if (pTerrAbPt(i, p, &lat, &lon) == 0) {
                        float ax = static_cast<float>((lon - originLon) * mPerLon);
                        float az = static_cast<float>((lat - originLat) * 111130.55);
                        if (ax * ax + az * az < 60000.0f * 60000.0f) inRange = true;
                        xz.push_back(ax);
                        xz.push_back(az);
                        sumLat += lat; sumLon += lon;
                    }
                }
                if (inRange && xz.size() >= 6) {
                    double cLat = sumLat / static_cast<double>(xz.size() / 2);
                    double cLon = sumLon / static_cast<double>(xz.size() / 2);
                    abCentroidsLat.push_back(cLat);
                    abCentroidsLon.push_back(cLon);
                    if ((abFlags & 4) != 0) {
                        pG3dAddApBg(xz.data(), static_cast<int>(xz.size() / 2), static_cast<float>(abAlt), cLat, cLon);
                    }
                }
            }
        }
        if (pG3dAddApBg && pTerrAp) {
            struct Pt2 { float x, z; };
            auto cross2 = [](const Pt2& O, const Pt2& A, const Pt2& B) {
                return (A.x - O.x) * (B.z - O.z) - (A.z - O.z) * (B.x - O.x);
            };
            for (int32_t i = 0; i < apCount; ++i) {
                FSX_BGLAirport ap = {};
                if (pTerrAp(i, &ap) != 0) continue;
                float apX = static_cast<float>((ap.lonDeg - originLon) * mPerLon);
                float apZ = static_cast<float>((ap.latDeg - originLat) * 111130.55);
                if (apX * apX + apZ * apZ >= 60000.0f * 60000.0f) continue;

                // Skip convex fallback if real CVX Airport_Backgrounds polygon covers this airport
                bool coveredByCvx = false;
                for (size_t c = 0; c < abCentroidsLat.size(); ++c) {
                    double dLatM = (abCentroidsLat[c] - ap.latDeg) * 111130.55;
                    double dLonM = (abCentroidsLon[c] - ap.lonDeg) * mPerLon;
                    if (dLatM * dLatM + dLonM * dLonM < 2500.0 * 2500.0) { coveredByCvx = true; break; }
                }
                if (coveredByCvx) continue;

                std::vector<Pt2> pts;
                for (int r = 0; r < ap.runwayCount; ++r) {
                    float rx = static_cast<float>((ap.runways[r].lonDeg - originLon) * mPerLon);
                    float rz = static_cast<float>((ap.runways[r].latDeg - originLat) * 111130.55);
                    float rad = ap.runways[r].headingDeg * 0.017453292519943295f;
                    float fx = sinf(rad), fz = cosf(rad);
                    float rightX = cosf(rad), rightZ = -sinf(rad);
                    float hl = ap.runways[r].lengthMeters * 0.5f + 120.0f;
                    float hw = ap.runways[r].widthMeters * 0.5f + 120.0f;
                    pts.push_back({rx - rightX * hw - fx * hl, rz - rightZ * hw - fz * hl});
                    pts.push_back({rx + rightX * hw - fx * hl, rz + rightZ * hw - fz * hl});
                    pts.push_back({rx + rightX * hw + fx * hl, rz + rightZ * hw + fz * hl});
                    pts.push_back({rx - rightX * hw + fx * hl, rz - rightZ * hw + fz * hl});
                }
                if (pTerrAprCt && pTerrApr) {
                    int32_t aprCt = pTerrAprCt();
                    for (int32_t a = 0; a < aprCt; ++a) {
                        FSX_BGLApron apr = {};
                        if (pTerrApr(a, &apr) == 0 && apr.vertexCount >= 3) {
                            float ax0 = static_cast<float>((apr.lonDeg[0] - originLon) * mPerLon);
                            float az0 = static_cast<float>((apr.latDeg[0] - originLat) * 111130.55);
                            if ((ax0 - apX) * (ax0 - apX) + (az0 - apZ) * (az0 - apZ) < 4000.0f * 4000.0f) {
                                for (int32_t v = 0; v < apr.vertexCount; ++v) {
                                    pts.push_back({static_cast<float>((apr.lonDeg[v] - originLon) * mPerLon),
                                                   static_cast<float>((apr.latDeg[v] - originLat) * 111130.55)});
                                }
                            }
                        }
                    }
                }
                if (pTerrTaxiCt && pTerrTaxi) {
                    int32_t txCt = pTerrTaxiCt();
                    for (int32_t t = 0; t < txCt; ++t) {
                        FSX_BGLTaxiPath tp = {};
                        if (pTerrTaxi(t, &tp) == 0) {
                            float x0 = static_cast<float>((tp.startLonDeg - originLon) * mPerLon);
                            float z0 = static_cast<float>((tp.startLatDeg - originLat) * 111130.55);
                            if ((x0 - apX) * (x0 - apX) + (z0 - apZ) * (z0 - apZ) < 4000.0f * 4000.0f) {
                                pts.push_back({x0, z0});
                                pts.push_back({static_cast<float>((tp.endLonDeg - originLon) * mPerLon),
                                               static_cast<float>((tp.endLatDeg - originLat) * 111130.55)});
                            }
                        }
                    }
                }
                if (pts.size() < 3) continue;
                std::sort(pts.begin(), pts.end(), [](const Pt2& a, const Pt2& b) {
                    return (a.x < b.x) || (a.x == b.x && a.z < b.z);
                });
                std::vector<Pt2> hull(2 * pts.size());
                size_t k = 0;
                for (size_t j = 0; j < pts.size(); ++j) {
                    while (k >= 2 && cross2(hull[k - 2], hull[k - 1], pts[j]) <= 0.0f) --k;
                    hull[k++] = pts[j];
                }
                for (size_t j = pts.size() - 1, t = k + 1; j > 0; --j) {
                    while (k >= t && cross2(hull[k - 2], hull[k - 1], pts[j - 1]) <= 0.0f) --k;
                    hull[k++] = pts[j - 1];
                }
                hull.resize(k > 1 ? k - 1 : k);
                if (hull.size() < 3) continue;

                float cx = 0.0f, cz = 0.0f;
                for (const auto& p : hull) { cx += p.x; cz += p.z; }
                cx /= static_cast<float>(hull.size());
                cz /= static_cast<float>(hull.size());

                std::vector<float> xz;
                xz.reserve(hull.size() * 2);
                for (const auto& p : hull) {
                    float dx = p.x - cx, dz = p.z - cz;
                    float d = sqrtf(dx * dx + dz * dz);
                    float pad = (d > 1.0f) ? (180.0f / d) : 0.0f;
                    xz.push_back(p.x + dx * pad);
                    xz.push_back(p.z + dz * pad);
                }
                pG3dAddApBg(xz.data(), static_cast<int>(hull.size()), ap.altMeters, ap.latDeg, ap.lonDeg);
            }
        }
        if (pTerrVecCt && pTerrVecInfo && pTerrVecPt && pG3dAddVec) {
            int32_t vecCt = pTerrVecCt();
            for (int32_t i = 0; i < vecCt; ++i) {
                int32_t kind = 0, ptCt = 0;
                float widthM = 12.0f;
                char texBuf[64] = {};
                if (pTerrVecInfo(i, &kind, &widthM, texBuf, sizeof(texBuf), &ptCt) != 0 || ptCt < 2) continue;
                if (kind == 4) continue; // Skip Utility pylon corridor masks on ground texture
                std::vector<float> xz;
                xz.reserve(static_cast<size_t>(ptCt) * 2u);
                bool inRange = false;
                for (int32_t p = 0; p < ptCt; ++p) {
                    double lat = 0.0, lon = 0.0;
                    float altM = 0.0f;
                    if (pTerrVecPt(i, p, &lat, &lon, &altM) == 0) {
                        float vx = static_cast<float>((lon - originLon) * mPerLon);
                        float vz = static_cast<float>((lat - originLat) * 111130.55);
                        if (vx * vx + vz * vz < 35000.0f * 35000.0f) inRange = true;
                        xz.push_back(vx);
                        xz.push_back(vz);
                    }
                }
                if (inRange && xz.size() >= 4) {
                    float yBias = (kind == 1) ? 0.30f : ((kind == 3) ? 0.25f : 0.22f);
                    pG3dAddVec(xz.data(), static_cast<int>(xz.size() / 2), widthM, texBuf, yBias);
                }
            }
        }
        if (pTerrShCt && pTerrShPtCt && pTerrShPt && pG3dAddShore) {
            int32_t shCt = pTerrShCt();
            for (int32_t i = 0; i < shCt; ++i) {
                int32_t ptCt = pTerrShPtCt(i);
                double prevLat = 0, prevLon = 0;
                for (int32_t p = 0; p < ptCt; ++p) {
                    double lat = 0, lon = 0;
                    if (pTerrShPt(i, p, &lat, &lon) == 0) {
                        if (p > 0) {
                            float x0 = static_cast<float>((prevLon - originLon) * mPerLon);
                            float z0 = static_cast<float>((prevLat - originLat) * 111130.55);
                            float x1 = static_cast<float>((lon - originLon) * mPerLon);
                            float z1 = static_cast<float>((lat - originLat) * 111130.55);
                            if (x0 * x0 + z0 * z0 < 60000.0f * 60000.0f) {
                                pG3dAddShore(x0, z0, x1, z1, 0.5f, 18.0f);
                            }
                        }
                        prevLat = lat; prevLon = lon;
                    }
                }
            }
        }
    };

    auto load_airport_worldwide = [&](const char* icao, bool airborneInit) -> bool {
        FSX_BGLAirport spawnAp = {};
        if (!pTerrFindAp || pTerrFindAp(g_fsxRoot, icao, &spawnAp) != 0) return false;
        originLat = spawnAp.latDeg;
        originLon = spawnAp.lonDeg;
        _snprintf_s(activeIcao, sizeof(activeIcao), _TRUNCATE, "%s", spawnAp.icao);
        lastStreamCc = static_cast<int>(floor((originLon + 180.0) / 3.75));
        lastStreamRr = static_cast<int>(floor((90.0 - originLat) / 2.8125));
        if (pG3dSetOrig) pG3dSetOrig(originLat, originLon);

        double rwyHdg = (spawnAp.runwayCount > 0) ? spawnAp.runways[0].headingDeg : 167.0;
        double rwyLen = (spawnAp.runwayCount > 0) ? spawnAp.runways[0].lengthMeters : 2200.0;
        double backRad = (rwyHdg + 180.0) * (3.14159265358979323846 / 180.0);
        double rwyLat = (spawnAp.runwayCount > 0) ? spawnAp.runways[0].latDeg : originLat;
        double rwyLon = (spawnAp.runwayCount > 0) ? spawnAp.runways[0].lonDeg : originLon;
        rwySpawnLat = rwyLat + ((rwyLen * 0.42) * cos(backRad)) / 111130.55;
        rwySpawnLon = rwyLon + ((rwyLen * 0.42) * sin(backRad)) / (111130.55 * cos(originLat * 3.14159265358979323846 / 180.0));
        rwySpawnAlt = spawnAp.altMeters;
        rwySpawnHdg = rwyHdg;
        if (airborneInit) {
            double spawnLat = originLat + (2500.0 * cos(backRad)) / 111130.55;
            double spawnLon = originLon + (2500.0 * sin(backRad)) / (111130.55 * cos(originLat * 3.14159265358979323846 / 180.0));
            if (pSimSetPos) pSimSetPos(spawnLat, spawnLon, rwySpawnAlt + 280.0, rwyHdg);
            if (pSimSetKts) pSimSetKts(90.0);
        }
        populate_g3d_from_terrain(spawnAp.altMeters, rwyHdg);
        return true;
    };

    load_airport_worldwide(activeIcao, true);

    struct AircraftEntry {
        char folder[64];
        char title[128];
        char cfgPath[MAX_PATH];
        char extMdlPath[MAX_PATH];
        char vcMdlPath[MAX_PATH];
        char panelDayPath[MAX_PATH];
        char panelNightPath[MAX_PATH];
    };
    std::vector<AircraftEntry> aircraftList;
    auto trimStr = [](char* s) {
        char* p = s;
        while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
        if (p != s) memmove(s, p, strlen(p) + 1);
        size_t l = strlen(s);
        while (l > 0 && isspace(static_cast<unsigned char>(s[l - 1]))) s[--l] = '\0';
    };
    auto readIniVal = [&](const char* path, const char* targetSec, const char* targetKey, char* out, size_t outSz) -> bool {
        out[0] = '\0';
        FILE* fp = nullptr;
        if (fopen_s(&fp, path, "r") != 0 || !fp) return false;
        char line[512] = {}, sec[64] = {};
        bool found = false;
        while (fgets(line, sizeof(line), fp)) {
            if (char* sc = strchr(line, ';')) *sc = '\0';
            if (char* sl = strstr(line, "//")) *sl = '\0';
            trimStr(line);
            if (!line[0]) continue;
            if (line[0] == '[') {
                char* rb = strchr(line, ']');
                if (rb) {
                    *rb = '\0';
                    _snprintf_s(sec, sizeof(sec), _TRUNCATE, "%s", line + 1);
                    for (char* c = sec; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
                }
                continue;
            }
            if (_stricmp(sec, targetSec) != 0) continue;
            char* eq = strchr(line, '=');
            if (!eq) continue;
            *eq = '\0';
            char* k = line; char* v = eq + 1;
            trimStr(k); trimStr(v);
            if (_stricmp(k, targetKey) == 0) {
                _snprintf_s(out, outSz, _TRUNCATE, "%s", v);
                found = true;
                break;
            }
        }
        fclose(fp);
        return found;
    };
    {
        char airGlob[MAX_PATH] = {};
        fsx_path(airGlob, sizeof(airGlob), "SimObjects\\Airplanes\\*");
        WIN32_FIND_DATAA fd = {};
        HANDLE hf = FindFirstFileA(airGlob, &fd);
        if (hf != INVALID_HANDLE_VALUE) {
            do {
                if ((fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) continue;
                if (fd.cFileName[0] == '.') continue;
                char cfg[MAX_PATH] = {};
                _snprintf_s(cfg, sizeof(cfg), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\aircraft.cfg", g_fsxRoot, fd.cFileName);
                if (GetFileAttributesA(cfg) == INVALID_FILE_ATTRIBUTES) continue;
                char mCfg[MAX_PATH] = {}, normM[128] = {}, intM[128] = {};
                _snprintf_s(mCfg, sizeof(mCfg), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\model\\model.cfg", g_fsxRoot, fd.cFileName);
                readIniVal(mCfg, "models", "normal", normM, sizeof(normM));
                readIniVal(mCfg, "models", "interior", intM, sizeof(intM));
                if (!normM[0]) continue;
                auto ensureMdlExt = [](char* name, size_t cap) {
                    size_t n = strlen(name);
                    if (n > 0 && (n < 4 || _stricmp(name + n - 4, ".mdl") != 0)) {
                        _snprintf_s(name + n, cap - n, _TRUNCATE, ".mdl");
                    }
                };
                ensureMdlExt(normM, sizeof(normM));
                if (intM[0]) ensureMdlExt(intM, sizeof(intM));

                AircraftEntry ac = {};
                _snprintf_s(ac.folder, sizeof(ac.folder), _TRUNCATE, "%s", fd.cFileName);
                _snprintf_s(ac.cfgPath, sizeof(ac.cfgPath), _TRUNCATE, "%s", cfg);
                if (!readIniVal(cfg, "fltsim.0", "title", ac.title, sizeof(ac.title))) {
                    _snprintf_s(ac.title, sizeof(ac.title), _TRUNCATE, "%s", fd.cFileName);
                }
                _snprintf_s(ac.extMdlPath, sizeof(ac.extMdlPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\model\\%s", g_fsxRoot, fd.cFileName, normM);
                if (intM[0]) {
                    _snprintf_s(ac.vcMdlPath, sizeof(ac.vcMdlPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\model\\%s", g_fsxRoot, fd.cFileName, intM);
                }
                char pCfg[MAX_PATH] = {}, pFile[128] = {};
                _snprintf_s(pCfg, sizeof(pCfg), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\panel\\panel.cfg", g_fsxRoot, fd.cFileName);
                if (!readIniVal(pCfg, "Window00", "file_1024", pFile, sizeof(pFile))) {
                    readIniVal(pCfg, "Window00", "file", pFile, sizeof(pFile));
                }
                if (pFile[0]) {
                    _snprintf_s(ac.panelDayPath, sizeof(ac.panelDayPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\panel\\%s", g_fsxRoot, fd.cFileName, pFile);
                }
                if (!ac.panelDayPath[0] || GetFileAttributesA(ac.panelDayPath) == INVALID_FILE_ATTRIBUTES) {
                    fsx_path(ac.panelDayPath, sizeof(ac.panelDayPath), "SimObjects\\Airplanes\\C172\\panel\\cessna_172_background.bmp");
                }
                char pNightFile[128] = {};
                if (!readIniVal(pCfg, "Window00", "file_1024_night", pNightFile, sizeof(pNightFile))) {
                    readIniVal(pCfg, "Window00", "file_night", pNightFile, sizeof(pNightFile));
                }
                if (pNightFile[0]) {
                    _snprintf_s(ac.panelNightPath, sizeof(ac.panelNightPath), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\panel\\%s", g_fsxRoot, fd.cFileName, pNightFile);
                } else if (pFile[0]) {
                    // Try <stem>_night<ext> next to the aircraft's own day panel bitmap.
                    const char* dot = strrchr(pFile, '.');
                    if (dot && dot != pFile) {
                        size_t stemLen = static_cast<size_t>(dot - pFile);
                        char nn[160] = {};
                        _snprintf_s(nn, sizeof(nn), _TRUNCATE, "%.*s_night%s",
                                    static_cast<int>(stemLen), pFile, dot);
                        _snprintf_s(ac.panelNightPath, sizeof(ac.panelNightPath), _TRUNCATE,
                                    "%s\\SimObjects\\Airplanes\\%s\\panel\\%s", g_fsxRoot, fd.cFileName, nn);
                    }
                }
                if (!ac.panelNightPath[0] || GetFileAttributesA(ac.panelNightPath) == INVALID_FILE_ATTRIBUTES) {
                    // Never swap another aircraft's cockpit to a C172 night panel; fall back to its own day panel.
                    _snprintf_s(ac.panelNightPath, sizeof(ac.panelNightPath), _TRUNCATE, "%s", ac.panelDayPath);
                }
                if (GetFileAttributesA(ac.extMdlPath) != INVALID_FILE_ATTRIBUTES) {
                    aircraftList.push_back(ac);
                }
            } while (FindNextFileA(hf, &fd));
            FindClose(hf);
        }
    }
    if (aircraftList.empty()) {
        AircraftEntry def = {};
        _snprintf_s(def.folder, sizeof(def.folder), _TRUNCATE, "C172");
        _snprintf_s(def.title, sizeof(def.title), _TRUNCATE, "Cessna Skyhawk 172SP");
        fsx_path(def.cfgPath, sizeof(def.cfgPath), "SimObjects\\Airplanes\\C172\\aircraft.cfg");
        fsx_path(def.extMdlPath, sizeof(def.extMdlPath), "SimObjects\\Airplanes\\C172\\model\\Cessna172SP.mdl");
        fsx_path(def.vcMdlPath, sizeof(def.vcMdlPath), "SimObjects\\Airplanes\\C172\\model\\Cessna172SP_interior.mdl");
        fsx_path(def.panelDayPath, sizeof(def.panelDayPath), "SimObjects\\Airplanes\\C172\\panel\\cessna_172_background.bmp");
        fsx_path(def.panelNightPath, sizeof(def.panelNightPath), "SimObjects\\Airplanes\\C172\\panel\\cessna_172_background_night.bmp");
        aircraftList.push_back(def);
    }
    std::sort(aircraftList.begin(), aircraftList.end(), [](const AircraftEntry& a, const AircraftEntry& b) {
        bool aC172 = (_stricmp(a.folder, "C172") == 0);
        bool bC172 = (_stricmp(b.folder, "C172") == 0);
        if (aC172 != bC172) return aC172;
        return _stricmp(a.folder, b.folder) < 0;
    });
    int activeAcIdx = 0;
    if (lpCmdLine) {
        if (const char* acArg = strstr(lpCmdLine, "--aircraft=")) {
            char req[64] = {};
            sscanf_s(acArg + 11, "%63s", req, static_cast<unsigned>(sizeof(req)));
            for (size_t i = 0; i < aircraftList.size(); ++i) {
                if (_stricmp(aircraftList[i].folder, req) == 0) { activeAcIdx = static_cast<int>(i); break; }
            }
        }
    }
    FSX_SystemsState sysState = {};
    FsxMultiGaugeHost multiGaugeHost;
    int multiGaugeLoadedAcIdx = -1;
    char gaugeHost32Exe[MAX_PATH] = {};
    if (GetModuleFileNameA(nullptr, gaugeHost32Exe, sizeof(gaugeHost32Exe)) > 0) {
        if (char* sl = strrchr(gaugeHost32Exe, '\\')) {
            _snprintf_s(sl + 1, sizeof(gaugeHost32Exe) - static_cast<size_t>(sl + 1 - gaugeHost32Exe),
                        _TRUNCATE, "gauge_host32.exe");
        }
    }
    const bool hasGaugeHost32 = (!automatedD3D11 && gaugeHost32Exe[0] &&
                                 GetFileAttributesA(gaugeHost32Exe) != INVALID_FILE_ATTRIBUTES);

    auto apply_aircraft_idx = [&](int idx) {
        if (aircraftList.empty()) return;
        activeAcIdx = (idx % static_cast<int>(aircraftList.size()) + static_cast<int>(aircraftList.size())) % static_cast<int>(aircraftList.size());
        const auto& ac = aircraftList[static_cast<size_t>(activeAcIdx)];
        if (pSimCfg) pSimCfg(ac.cfgPath);
        if (pG3dLoadMdl) pG3dLoadMdl(ac.extMdlPath);
        if (pG3dLoadVc && ac.vcMdlPath[0]) pG3dLoadVc(ac.vcMdlPath);
        if (pG2dLoadPn) pG2dLoadPn(ac.panelDayPath, ac.panelNightPath);
        // Lazy-load 32-bit gauges on demand when 2D panel (F10) is opened so startup & aircraft switching stay instant.
        if (multiGaugeLoadedAcIdx != activeAcIdx) {
            multiGaugeHost.stopAll();
            multiGaugeLoadedAcIdx = -1;
        }
        if (pG3dVcEye) {
            if (_stricmp(ac.folder, "C172") == 0) {
                pG3dVcEye(-0.26f, 0.55f, 0.10f);
            } else if (pSimGetSys && pSimGetSys(&sysState) == 0) {
                pG3dVcEye(static_cast<float>(sysState.eyeX), static_cast<float>(sysState.eyeY), static_cast<float>(sysState.eyeZ));
            }
        }
        if (pSndLoadSet) {
            char sndDir[MAX_PATH] = {};
            _snprintf_s(sndDir, sizeof(sndDir), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s\\sound", g_fsxRoot, ac.folder);
            pSndLoadSet(sndDir);
        }
    };
    apply_aircraft_idx(activeAcIdx);

    int camMode = 1; // 1 = 3D Virtual Cockpit (default), 0 = 3D Chase, 2 = 2D Cockpit (hotkey P/F10)
    if (pG3dCockpit) pG3dCockpit(camMode);
    bool showPanel2D = false;
    bool pKeyWasDown = false;
    bool cKeyWasDown = false;
    bool showHud = false;
    bool hKeyWasDown = false;
    int masterBat = 1, avionicsOn = 1, panelLightsOn = 0, parkBrakeOn = 0;
    int alternatorOn = 1, gearDownCmd = 1, magnetos = 3, fuelSelector = 3, pitotHeat = 0;
    int lightMask = 1 | 2; // Nav + Beacon on by default
    double mixture = 1.0, propPitch = 1.0, pitchTrim = 0.0, spoilers = 0.0;
    bool uKeyWasDown = false, lKeyWasDown = false, slashKeyWasDown = false, f11KeyWasDown = false;
    bool jKeyWasDown = false, kKeyWasDown = false;
    float kollsmanHpa = 1013.25f, headingBugDeg = 360.0f;
    float obs1Deg = 340.0f;
    int com1Khz = 118500, com1StbyKhz = 122100, nav1Khz = 110300, nav1StbyKhz = 112700, adfKhz = 350, xpdrCode = 1200;
    int apMaster = 0, apHdgHold = 0, apNavHold = 0, apAprHold = 0, apAltHold = 0, navGpsMode = 0;
    int apAtArm = 0, apSpdHold = 0, apFdActive = 1;
    float apAltTargetFt = 2500.0f, afdsHeldAltFt = 2500.0f, apSpdTargetKts = 250.0f, apVsTargetFpm = 0.0f;
    double apOutElev = 0.0, apOutAil = 0.0;
    bool   apServosActive = false;
    openfsx::afds::AFDSController afdsCtrl;
    afdsCtrl.setFlightDirector(true);
    afdsCtrl.adjustAltitude(static_cast<int>(apAltTargetFt) - afdsCtrl.mcp().altitudeFt);
    openfsx::nav::NavDatabase navDb;
    navDb.openAiracDatabase(g_fsxRoot);
    openfsx::nav::FlightPlan activePlan;
    openfsx::nav::LnavVnavComputer lnavVnav;
    openfsx::atc::ATCController atcCtrl;
    openfsx::nav::McduWindow mcduWnd;
    bool lnavActive = false;
    bool vnavActive = false;
    bool apN1Hold = false;
    bool lvlChgActive = false;
    bool spdIntvActive = false;
    bool   s_lnavHasLeg = false;
    double s_lnavDtkDeg = 0.0;
    double s_lnavXteNm  = 0.0;
    int    s_vnavTgtAltFt = 0;
    int    s_vnavTgtVsFpm = 0;
    auto selectApProfileForFolder = [&](const char* folder) {
        using openfsx::afds::AircraftAPType;
        if (!folder) return;
        if (const auto* t = openfsx::aircraft::findByFsxFolder(folder)) {
            if (strcmp(t->apProfileName, "A321") == 0)         afdsCtrl.setProfile(AircraftAPType::A321);
            else if (strcmp(t->apProfileName, "B747_400") == 0) afdsCtrl.setProfile(AircraftAPType::B747_400);
            else if (strcmp(t->apProfileName, "CRJ_700") == 0)  afdsCtrl.setProfile(AircraftAPType::CRJ_700);
            else if (strcmp(t->apProfileName, "Lear45") == 0)   afdsCtrl.setProfile(AircraftAPType::Lear45);
            else if (strcmp(t->apProfileName, "B737_800") == 0) afdsCtrl.setProfile(AircraftAPType::B737_800);
            else                                                afdsCtrl.setProfile(AircraftAPType::KAP140);
            return;
        }
        afdsCtrl.setProfile(AircraftAPType::KAP140);
    };
    if (activeAcIdx >= 0 && activeAcIdx < static_cast<int>(aircraftList.size())) {
        selectApProfileForFolder(aircraftList[static_cast<size_t>(activeAcIdx)].folder);
    }
    bool showGps = false;
    bool showGlassAvionics = false;
    bool glassKeyWasDown = false;
    char vcTooltipText[128] = {};
    int  vcTooltipWinW = 1280, vcTooltipWinH = 720;
    float gpsRangeNm = 25.0f;
    int gpsPageMode = 0; // 0 = MAP, 1 = FPL, 2 = NRST
    int gpsTrackUp = 1;  // 1 = Track-Up, 0 = North-Up
    struct GpsWpt { char ident[8]; double latDeg, lonDeg; };
    std::vector<GpsWpt> gpsRoute;
    int gpsLegIdx = 1;
    std::vector<FSX_GpsNearestAirport> gpsNearestCache;
    bool nKeyWasDown = false, mKeyWasDown = false, zKeyWasDown = false;
    bool f4KeyWasDown = false, f5KeyWasDown = false, f6KeyWasDown = false, f9KeyWasDown = false;
    int wxPresetIdx = 3; // Fair Weather (matches FSX default)
    bool k1WasDown = false, k2WasDown = false, k3WasDown = false;
    auto build_gps_route = [&](const char* origIcao, double origLat, double origLon, const char* dstIdent) {
        gpsRoute.clear();
        GpsWpt dep = {};
        _snprintf_s(dep.ident, sizeof(dep.ident), _TRUNCATE, "%s", origIcao);
        dep.latDeg = origLat; dep.lonDeg = origLon;
        gpsRoute.push_back(dep);
        if (dstIdent && dstIdent[0]) {
            double dstLat = 0.0, dstLon = 0.0;
            bool found = false;
            FSX_BGLAirport dap = {};
            if (pTerrFindAp && pTerrFindAp(g_fsxRoot, dstIdent, &dap) == 0) {
                dstLat = dap.latDeg; dstLon = dap.lonDeg; found = true;
            } else if (pTerrNavCt && pTerrNav) {
                int32_t nc = pTerrNavCt();
                for (int32_t i = 0; i < nc; ++i) {
                    FSX_BGLNavaid nv = {};
                    if (pTerrNav(i, &nv) == 0 && _stricmp(nv.ident, dstIdent) == 0) {
                        dstLat = nv.latDeg; dstLon = nv.lonDeg; found = true; break;
                    }
                }
            }
            if (found) {
                if (pTerrNavCt && pTerrNav) {
                    int32_t nc = pTerrNavCt();
                    double cosM = cos((origLat + dstLat) * 0.5 * 3.14159265358979323846 / 180.0);
                    double totNm = hypot((dstLat - origLat) * 60.0, (dstLon - origLon) * 60.0 * cosM);
                    int segs = (totNm > 80.0) ? static_cast<int>(totNm / 45.0) : 2;
                    if (segs < 2) segs = 2;
                    if (segs > 6) segs = 6;
                    for (int si = 1; si < segs; ++si) {
                        double frac = static_cast<double>(si) / static_cast<double>(segs);
                        double midLat = origLat + (dstLat - origLat) * frac;
                        double midLon = origLon + (dstLon - origLon) * frac;
                        double bestD = 1e9; GpsWpt midW = {};
                        for (int32_t i = 0; i < nc; ++i) {
                            FSX_BGLNavaid nv = {};
                            if (pTerrNav(i, &nv) == 0 && (nv.type == 1 || nv.type == 2 || nv.type == 5) && _stricmp(nv.ident, dstIdent) != 0) {
                                double d = hypot((nv.latDeg - midLat) * 60.0, (nv.lonDeg - midLon) * 60.0 * cosM);
                                if (d < bestD && d < 25.0) {
                                    bool dup = false;
                                    for (const auto& ex : gpsRoute) if (_stricmp(ex.ident, nv.ident) == 0) { dup = true; break; }
                                    if (!dup) {
                                        bestD = d;
                                        _snprintf_s(midW.ident, sizeof(midW.ident), _TRUNCATE, "%s", nv.ident);
                                        midW.latDeg = nv.latDeg; midW.lonDeg = nv.lonDeg;
                                    }
                                }
                            }
                        }
                        if (midW.ident[0]) gpsRoute.push_back(midW);
                    }
                }
                GpsWpt dst = {};
                _snprintf_s(dst.ident, sizeof(dst.ident), _TRUNCATE, "%s", dstIdent);
                dst.latDeg = dstLat; dst.lonDeg = dstLon;
                gpsRoute.push_back(dst);
            }
        } else if (pTerrNavCt && pTerrNav) {
            int32_t nc = pTerrNavCt();
            double bestD = 1e9; GpsWpt vor = {};
            const double cosL = cos(origLat * 3.14159265358979323846 / 180.0);
            for (int32_t i = 0; i < nc; ++i) {
                FSX_BGLNavaid nv = {};
                if (pTerrNav(i, &nv) == 0 && (nv.type == 1 || nv.type == 2 || nv.type == 5)) {
                    double d = hypot((nv.latDeg - origLat) * 60.0, (nv.lonDeg - origLon) * 60.0 * cosL);
                    if (d > 2.0 && d < bestD && d < 40.0) {
                        bestD = d;
                        _snprintf_s(vor.ident, sizeof(vor.ident), _TRUNCATE, "%s", nv.ident);
                        vor.latDeg = nv.latDeg; vor.lonDeg = nv.lonDeg;
                    }
                }
            }
            if (vor.ident[0]) gpsRoute.push_back(vor);
        }
        gpsLegIdx = (gpsRoute.size() > 1) ? 1 : 0;
    };
    auto auto_tune_radios = [&](const char* icao, double refLat, double refLon, double rwyHdg) {
        obs1Deg = static_cast<float>(rwyHdg);
        if (pTerrComCt && pTerrCom) {
            int32_t cc = pTerrComCt();
            for (int32_t i = 0; i < cc; ++i) {
                FSX_BGLComFreq cf = {};
                if (pTerrCom(i, &cf) == 0 && _stricmp(cf.airportIcao, icao) == 0 &&
                    (cf.comType == 6 || cf.comType == 4 || cf.comType == 3)) {
                    com1Khz = static_cast<int>(cf.freqMhz * 1000.0f + 0.5f);
                    break;
                }
            }
        }
        if (pTerrNavCt && pTerrNav) {
            int32_t nc = pTerrNavCt();
            double bestVorD = 1e9, bestNdbD = 1e9;
            const double cosL = cos(refLat * 3.14159265358979323846 / 180.0);
            for (int32_t i = 0; i < nc; ++i) {
                FSX_BGLNavaid nv = {};
                if (pTerrNav(i, &nv) != 0) continue;
                double dLat = (nv.latDeg - refLat) * 60.0;
                double dLon = (nv.lonDeg - refLon) * 60.0 * cosL;
                double dNm = sqrt(dLat * dLat + dLon * dLon);
                if (nv.type >= 1 && nv.type <= 6 && dNm < bestVorD && dNm < 80.0) {
                    bestVorD = dNm;
                    nav1Khz = static_cast<int>(nv.freqKhz + 0.5f);
                } else if (nv.type == 7 && dNm < bestNdbD && dNm < 80.0) {
                    bestNdbD = dNm;
                    adfKhz = static_cast<int>(nv.freqKhz + 0.5f);
                }
            }
        }
    };
    auto_tune_radios(activeIcao, rwySpawnLat, rwySpawnLon, rwySpawnHdg);
    build_gps_route(activeIcao, rwySpawnLat, rwySpawnLon, nullptr);

    // AI Traffic & ATC Ground Operations State
    struct AiTrafficUnit {
        int   slot;
        int   phase; // 0=Parked, 1=Taxi, 2=HoldShort, 3=TakeoffRoll, 4=ClimbOut, 5=FinalApproach, 6=LandingRoll
        float wx, wy, wz, pitchDeg, bankDeg, headingDeg, speedMps;
        float baseWy, rwyHdg, rwyLen;
        float rwyStartX, rwyStartZ, rwyEndX, rwyEndZ;
        std::vector<std::pair<float, float>> taxiWpts;
        size_t taxiIdx = 0;
        double waitTimer = 0.0;
    };
    std::vector<AiTrafficUnit> aiUnits;
    bool aiMdlsRegistered = false;
    bool showAtc = false;
    bool showLauncher = (lpCmdLine && strstr(lpCmdLine, "--launcher") != nullptr);
    bool f2KeyWasDown = false;
    bool shadowsOn = true;
    bool approachLightsOn = true;
    struct ReplaySample {
        double t, lat, lon, alt, pitch, bank, hdg, kts, vs, rpm, flaps, gear, spoilers;
    };
    std::vector<ReplaySample> replayBuf;
    bool replayMode = false;
    bool f8KeyWasDown = false;
    double replayClock = 0.0;
    double replayRecAccum = 0.0;
    double replayPlayTime = 0.0;
    bool f12KeyWasDown = false, tildeKeyWasDown = false, k4WasDown = false;
    FSX_AtcDisplayState atcState = {};
    auto syncAtcOverlay = [&]() {
        const auto opts = atcCtrl.menuOptions();
        atcState.optionCount = 0;
        for (size_t i = 0; i < opts.size() && i < 6; ++i) {
            _snprintf_s(atcState.options[i], 64, _TRUNCATE, "%s", opts[i].label.c_str());
            ++atcState.optionCount;
        }
        xpdrCode = atcCtrl.squawk();
    };
    atcCtrl.setMessageCallback([&](const openfsx::atc::ATCMessage& msg) {
        const char* facName = "TOWER";
        switch (msg.facility) {
        case openfsx::atc::ATCFacility::CLEARANCE: facName = "CLEARANCE"; break;
        case openfsx::atc::ATCFacility::GROUND:    facName = "GROUND"; break;
        case openfsx::atc::ATCFacility::TOWER:     facName = "TOWER"; break;
        case openfsx::atc::ATCFacility::DEPARTURE: facName = "DEPARTURE"; break;
        case openfsx::atc::ATCFacility::CENTER:    facName = "CENTER"; break;
        case openfsx::atc::ATCFacility::APPROACH:  facName = "APPROACH"; break;
        default: break;
        }
        _snprintf_s(atcState.stationTitle, sizeof(atcState.stationTitle), _TRUNCATE,
                    "%s %.3f", facName, msg.freqMhz);
        _snprintf_s(atcState.lastAtcMsg, sizeof(atcState.lastAtcMsg), _TRUNCATE,
                    "%s", msg.text.c_str());
        if (pSndSpeakAtc) pSndSpeakAtc(msg.text.c_str(), msg.freqMhz);
    });
    mcduWnd.bind(&navDb, &activePlan, &atcCtrl, [&](const openfsx::nav::FlightPlan& np) {
        lnavVnav.reset();
        gpsRoute.clear();
        for (const auto& leg : np.activeRoute) {
            GpsWpt w = {};
            _snprintf_s(w.ident, sizeof(w.ident), _TRUNCATE, "%s", leg.ident.c_str());
            w.latDeg = leg.lat; w.lonDeg = leg.lon;
            gpsRoute.push_back(w);
        }
        gpsLegIdx = (gpsRoute.size() > 1) ? 1 : 0;
        apAltTargetFt = static_cast<float>(np.cruiseAltFt);
        atcCtrl.startSession(navDb, np, 0.0, 5.0);
        syncAtcOverlay();
        char fplMsg[160];
        _snprintf_s(fplMsg, sizeof(fplMsg), _TRUNCATE, "FMC EXEC: %s -> %s FL%03d (%zu WPT)",
                    np.originIcao.c_str(), np.destIcao.c_str(), np.cruiseAltFt / 100, np.activeRoute.size());
        _snprintf_s(atcState.lastPilotMsg, sizeof(atcState.lastPilotMsg), _TRUNCATE, "%s", fplMsg);
        if (pSndSpeakAtc) pSndSpeakAtc("Route executed.", 121.975);
    });
    mcduWnd.setLnavVnavCallbacks(
        [&](bool on) {
            // Decoupled from 3D MCP VOR LOC (apNavHold stays untouched)
            lnavActive = on;
            if (on) {
                apFdActive = 1;
                apHdgHold = 0;
                apAprHold = 0;
                afdsCtrl.setFlightDirector(true);
                afdsCtrl.commandLnav();
            }
        },
        [&](bool on) {
            // Decoupled from 3D MCP ALT HLD (apAltHold stays untouched)
            vnavActive = on;
            if (on) {
                lvlChgActive = false;
                apFdActive = 1;
                afdsCtrl.setFlightDirector(true);
                afdsCtrl.commandVnav();
            }
        });
    mcduWnd.setMcpExtensionCallbacks(
        [&](bool on) {
            lvlChgActive = on;
            if (on) {
                vnavActive = false;
                apFdActive = 1;
                apAltHold = 1;
                afdsCtrl.setFlightDirector(true);
                afdsCtrl.commandLvlChg();
            }
        },
        [&](bool on) {
            spdIntvActive = on;
            afdsCtrl.pressSpdIntv();
        },
        [&]() {
            afdsHeldAltFt = apAltTargetFt;
            afdsCtrl.pressAltIntv();
        },
        [&]() -> double {
            return afdsCtrl.cycleBankLimit();
        },
        [&](double pct) {
            afdsCtrl.setN1LimitPct(pct);
        });
    std::vector<std::pair<float, float>> userTaxiRoute;
    size_t userTaxiIdx = 0;

    auto init_ai_traffic_for_airport = [&](const char* icao, double apAltM, double rwyHdgDeg) {
        aiUnits.clear();
        userTaxiRoute.clear();
        userTaxiIdx = 0;
        if (!aiMdlsRegistered && pG3dRegAiMdl) {
            char p0[MAX_PATH] = {}, p1[MAX_PATH] = {}, p2[MAX_PATH] = {}, p3[MAX_PATH] = {};
            fsx_path(p0, sizeof(p0), "SimObjects\\Airplanes\\C172\\model\\Cessna172SP.mdl");
            fsx_path(p1, sizeof(p1), "SimObjects\\Airplanes\\B737_800\\model\\B737_800.mdl");
            fsx_path(p2, sizeof(p2), "SimObjects\\Airplanes\\Airbus_A321\\model\\Airbus_A321.mdl");
            fsx_path(p3, sizeof(p3), "SimObjects\\GroundVehicles\\FuelTruck\\model\\FuelTruck.mdl");
            pG3dRegAiMdl(0, p0);
            pG3dRegAiMdl(1, p1);
            pG3dRegAiMdl(2, p2);
            pG3dRegAiMdl(3, p3);
            livingWorld.registerModels(g_fsxRoot, pG3dRegAiMdl);
            aiMdlsRegistered = true;
        }
        double mPerLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);
        double rwyRad = rwyHdgDeg * (3.14159265358979323846 / 180.0);
        float rwyFwdX = static_cast<float>(sin(rwyRad));
        float rwyFwdZ = static_cast<float>(cos(rwyRad));
        float rwyStartX = static_cast<float>((rwySpawnLon - originLon) * mPerLon);
        float rwyStartZ = static_cast<float>((rwySpawnLat - originLat) * 111130.55);
        float rwyLen = 2800.0f;
        if (pTerrFindAp) {
            FSX_BGLAirport curAp = {};
            if (pTerrFindAp(g_fsxRoot, icao, &curAp) == 0 && curAp.runwayCount > 0) {
                rwyLen = curAp.runways[0].lengthMeters;
                if (rwyLen < 800.0f) rwyLen = 2000.0f;
            }
        }
        float thrX = rwyStartX - rwyFwdX * (rwyLen * 0.45f);
        float thrZ = rwyStartZ - rwyFwdZ * (rwyLen * 0.45f);
        float depX = rwyStartX + rwyFwdX * (rwyLen * 0.50f);
        float depZ = rwyStartZ + rwyFwdZ * (rwyLen * 0.50f);

        // Build taxiway node graph around active airport
        std::vector<std::pair<float, float>> tNodes;
        std::vector<std::vector<int>> tAdj;
        auto getNode = [&](float x, float z) -> int {
            for (size_t i = 0; i < tNodes.size(); ++i) {
                if (hypotf(tNodes[i].first - x, tNodes[i].second - z) < 12.0f) return static_cast<int>(i);
            }
            tNodes.push_back({x, z});
            tAdj.emplace_back();
            return static_cast<int>(tNodes.size() - 1);
        };
        if (pTerrTaxiCt && pTerrTaxi) {
            int32_t tc = pTerrTaxiCt();
            for (int32_t i = 0; i < tc; ++i) {
                FSX_BGLTaxiPath tp = {};
                if (pTerrTaxi(i, &tp) == 0) {
                    float x0 = static_cast<float>((tp.startLonDeg - originLon) * mPerLon);
                    float z0 = static_cast<float>((tp.startLatDeg - originLat) * 111130.55);
                    float x1 = static_cast<float>((tp.endLonDeg - originLon) * mPerLon);
                    float z1 = static_cast<float>((tp.endLatDeg - originLat) * 111130.55);
                    if (hypotf(x0 - rwyStartX, z0 - rwyStartZ) > 5500.0f) continue;
                    int a = getNode(x0, z0), b = getNode(x1, z1);
                    if (a != b) { tAdj[a].push_back(b); tAdj[b].push_back(a); }
                }
            }
        }
        auto findTaxiPath = [&](float sx, float sz, float gx, float gz) -> std::vector<std::pair<float, float>> {
            std::vector<std::pair<float, float>> path;
            if (tNodes.size() < 2) { path.push_back({gx, gz}); return path; }
            int sIdx = 0, gIdx = 0;
            float bestS = 1e9f, bestG = 1e9f;
            for (size_t i = 0; i < tNodes.size(); ++i) {
                float ds = hypotf(tNodes[i].first - sx, tNodes[i].second - sz);
                float dg = hypotf(tNodes[i].first - gx, tNodes[i].second - gz);
                if (ds < bestS) { bestS = ds; sIdx = static_cast<int>(i); }
                if (dg < bestG) { bestG = dg; gIdx = static_cast<int>(i); }
            }
            std::vector<int> prev(tNodes.size(), -1);
            std::vector<int> q;
            q.push_back(sIdx);
            prev[sIdx] = sIdx;
            for (size_t qi = 0; qi < q.size(); ++qi) {
                int u = q[qi];
                if (u == gIdx) break;
                for (int v : tAdj[u]) {
                    if (prev[v] == -1) { prev[v] = u; q.push_back(v); }
                }
            }
            if (prev[gIdx] != -1) {
                for (int cur = gIdx; cur != sIdx; cur = prev[cur]) path.push_back(tNodes[cur]);
                std::reverse(path.begin(), path.end());
            }
            path.push_back({gx, gz});
            return path;
        };

        // Air traffic is driven strictly by original trafficAircraft.bgl on the background thread (no synthetic AI aircraft).
        // Synthetic airport ground service vehicle patrol removed (vehicles must follow real airport service paths).
        // Populate jetways strictly from large commercial gate parking spots (radius >= 20m) in the airport BGL.
        // Military/GA airports without large gates (e.g. LGAD) get zero jetways.
        {
            std::vector<FSX_JetwayInstance> gateSpots;
            if (pTerrParkCt && pTerrPark) {
                int32_t pkCt = pTerrParkCt();
                for (int32_t i = 0; i < pkCt && gateSpots.size() < 12; ++i) {
                    FSX_BGLParking pk = {};
                    if (pTerrPark(i, &pk) != 0) continue;
                    if (pk.radiusMeters < 20.0f) continue;
                    float px = static_cast<float>((pk.lonDeg - originLon) * mPerLon);
                    float pz = static_cast<float>((pk.latDeg - originLat) * 111130.55);
                    if (hypotf(px - rwyStartX, pz - rwyStartZ) > 4500.0f) continue;
                    float hdgRad = pk.headingDeg * (3.14159265f / 180.0f);
                    // Offset jetway rotunda behind/left of the aircraft nose toward the terminal.
                    FSX_JetwayInstance jw;
                    jw.wx = px + sinf(hdgRad) * 18.0f - cosf(hdgRad) * 14.0f;
                    jw.wz = pz + cosf(hdgRad) * 18.0f + sinf(hdgRad) * 14.0f;
                    jw.wy = static_cast<float>(apAltM);
                    jw.headingDeg = fmodf(pk.headingDeg + 150.0f, 360.0f);
                    jw.progress = 0.0f;
                    jw.target = 0.0f;
                    gateSpots.push_back(jw);
                }
            }
            livingWorld.populateForAirport(rwyStartX, rwyStartZ, static_cast<float>(apAltM),
                                           static_cast<float>(rwyHdgDeg), originLat, originLon,
                                           pTerrElev, gateSpots);

            // Real CVX road-vector traffic (strictly follows kind == 1 polylines within 18 km of the airport)
            if (pTerrVecCt && pTerrVecInfo && pTerrVecPt) {
                int32_t vecCt = pTerrVecCt();
                int roadSeed = 0;
                for (int32_t vi = 0; vi < vecCt && roadSeed < 32; ++vi) {
                    int32_t kind = 0, ptCt = 0;
                    float widthM = 12.0f;
                    char texBuf[64] = {};
                    if (pTerrVecInfo(vi, &kind, &widthM, texBuf, sizeof(texBuf), &ptCt) != 0) continue;
                    if (kind != 1 || ptCt < 2) continue;
                    std::vector<std::pair<float, float>> pts;
                    pts.reserve(static_cast<size_t>(ptCt));
                    bool nearAirport = false;
                    for (int32_t p = 0; p < ptCt; ++p) {
                        double lat = 0.0, lon = 0.0;
                        float altM = 0.0f;
                        if (pTerrVecPt(vi, p, &lat, &lon, &altM) == 0) {
                            float vx = static_cast<float>((lon - originLon) * mPerLon);
                            float vz = static_cast<float>((lat - originLat) * 111130.55);
                            if (hypotf(vx - rwyStartX, vz - rwyStartZ) < 18000.0f) nearAirport = true;
                            pts.push_back({vx, vz});
                        }
                    }
                    if (nearAirport && pts.size() >= 2) {
                        livingWorld.addRoadPolyline(pts, static_cast<float>(apAltM), roadSeed++);
                    }
                }
            }

            // Apron service-vehicle paths strictly following real BGL taxiway edges between parking spots
            if (pTerrParkCt && pTerrPark && tNodes.size() >= 2) {
                std::vector<std::pair<float, float>> localParks;
                int32_t pkCt = pTerrParkCt();
                for (int32_t i = 0; i < pkCt && localParks.size() < 24; ++i) {
                    FSX_BGLParking pk = {};
                    if (pTerrPark(i, &pk) != 0) continue;
                    float px = static_cast<float>((pk.lonDeg - originLon) * mPerLon);
                    float pz = static_cast<float>((pk.latDeg - originLat) * 111130.55);
                    if (hypotf(px - rwyStartX, pz - rwyStartZ) < 4000.0f) {
                        localParks.push_back({px, pz});
                    }
                }
                int svcSeed = 0;
                for (size_t i = 0; i + 1 < localParks.size() && svcSeed < 6; i += 2) {
                    auto route = findTaxiPath(localParks[i].first, localParks[i].second,
                                              localParks[i + 1].first, localParks[i + 1].second);
                    if (route.size() >= 2) {
                        livingWorld.addApronServicePath(route, static_cast<float>(apAltM), svcSeed++);
                    }
                }
            }
        }
        // Kick off dedicated background traffic thread (reads original trafficAircraft/Boats/Carriers.bgl)
        if (!automatedD3D11) {
            trafficEngine.start(g_fsxRoot);
            trafficEngine.setActiveAirport(icao, originLat, originLon, static_cast<float>(apAltM), static_cast<float>(rwyHdgDeg));
        }

        // Reset ATC window strings for active airport
        _snprintf_s(atcState.stationTitle, sizeof(atcState.stationTitle), _TRUNCATE, "%s TOWER", icao);
        _snprintf_s(atcState.lastAtcMsg, sizeof(atcState.lastAtcMsg), _TRUNCATE,
                    "%s GROUND: TAXI AND HOLD SHORT RWY %02d", icao, static_cast<int>((rwyHdgDeg + 5.0) / 10.0) % 36);
        atcState.lastPilotMsg[0] = '\0';
        atcState.taxiInfo[0] = '\0';
        _snprintf_s(atcState.options[0], 64, _TRUNCATE, "Tune %s ATIS (Weather & Active Rwy)", icao);
        _snprintf_s(atcState.options[1], 64, _TRUNCATE, "Request Taxi to Active Runway");
        _snprintf_s(atcState.options[2], 64, _TRUNCATE, "Request Takeoff / Landing Clearance");
        _snprintf_s(atcState.options[3], 64, _TRUNCATE, "Request Approach / Flight Following Vectors");
        _snprintf_s(atcState.options[4], 64, _TRUNCATE, "Request IFR Clearance (CRAFT / FPL)");
        _snprintf_s(atcState.options[5], 64, _TRUNCATE, "Request Missed Approach / Go-Around");
        atcState.optionCount = 6;
        atcState.aiTrafficCount = static_cast<int>(aiUnits.size());
        if (navDb.buildDirectPlan(activePlan, icao, (strcmp(icao, "LGAV") == 0 ? "LGZA" : "LGAV"),
                                  25000)) {
            atcCtrl.startSession(navDb, activePlan, 0.0, 5.0);
            syncAtcOverlay();
        }
    };
    init_ai_traffic_for_airport(activeIcao, rwySpawnAlt, rwySpawnHdg);
    int initTodIdx = 4; // Noon (12:00)
    if (useExternalMenu) {
        std::vector<const char*> acTitles;
        acTitles.reserve(aircraftList.size());
        for (const auto& ac : aircraftList) {
            acTitles.push_back(ac.title[0] ? ac.title : ac.folder);
        }
        FreeFlightDialogResult ffr;
        ffr.acIdx = activeAcIdx;
        _snprintf_s(ffr.icao, sizeof(ffr.icao), _TRUNCATE, "%s", activeIcao);
        ffr.wxIdx = wxPresetIdx;
        ffr.todIdx = 4;
        ffr.showAtc = showAtc;
        ffr.shadowsOn = shadowsOn;
        ffr.approachLightsOn = approachLightsOn;
        ffr.showHud = showHud;
        if (!show_free_flight_dialog(acTitles, ffr)) {
            mpNode.stop();
            simConnectSrv.stop();
            if (pSndDeinit) pSndDeinit();
            if (pTerrDeinit) pTerrDeinit();
            if (pPanDeinit) pPanDeinit();
            if (pWxDeinit) pWxDeinit();
            if (pSimDeinit) pSimDeinit();
            g_pG2dResize = nullptr;
            pG3dDeinit();
            pG2dDeinit();
            DestroyWindow(hwnd);
            app->Shutdown();
            if (hSound) FreeLibrary(hSound);
            if (hTerr) FreeLibrary(hTerr);
            if (hPanels) FreeLibrary(hPanels);
            if (hWx) FreeLibrary(hWx);
            if (hSim1) FreeLibrary(hSim1);
            FreeLibrary(hG3d);
            FreeLibrary(hG2d);
            FreeLibrary(hApi);
            return 0;
        }
        if (ffr.acIdx != activeAcIdx) {
            apply_aircraft_idx(ffr.acIdx);
        }
        if (ffr.icao[0] && _stricmp(ffr.icao, activeIcao) != 0) {
            if (load_airport_worldwide(ffr.icao, false)) {
                auto_tune_radios(ffr.icao, rwySpawnLat, rwySpawnLon, rwySpawnHdg);
                init_ai_traffic_for_airport(ffr.icao, rwySpawnAlt, rwySpawnHdg);
            } else {
                MessageBoxA(nullptr, "ICAO not found in FSX Scenery; using default airport.", "FSX Free Flight", MB_OK | MB_ICONINFORMATION);
            }
        }
        if (pSimSetPos) pSimSetPos(rwySpawnLat, rwySpawnLon, rwySpawnAlt + 0.5, rwySpawnHdg);
        if (pSimSetKts) pSimSetKts(0.0);
        if (ffr.destIcao[0]) {
            build_gps_route(activeIcao, rwySpawnLat, rwySpawnLon, ffr.destIcao);
            navGpsMode = 1;
            showGps = true;
        } else {
            build_gps_route(activeIcao, rwySpawnLat, rwySpawnLon, nullptr);
        }
        if (ffr.wxIdx == 10 && pWxLiveMetar && pWxLiveMetar(activeIcao) == 0) {
            wxPresetIdx = 3;
            if (pWxGetSky && pSimWind) {
                FSX_SkyStateHost sky = {};
                if (pWxGetSky(&sky) == 0) pSimWind(sky.windDirDeg, sky.windSpeedKts, sky.turbulence);
            }
        } else {
            wxPresetIdx = ((ffr.wxIdx % 10) + 10) % 10;
            if (pWxPreset) {
                pWxPreset(wxPresetIdx);
                if (pWxGetSky && pSimWind) {
                    FSX_SkyStateHost sky = {};
                    if (pWxGetSky(&sky) == 0) pSimWind(sky.windDirDeg, sky.windSpeedKts, sky.turbulence);
                }
            }
        }
        static const double kInitTod[5] = {15.0, 18.4, 22.0, 6.2, 12.0};
        initTodIdx = ffr.todIdx % 5;
        if (pWxSetTod) pWxSetTod(kInitTod[initTodIdx]);
        showAtc = ffr.showAtc;
        shadowsOn = ffr.shadowsOn;
        approachLightsOn = ffr.approachLightsOn;
        showHud = ffr.showHud;
        if (pG3dGfx) pG3dGfx(shadowsOn ? 1 : 0, approachLightsOn ? 1 : 0);
        if (pG3dCloudMode) pG3dCloudMode(ffr.cloudMode);
        bool dynLightOn = ffr.dynLighting && !(lpCmdLine && strstr(lpCmdLine, "--no-dyn-light"));
        if (pG3dDynLight) pG3dDynLight(dynLightOn ? 1 : 0);
        bool treeShadOn = ffr.treeShadows && !(lpCmdLine && strstr(lpCmdLine, "--no-tree-shadows"));
        if (pG3dTreeShad) pG3dTreeShad(treeShadOn ? 1 : 0);
        int aaMode = (lpCmdLine && strstr(lpCmdLine, "--dlaa")) ? 1 : ffr.aaMode;
        if (pG2dSetAaMode) pG2dSetAaMode(aaMode);
        bool hbaoOn = (ffr.hbaoPlus || (lpCmdLine && strstr(lpCmdLine, "--hbao"))) && !(lpCmdLine && strstr(lpCmdLine, "--no-hbao"));
        if (pG2dSetHbao) pG2dSetHbao(hbaoOn ? 1 : 0);
        ShowWindow(hwnd, SW_SHOW);
        UpdateWindow(hwnd);
        SetForegroundWindow(hwnd);
        if (ffr.displayPreset > 0) ApplyDisplayPreset(hwnd, ffr.displayPreset);
    } else {
        if (lpCmdLine && strstr(lpCmdLine, "--dlaa") && pG2dSetAaMode) pG2dSetAaMode(1);
        if (lpCmdLine && strstr(lpCmdLine, "--hbao") && pG2dSetHbao) pG2dSetHbao(1);
    }
    double flapsSetting = 0.0;
    bool fKeyWasDown = false;
    bool rKeyWasDown = false;
    bool tKeyWasDown = false;
    bool gKeyWasDown = false;
    static const double kTodPresets[5] = {15.0, 18.4, 22.0, 6.2, 12.0};
    int todIdx = initTodIdx;
    const double metersPerDegLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);

    LARGE_INTEGER qpcFreq = {}, qpcPrev = {};
    QueryPerformanceFrequency(&qpcFreq);
    QueryPerformanceCounter(&qpcPrev);

    double throttle = useExternalMenu ? 0.10 : 0.75;
    int renderedFrames = 0;
    bool running = true;

    struct SharedSimBridge {
        SRWLOCK lock = SRWLOCK_INIT;
        volatile LONG stop = 0;
        volatile LONG paused = 0;
        double throttle = 0.75, elevator = 0.0, aileron = 0.0, rudder = 0.0;
        double flaps = 0.0;
        int brakes = 0;
        int flapsTrig = 0;
        bool resetReq = false;
        FSX_AircraftState state = {};
        FSX_SystemsInput  sysIn = {1.0, 1.0, 0.0, 0.0, 1, 3, 1, 1, 1, 3, 0, 3};
        FSX_SystemsState  sysOut = {};
        bool haveState = false;
        int onGround = 0, isStalling = 0;
        // Function pointers & config
        decltype(pSimCtrl) pSimCtrl = nullptr;
        decltype(pSimStep) pSimStep = nullptr;
        decltype(pSimState) pSimState = nullptr;
        decltype(pSimSetPos) pSimSetPos = nullptr;
        decltype(pSimSetGnd) pSimSetGnd = nullptr;
        decltype(pSimFlaps) pSimFlaps = nullptr;
        decltype(pSimBrakes) pSimBrakes = nullptr;
        decltype(pSimSetKts) pSimSetKts = nullptr;
        decltype(pSimOnGnd) pSimOnGnd = nullptr;
        decltype(pSimStall) pSimStall = nullptr;
        decltype(pSimTd) pSimTd = nullptr;
        decltype(pSimSetSys) pSimSetSys = nullptr;
        decltype(pSimGetSys) pSimGetSys = nullptr;
        decltype(pTerrElev) pTerrElev = nullptr;
        decltype(pSndEng) pSndEng = nullptr;
        decltype(pSndWarn) pSndWarn = nullptr;
        CleanSimConnectServer* srv = nullptr;
        double rwyLat = 0, rwyLon = 0, rwyAlt = 0, rwyHdg = 0;
    } bridge;

    bridge.pSimCtrl = pSimCtrl; bridge.pSimStep = pSimStep; bridge.pSimState = pSimState;
    bridge.pSimSetPos = pSimSetPos; bridge.pSimSetGnd = pSimSetGnd; bridge.pSimFlaps = pSimFlaps;
    bridge.pSimBrakes = pSimBrakes; bridge.pSimSetKts = pSimSetKts; bridge.pSimOnGnd = pSimOnGnd;
    bridge.pSimStall = pSimStall; bridge.pSimTd = pSimTd; bridge.pTerrElev = pTerrElev;
    bridge.pSimSetSys = pSimSetSys; bridge.pSimGetSys = pSimGetSys;
    bridge.pSndEng = pSndEng; bridge.pSndWarn = pSndWarn; bridge.srv = &simConnectSrv;
    bridge.rwyLat = rwySpawnLat; bridge.rwyLon = rwySpawnLon; bridge.rwyAlt = rwySpawnAlt; bridge.rwyHdg = rwySpawnHdg;
    if (pSimState) bridge.haveState = (pSimState(&bridge.state) == 0);

    HANDLE hPhysThread = nullptr;
    if (!automatedD3D11 && pSimStep && pSimState) {
        SetThreadIdealProcessor(GetCurrentThread(), 0); // Prefer P-core 0 for D3D11 render thread
        auto physProc = [](LPVOID param) -> DWORD {
            auto* b = static_cast<SharedSimBridge*>(param);
            LARGE_INTEGER freq = {}, prev = {};
            QueryPerformanceFrequency(&freq);
            QueryPerformanceCounter(&prev);
            while (InterlockedCompareExchange(&b->stop, 0, 0) == 0) {
                LARGE_INTEGER now = {};
                QueryPerformanceCounter(&now);
                double dt = static_cast<double>(now.QuadPart - prev.QuadPart) / static_cast<double>(freq.QuadPart);
                prev = now;
                if (dt < 0.001) dt = 0.001;
                if (dt > 0.03)  dt = 0.03;

                AcquireSRWLockExclusive(&b->lock);
                double thr = b->throttle, elv = b->elevator, ail = b->aileron, rud = b->rudder, flp = b->flaps;
                int brk = b->brakes, flpTrig = b->flapsTrig;
                FSX_SystemsInput sysIn = b->sysIn;
                b->flapsTrig = 0;
                bool doReset = b->resetReq;
                b->resetReq = false;
                ReleaseSRWLockExclusive(&b->lock);

                if (doReset && b->pSimSetPos) {
                    if (b->pSimSetGnd) b->pSimSetGnd(b->rwyAlt);
                    b->pSimSetPos(b->rwyLat, b->rwyLon, b->rwyAlt + 1.35, b->rwyHdg);
                    if (b->pSimSetKts) b->pSimSetKts(0.0);
                }
                if (b->pSimFlaps) b->pSimFlaps(flp);
                if (b->pSimBrakes) b->pSimBrakes(brk);
                if (b->pSimSetSys) b->pSimSetSys(&sysIn);
                FSX_AircraftState cur = {};
                if (b->pTerrElev && b->pSimSetGnd && b->pSimState(&cur) == 0) {
                    double gnd = 0.0;
                    if (b->pTerrElev(cur.latDeg, cur.lonDeg, &gnd) == 0) b->pSimSetGnd(gnd);
                }
                if (b->pSimCtrl) b->pSimCtrl(thr, elv, ail, rud);
                if (InterlockedCompareExchange(&b->paused, 0, 0) == 0) {
                    b->pSimStep(dt);
                }
                if (b->pSimState(&cur) == 0) {
                    int onGnd = b->pSimOnGnd ? b->pSimOnGnd() : 0;
                    int stall = b->pSimStall ? b->pSimStall() : 0;
                    int td = b->pSimTd ? b->pSimTd() : 0;
                    FSX_SystemsState curSys = {};
                    if (b->pSimGetSys) b->pSimGetSys(&curSys);
                    if (b->pSndEng) b->pSndEng(cur.rpm, thr);
                    if (b->pSndWarn) b->pSndWarn(stall || curSys.gearWarning, flpTrig, td);
                    if (b->srv) b->srv->pump(cur.latDeg, cur.lonDeg, cur.altMeters, cur.airspeedKts,
                                             cur.headingDeg, cur.pitchDeg, cur.bankDeg, cur.verticalSpeedFpm, cur.rpm);
                    AcquireSRWLockExclusive(&b->lock);
                    b->state = cur;
                    b->sysOut = curSys;
                    b->haveState = true;
                    b->onGround = onGnd;
                    b->isStalling = stall;
                    ReleaseSRWLockExclusive(&b->lock);
                }
                Sleep(4); // ~120-200 Hz physics cadence
            }
            return 0;
        };
        hPhysThread = CreateThread(nullptr, 0, physProc, &bridge, 0, nullptr);
        if (hPhysThread) SetThreadIdealProcessor(hPhysThread, 2); // Prefer P-core 1 for JSBSim physics thread
    }

    MSG msg{};
    while (running) {
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running = false;
                break;
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        if (!running) break;

        LARGE_INTEGER qpcNow = {};
        QueryPerformanceCounter(&qpcNow);
        double dt = static_cast<double>(qpcNow.QuadPart - qpcPrev.QuadPart) / static_cast<double>(qpcFreq.QuadPart);
        qpcPrev = qpcNow;
        if (dt < 0.001) dt = 0.001;
        if (dt > 0.05)  dt = 0.05;
        if (automatedD3D11) dt = 1.0 / 60.0;

        if (!automatedD3D11 && (GetAsyncKeyState(VK_ESCAPE) & 0x8000)) {
            break;
        }

        // Keyboard + Xbox (XInput) flight controls
        static HMODULE hXInput = []() -> HMODULE {
            HMODULE m = LoadLibraryA("xinput1_4.dll");
            if (!m) m = LoadLibraryA("xinput9_1_0.dll");
            if (!m) m = LoadLibraryA("xinput1_3.dll");
            return m;
        }();
        using XInputGetStateFn = DWORD(WINAPI*)(DWORD, XINPUT_STATE*);
        static auto pXInputGetState = hXInput
            ? reinterpret_cast<XInputGetStateFn>(reinterpret_cast<void*>(GetProcAddress(hXInput, "XInputGetState")))
            : nullptr;
        static WORD prevPadBtns = 0;
        static float camYawOff = 0.0f, camPitchOff = 0.0f;
        static double kbdElev = 0.0, kbdAil = 0.0, kbdRud = 0.0;
        static bool sKeyWasDown = false, f9Was = false, f10Was = false, f11Was = false, bkspWas = false;
        static bool pauseWas = false, f5Was = false, f6Was = false, f7Was = false, f8Was = false;
        static bool gWas = false, parkWas = false, slashWas = false, lWas = false, tildeWas = false;
        static bool zWas = false, apHdgWas = false, apNavWas = false, apAprWas = false, apAltWas = false;

        double elevator = 0.0;
        double aileron = 0.0;
        double rudder = 0.0;
        int flapsTrig = 0;
        int brakesOn = 0;
        int effMagnetos = magnetos;
        bool k1Down = false, k2Down = false, k3Down = false;
        bool doReset = false;
        if (!automatedD3D11) {
            bool shiftHeld = (GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0;
            bool ctrlHeld  = (GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0;

            // 1. Flight Surfaces (FSX KEYBOARD_MAIN + fsx.CFG KBDAIL=64, KBDELEV=64, KBDRUD=64)
            auto stepKbdAxis = [&](double& cur, int dir, int kbdSens) {
                double maxDefl = 0.55 + 0.45 * (static_cast<double>(kbdSens) / 127.0);
                double rate = 1.15 + 1.40 * (static_cast<double>(kbdSens) / 127.0);
                if (dir != 0) {
                    cur += static_cast<double>(dir) * rate * dt;
                    if (cur > maxDefl) cur = maxDefl;
                    if (cur < -maxDefl) cur = -maxDefl;
                } else {
                    double dec = 2.6 * dt;
                    if (cur > dec) cur -= dec;
                    else if (cur < -dec) cur += dec;
                    else cur = 0.0;
                }
            };
            int elevDir = 0;
            if (GetAsyncKeyState(VK_DOWN) & 0x8000 || GetAsyncKeyState(VK_NUMPAD2) & 0x8000) elevDir += 1;
            if (GetAsyncKeyState(VK_UP)   & 0x8000 || GetAsyncKeyState(VK_NUMPAD8) & 0x8000) elevDir -= 1;
            int ailDir = 0;
            if (GetAsyncKeyState(VK_LEFT)  & 0x8000 || GetAsyncKeyState(VK_NUMPAD4) & 0x8000) ailDir -= 1;
            if (GetAsyncKeyState(VK_RIGHT) & 0x8000 || GetAsyncKeyState(VK_NUMPAD6) & 0x8000) ailDir += 1;
            int rudDir = 0;
            if (GetAsyncKeyState(VK_NUMPAD0) & 0x8000) rudDir -= 1;
            if (GetAsyncKeyState(VK_RETURN)  & 0x8000) rudDir += 1;
            stepKbdAxis(kbdElev, elevDir, 64);
            stepKbdAxis(kbdAil,  ailDir,  64);
            stepKbdAxis(kbdRud,  rudDir,  64);
            elevator += kbdElev;
            aileron  += kbdAil;
            rudder   += kbdRud;

            // 2. Elevator Trim: Num1=Up, Num7=Down
            if (GetAsyncKeyState(VK_NUMPAD1) & 0x8000) { pitchTrim += 0.015; if (pitchTrim >  1.0) pitchTrim =  1.0; }
            if (GetAsyncKeyState(VK_NUMPAD7) & 0x8000) { pitchTrim -= 0.015; if (pitchTrim < -1.0) pitchTrim = -1.0; }

            // 3. Throttle: F1=Cut, F2/Num3=Decr, F3/Num9=Incr, F4=Full
            if (GetAsyncKeyState(VK_F1) & 0x8000) throttle = 0.0;
            if ((GetAsyncKeyState(VK_F2) & 0x8000) || (GetAsyncKeyState(VK_NUMPAD3) & 0x8000)) {
                throttle = (throttle - 0.55 * dt < 0.0) ? 0.0 : throttle - 0.55 * dt;
            }
            if ((GetAsyncKeyState(VK_F3) & 0x8000) || (GetAsyncKeyState(VK_NUMPAD9) & 0x8000)) {
                throttle = (throttle + 0.55 * dt > 1.0) ? 1.0 : throttle + 0.55 * dt;
            }
            if (GetAsyncKeyState(VK_F4) & 0x8000) throttle = 1.0;

            // 4. Flaps: F5=Up, F6=Decr, F7=Incr, F8=Down
            bool f5d = (GetAsyncKeyState(VK_F5) & 0x8000) != 0;
            if (f5d && !f5Was) { flapsSetting = 0.0; flapsTrig = 1; }
            f5Was = f5d;
            bool f6d = (GetAsyncKeyState(VK_F6) & 0x8000) != 0;
            if (f6d && !f6Was) { flapsSetting -= 0.34; if (flapsSetting < 0.0) flapsSetting = 0.0; flapsTrig = 1; }
            f6Was = f6d;
            bool f7d = (GetAsyncKeyState(VK_F7) & 0x8000) != 0;
            if (f7d && !f7Was) { flapsSetting += 0.34; if (flapsSetting > 1.0) flapsSetting = 1.0; flapsTrig = 1; }
            f7Was = f7d;
            bool f8d = (GetAsyncKeyState(VK_F8) & 0x8000) != 0;
            if (f8d && !f8Was) { flapsSetting = 1.0; flapsTrig = 1; }
            f8Was = f8d;

            // 5. Gear (G), Brakes (.), Parking Brakes (Ctrl+.), Spoilers (/)
            bool gd = ((GetAsyncKeyState('G') & 0x8000) != 0) && !shiftHeld && !ctrlHeld;
            if (gd && !gWas) gearDownCmd = !gearDownCmd;
            gWas = gd;
            bool pkd = ((GetAsyncKeyState(VK_OEM_PERIOD) & 0x8000) != 0) && ctrlHeld;
            if (pkd && !parkWas) parkBrakeOn = !parkBrakeOn;
            parkWas = pkd;
            if (((GetAsyncKeyState(VK_OEM_PERIOD) & 0x8000) && !ctrlHeld) || parkBrakeOn) brakesOn = 1;
            bool sld = (GetAsyncKeyState(VK_OEM_2) & 0x8000) != 0;
            if (sld && !slashWas) spoilers = (spoilers < 0.5) ? 1.0 : 0.0;
            slashWas = sld;

            // 6. Views: S=Cycle VC/Chase, F9=3D VC, F10=2D Cockpit, F11=3D Chase, Backspace=Center
            auto setCam = [&](int mode) {
                camMode = mode;
                if (pG3dCockpit) pG3dCockpit(camMode);
                else if (pG3dChase) pG3dChase(camMode == 0 ? 1 : 0);
                showPanel2D = (camMode == 2);
                camYawOff = 0.0f; camPitchOff = 0.0f;
                if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
            };
            bool sd = ((GetAsyncKeyState('S') & 0x8000) != 0) && !shiftHeld && !ctrlHeld;
            if (sd && !sKeyWasDown) setCam((camMode == 1) ? 0 : 1);
            sKeyWasDown = sd;
            bool f9d = (GetAsyncKeyState(VK_F9) & 0x8000) != 0;
            if (f9d && !f9Was) setCam(1);
            f9Was = f9d;
            bool f10d = (GetAsyncKeyState(VK_F10) & 0x8000) != 0;
            if (f10d && !f10Was) setCam((camMode == 2) ? 1 : 2);
            f10Was = f10d;
            bool f11d = (GetAsyncKeyState(VK_F11) & 0x8000) != 0;
            if (f11d && !f11Was) setCam(0);
            f11Was = f11d;
            bool bkd = (GetAsyncKeyState(VK_BACK) & 0x8000) != 0;
            if (bkd && !bkspWas) { camYawOff = 0.0f; camPitchOff = 0.0f; if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f); }
            bkspWas = bkd;

            // 7. Pause (P / Pause), Lights (L), ATC (~), Autopilot (Z, Ctrl+H/N/A/Z)
            bool pd = (((GetAsyncKeyState('P') & 0x8000) != 0) && !shiftHeld && !ctrlHeld) ||
                      ((GetAsyncKeyState(VK_PAUSE) & 0x8000) != 0);
            if (pd && !pauseWas) {
                LONG curP = InterlockedCompareExchange(&bridge.paused, 0, 0);
                InterlockedExchange(&bridge.paused, curP ? 0 : 1);
            }
            pauseWas = pd;
            bool ld = (GetAsyncKeyState('L') & 0x8000) != 0;
            if (ld && !lWas) {
                if ((lightMask & 4) == 0) lightMask |= (1 | 2 | 4 | 8 | 16);
                else lightMask = (lightMask & ~(4 | 8 | 16)) | 1 | 2;
                panelLightsOn = (lightMask & 32) ? 1 : panelLightsOn;
            }
            lWas = ld;
            bool td = (GetAsyncKeyState(VK_OEM_3) & 0x8000) != 0;
            if (td && !tildeWas) showAtc = !showAtc;
            tildeWas = td;

            bool zd = ((GetAsyncKeyState('Z') & 0x8000) != 0) && !ctrlHeld;
            if (zd && !zWas) {
                apMaster = !apMaster;
                // CMD only gates servo application; snapshot held altitude only if ALT HLD was already armed with no snapshot
                if (apMaster && apAltHold && afdsHeldAltFt <= 0.0f && bridge.haveState) {
                    afdsHeldAltFt = static_cast<float>(bridge.state.altMeters * 3.28084);
                }
            }
            zWas = zd;
            bool ahd = ((GetAsyncKeyState('H') & 0x8000) != 0) && ctrlHeld;
            if (ahd && !apHdgWas && (apFdActive || apMaster)) { apHdgHold = !apHdgHold; if (apHdgHold) { apNavHold = 0; apAprHold = 0; } }
            apHdgWas = ahd;
            bool and_ = ((GetAsyncKeyState('N') & 0x8000) != 0) && ctrlHeld;
            if (and_ && !apNavWas && (apFdActive || apMaster)) { apNavHold = !apNavHold; if (apNavHold) { apHdgHold = 0; apAprHold = 0; } }
            apNavWas = and_;
            bool apd = ((GetAsyncKeyState('A') & 0x8000) != 0) && ctrlHeld;
            if (apd && !apAprWas && (apFdActive || apMaster)) { apAprHold = !apAprHold; if (apAprHold) { apHdgHold = 0; apNavHold = 0; } }
            apAprWas = apd;
            bool azd = ((GetAsyncKeyState('Z') & 0x8000) != 0) && ctrlHeld;
            if (azd && !apAltWas && (apFdActive || apMaster)) {
                apAltHold = !apAltHold;
                if (apAltHold && bridge.haveState) {
                    const double curAlt = bridge.state.altMeters * 3.28084;
                    afdsHeldAltFt = (fabs(static_cast<double>(apAltTargetFt) - curAlt) > 200.0)
                                  ? apAltTargetFt : static_cast<float>(curAlt);
                }
            }
            apAltWas = azd;

            k1Down = (GetAsyncKeyState('1') & 0x8000) != 0;
            k2Down = (GetAsyncKeyState('2') & 0x8000) != 0;
            k3Down = (GetAsyncKeyState('3') & 0x8000) != 0;

            bool k4Down = (GetAsyncKeyState('4') & 0x8000) != 0;
            static bool k5WasDown = false, k6WasDown = false;
            bool k5Down = (GetAsyncKeyState('5') & 0x8000) != 0;
            bool k6Down = (GetAsyncKeyState('6') & 0x8000) != 0;
            if (showAtc) {
                int atcChoice = 0;
                if (k1Down && !k1WasDown) atcChoice = 1;
                else if (k2Down && !k2WasDown) atcChoice = 2;
                else if (k3Down && !k3WasDown) atcChoice = 3;
                else if (k4Down && !k4WasDown) atcChoice = 4;
                else if (k5Down && !k5WasDown) atcChoice = 5;
                else if (k6Down && !k6WasDown) atcChoice = 6;
                if (atcChoice > 0) {
                    FSX_SkyStateHost sky = {};
                    if (pWxGetSky) pWxGetSky(&sky);
                    openfsx::atc::ATCAircraftState atcAc;
                    atcAc.latDeg = bridge.haveState ? bridge.state.latDeg : rwySpawnLat;
                    atcAc.lonDeg = bridge.haveState ? bridge.state.lonDeg : rwySpawnLon;
                    atcAc.altFt  = bridge.haveState ? (bridge.state.altMeters * 3.28084) : rwySpawnAlt;
                    atcAc.windFromDeg = sky.windDirDeg;
                    atcAc.windKts     = sky.windSpeedKts;
                    atcAc.onGround    = bridge.haveState ? (bridge.onGround != 0) : true;
                    std::vector<openfsx::atc::ATCTrafficActor> tActors;
                    for (const auto& au : aiUnits) {
                        openfsx::atc::ATCTrafficActor ta;
                        ta.callsign = "AI";
                        ta.latDeg = rwySpawnLat + au.wz / 111320.0;
                        ta.lonDeg = rwySpawnLon + au.wx / (111320.0 * cos(rwySpawnLat * 0.017453292519943295));
                        ta.altFt  = au.wy * 3.28084;
                        ta.onGround = (au.phase == 3 || au.phase == 6);
                        tActors.push_back(ta);
                    }
                    if (atcCtrl.selectMenuOption(atcChoice, navDb, atcAc, tActors)) {
                        atcState.aiTrafficCount = static_cast<int>(aiUnits.size());
                        syncAtcOverlay();
                    }
                }
            }
            // Ctrl+P: Toggle interactive 2D Boeing 737-800 NG FMC / MCDU gauge
            static bool fplKeyWasDown = false;
            bool fplKeyDown = ((GetAsyncKeyState('P') & 0x8000) != 0) && ctrlHeld;
            if (fplKeyDown && !fplKeyWasDown) {
                mcduWnd.toggle(hwnd);
            }
            fplKeyWasDown = fplKeyDown;
            k1WasDown = k1Down; k2WasDown = k2Down; k3WasDown = k3Down; k4WasDown = k4Down;
            k5WasDown = k5Down; k6WasDown = k6Down;

            // Mouse right-drag head look & 2D cockpit hotspot interaction
            if (g_dragDeltaX != 0 || g_dragDeltaY != 0) {
                camYawOff += static_cast<float>(g_dragDeltaX) * 0.25f;
                camPitchOff -= static_cast<float>(g_dragDeltaY) * 0.20f;
                if (camYawOff > 180.0f) camYawOff -= 360.0f;
                if (camYawOff < -180.0f) camYawOff += 360.0f;
                if (camPitchOff > 60.0f) camPitchOff = 60.0f;
                if (camPitchOff < -60.0f) camPitchOff = -60.0f;
                g_dragDeltaX = 0; g_dragDeltaY = 0;
                if (pG3dCamLook) pG3dCamLook(camYawOff, camPitchOff);
            }
            auto handlePanelClickAt = [&](float px, float py) {
                if (px >= 121.0f && px <= 161.0f && py >= 425.0f && py <= 470.0f) {
                    masterBat = !masterBat;
                } else if (px >= 288.0f && px <= 325.0f && py >= 426.0f && py <= 473.0f) {
                    avionicsOn = !avionicsOn;
                } else if (px >= 342.0f && px <= 372.0f && py >= 418.0f && py <= 452.0f) {
                    panelLightsOn = !panelLightsOn;
                    if (panelLightsOn) lightMask |= 32; else lightMask &= ~32;
                } else if (px >= 467.0f && px <= 515.0f && py >= 415.0f && py <= 479.0f) {
                    flapsSetting = (flapsSetting < 0.25) ? 0.34 : (flapsSetting < 0.55 ? 0.67 : (flapsSetting < 0.85 ? 1.0 : 0.0));
                    flapsTrig = 1;
                } else if (px >= 340.0f && px <= 366.0f && py >= 225.0f && py <= 248.0f) {
                    kollsmanHpa += (px >= 353.0f) ? 1.0f : -1.0f;
                    if (kollsmanHpa < 950.0f) kollsmanHpa = 950.0f;
                    if (kollsmanHpa > 1050.0f) kollsmanHpa = 1050.0f;
                } else if (px >= 325.0f && px <= 350.0f && py >= 308.0f && py <= 332.0f) {
                    headingBugDeg = fmodf(headingBugDeg + ((px >= 337.0f) ? 5.0f : -5.0f) + 360.0f, 360.0f);
                } else if (px >= 515.0f && px <= 545.0f && py >= 156.0f && py <= 178.0f) {
                    parkBrakeOn = !parkBrakeOn;
                } else if (px >= 430.0f && px <= 452.0f && py >= 224.0f && py <= 246.0f) {
                    obs1Deg = fmodf(obs1Deg + ((px >= 441.0f) ? 5.0f : -5.0f) + 360.0f, 360.0f);
                } else if (px >= 519.0f && px <= 639.0f && py >= 200.0f && py < 240.0f) {
                    if (px >= 570.0f && px <= 586.0f) { std::swap(com1Khz, com1StbyKhz); }
                    else if (px > 586.0f) {
                        int step = (py < 220.0f) ? 1000 : 25;
                        com1StbyKhz += (px >= 613.0f) ? step : -step;
                        if (com1StbyKhz < 118000) com1StbyKhz = 136975;
                        if (com1StbyKhz > 136975) com1StbyKhz = 118000;
                    }
                } else if (px >= 519.0f && px <= 639.0f && py >= 240.0f && py < 281.0f) {
                    if (px >= 570.0f && px <= 586.0f) { std::swap(nav1Khz, nav1StbyKhz); }
                    else if (px > 586.0f) {
                        int step = (py < 260.0f) ? 1000 : 50;
                        nav1StbyKhz += (px >= 613.0f) ? step : -step;
                        if (nav1StbyKhz < 108000) nav1StbyKhz = 117950;
                        if (nav1StbyKhz > 117950) nav1StbyKhz = 108000;
                    }
                } else if (px >= 519.0f && px <= 639.0f && py >= 281.0f && py < 313.0f) {
                    int step = (py < 297.0f) ? 10 : 1;
                    adfKhz += (px >= 579.0f) ? step : -step;
                    if (adfKhz < 190) adfKhz = 1750;
                    if (adfKhz > 1750) adfKhz = 190;
                } else if (px >= 519.0f && px <= 639.0f && py >= 343.0f && py < 377.0f) {
                    xpdrCode = (xpdrCode + ((px >= 579.0f) ? 1 : 7776)) % 7778;
                } else if (px >= 519.0f && px <= 640.0f && py >= 377.0f && py <= 412.0f) {
                    if (px < 537.0f) { apMaster = !apMaster; }
                    else if (px < 554.0f) { if (apFdActive) { apHdgHold = !apHdgHold; if (apHdgHold) { apNavHold = 0; apAprHold = 0; } } }
                    else if (px < 570.0f) { if (apFdActive) { apNavHold = !apNavHold; if (apNavHold) { apHdgHold = 0; apAprHold = 0; } } }
                    else if (px < 586.0f) { if (apFdActive) { apAprHold = !apAprHold; if (apAprHold) { apHdgHold = 0; apNavHold = 0; } } }
                    else if (px < 604.0f) {
                        if (apFdActive) {
                            apAltHold = !apAltHold;
                            if (apAltHold && bridge.haveState) afdsHeldAltFt = static_cast<float>(bridge.state.altMeters * 3.28084);
                        }
                    } else {
                        apAltTargetFt += (px >= 622.0f) ? 100.0f : -100.0f;
                        if (apAltTargetFt < 500.0f) apAltTargetFt = 500.0f;
                        if (apAltTargetFt > 18000.0f) apAltTargetFt = 18000.0f;
                    }
                }
            };
            if (showLauncher && pG2dHitSetup && g_lBtnClicked) {
                int uAct = 0;
                if (pG2dHitSetup(g_mouseX, g_mouseY, &uAct)) {
                    g_lBtnClicked = false;
                    if (uAct == 1 || uAct == 2) {
                        apply_aircraft_idx(activeAcIdx + (uAct == 1 ? -1 : 1));
                    } else if (uAct == 3 || uAct == 4) {
                        char chosenIcao[16] = {};
                        _snprintf_s(chosenIcao, sizeof(chosenIcao), _TRUNCATE, "%s", activeIcao);
                        if (prompt_airport_icao(hwnd, chosenIcao, sizeof(chosenIcao))) {
                            if (load_airport_worldwide(chosenIcao, false)) {
                                auto_tune_radios(chosenIcao, rwySpawnLat, rwySpawnLon, rwySpawnHdg);
                                build_gps_route(chosenIcao, rwySpawnLat, rwySpawnLon, nullptr);
                                init_ai_traffic_for_airport(chosenIcao, rwySpawnAlt, rwySpawnHdg);
                                AcquireSRWLockExclusive(&bridge.lock);
                                bridge.rwyLat = rwySpawnLat; bridge.rwyLon = rwySpawnLon;
                                bridge.rwyAlt = rwySpawnAlt + 0.5; bridge.rwyHdg = rwySpawnHdg;
                                bridge.resetReq = true;
                                ReleaseSRWLockExclusive(&bridge.lock);
                                throttle = 0.10;
                            } else {
                                MessageBoxA(hwnd, "ICAO not found in FSX Scenery.", "FSX Airport Search", MB_OK | MB_ICONINFORMATION);
                            }
                        }
                        QueryPerformanceCounter(&qpcPrev);
                    } else if ((uAct == 5 || uAct == 6) && pWxPreset) {
                        wxPresetIdx = (wxPresetIdx + (uAct == 5 ? 9 : 1)) % 10;
                        pWxPreset(wxPresetIdx);
                        if (pWxGetSky && pSimWind) {
                            FSX_SkyStateHost sky = {};
                            if (pWxGetSky(&sky) == 0) pSimWind(sky.windDirDeg, sky.windSpeedKts, sky.turbulence);
                        }
                    } else if ((uAct == 7 || uAct == 8) && pWxSetTod) {
                        todIdx = (todIdx + (uAct == 7 ? 4 : 1)) % 5;
                        pWxSetTod(kTodPresets[todIdx]);
                    } else if (uAct == 9) {
                        shadowsOn = !shadowsOn;
                        if (pG3dGfx) pG3dGfx(shadowsOn ? 1 : 0, approachLightsOn ? 1 : 0);
                    } else if (uAct == 10) {
                        approachLightsOn = !approachLightsOn;
                        if (pG3dGfx) pG3dGfx(shadowsOn ? 1 : 0, approachLightsOn ? 1 : 0);
                    } else if (uAct == 11) {
                        showHud = !showHud;
                    } else if (uAct == 12) {
                        showLauncher = false;
                    }
                }
            }
            if (showGps && pG2dHitGps && g_lBtnClicked) {
                int gAct = 0, gIdx = 0;
                if (pG2dHitGps(g_mouseX, g_mouseY, gpsPageMode, &gAct, &gIdx)) {
                    g_lBtnClicked = false;
                    if (gAct == 1) { // D-> Direct-To prompt
                        char dstBuf[16] = {};
                        if (gpsRoute.size() > 1) _snprintf_s(dstBuf, sizeof(dstBuf), _TRUNCATE, "%s", gpsRoute.back().ident);
                        if (prompt_airport_icao(hwnd, dstBuf, sizeof(dstBuf))) {
                            double curLat = bridge.haveState ? bridge.state.latDeg : rwySpawnLat;
                            double curLon = bridge.haveState ? bridge.state.lonDeg : rwySpawnLon;
                            build_gps_route("P.POS", curLat, curLon, dstBuf);
                            navGpsMode = 1;
                            gpsPageMode = 0;
                        }
                        QueryPerformanceCounter(&qpcPrev);
                    } else if (gAct == 2) {
                        gpsPageMode = (gpsPageMode == 1) ? 0 : 1;
                    } else if (gAct == 3) {
                        gpsPageMode = (gpsPageMode == 2) ? 0 : 2;
                    } else if (gAct == 4) {
                        gpsTrackUp = !gpsTrackUp;
                    } else if (gAct == 5) {
                        static const float kRngs[6] = {5.0f, 10.0f, 25.0f, 50.0f, 100.0f, 200.0f};
                        for (int ri = 5; ri > 0; --ri) { if (gpsRangeNm >= kRngs[ri] - 0.5f) { gpsRangeNm = kRngs[ri - 1]; break; } }
                    } else if (gAct == 6) {
                        static const float kRngs[6] = {5.0f, 10.0f, 25.0f, 50.0f, 100.0f, 200.0f};
                        for (int ri = 0; ri < 5; ++ri) { if (gpsRangeNm <= kRngs[ri] + 0.5f) { gpsRangeNm = kRngs[ri + 1]; break; } }
                    } else if (gAct == 7 && gIdx >= 0 && static_cast<size_t>(gIdx) < gpsNearestCache.size()) {
                        double curLat = bridge.haveState ? bridge.state.latDeg : rwySpawnLat;
                        double curLon = bridge.haveState ? bridge.state.lonDeg : rwySpawnLon;
                        build_gps_route("P.POS", curLat, curLon, gpsNearestCache[static_cast<size_t>(gIdx)].ident);
                        navGpsMode = 1;
                        gpsPageMode = 0;
                    } else if (gAct == 8 && gIdx >= 0 && static_cast<size_t>(gIdx) < gpsRoute.size()) {
                        gpsLegIdx = gIdx;
                        navGpsMode = 1;
                        gpsPageMode = 0;
                    } else if (gAct == 9) {
                        navGpsMode = !navGpsMode;
                    }
                }
            }
            bool shiftDownG = ((GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0);
            bool gGlassDown = shiftDownG && ((GetAsyncKeyState('G') & 0x8000) != 0);
            if (gGlassDown && !glassKeyWasDown) showGlassAvionics = !showGlassAvionics;
            glassKeyWasDown = gGlassDown;

            vcTooltipText[0] = '\0';
            if (showPanel2D && pG2dMapPn && (g_lBtnClicked || g_lBtnDown)) {
                float px = 0.0f, py = 0.0f;
                if (pG2dMapPn(g_mouseX, g_mouseY, &px, &py)) {
                    // Continuous drag on throttle vernier (375..456, 425..480)
                    if (px >= 375.0f && px <= 456.0f && py >= 425.0f && py <= 480.0f) {
                        double t = (px - 385.0f) / 60.0f;
                        if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
                        throttle = t;
                    }
                    if (g_lBtnClicked) handlePanelClickAt(px, py);
                }
            } else if (camMode == 1 && !showPanel2D && pG3dRayVc) {
                RECT rcVc = {};
                GetClientRect(hwnd, &rcVc);
                vcTooltipWinW = rcVc.right - rcVc.left;
                vcTooltipWinH = rcVc.bottom - rcVc.top;
                int vcAct = 0;
                float hitU = 0.0f, hitV = 0.0f;
                int wheelSteps = g_mouseWheelDelta / 120;
                if (pG3dRayVc(g_mouseX, g_mouseY, vcTooltipWinW, vcTooltipWinH, &vcAct, &hitU, &hitV) == 0) {
                    SetCursor(LoadCursorA(nullptr, IDC_HAND));
                    FSX_GlassTelemetry tipTel = {};
                    tipTel.obs1Deg = obs1Deg; tipTel.headingBugDeg = headingBugDeg; tipTel.kollsmanHpa = kollsmanHpa;
                    tipTel.com1Khz = com1Khz; tipTel.nav1Khz = nav1Khz; tipTel.adfKhz = adfKhz; tipTel.xpdrCode = xpdrCode;
                    tipTel.apMaster = apMaster; tipTel.apAltTargetFt = apAltTargetFt;
                    fsx_format_vc_tooltip(vcAct, hitU, hitV, throttle, flapsSetting, gearDownCmd != 0,
                                          mixture, propPitch, pitchTrim, masterBat != 0, avionicsOn != 0,
                                          magnetos, parkBrakeOn != 0, fuelSelector, lightMask,
                                          pitotHeat != 0, spoilers, tipTel, vcTooltipText, sizeof(vcTooltipText));
                    if (vcAct == 116) {
                        _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                    "B737-800 FMC / MCDU [Click: Open 2D CDU]");
                    } else if (vcAct == 3) {
                        const float px = hitU * 1024.0f, py = hitV * 1024.0f;
                        if (px >= 205.0f && px <= 668.0f && py >= 801.0f && py <= 891.0f) {
                            // Exact autopilot.xml local coordinates (463x90)
                            const float lx = px - 205.0f, ly = py - 801.0f;
                            if (lx >= 30.0f && lx <= 66.0f && ly >= 34.0f && ly <= 70.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP COURSE (%03d) [Click L/R or Wheel: +/-5]", static_cast<int>(obs1Deg) % 360);
                            } else if (lx >= 62.0f && lx <= 88.0f && ly >= 48.0f && ly <= 88.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP FLIGHT DIRECTOR (%s) [Click: Toggle]", apFdActive ? "ON" : "OFF");
                            } else if (lx >= 88.0f && lx <= 134.0f && ly >= 4.0f && ly <= 62.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP A/T ARM (%s) [Click: Toggle]", apAtArm ? "ON" : "OFF");
                            } else if (lx >= 88.0f && lx < 118.0f && ly >= 62.0f && ly <= 88.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP N1 (%.0f%% LIM, %s) [Click: Toggle]", afdsCtrl.n1LimitPct(), apN1Hold ? "ON" : "OFF");
                            } else if (lx >= 118.0f && lx <= 156.0f && ly >= 62.0f && ly <= 88.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP SPEED (%s) [Click: Toggle]", apSpdHold ? "ON" : "OFF");
                            } else if (lx >= 158.0f && lx <= 194.0f && ly >= 40.0f && ly <= 72.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP IAS/MACH (%.0f kts) [Click L/R or Wheel: +/-5]", apSpdTargetKts);
                            } else if (lx >= 198.0f && lx <= 226.0f && ly >= 2.0f && ly <= 44.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP NAV/GPS (%s) [Click: Toggle]", navGpsMode ? "GPS" : "NAV");
                            } else if (lx >= 248.0f && lx <= 284.0f && ly >= 32.0f && ly <= 62.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP HEADING (%03d) [Click L/R or Wheel: +/-5]", static_cast<int>(headingBugDeg) % 360);
                            } else if (lx >= 248.0f && lx <= 282.0f && ly >= 62.0f && ly <= 84.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP HDG SEL (%s) [Click: Toggle]", apHdgHold ? "ON" : "OFF");
                            } else if (lx >= 294.0f && lx <= 326.0f && ly >= 40.0f && ly <= 62.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP VOR LOC (%s) [Click: Toggle]", apNavHold ? "ON" : "OFF");
                            } else if (lx >= 294.0f && lx <= 326.0f && ly >= 64.0f && ly <= 86.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP APP (%s) [Click: Toggle]", apAprHold ? "ON" : "OFF");
                            } else if (lx >= 342.0f && lx <= 378.0f && ly >= 30.0f && ly <= 64.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP ALTITUDE (%.0f ft) [Click L/R or Wheel: +/-100]", apAltTargetFt);
                            } else if (lx >= 342.0f && lx <= 376.0f && ly >= 64.0f && ly <= 86.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP ALT HLD (%s) [Click: Toggle]", apAltHold ? "ON" : "OFF");
                            } else if (lx >= 378.0f && lx <= 412.0f && ly >= 64.0f && ly <= 86.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP CMD A (%s) [Click: Toggle AP]", apMaster ? "ON" : "OFF");
                            } else if (lx >= 424.0f && lx <= 452.0f && ly >= 35.0f && ly <= 85.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "MCP VERT SPD (%.0f fpm) [Wheel/Click: +/-100]", apVsTargetFpm);
                            } else {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE, "B737-800 Autopilot MCP");
                            }
                        } else if (px >= 672.0f && px <= 815.0f && py >= 815.0f && py <= 891.0f) {
                            if (px < 743.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "EFIS BARO (%.0f hPa) [Click: STD 1013, Wheel: +/-1]", kollsmanHpa);
                            } else {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "EFIS NAV/GPS (%s) [Click: Toggle]", navGpsMode ? "GPS" : "NAV");
                            }
                        } else if (px >= 589.0f && px <= 779.0f && py >= 4.0f && py <= 534.0f) {
                            if (py < 82.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "XPDR (%04d) [Wheel: +/-1]", xpdrCode);
                            } else if (py < 246.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "NAV (%03d.%02d) [Click: Swap, Wheel: +/-50kHz]", nav1Khz / 1000, (nav1Khz % 1000) / 10);
                            } else if (py < 408.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "COM (%03d.%03d) [Click: Swap, Wheel: +/-25kHz]", com1Khz / 1000, com1Khz % 1000);
                            } else if (py >= 454.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "ADF (%d kHz) [Wheel: +/-1]", adfKhz);
                            } else {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE, "Radio Audio Panel");
                            }
                        } else if (px >= 4.0f && px <= 585.0f && py >= 4.0f && py <= 533.0f) {
                            if (py >= 410.0f && px >= 390.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "Overhead Lights (%s) [Click: Toggle]", panelLightsOn ? "ON" : "OFF");
                            } else if (py >= 260.0f && px < 200.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "Overhead Battery (%s) [Click: Toggle]", masterBat ? "ON" : "OFF");
                            } else if (py >= 260.0f && px < 390.0f) {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "Overhead Avionics/Bus (%s) [Click: Toggle]", avionicsOn ? "ON" : "OFF");
                            } else {
                                _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                            "Overhead Pitot/Anti-Ice (%s) [Click: Toggle]", pitotHeat ? "ON" : "OFF");
                            }
                        }
                    }
                    if (g_lBtnClicked || g_rBtnClicked || wheelSteps != 0) {
                        if (vcAct == 116) {
                        _snprintf_s(vcTooltipText, sizeof(vcTooltipText), _TRUNCATE,
                                    "B737-800 FMC / MCDU [Click: Open 2D CDU]");
                        if (g_lBtnClicked) {
                            mcduWnd.toggle(hwnd);
                        }
                    } else if (vcAct == 3) {
                            const float px = hitU * 1024.0f, py = hitV * 1024.0f;
                            if (px >= 205.0f && px <= 668.0f && py >= 801.0f && py <= 891.0f) {
                                // Exact autopilot.xml local coordinates (463x90)
                                const float lx = px - 205.0f, ly = py - 801.0f;
                                if (lx >= 30.0f && lx <= 66.0f && ly >= 34.0f && ly <= 70.0f) {
                                    int dir = (wheelSteps != 0) ? wheelSteps : (g_lBtnClicked ? (lx >= 48.0f ? 1 : -1) : 0);
                                    if (dir != 0) obs1Deg = fmodf(obs1Deg + dir * 5.0f + 360.0f, 360.0f);
                                } else if (lx >= 62.0f && lx <= 88.0f && ly >= 48.0f && ly <= 88.0f && g_lBtnClicked) {
                                    apFdActive = !apFdActive;
                                } else if (lx >= 88.0f && lx <= 134.0f && ly >= 4.0f && ly <= 62.0f && g_lBtnClicked) {
                                    apAtArm = !apAtArm;
                                    if (!apAtArm) { apSpdHold = 0; apN1Hold = false; }
                                } else if (lx >= 88.0f && lx < 118.0f && ly >= 62.0f && ly <= 88.0f && g_lBtnClicked) {
                                    if (apAtArm) {
                                        apN1Hold = !apN1Hold;
                                        if (apN1Hold) { apSpdHold = 0; afdsCtrl.pressN1(); }
                                        else afdsCtrl.pressN1();
                                    } else {
                                        apN1Hold = false;
                                    }
                                } else if (lx >= 118.0f && lx <= 156.0f && ly >= 62.0f && ly <= 88.0f && g_lBtnClicked) {
                                    // Match FSX autothrottle_arming_required=1: SPEED only engages when A/T ARM is ON
                                    if (apAtArm) {
                                        apSpdHold = !apSpdHold;
                                        if (apSpdHold) {
                                            apN1Hold = false;
                                            if (bridge.haveState && bridge.state.airspeedKts > 60.0) {
                                                apSpdTargetKts = floorf(static_cast<float>(bridge.state.airspeedKts) + 0.5f);
                                            }
                                        }
                                    } else {
                                        apSpdHold = 0;
                                    }
                                } else if (lx >= 158.0f && lx <= 194.0f && ly >= 40.0f && ly <= 72.0f) {
                                    int dir = (wheelSteps != 0) ? wheelSteps : (g_lBtnClicked ? (lx >= 176.0f ? 1 : -1) : 0);
                                    if (dir != 0) {
                                        apSpdTargetKts += dir * 5.0f;
                                        if (apSpdTargetKts < 100.0f) apSpdTargetKts = 100.0f;
                                        if (apSpdTargetKts > 400.0f) apSpdTargetKts = 400.0f;
                                    }
                                } else if (lx >= 198.0f && lx <= 226.0f && ly >= 2.0f && ly <= 44.0f && g_lBtnClicked) {
                                    navGpsMode = !navGpsMode;
                                } else if (lx >= 248.0f && lx <= 284.0f && ly >= 32.0f && ly <= 62.0f) {
                                    int dir = (wheelSteps != 0) ? wheelSteps : (g_lBtnClicked ? (lx >= 266.0f ? 1 : -1) : 0);
                                    if (dir != 0) headingBugDeg = fmodf(headingBugDeg + dir * 5.0f + 360.0f, 360.0f);
                                } else if (lx >= 248.0f && lx <= 282.0f && ly >= 62.0f && ly <= 84.0f && g_lBtnClicked) {
                                    if (apFdActive || apMaster) { apHdgHold = !apHdgHold; if (apHdgHold) { apNavHold = 0; apAprHold = 0; lnavActive = false; mcduWnd.setLnavVnavState(lnavActive, vnavActive); } }
                                } else if (lx >= 294.0f && lx <= 326.0f && ly >= 40.0f && ly <= 62.0f && g_lBtnClicked) {
                                    if (apFdActive || apMaster) { apNavHold = !apNavHold; if (apNavHold) { apHdgHold = 0; apAprHold = 0; lnavActive = false; mcduWnd.setLnavVnavState(lnavActive, vnavActive); } }
                                } else if (lx >= 294.0f && lx <= 326.0f && ly >= 64.0f && ly <= 86.0f && g_lBtnClicked) {
                                    if (apFdActive || apMaster) { apAprHold = !apAprHold; if (apAprHold) { apHdgHold = 0; apNavHold = 0; lnavActive = false; vnavActive = false; mcduWnd.setLnavVnavState(lnavActive, vnavActive); } }
                                } else if (lx >= 342.0f && lx <= 378.0f && ly >= 30.0f && ly <= 64.0f) {
                                    int dir = (wheelSteps != 0) ? wheelSteps : (g_lBtnClicked ? (lx >= 360.0f ? 1 : -1) : 0);
                                    if (dir != 0) {
                                        apAltTargetFt += dir * 100.0f;
                                        if (apAltTargetFt < 0.0f) apAltTargetFt = 0.0f;
                                        if (apAltTargetFt > 45000.0f) apAltTargetFt = 45000.0f;
                                        if (bridge.haveState) {
                                            const double curAlt = bridge.state.altMeters * 3.28084;
                                            const double diff = static_cast<double>(apAltTargetFt) - curAlt;
                                            if (diff > 200.0 && apVsTargetFpm <= 0.0f) {
                                                apVsTargetFpm = 2100.0f;
                                                afdsHeldAltFt = apAltTargetFt;
                                            } else if (diff < -200.0 && apVsTargetFpm >= 0.0f) {
                                                apVsTargetFpm = -2000.0f;
                                                afdsHeldAltFt = apAltTargetFt;
                                            }
                                        }
                                    }
                                } else if (lx >= 342.0f && lx <= 376.0f && ly >= 64.0f && ly <= 86.0f && g_lBtnClicked) {
                                    if (apFdActive || apMaster) {
                                        apAltHold = !apAltHold;
                                        if (apAltHold) { vnavActive = false; mcduWnd.setLnavVnavState(lnavActive, vnavActive); }
                                        if (apAltHold && bridge.haveState) {
                                            const double curAlt = bridge.state.altMeters * 3.28084;
                                            const double diff = static_cast<double>(apAltTargetFt) - curAlt;
                                            // FSX 737 MCP has no LVL CHG button: climb/descend to MCP altitude if >200 ft away
                                            if (diff > 200.0) {
                                                afdsHeldAltFt = apAltTargetFt;
                                                if (apVsTargetFpm <= 0.0f) apVsTargetFpm = 2100.0f;
                                            } else if (diff < -200.0) {
                                                afdsHeldAltFt = apAltTargetFt;
                                                if (apVsTargetFpm >= 0.0f) apVsTargetFpm = -2000.0f;
                                            } else {
                                                afdsHeldAltFt = static_cast<float>(curAlt);
                                                apVsTargetFpm = 0.0f;
                                            }
                                        }
                                    }
                                } else if (lx >= 378.0f && lx <= 412.0f && ly >= 64.0f && ly <= 86.0f && g_lBtnClicked) {
                                    apMaster = !apMaster;
                                    if (apMaster && apAltHold && afdsHeldAltFt <= 0.0f && bridge.haveState) {
                                        afdsHeldAltFt = static_cast<float>(bridge.state.altMeters * 3.28084);
                                    }
                                } else if (lx >= 424.0f && lx <= 452.0f && ly >= 35.0f && ly <= 85.0f) {
                                    int dir = (wheelSteps != 0) ? wheelSteps : (g_lBtnClicked ? (ly < 60.0f ? 1 : -1) : 0);
                                    if (dir != 0) {
                                        apVsTargetFpm += dir * 100.0f;
                                        if (apVsTargetFpm < -4000.0f) apVsTargetFpm = -4000.0f;
                                        if (apVsTargetFpm > 4000.0f) apVsTargetFpm = 4000.0f;
                                    }
                                }
                            } else if (px >= 672.0f && px <= 815.0f && py >= 815.0f && py <= 891.0f) {
                                if (px < 743.0f) {
                                    if (wheelSteps != 0) {
                                        kollsmanHpa += wheelSteps * 1.0f;
                                        if (kollsmanHpa < 950.0f) kollsmanHpa = 950.0f;
                                        if (kollsmanHpa > 1050.0f) kollsmanHpa = 1050.0f;
                                    } else if (g_lBtnClicked) {
                                        kollsmanHpa = 1013.25f;
                                    }
                                } else if (g_lBtnClicked) {
                                    navGpsMode = !navGpsMode;
                                }
                            } else if (px >= 589.0f && px <= 779.0f && py >= 4.0f && py <= 534.0f) {
                                if (py < 82.0f && wheelSteps != 0) {
                                    xpdrCode = (xpdrCode + wheelSteps + 7778) % 7778;
                                } else if (py >= 87.0f && py < 246.0f) {
                                    if (wheelSteps != 0) {
                                        nav1Khz += wheelSteps * 50;
                                        if (nav1Khz < 108000) nav1Khz = 108000;
                                        if (nav1Khz > 117950) nav1Khz = 117950;
                                    } else if (g_lBtnClicked) {
                                        std::swap(nav1Khz, nav1StbyKhz);
                                    }
                                } else if (py >= 249.0f && py < 408.0f) {
                                    if (wheelSteps != 0) {
                                        com1Khz += wheelSteps * 25;
                                        if (com1Khz < 118000) com1Khz = 118000;
                                        if (com1Khz > 136975) com1Khz = 136975;
                                    } else if (g_lBtnClicked) {
                                        std::swap(com1Khz, com1StbyKhz);
                                    }
                                } else if (py >= 454.0f && wheelSteps != 0) {
                                    adfKhz += wheelSteps;
                                    if (adfKhz < 190) adfKhz = 190;
                                    if (adfKhz > 1750) adfKhz = 1750;
                                }
                            } else if (px >= 4.0f && px <= 585.0f && py >= 4.0f && py <= 533.0f && g_lBtnClicked) {
                                if (py >= 410.0f && px >= 390.0f) {
                                    panelLightsOn = !panelLightsOn;
                                    lightMask ^= 4;
                                } else if (py >= 260.0f && px < 200.0f) {
                                    masterBat = !masterBat;
                                } else if (py >= 260.0f && px < 390.0f) {
                                    avionicsOn = !avionicsOn;
                                } else {
                                    pitotHeat = !pitotHeat;
                                }
                            }
                        } else if (vcAct == 1 || vcAct == 2) {
                            if (wheelSteps != 0) {
                                if (vcAct == 1) {
                                    if (hitU > 0.72f) obs1Deg = fmodf(obs1Deg + wheelSteps * 5.0f + 360.0f, 360.0f);
                                    else headingBugDeg = fmodf(headingBugDeg + wheelSteps * 5.0f + 360.0f, 360.0f);
                                } else if (hitV < 0.35f) {
                                    com1Khz += wheelSteps * 25;
                                    if (com1Khz < 118000) com1Khz = 118000; else if (com1Khz > 136975) com1Khz = 136975;
                                } else {
                                    apAltTargetFt += wheelSteps * 100.0f;
                                    if (apAltTargetFt < 0.0f) apAltTargetFt = 0.0f;
                                }
                            } else if (g_lBtnClicked) {
                                if (vcAct == 2) {
                                    handlePanelClickAt(519.0f + hitU * 121.0f, 200.0f + hitV * 212.0f);
                                } else if (hitV > 0.75f) {
                                    handlePanelClickAt(120.0f + hitU * 400.0f, 445.0f);
                                } else if (hitU > 0.72f) {
                                    handlePanelClickAt(440.0f, 235.0f);
                                } else {
                                    handlePanelClickAt(337.0f, 320.0f);
                                }
                            }
                        } else if (vcAct == 100) { // ANIM_THROTTLE
                            if (wheelSteps != 0) throttle = (std::max)(0.0, (std::min)(1.0, throttle + wheelSteps * 0.05));
                            else if (g_lBtnClicked) throttle = (throttle < 0.5) ? 0.85 : 0.25;
                        } else if (vcAct == 101) { // ANIM_FLAPS_HANDLE
                            int dir = (wheelSteps != 0) ? (wheelSteps > 0 ? -1 : 1) : (g_rBtnClicked ? -1 : 1);
                            flapsSetting = (std::max)(0.0, (std::min)(1.0, flapsSetting + dir * 0.334));
                            flapsTrig = 1;
                        } else if (vcAct == 102 && g_lBtnClicked) { // ANIM_GEAR
                            gearDownCmd = !gearDownCmd;
                        } else if (vcAct == 103) { // ANIM_MIXTURE
                            if (wheelSteps != 0) mixture = (std::max)(0.0, (std::min)(1.0, mixture + wheelSteps * 0.05));
                            else if (g_lBtnClicked) mixture = (mixture < 0.5) ? 1.0 : 0.0;
                        } else if (vcAct == 104) { // ANIM_PROP_LEVER
                            if (wheelSteps != 0) propPitch = (std::max)(0.0, (std::min)(1.0, propPitch + wheelSteps * 0.05));
                            else if (g_lBtnClicked) propPitch = (propPitch < 0.5) ? 1.0 : 0.5;
                        } else if (vcAct == 105) { // ANIM_TRIM
                            if (wheelSteps != 0) pitchTrim = (std::max)(-1.0, (std::min)(1.0, pitchTrim + wheelSteps * 0.05));
                            else if (g_lBtnClicked) pitchTrim = 0.0;
                        } else if (vcAct == 106 && g_lBtnClicked) { // ANIM_MASTER_BAT
                            masterBat = !masterBat;
                        } else if (vcAct == 107 && g_lBtnClicked) { // ANIM_AVIONICS
                            avionicsOn = !avionicsOn;
                        } else if (vcAct == 108) { // ANIM_MAGNETOS
                            int step = (wheelSteps != 0) ? (wheelSteps > 0 ? 1 : 3) : (g_rBtnClicked ? 3 : 1);
                            magnetos = (magnetos + step) % 4;
                        } else if (vcAct == 109 && g_lBtnClicked) { // ANIM_PARK_BRAKE
                            parkBrakeOn = !parkBrakeOn;
                        } else if (vcAct == 110) { // ANIM_FUEL_SEL
                            int step = (wheelSteps != 0) ? (wheelSteps > 0 ? 1 : 3) : (g_rBtnClicked ? 3 : 1);
                            fuelSelector = (fuelSelector + step) % 4;
                        } else if (vcAct == 111 && g_lBtnClicked) { // ANIM_LIGHT_SWITCH
                            lightMask ^= 4;
                        } else if (vcAct == 112 && g_lBtnClicked) { // ANIM_PITOT_HEAT
                            pitotHeat = !pitotHeat;
                        } else if (vcAct == 113) { // ANIM_SPOILERS
                            if (wheelSteps != 0) spoilers = (std::max)(0.0, (std::min)(1.0, spoilers + wheelSteps * 0.1));
                            else if (g_lBtnClicked) spoilers = (spoilers < 0.5) ? 1.0 : 0.0;
                        } else if (vcAct == 114 && g_lBtnClicked) { // ANIM_AT_ARM
                            apAtArm = !apAtArm;
                            if (!apAtArm) apSpdHold = 0;
                        } else if (vcAct == 115 && g_lBtnClicked) { // ANIM_FD_SWITCH (1:1 AUTOPILOT FLIGHT DIRECTOR ACTIVE)
                            apFdActive = !apFdActive;
                        }
                    }
                }
            }
            g_lBtnClicked = false;
            g_rBtnClicked = false;
            if (g_mouseWheelDelta >= 120 || g_mouseWheelDelta <= -120) g_mouseWheelDelta %= 120;

            bool gotPad = false;
            if (pXInputGetState) {
                XINPUT_STATE xst = {};
                for (DWORD u = 0; u < 4; ++u) {
                    if (pXInputGetState(u, &xst) == ERROR_SUCCESS) { gotPad = true; break; }
                }
                if (gotPad) {
                    // Exact FSX Standard.xml Xbox 360 Controller AxScale & AxNull sensitivity curve
                    auto applyFsxAxis = [](double rawNorm, int axScale, int axNull) -> double {
                        double nullZone = static_cast<double>(axNull) / 127.0;
                        if (fabs(rawNorm) <= nullZone) return 0.0;
                        double u = (fabs(rawNorm) - nullZone) / (1.0 - nullZone);
                        if (u > 1.0) u = 1.0;
                        double sens = static_cast<double>(abs(axScale)) / 127.0;
                        double curved = pow(u, 1.35) * (0.65 + 0.70 * sens);
                        if (curved > 1.0) curved = 1.0;
                        double sgn = (rawNorm >= 0.0) ? 1.0 : -1.0;
                        if (axScale < 0) sgn = -sgn;
                        return sgn * curved;
                    };
                    const auto& gp = xst.Gamepad;
                    aileron  += applyFsxAxis(static_cast<double>(gp.sThumbLX) / 32767.0,  64, 36); // AXIS_AILERONS_SET
                    elevator += applyFsxAxis(static_cast<double>(gp.sThumbLY) / 32767.0, -64, 36); // AXIS_ELEVATOR_SET
                    double rawRud = (static_cast<double>(gp.bRightTrigger) - static_cast<double>(gp.bLeftTrigger)) / 255.0;
                    rudder   += applyFsxAxis(rawRud, 64, 36); // AXIS_RUDDER_SET

                    double rx = applyFsxAxis(static_cast<double>(gp.sThumbRX) / 32767.0,  16, 64); // AXIS_PAN_HEADING
                    double ry = applyFsxAxis(static_cast<double>(gp.sThumbRY) / 32767.0, -16, 64); // AXIS_PAN_PITCH
                    if (rx != 0.0 || ry != 0.0) {
                        camYawOff += static_cast<float>(-rx * 140.0 * dt);
                        if (camYawOff >  180.0f) camYawOff -= 360.0f;
                        if (camYawOff < -180.0f) camYawOff += 360.0f;
                        camPitchOff += static_cast<float>(-ry * 95.0 * dt);
                        if (camPitchOff >  60.0f) camPitchOff =  60.0f;
                        if (camPitchOff < -60.0f) camPitchOff = -60.0f;
                        if (pG3dCamLook) pG3dCamLook(camYawOff, camPitchOff);
                    }

                    // Exact FSX Standard.xml Xbox 360 Controller Buttons:
                    // A=BRAKES, B=DECREASE_THROTTLE, Y=INCREASE_THROTTLE, LB/RB=VIEW_MODE, Start=GEAR_TOGGLE, L3=PAUSE, R3=Center
                    // D-Pad Up/Down=ELEV_TRIM_DN/UP, D-Pad Left/Right=FLAPS_DECR/INCR
                    if (gp.wButtons & XINPUT_GAMEPAD_A) brakesOn = 1;
                    double thrStep = 0.0;
                    if (gp.wButtons & XINPUT_GAMEPAD_Y) thrStep =  0.55;
                    if (gp.wButtons & XINPUT_GAMEPAD_B) thrStep = -0.55;
                    if (thrStep != 0.0) {
                        throttle += thrStep * dt;
                        if (throttle < 0.0) throttle = 0.0;
                        if (throttle > 1.0) throttle = 1.0;
                    }
                    if (gp.wButtons & XINPUT_GAMEPAD_DPAD_UP)   { pitchTrim -= 0.65 * dt; if (pitchTrim < -1.0) pitchTrim = -1.0; }
                    if (gp.wButtons & XINPUT_GAMEPAD_DPAD_DOWN) { pitchTrim += 0.65 * dt; if (pitchTrim >  1.0) pitchTrim =  1.0; }

                    WORD pressed = static_cast<WORD>(gp.wButtons & ~prevPadBtns);
                    if (pressed & XINPUT_GAMEPAD_RIGHT_THUMB) {
                        camYawOff = 0.0f;
                        camPitchOff = 0.0f;
                        if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                    }
                    if (pressed & (XINPUT_GAMEPAD_LEFT_SHOULDER | XINPUT_GAMEPAD_RIGHT_SHOULDER)) {
                        camMode = (camMode == 1) ? 0 : 1;
                        if (pG3dCockpit) pG3dCockpit(camMode);
                        else if (pG3dChase) pG3dChase(camMode == 0 ? 1 : 0);
                        showPanel2D = false;
                        camYawOff = 0.0f;
                        camPitchOff = 0.0f;
                        if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                    }
                    if (pressed & XINPUT_GAMEPAD_START) {
                        gearDownCmd = !gearDownCmd;
                    }
                    if (pressed & XINPUT_GAMEPAD_LEFT_THUMB) {
                        LONG curP = InterlockedCompareExchange(&bridge.paused, 0, 0);
                        InterlockedExchange(&bridge.paused, curP ? 0 : 1);
                    }
                    if (pressed & XINPUT_GAMEPAD_DPAD_RIGHT) {
                        flapsSetting += 0.34;
                        if (flapsSetting > 1.0) flapsSetting = 1.0;
                        flapsTrig = 1;
                    }
                    if (pressed & XINPUT_GAMEPAD_DPAD_LEFT) {
                        flapsSetting -= 0.34;
                        if (flapsSetting < 0.0) flapsSetting = 0.0;
                        flapsTrig = 1;
                    }
                    prevPadBtns = gp.wButtons;
                } else {
                    prevPadBtns = 0;
                }
            }

            // Logitech Extreme 3D Pro (and standard WinMM 4-axis flight joysticks)
            static HMODULE hWinMM = LoadLibraryA("winmm.dll");
            using JoyGetPosExFn   = MMRESULT(WINAPI*)(UINT, LPJOYINFOEX);
            using JoyGetDevCapsFn = MMRESULT(WINAPI*)(UINT_PTR, LPJOYCAPSA, UINT);
            static auto pJoyGetPosEx = hWinMM
                ? reinterpret_cast<JoyGetPosExFn>(reinterpret_cast<void*>(GetProcAddress(hWinMM, "joyGetPosEx")))
                : nullptr;
            static auto pJoyGetDevCaps = hWinMM
                ? reinterpret_cast<JoyGetDevCapsFn>(reinterpret_cast<void*>(GetProcAddress(hWinMM, "joyGetDevCapsA")))
                : nullptr;
            static int    s_joyId = -2;
            static DWORD  s_prevJoyBtns = 0;
            static double s_prevJoySlider = -1.0;

            if (!gotPad && pJoyGetPosEx) {
                if (s_joyId == -2) {
                    s_joyId = -1;
                    for (UINT id = 0; id < 16; ++id) {
                        JOYINFOEX probe = {};
                        probe.dwSize = sizeof(probe);
                        probe.dwFlags = JOY_RETURNALL;
                        if (pJoyGetPosEx(id, &probe) == JOYERR_NOERROR) {
                            if (s_joyId < 0) s_joyId = static_cast<int>(id);
                            if (pJoyGetDevCaps) {
                                JOYCAPSA caps = {};
                                if (pJoyGetDevCaps(id, &caps, sizeof(caps)) == JOYERR_NOERROR) {
                                    if (strstr(caps.szPname, "Logitech") || strstr(caps.szPname, "Extreme")) {
                                        s_joyId = static_cast<int>(id);
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
                if (s_joyId >= 0) {
                    JOYINFOEX ji = {};
                    ji.dwSize = sizeof(ji);
                    ji.dwFlags = JOY_RETURNALL;
                    if (pJoyGetPosEx(static_cast<UINT>(s_joyId), &ji) == JOYERR_NOERROR) {
                        auto normJoyAxis = [](DWORD raw, double dz) -> double {
                            double v = (static_cast<double>(raw) - 32767.5) / 32767.5;
                            if (fabs(v) <= dz) return 0.0;
                            double s = (fabs(v) - dz) / (1.0 - dz);
                            if (s > 1.0) s = 1.0;
                            return (v >= 0.0) ? s : -s;
                        };
                        aileron  += normJoyAxis(ji.dwXpos, 0.05) * 0.90;
                        elevator += normJoyAxis(ji.dwYpos, 0.05) * 0.90;
                        rudder   -= normJoyAxis(ji.dwRpos, 0.08) * 0.85;

                        double sliderThr = 1.0 - (static_cast<double>(ji.dwZpos) / 65535.0);
                        if (sliderThr < 0.0) sliderThr = 0.0; else if (sliderThr > 1.0) sliderThr = 1.0;
                        if (s_prevJoySlider < 0.0 || fabs(sliderThr - s_prevJoySlider) > 0.005) {
                            throttle = sliderThr;
                            s_prevJoySlider = sliderThr;
                        }

                        if (ji.dwPOV != JOY_POVCENTERED && ji.dwPOV <= 35999) {
                            double povRad = static_cast<double>(ji.dwPOV) * 0.01 * (3.14159265358979323846 / 180.0);
                            double hx = sin(povRad);
                            double hy = cos(povRad);
                            camYawOff += static_cast<float>(-hx * 120.0 * dt);
                            if (camYawOff >  180.0f) camYawOff -= 360.0f;
                            if (camYawOff < -180.0f) camYawOff += 360.0f;
                            camPitchOff += static_cast<float>(hy * 80.0 * dt);
                            if (camPitchOff >  60.0f) camPitchOff =  60.0f;
                            if (camPitchOff < -60.0f) camPitchOff = -60.0f;
                            if (pG3dCamLook) pG3dCamLook(camYawOff, camPitchOff);
                        }

                        if (ji.dwButtons & 0x001u) brakesOn = 1; // Trigger: wheel brakes
                        DWORD jPressed = ji.dwButtons & ~s_prevJoyBtns;
                        if (jPressed & 0x002u) { // Thumb button: center look
                            camYawOff = 0.0f;
                            camPitchOff = 0.0f;
                            if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                        }
                        if (jPressed & 0x004u) { // Btn 3: flaps down / cycle
                            flapsSetting = (flapsSetting < 0.25) ? 0.5 : (flapsSetting < 0.75 ? 1.0 : 0.0);
                            flapsTrig = 1;
                        }
                        if (jPressed & 0x008u) { // Btn 4: flaps up
                            flapsSetting = (flapsSetting > 0.75) ? 0.5 : 0.0;
                            flapsTrig = 1;
                        }
                        if (jPressed & 0x010u) { // Btn 5: cycle camera
                            camMode = (camMode == 1) ? 0 : 1;
                            if (pG3dCockpit) pG3dCockpit(camMode);
                            else if (pG3dChase) pG3dChase(camMode == 0 ? 1 : 0);
                            showPanel2D = false;
                            camYawOff = 0.0f;
                            camPitchOff = 0.0f;
                            if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                        }
                        if (jPressed & 0x020u) { // Btn 6: toggle HUD
                            showHud = !showHud;
                        }
                        if (jPressed & 0x0C0u) { // Btn 7/8: reset to runway
                            doReset = true;
                            throttle = 0.10;
                        }
                        s_prevJoyBtns = ji.dwButtons;
                    } else {
                        s_joyId = -2;
                        s_prevJoyBtns = 0;
                    }
                }
            }

            if (elevator < -1.0) elevator = -1.0; else if (elevator > 1.0) elevator = 1.0;
            if (aileron  < -1.0) aileron  = -1.0; else if (aileron  > 1.0) aileron  = 1.0;
            if (rudder   < -1.0) rudder   = -1.0; else if (rudder   > 1.0) rudder   = 1.0;

            AcquireSRWLockExclusive(&bridge.lock);
            bridge.throttle = throttle;
            // Preserve AP servo outputs when CMD is active and manual yoke is neutral
            bridge.elevator = (apServosActive && fabs(elevator) < 0.25) ? apOutElev : elevator;
            bridge.aileron = (apServosActive && fabs(aileron) < 0.25) ? apOutAil : aileron;
            bridge.rudder = rudder;
            bridge.flaps = flapsSetting;
            bridge.brakes = brakesOn;
            bridge.sysIn = {mixture, propPitch, pitchTrim, spoilers, gearDownCmd, effMagnetos,
                            masterBat, alternatorOn, avionicsOn, fuelSelector, pitotHeat, lightMask};
            if (flapsTrig) bridge.flapsTrig = 1;
            if (doReset) bridge.resetReq = true;
            ReleaseSRWLockExclusive(&bridge.lock);
        }

        app->StepTick();
        FSX_AircraftState st = {};
        bool haveState = false;
        int isStall = 0;
        int onGnd = 0;
        if (hPhysThread) {
            AcquireSRWLockShared(&bridge.lock);
            st = bridge.state;
            sysState = bridge.sysOut;
            haveState = bridge.haveState;
            isStall = bridge.isStalling;
            onGnd = bridge.onGround;
            ReleaseSRWLockShared(&bridge.lock);
        } else if (pSimCtrl && pSimStep && pSimState) {
            if (pTerrElev && pSimSetGnd && pSimState(&st) == 0) {
                double gnd = 0.0;
                if (pTerrElev(st.latDeg, st.lonDeg, &gnd) == 0) pSimSetGnd(gnd);
            }
            if (pSimSetSys) {
                FSX_SystemsInput si = {mixture, propPitch, pitchTrim, spoilers, gearDownCmd, magnetos,
                                       masterBat, alternatorOn, avionicsOn, fuelSelector, pitotHeat, lightMask};
                pSimSetSys(&si);
            }
            pSimCtrl(throttle, elevator, aileron, rudder);
            pSimStep(dt);
            if (pSimState(&st) == 0) {
                haveState = true;
                isStall = pSimStall ? pSimStall() : 0;
                onGnd = pSimOnGnd ? pSimOnGnd() : 0;
                if (pSimGetSys) pSimGetSys(&sysState);
                if (pSndEng) pSndEng(st.rpm, throttle);
                int tdTrig = pSimTd ? pSimTd() : 0;
                if (pSndWarn) pSndWarn(isStall || sysState.gearWarning, flapsTrig, tdTrig);
                simConnectSrv.pump(st.latDeg, st.lonDeg, st.altMeters, st.airspeedKts,
                                   st.headingDeg, st.pitchDeg, st.bankDeg, st.verticalSpeedFpm, st.rpm);
            }
        }
        if (!automatedD3D11) {
            SimConnectRemoteCmd rc;
            while (simConnectSrv.pollCommand(rc)) {
                if (rc.type == SimConnectRemoteCmd::CMD_SET_POS) {
                    AcquireSRWLockExclusive(&bridge.lock);
                    bridge.rwyLat = rc.a; bridge.rwyLon = rc.b;
                    bridge.rwyAlt = rc.c; bridge.rwyHdg = rc.d;
                    bridge.resetReq = true;
                    ReleaseSRWLockExclusive(&bridge.lock);
                } else if (rc.type == SimConnectRemoteCmd::CMD_SET_WX && pWxPreset) {
                    wxPresetIdx = ((static_cast<int>(rc.a) % 10) + 10) % 10;
                    pWxPreset(wxPresetIdx);
                    if (pWxGetSky && pSimWind) {
                        FSX_SkyStateHost sky = {};
                        if (pWxGetSky(&sky) == 0) pSimWind(sky.windDirDeg, sky.windSpeedKts, sky.turbulence);
                    }
                } else if (rc.type == SimConnectRemoteCmd::CMD_SET_TOD && pWxSetTod) {
                    pWxSetTod(rc.a);
                } else if (rc.type == SimConnectRemoteCmd::CMD_EVENT) {
                    if (_stricmp(rc.text, "GEAR_TOGGLE") == 0) gearDownCmd = !gearDownCmd;
                    else if (_stricmp(rc.text, "SPOILERS_TOGGLE") == 0) spoilers = (spoilers < 0.5) ? 1.0 : 0.0;
                    else if (_stricmp(rc.text, "FLAPS_INCR") == 0) { flapsSetting += 0.3333; if (flapsSetting > 1.0) flapsSetting = 1.0; }
                    else if (_stricmp(rc.text, "FLAPS_DECR") == 0) { flapsSetting -= 0.3333; if (flapsSetting < 0.0) flapsSetting = 0.0; }
                }
            }
        }
        if (haveState) {
            if (!replayMode) {
                replayClock += dt;
                replayRecAccum += dt;
                if (replayRecAccum >= 0.033) {
                    replayRecAccum = 0.0;
                    replayBuf.push_back({replayClock, st.latDeg, st.lonDeg, st.altMeters,
                                         st.pitchDeg, st.bankDeg, st.headingDeg,
                                         st.airspeedKts, st.verticalSpeedFpm, st.rpm,
                                         flapsSetting, sysState.gearPos, spoilers});
                    if (replayBuf.size() > 18000) replayBuf.erase(replayBuf.begin());
                }
            } else if (!replayBuf.empty()) {
                replayPlayTime += dt;
                if (replayPlayTime > replayBuf.back().t) replayPlayTime = replayBuf.front().t;
                size_t hi = 0;
                while (hi + 1 < replayBuf.size() && replayBuf[hi + 1].t < replayPlayTime) ++hi;
                size_t lo = hi;
                size_t nx = (hi + 1 < replayBuf.size()) ? (hi + 1) : hi;
                double span = replayBuf[nx].t - replayBuf[lo].t;
                double alpha = (span > 1e-6) ? ((replayPlayTime - replayBuf[lo].t) / span) : 0.0;
                if (alpha < 0.0) alpha = 0.0;
                if (alpha > 1.0) alpha = 1.0;
                auto lerpD = [&](double a, double b) { return a + (b - a) * alpha; };
                const auto& s0 = replayBuf[lo];
                const auto& s1 = replayBuf[nx];
                st.latDeg = lerpD(s0.lat, s1.lat);
                st.lonDeg = lerpD(s0.lon, s1.lon);
                st.altMeters = lerpD(s0.alt, s1.alt);
                st.pitchDeg = lerpD(s0.pitch, s1.pitch);
                st.bankDeg = lerpD(s0.bank, s1.bank);
                double dh = fmod(s1.hdg - s0.hdg + 540.0, 360.0) - 180.0;
                st.headingDeg = fmod(s0.hdg + dh * alpha + 360.0, 360.0);
                st.airspeedKts = lerpD(s0.kts, s1.kts);
                st.verticalSpeedFpm = lerpD(s0.vs, s1.vs);
                st.rpm = lerpD(s0.rpm, s1.rpm);
                flapsSetting = lerpD(s0.flaps, s1.flaps);
                sysState.gearPos = lerpD(s0.gear, s1.gear);
                spoilers = lerpD(s0.spoilers, s1.spoilers);
            }
            if (mpNode.isRunning()) {
                FSX_MultiplayerPacket lp = {};
                lp.magic = 0x4653584Du;
                lp.peerId = static_cast<uint32_t>(GetCurrentProcessId()) ^ 0x5A17u;
                const char* acF = aircraftList.empty() ? "C172" : aircraftList[static_cast<size_t>(activeAcIdx)].folder;
                lp.aircraftSlot = (_stricmp(acF, "B737_800") == 0) ? 1 : ((_stricmp(acF, "Airbus_A321") == 0) ? 2 : 0);
                _snprintf_s(lp.callsign, sizeof(lp.callsign), _TRUNCATE, "FSX-%04X", lp.peerId & 0xFFFFu);
                lp.latDeg = st.latDeg; lp.lonDeg = st.lonDeg; lp.altMeters = st.altMeters;
                lp.pitchDeg = static_cast<float>(st.pitchDeg);
                lp.bankDeg = static_cast<float>(st.bankDeg);
                lp.headingDeg = static_cast<float>(st.headingDeg);
                lp.airspeedKts = static_cast<float>(st.airspeedKts);
                mpNode.pump(lp, static_cast<uint64_t>(GetTickCount64()), mpPeers);
            }
        }
        if (haveState) {
            int curCc = static_cast<int>(floor((st.lonDeg + 180.0) / 3.75));
            int curRr = static_cast<int>(floor((90.0 - st.latDeg) / 2.8125));
            if (pTerrLoadReg && lastStreamCc >= 0 && (curCc != lastStreamCc || curRr != lastStreamRr)) {
                lastStreamCc = curCc;
                lastStreamRr = curRr;
                pTerrLoadReg(g_fsxRoot, st.latDeg, st.lonDeg);
                populate_g3d_from_terrain(st.altMeters, st.headingDeg);
            }
            double curMetersPerDegLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);
            float eastM  = static_cast<float>((st.lonDeg - originLon) * curMetersPerDegLon);
            float northM = static_cast<float>((st.latDeg - originLat) * 111130.55);
            if (pG3dSetPos) pG3dSetPos(eastM, northM, static_cast<float>(st.headingDeg));
            if (pG3dSetAtt) pG3dSetAtt(static_cast<float>(st.pitchDeg) - 4.0f,
                                       static_cast<float>(st.bankDeg),
                                       static_cast<float>(st.altMeters));
            if (pG3dMdlPose) pG3dMdlPose(eastM, static_cast<float>(st.altMeters), northM,
                                         static_cast<float>(st.pitchDeg),
                                         static_cast<float>(st.bankDeg),
                                         static_cast<float>(st.headingDeg));
            if (pG3dAnim)    pG3dAnim(st.rpm, elevator, aileron, rudder, flapsSetting, st.airspeedKts, onGnd);
            if (pG3dSysAnim) pG3dSysAnim(static_cast<float>(sysState.gearPos), static_cast<float>(mixture),
                                         static_cast<float>(propPitch), static_cast<float>(pitchTrim),
                                         static_cast<float>(spoilers), masterBat, avionicsOn, magnetos, lightMask);
            if (pSndListen) pSndListen(eastM, st.altMeters, northM, automatedD3D11 ? 1 : 0);
            if (pSndEnv) {
                int gearMov = (sysState.gearRetractable && sysState.gearPos > 0.02 && sysState.gearPos < 0.98) ? 1 : 0;
                int starter = (kKeyWasDown && masterBat && sysState.busVolts > 9.0) ? 1 : 0;
                pSndEnv(st.airspeedKts, onGnd, gearMov, camMode != 0 ? 1 : 0, starter, sysState.engineRunning);
            }
            if (pPanSync) pPanSync(st.altMeters, st.airspeedKts, st.headingDeg,
                                   st.pitchDeg, st.bankDeg, st.verticalSpeedFpm);
            if (pPanCockpit) pPanCockpit(st.rpm, throttle, flapsSetting, parkBrakeOn, masterBat, avionicsOn,
                                         panelLightsOn, kollsmanHpa, headingBugDeg, com1Khz, nav1Khz);

            if (!automatedD3D11 && (renderedFrames % 10) == 0) {
                FSX_Atmosphere atmo = {};
                if (pWxAtAlt) pWxAtAlt(st.altMeters, &atmo);
                const char* phaseTag = onGnd ? "GND" : (isStall ? "STALL!" : "AIR");
                const char* camTag = (camMode == 2) ? "2D" : (camMode == 1 ? "VC" : "CHASE");
                const char* acFolder = aircraftList.empty() ? "C172" : aircraftList[static_cast<size_t>(activeAcIdx)].folder;
                double curTod = kTodPresets[todIdx];
                int todH = static_cast<int>(curTod);
                int todM = static_cast<int>((curTod - todH) * 60.0 + 0.5);
                char titleBuf[256];
                static const char* kWxTags[10] = {
                    "CLR", "BLDSTORM", "CFRONTS", "FAIR", "FOG", "GRAYRAIN", "SNOW", "TSTORM", "STORMY", "WWONDER"
                };
                char extraTag[48] = {};
                if (replayMode && !replayBuf.empty()) {
                    _snprintf_s(extraTag, sizeof(extraTag), _TRUNCATE, " [REPLAY %.1f/%.1fs]",
                                replayPlayTime - replayBuf.front().t, replayBuf.back().t - replayBuf.front().t);
                } else if (!mpPeers.empty()) {
                    _snprintf_s(extraTag, sizeof(extraTag), _TRUNCATE, " [MP:%zu]", mpPeers.size());
                }
                _snprintf_s(titleBuf, sizeof(titleBuf), _TRUNCATE,
                            "FSX [%s %s %s %s %02d:%02d %s]%s ALT:%.0fm IAS:%.0fkt HDG:%.0f FLP:%.0f%% GEAR:%s BAT:%.1fV | [F1-F4:Thr F5-F8:Flp G:Gear S:View]",
                            acFolder, activeIcao, camTag, phaseTag, todH, todM, kWxTags[wxPresetIdx % 10], extraTag,
                            st.altMeters, st.airspeedKts, st.headingDeg,
                            flapsSetting * 100.0, sysState.gearPos > 0.5 ? "DN" : "UP", sysState.busVolts);
                SetWindowTextA(hwnd, titleBuf);
            }
        }

        FSX_GpsMapState gpsMap = {};
        auto wrap180d = [](double deg) -> double {
            deg = fmod(deg, 360.0);
            if (deg > 180.0) deg -= 360.0;
            if (deg < -180.0) deg += 360.0;
            return deg;
        };
        auto wrap360d = [](double deg) -> double {
            deg = fmod(deg, 360.0);
            if (deg < 0.0) deg += 360.0;
            return deg;
        };
        {
            double curLat = haveState ? st.latDeg : rwySpawnLat;
            double curLon = haveState ? st.lonDeg : rwySpawnLon;
            double cosL = cos(curLat * 3.14159265358979323846 / 180.0);
            gpsMap.acLatDeg = curLat;
            gpsMap.acLonDeg = curLon;
            gpsMap.headingDeg = haveState ? static_cast<float>(st.headingDeg) : static_cast<float>(rwySpawnHdg);
            gpsMap.airspeedKts = haveState ? static_cast<float>(st.airspeedKts) : 92.0f;
            gpsMap.rangeNm = gpsRangeNm;
            gpsMap.navGpsMode = navGpsMode;
            gpsMap.pageMode = gpsPageMode;
            gpsMap.trackUp = gpsTrackUp;
            gpsMap.apMaster = apMaster; gpsMap.apHdgHold = apHdgHold;
            gpsMap.apNavHold = apNavHold; gpsMap.apAprHold = apAprHold; gpsMap.apAltHold = apAltHold;
            gpsMap.apAltTargetFt = apAltTargetFt;

            if (!gpsRoute.empty()) {
                if (gpsLegIdx < 0) gpsLegIdx = 0;
                if (gpsLegIdx >= static_cast<int>(gpsRoute.size())) gpsLegIdx = static_cast<int>(gpsRoute.size()) - 1;
                const auto& wpt = gpsRoute[static_cast<size_t>(gpsLegIdx)];
                double dN = (wpt.latDeg - curLat) * 60.0;
                double dE = (wpt.lonDeg - curLon) * 60.0 * cosL;
                double distNm = hypot(dE, dN);
                if (distNm < 1.2 && gpsLegIdx + 1 < static_cast<int>(gpsRoute.size())) {
                    ++gpsLegIdx;
                }
                const auto& aw = gpsRoute[static_cast<size_t>(gpsLegIdx)];
                dN = (aw.latDeg - curLat) * 60.0;
                dE = (aw.lonDeg - curLon) * 60.0 * cosL;
                distNm = hypot(dE, dN);
                double brg = wrap360d(atan2(dE, dN) * (180.0 / 3.14159265358979323846));
                double dtk = brg;
                double xteNm = 0.0;
                if (gpsLegIdx > 0) {
                    const auto& pw = gpsRoute[static_cast<size_t>(gpsLegIdx - 1)];
                    double legN = (aw.latDeg - pw.latDeg) * 60.0;
                    double legE = (aw.lonDeg - pw.lonDeg) * 60.0 * cosL;
                    double legLen = hypot(legE, legN);
                    if (legLen > 0.1) {
                        dtk = wrap360d(atan2(legE, legN) * (180.0 / 3.14159265358979323846));
                        double acRelN = (curLat - pw.latDeg) * 60.0;
                        double acRelE = (curLon - pw.lonDeg) * 60.0 * cosL;
                        xteNm = (acRelE * legN - acRelN * legE) / legLen;
                    }
                }
                _snprintf_s(gpsMap.activeWptIdent, sizeof(gpsMap.activeWptIdent), _TRUNCATE, "%s", aw.ident);
                gpsMap.activeWptDistNm = static_cast<float>(distNm);
                gpsMap.activeWptBrgDeg = static_cast<float>(brg);
                gpsMap.activeWptDtkDeg = static_cast<float>(dtk);
                gpsMap.activeWptXteNm  = static_cast<float>(xteNm);
                gpsMap.routeCount = static_cast<int>(gpsRoute.size() < 16 ? gpsRoute.size() : 16);
                gpsMap.activeLegIdx = (gpsLegIdx > 0) ? (gpsLegIdx - 1) : 0;
                for (int ri = 0; ri < gpsMap.routeCount; ++ri) {
                    gpsMap.routeXNm[ri] = static_cast<float>((gpsRoute[ri].lonDeg - curLon) * 60.0 * cosL);
                    gpsMap.routeZNm[ri] = static_cast<float>((gpsRoute[ri].latDeg - curLat) * 60.0);
                    _snprintf_s(gpsMap.routeIdent[ri], sizeof(gpsMap.routeIdent[ri]), _TRUNCATE, "%s", gpsRoute[ri].ident);
                }
            }
            if (showGps) {
                int symN = 0;
                gpsNearestCache.clear();
                if (pTerrCnt && pTerrAp) {
                    int32_t ac = pTerrCnt();
                    std::vector<FSX_GpsNearestAirport> cands;
                    for (int32_t i = 0; i < ac; ++i) {
                        FSX_BGLAirport ap = {};
                        if (pTerrAp(i, &ap) == 0) {
                            float xNm = static_cast<float>((ap.lonDeg - curLon) * 60.0 * cosL);
                            float zNm = static_cast<float>((ap.latDeg - curLat) * 60.0);
                            float dNm = hypotf(xNm, zNm);
                            if (dNm <= gpsRangeNm * 1.2f && symN < 64) {
                                gpsMap.symbols[symN].xNm = xNm; gpsMap.symbols[symN].zNm = zNm;
                                gpsMap.symbols[symN].kind = 1;
                                _snprintf_s(gpsMap.symbols[symN].ident, 8, _TRUNCATE, "%s", ap.icao);
                                ++symN;
                            }
                            if (dNm < 120.0f) {
                                FSX_GpsNearestAirport na = {};
                                _snprintf_s(na.ident, sizeof(na.ident), _TRUNCATE, "%s", ap.icao);
                                na.distNm = dNm;
                                na.brgDeg = static_cast<float>(wrap360d(atan2(xNm, zNm) * (180.0 / 3.14159265358979323846)));
                                cands.push_back(na);
                            }
                        }
                    }
                    std::sort(cands.begin(), cands.end(), [](const FSX_GpsNearestAirport& a, const FSX_GpsNearestAirport& b) {
                        return a.distNm < b.distNm;
                    });
                    gpsMap.nearestCount = static_cast<int>(cands.size() < 6 ? cands.size() : 6);
                    for (int ni = 0; ni < gpsMap.nearestCount; ++ni) {
                        gpsMap.nearest[ni] = cands[static_cast<size_t>(ni)];
                        gpsNearestCache.push_back(cands[static_cast<size_t>(ni)]);
                    }
                }
                if (pTerrNavCt && pTerrNav) {
                    int32_t nc = pTerrNavCt();
                    for (int32_t i = 0; i < nc && symN < 64; ++i) {
                        FSX_BGLNavaid nv = {};
                        if (pTerrNav(i, &nv) == 0 && (nv.type == 1 || nv.type == 2 || nv.type == 5 || nv.type == 7)) {
                            float xNm = static_cast<float>((nv.lonDeg - curLon) * 60.0 * cosL);
                            float zNm = static_cast<float>((nv.latDeg - curLat) * 60.0);
                            if (xNm * xNm + zNm * zNm <= gpsRangeNm * gpsRangeNm * 1.4f) {
                                gpsMap.symbols[symN].xNm = xNm; gpsMap.symbols[symN].zNm = zNm;
                                gpsMap.symbols[symN].kind = (nv.type == 7) ? 3 : 2;
                                _snprintf_s(gpsMap.symbols[symN].ident, 8, _TRUNCATE, "%s", nv.ident);
                                ++symN;
                            }
                        }
                    }
                }
                gpsMap.symbolCount = symN;
            }
        }

        FSX_CockpitGaugeState gState = {};
        gState.pitchDeg = haveState ? static_cast<float>(st.pitchDeg) : 0.0f;
        gState.bankDeg = haveState ? static_cast<float>(st.bankDeg) : 0.0f;
        gState.airspeedKts = haveState ? static_cast<float>(st.airspeedKts) : 92.0f;
        gState.altMeters = haveState ? static_cast<float>(st.altMeters) : 300.0f;
        gState.headingDeg = haveState ? static_cast<float>(st.headingDeg) : 360.0f;
        gState.verticalSpeedFpm = haveState ? static_cast<float>(st.verticalSpeedFpm) : 0.0f;
        gState.rpm = haveState ? static_cast<float>(st.rpm) : 2100.0f;
        gState.throttle = static_cast<float>(throttle);
        gState.flaps = static_cast<float>(flapsSetting);
        gState.aileron = static_cast<float>(bridge.aileron);
        gState.elevator = static_cast<float>(bridge.elevator);
        gState.rudder = static_cast<float>(bridge.rudder);
        gState.kollsmanHpa = kollsmanHpa;
        gState.headingBugDeg = headingBugDeg;
        gState.sunY = (todIdx == 2) ? -0.15f : ((todIdx == 1 || todIdx == 3) ? 0.05f : 0.65f);
        gState.brakesOn = parkBrakeOn;
        gState.isStalling = isStall;
        bool hasBusPower = (!pSimGetSys || sysState.busVolts > 8.0);
        gState.masterBat = (masterBat && hasBusPower) ? 1 : 0;
        gState.avionicsOn = (avionicsOn && gState.masterBat) ? 1 : 0;
        gState.panelLightsOn = panelLightsOn;
        gState.com1Khz = com1Khz;
        gState.nav1Khz = nav1Khz;
        gState.xpdrCode = xpdrCode;
        gState.obs1Deg = obs1Deg;
        gState.adfKhz = adfKhz;
        gState.com1StbyKhz = com1StbyKhz;
        gState.nav1StbyKhz = nav1StbyKhz;
        gState.apMaster = apMaster;
        gState.apHdgHold = apHdgHold;
        gState.apNavHold = apNavHold;
        gState.apAprHold = apAprHold;
        gState.apAltHold = apAltHold;
        gState.navGpsMode = navGpsMode;
        gState.apAltTargetFt = apAltTargetFt;
        if (pTerrCompNav && masterBat && avionicsOn) {
            double rxLat = haveState ? st.latDeg : rwySpawnLat;
            double rxLon = haveState ? st.lonDeg : rwySpawnLon;
            double rxAlt = haveState ? st.altMeters : (rwySpawnAlt + 2.0);
            FSX_NavRadioState nav1Rx = {}, adfRx = {};
            if (pTerrCompNav(rxLat, rxLon, rxAlt, static_cast<float>(nav1Khz), obs1Deg, 0, &nav1Rx) == 0 && nav1Rx.tuned) {
                gState.nav1Cdi = nav1Rx.cdiDeflection;
                gState.nav1Gs = nav1Rx.gsDeflection;
                gState.nav1DmeNm = nav1Rx.dmeNm;
                gState.nav1ToFrom = nav1Rx.toFrom;
                gState.nav1HasGs = nav1Rx.hasGs;
                gState.nav1HasDme = nav1Rx.hasDme;
                _snprintf_s(gState.nav1Ident, sizeof(gState.nav1Ident), _TRUNCATE, "%s", nav1Rx.ident);
            }
            if (pTerrCompNav(rxLat, rxLon, rxAlt, static_cast<float>(adfKhz), 0.0f, 1, &adfRx) == 0 && adfRx.tuned) {
                gState.adfBearingDeg = adfRx.bearingDeg;
                gState.adfValid = 1;
                _snprintf_s(gState.adfIdent, sizeof(gState.adfIdent), _TRUNCATE, "%s", adfRx.ident);
            }
        }

        // 64-bit native Boeing 737-800 AFDS & MCP controller (strict FSX MCP hardware scope)
        const double apDt = (dt > 0.0 && dt <= 0.05) ? dt : 0.016;
        if (!automatedD3D11 && haveState) {
            openfsx::afds::AFDSSimInputs ain;
            ain.dt = apDt;
            ain.indicatedAltFt = st.altMeters * 3.28084;
            ain.radioAltFt = st.altMeters * 3.28084;
            ain.airspeedKts = st.airspeedKts;
            ain.mach = st.airspeedKts / 661.47;
            ain.headingDeg = st.headingDeg;
            ain.pitchDeg = st.pitchDeg;
            ain.bankDeg = st.bankDeg;
            ain.vsFpm = st.verticalSpeedFpm;
            ain.onGround = onGnd;
            ain.hasPower = (masterBat && avionicsOn);
            // Feed TRUE manual yoke inputs (not AP's own written bridge.elevator/aileron)
            ain.yokePitch = elevator;
            ain.yokeRoll = aileron;
            ain.nav1FreqMhz = nav1Khz * 0.001;
            ain.nav2FreqMhz = nav1Khz * 0.001;
            ain.nav1HasSignal = (gState.nav1Ident[0] != '\0');
            ain.nav1IsIls = (gState.nav1HasGs != 0);
            ain.nav1HasGs = (gState.nav1HasGs != 0);
            ain.nav1CdiNorm = gState.nav1Cdi;
            ain.nav1GsNorm = gState.nav1Gs;
            ain.gpsHasActiveLeg = (gpsMap.activeWptIdent[0] != '\0');
            ain.gpsDesiredTrkDeg = gpsMap.activeWptDtkDeg;
            ain.gpsXteNm = gpsMap.activeWptXteNm;

            // Keep AFDS state synced from host controls (handles keyboard/2D/3D click inputs uniformly)
            afdsCtrl.setFlightDirector(apFdActive != 0);
            afdsCtrl.setAtArm(apAtArm != 0);
            afdsCtrl.setNavGpsSwitch(navGpsMode != 0);
            afdsCtrl.adjustCourse(static_cast<int>(obs1Deg) - afdsCtrl.mcp().courseDeg);
            afdsCtrl.adjustHeading(static_cast<int>(headingBugDeg) - afdsCtrl.mcp().headingDeg);
            afdsCtrl.adjustAltitude(static_cast<int>(apAltTargetFt) - afdsCtrl.mcp().altitudeFt);
            if (!afdsCtrl.mcp().machMode) {
                afdsCtrl.adjustSpeed(static_cast<double>(apSpdTargetKts) - afdsCtrl.mcp().iasTargetKt);
            }
            if (apMaster && !afdsCtrl.isCmdEngaged()) {
                afdsCtrl.pressCmd(ain);
            } else if (apMaster && afdsCtrl.isCmdEngaged() == false) {
            }
            if (!apMaster && afdsCtrl.isCmdEngaged()) {
                afdsCtrl.disconnectAP();
                if (pSndApDisc) pSndApDisc();
            }
            // Live nav_core LNAV/VNAV guidance injection into AFDSController
            if (mcduWnd.isVisible()) {
                mcduWnd.setTelemetry(st.latDeg, st.lonDeg, st.altMeters * 3.28084,
                                     st.airspeedKts, st.headingDeg, 135000.0, activeIcao);
            }
            if (!activePlan.activeRoute.empty()) {
                openfsx::nav::AircraftNavInputs nIn;
                nIn.latDeg     = st.latDeg;
                nIn.lonDeg     = st.lonDeg;
                nIn.altFt      = st.altMeters * 3.28084;
                nIn.iasKts     = st.airspeedKts;
                nIn.gsKts      = st.airspeedKts;
                nIn.magVarDeg  = 0.0;
                nIn.hdgTrueDeg = st.headingDeg;
                nIn.trkTrueDeg = st.headingDeg;
                nIn.mcpAltFt   = static_cast<int>(apAltTargetFt);
                nIn.appHoldOn  = (apAprHold != 0);
                auto lnavSt = lnavVnav.update(activePlan, nIn);
                if (lnavSt.handOffToApp) {
                    lnavActive = false;
                    vnavActive = false;
                    mcduWnd.setLnavVnavState(false, false);
                }
                s_lnavHasLeg  = lnavSt.hasActiveLeg;
                s_lnavDtkDeg  = lnavSt.desiredTrackDeg;
                s_lnavXteNm   = lnavSt.xteNm;
                s_vnavTgtAltFt = lnavSt.targetAltFt;
                s_vnavTgtVsFpm = lnavSt.targetVsFpm;
                if (pG3dSetFmc) {
                    pG3dSetFmc(activePlan.originIcao.c_str(), activePlan.destIcao.c_str(),
                               lnavSt.activeIdent.c_str(), activePlan.cruiseAltFt,
                               lnavActive ? 1 : 0,
                               vnavActive ? 1 : 0,
                               lnavSt.distToWpNm);
                }
                if (vnavActive && lnavSt.hasActiveLeg) {
                    const float maxSpdNow = (nIn.altFt < 10000.0) ? 250.0f : 320.0f;
                    if (!spdIntvActive) {
                        float tgtSpd = (lnavSt.targetSpeedKts > 0) ? static_cast<float>(lnavSt.targetSpeedKts) : maxSpdNow;
                        if (tgtSpd > maxSpdNow) tgtSpd = maxSpdNow;
                        apSpdTargetKts = tgtSpd;
                    }
                    // Do NOT force apAltHold=1 (ALT HLD stays decoupled & unlit)
                }
                openfsx::afds::AFDSController::RouteGuidance rg;
                rg.hasActiveLeg    = lnavSt.hasActiveLeg;
                rg.desiredTrackDeg = lnavSt.desiredTrackDeg;
                rg.xteNm           = lnavSt.xteNm;
                rg.targetAltFt     = lnavSt.targetAltFt;
                rg.targetVsFpm     = lnavSt.targetVsFpm;
                rg.targetSpeedKts  = lnavSt.targetSpeedKts;
                rg.handOffToApp    = lnavSt.handOffToApp;
                afdsCtrl.applyRouteGuidance(rg);
            }
            // Live atc_core tick (automatic departure/approach handoffs & runway incursion go-arounds)
            {
                FSX_SkyStateHost skyTick = {};
                if (pWxGetSky) pWxGetSky(&skyTick);
                openfsx::atc::ATCAircraftState atcAc;
                atcAc.latDeg      = st.latDeg;
                atcAc.lonDeg      = st.lonDeg;
                atcAc.altFt       = st.altMeters * 3.28084;
                atcAc.radioAltFt  = (st.altMeters - rwySpawnAlt) * 3.28084;
                atcAc.gsKts       = st.airspeedKts;
                atcAc.windFromDeg = skyTick.windDirDeg;
                atcAc.windKts     = skyTick.windSpeedKts;
                atcAc.onGround    = (onGnd != 0);
                std::vector<openfsx::atc::ATCTrafficActor> tActors;
                for (const auto& au : aiUnits) {
                    openfsx::atc::ATCTrafficActor ta;
                    ta.callsign = "AI";
                    ta.latDeg = rwySpawnLat + au.wz / 111320.0;
                    ta.lonDeg = rwySpawnLon + au.wx / (111320.0 * cos(rwySpawnLat * 0.017453292519943295));
                    ta.altFt  = au.wy * 3.28084;
                    ta.onGround = (au.phase == 3 || au.phase == 6);
                    tActors.push_back(ta);
                }
                const auto prevPhase = atcCtrl.phase();
                atcCtrl.update(navDb, atcAc, tActors, dt);
                if (atcCtrl.phase() != prevPhase) {
                    syncAtcOverlay();
                }
            }
            auto aout = afdsCtrl.update(ain, throttle);
            if (aout.applyThrottle) {
                throttle = aout.throttleCmd;
                AcquireSRWLockExclusive(&bridge.lock);
                bridge.throttle = throttle;
                ReleaseSRWLockExclusive(&bridge.lock);
            }
        }
        // Autopilot cascaded lateral & vertical controller (F/D computes guidance; CMD only gates servo writes).
        // sim1_shim.cpp convention: bridge.elevator > 0 = pull back / nose up (negated internally for JSBSim).
        static double s_apCmdBank = 0.0, s_apCmdPitch = 0.0;
        static double s_apAilI = 0.0, s_apAilPrevErr = 0.0;
        static double s_apElevI = 0.0, s_apElevPrevErr = 0.0;
        static int    s_prevApMaster = 0, s_prevPitchMode = 0;
        static double s_apLogTimer = 0.0;
        const int pitchMode = (apAprHold && gState.nav1HasGs) ? 1
                            : (vnavActive && s_lnavHasLeg ? 4
                            : (apAltHold ? 2
                            : (fabs(static_cast<double>(apVsTargetFpm)) > 10.0 ? 3 : 0)));

        // Reset PID integrators & previous errors on CMD OFF->ON transition or pitch mode change
        const bool cmdRising = (apMaster != 0 && s_prevApMaster == 0);
        const bool modeChanged = (pitchMode != s_prevPitchMode);
        if (cmdRising || modeChanged) {
            s_apAilI = 0.0; s_apAilPrevErr = 0.0;
            s_apElevI = 0.0; s_apElevPrevErr = 0.0;
            if (haveState) { s_apCmdBank = st.bankDeg; s_apCmdPitch = st.pitchDeg; }
        }
        s_prevApMaster = apMaster;
        s_prevPitchMode = pitchMode;

        if (!automatedD3D11 && (apFdActive || apMaster) && masterBat && avionicsOn && haveState && !onGnd) {
            const double altFtNow = st.altMeters * 3.28084;
            const double maxPitchVel = (altFtNow < 20000.0) ? 2.0 : ((altFtNow > 28000.0) ? 1.5 : (2.0 - 0.5 * (altFtNow - 20000.0) / 8000.0));
            const double maxBankVel = 3.0;

            // --- Lateral guidance (LNAV / HDG SEL / VOR LOC / APP) ---
            double desiredHdg = st.headingDeg;
            if (lnavActive && s_lnavHasLeg) {
                desiredHdg = s_lnavDtkDeg;
            } else if (apHdgHold) {
                desiredHdg = headingBugDeg;
            } else if (apNavHold) {
                if (navGpsMode && gpsMap.activeWptIdent[0]) {
                    double xteCorr = gpsMap.activeWptXteNm * -25.0;
                    if (xteCorr < -40.0) xteCorr = -40.0; else if (xteCorr > 40.0) xteCorr = 40.0;
                    desiredHdg = gpsMap.activeWptDtkDeg + xteCorr;
                } else if (gState.nav1Ident[0]) {
                    desiredHdg = obs1Deg + static_cast<double>(gState.nav1Cdi) * 35.0;
                }
            } else if (apAprHold && gState.nav1Ident[0]) {
                desiredHdg = obs1Deg + static_cast<double>(gState.nav1Cdi) * 35.0;
            }
            double hdgErr = wrap180d(desiredHdg - st.headingDeg);
            const double bankLim = afdsCtrl.bankLimitDeg();
            double tgtBank = hdgErr * 1.2;
            if (tgtBank < -bankLim) tgtBank = -bankLim; else if (tgtBank > bankLim) tgtBank = bankLim;
            double dBank = tgtBank - s_apCmdBank;
            double maxDBank = maxBankVel * apDt;
            if (dBank > maxDBank) dBank = maxDBank; else if (dBank < -maxDBank) dBank = -maxDBank;
            s_apCmdBank += dBank;
            double bankErr = s_apCmdBank - st.bankDeg;
            double bankDeriv = (bankErr - s_apAilPrevErr) / apDt;
            s_apAilPrevErr = bankErr;
            s_apAilI += bankErr * apDt * 0.015;
            if (s_apAilI < -0.25) s_apAilI = -0.25; else if (s_apAilI > 0.25) s_apAilI = 0.25;
            double aileronCmd = bankErr * 0.065 + s_apAilI + bankDeriv * 0.005;
            if (aileronCmd < -0.75) aileronCmd = -0.75; else if (aileronCmd > 0.75) aileronCmd = 0.75;

            // --- Cascaded vertical guidance: alt_error -> target_vs [-1500,+1500] -> target_pitch [-8,+12] -> elevator_cmd [-0.5,+0.5] ---
            double tgtVsFpm = 0.0;
            double tgtPitchDeg = st.pitchDeg;
            bool   inAltDeadband = false;
            if (pitchMode == 1) { // APP GS
                tgtPitchDeg = -3.0 + static_cast<double>(gState.nav1Gs) * 4.0;
            } else if (pitchMode == 2) { // ALT HLD / ALT ACQ toward MCP altitude if >200 ft away
                double targetAltNow = (fabs(static_cast<double>(apAltTargetFt) - altFtNow) > 200.0)
                                    ? static_cast<double>(apAltTargetFt)
                                    : static_cast<double>(afdsHeldAltFt);
                double altErrFt = targetAltNow - altFtNow;
                if (fabs(altErrFt) <= 150.0) {
                    apVsTargetFpm = 0.0f;
                } else if (altErrFt > 200.0 && apVsTargetFpm <= 0.0f) {
                    apVsTargetFpm = 2150.0f;
                } else if (altErrFt < -200.0 && apVsTargetFpm >= 0.0f) {
                    apVsTargetFpm = -1800.0f;
                }
                bool   hasUserVs = (fabs(static_cast<double>(apVsTargetFpm)) >= 100.0);
                double climbCap = hasUserVs ? fabs(static_cast<double>(apVsTargetFpm)) : 2150.0;
                double descCap  = hasUserVs ? fabs(static_cast<double>(apVsTargetFpm)) : 1800.0;
                if (fabs(altErrFt) <= 12.0) {
                    tgtVsFpm = 0.0;
                    inAltDeadband = true;
                } else if (fabs(altErrFt) <= 150.0) {
                    tgtVsFpm = altErrFt * 1.4; // Gentle proportional settle to prevent pulsing
                } else {
                    tgtVsFpm = altErrFt * 2.5;
                }
                if (tgtVsFpm < -descCap) tgtVsFpm = -descCap; else if (tgtVsFpm > climbCap) tgtVsFpm = climbCap;
                tgtPitchDeg = (tgtVsFpm - st.verticalSpeedFpm) * 0.0065;
            } else if (pitchMode == 4) { // Dedicated VNAV (decoupled from ALT HLD)
                const double tgtAlt = (s_vnavTgtAltFt > 0) ? static_cast<double>(s_vnavTgtAltFt)
                                                           : static_cast<double>(activePlan.cruiseAltFt);
                const double altErrFt = tgtAlt - altFtNow;
                if (fabs(altErrFt) <= 12.0) {
                    tgtVsFpm = 0.0;
                    inAltDeadband = true;
                } else if (fabs(altErrFt) <= 150.0) {
                    tgtVsFpm = altErrFt * 1.4;
                } else if (altErrFt > 0.0) {
                    tgtVsFpm = (s_vnavTgtVsFpm > 0) ? static_cast<double>(s_vnavTgtVsFpm) : 2150.0;
                    if (altErrFt < 400.0) tgtVsFpm = fmin(tgtVsFpm, altErrFt * 2.8);
                } else {
                    tgtVsFpm = (s_vnavTgtVsFpm < 0) ? static_cast<double>(s_vnavTgtVsFpm) : -1800.0;
                    if (fabs(altErrFt) < 400.0) tgtVsFpm = fmax(tgtVsFpm, altErrFt * 2.8);
                }
                if (tgtVsFpm < -2600.0) tgtVsFpm = -2600.0; else if (tgtVsFpm > 2500.0) tgtVsFpm = 2500.0;
                tgtPitchDeg = (tgtVsFpm - st.verticalSpeedFpm) * 0.0065;
            } else if (pitchMode == 3) { // VS hold with automatic MCP altitude capture
                const double altErr = static_cast<double>(apAltTargetFt) - altFtNow;
                const double leadFt = fmax(120.0, fabs(static_cast<double>(apVsTargetFpm)) * 0.1);
                const bool   closing = (altErr * static_cast<double>(apVsTargetFpm)) > 0.0;
                if (closing && fabs(altErr) <= leadFt) {
                    apAltHold = 1;
                    afdsHeldAltFt = apAltTargetFt;
                    apVsTargetFpm = 0.0f;
                    tgtVsFpm = altErr * 1.4;
                } else {
                    tgtVsFpm = static_cast<double>(apVsTargetFpm);
                }
                if (tgtVsFpm < -2500.0) tgtVsFpm = -2500.0; else if (tgtVsFpm > 2500.0) tgtVsFpm = 2500.0;
                tgtPitchDeg = (tgtVsFpm - st.verticalSpeedFpm) * 0.0065;
            }
            if (tgtPitchDeg < -8.0) tgtPitchDeg = -8.0; else if (tgtPitchDeg > 12.0) tgtPitchDeg = 12.0;
            double dPitch = tgtPitchDeg - s_apCmdPitch;
            double maxDPitch = maxPitchVel * apDt;
            if (dPitch > maxDPitch) dPitch = maxDPitch; else if (dPitch < -maxDPitch) dPitch = -maxDPitch;
            s_apCmdPitch += dPitch;
            double pitchErr = s_apCmdPitch - st.pitchDeg;
            double pitchDeriv = (pitchErr - s_apElevPrevErr) / apDt;
            s_apElevPrevErr = pitchErr;
            if (inAltDeadband) {
                s_apElevI *= 0.96; // Gently bleed integrator windup when locked flat
            } else {
                s_apElevI += pitchErr * apDt * 0.020;
            }
            if (s_apElevI < -0.25) s_apElevI = -0.25; else if (s_apElevI > 0.25) s_apElevI = 0.25;
            // POSITIVE sign: bridge.elevator > 0 = pull back (nose up); sim1_shim negates it for JSBSim
            double elevatorCmd = +(pitchErr * 0.07 + s_apElevI + pitchDeriv * 0.020);
            if (elevatorCmd < -0.5) elevatorCmd = -0.5; else if (elevatorCmd > 0.5) elevatorCmd = 0.5;

            apOutElev = elevatorCmd;
            apOutAil  = aileronCmd;
            apServosActive = (apMaster != 0);

            double appliedElev = 0.0;
            if (apMaster) {
                AcquireSRWLockExclusive(&bridge.lock);
                if (fabs(aileron) < 0.25)  bridge.aileron  = aileronCmd;
                if (fabs(elevator) < 0.25) bridge.elevator = elevatorCmd;
                appliedElev = bridge.elevator;
                ReleaseSRWLockExclusive(&bridge.lock);
            } else {
                AcquireSRWLockShared(&bridge.lock);
                appliedElev = bridge.elevator;
                ReleaseSRWLockShared(&bridge.lock);
            }

            s_apLogTimer += apDt;
            if (s_apLogTimer >= 1.0) {
                s_apLogTimer = 0.0;
                const char* rollStr = apHdgHold ? "HDG_SEL" : (apNavHold ? (navGpsMode ? "LNAV" : "VOR_LOC") : (apAprHold ? "APP" : "NONE"));
                const char* pitchStr = (pitchMode == 1) ? "GS" : (pitchMode == 2 ? (fabs(static_cast<double>(apAltTargetFt) - altFtNow) > 200.0 ? "ALT_ACQ" : "ALT_HLD") : (pitchMode == 3 ? "VS" : "NONE"));
                char apDbg[256] = {};
                _snprintf_s(apDbg, sizeof(apDbg), _TRUNCATE,
                            "[AFDS] FD=%d CMD=%d RollMode=%s PitchMode=%s | Alt=%.0f TargetAlt=%.0f | TargetPitch=%.2f CurPitch=%.2f | ElevCmd=%.3f AppliedElev=%.3f\n",
                            apFdActive, apMaster, rollStr, pitchStr,
                            altFtNow, static_cast<double>(apAltTargetFt),
                            s_apCmdPitch, st.pitchDeg, elevatorCmd, appliedElev);
                OutputDebugStringA(apDbg);
                fprintf(stderr, "%s", apDbg);
            }
        } else {
            apServosActive = false;
            if (haveState) { s_apCmdBank = st.bankDeg; s_apCmdPitch = st.pitchDeg; }
            s_apAilI = 0.0; s_apAilPrevErr = 0.0;
            s_apElevI = 0.0; s_apElevPrevErr = 0.0;
        }
        // Auto-throttle speed hold with deadband & acceleration damping (prevents 60-90% hunting)
        static double s_atPrevSpdErr = 0.0;
        static double s_atSmoothedDeriv = 0.0;
        if (!automatedD3D11 && apAtArm && apSpdHold && masterBat && avionicsOn && haveState && !onGnd) {
            double spdErr = static_cast<double>(apSpdTargetKts) - st.airspeedKts;
            double rawDeriv = (spdErr - s_atPrevSpdErr) / apDt;
            s_atPrevSpdErr = spdErr;
            // Low-pass filter derivative to avoid noise spikes
            s_atSmoothedDeriv = s_atSmoothedDeriv * 0.90 + rawDeriv * 0.10;
            // Hold steady inside +/-1.0 kt deadband
            double dThr = 0.0;
            if (fabs(spdErr) > 1.0 || fabs(s_atSmoothedDeriv) > 0.35) {
                double rateCmd = spdErr * 0.0045 + s_atSmoothedDeriv * 0.022;
                double maxRate = (fabs(spdErr) < 8.0) ? 0.035 : 0.10;
                if (rateCmd > maxRate) rateCmd = maxRate; else if (rateCmd < -maxRate) rateCmd = -maxRate;
                dThr = rateCmd * apDt;
            }
            throttle += dThr;
            if (throttle < 0.0) throttle = 0.0; else if (throttle > 0.90) throttle = 0.90;
            AcquireSRWLockExclusive(&bridge.lock);
            bridge.throttle = throttle;
            ReleaseSRWLockExclusive(&bridge.lock);
        } else if (haveState) {
            s_atPrevSpdErr = static_cast<double>(apSpdTargetKts) - st.airspeedKts;
            s_atSmoothedDeriv = 0.0;
        }

        // Step AI Traffic (taxiing, runway hold-short, takeoff, climbout, final approach & landing)
        if (!aiUnits.empty()) {
            bool rwyBusy = false;
            for (const auto& au : aiUnits) {
                if (au.phase == 3 || au.phase == 6) { rwyBusy = true; break; }
            }
            std::vector<FSX_AiDrawState> drawAi;
            drawAi.reserve(aiUnits.size());
            float stepDt = static_cast<float>(dt > 0.05 ? 0.05 : dt);
            for (auto& au : aiUnits) {
                if (au.phase == 1) { // Taxi along BGL taxiway path
                    if (au.taxiIdx < au.taxiWpts.size()) {
                        float tx = au.taxiWpts[au.taxiIdx].first, tz = au.taxiWpts[au.taxiIdx].second;
                        float dx = tx - au.wx, dz = tz - au.wz;
                        float d = hypotf(dx, dz);
                        if (d < 8.0f) {
                            ++au.taxiIdx;
                        } else {
                            au.headingDeg = fmodf(atan2f(dx, dz) * 57.29578f + 360.0f, 360.0f);
                            au.wx += (dx / d) * au.speedMps * stepDt;
                            au.wz += (dz / d) * au.speedMps * stepDt;
                        }
                    } else {
                        au.phase = 2; // Reached hold-short
                        au.waitTimer = 3.0;
                    }
                } else if (au.phase == 2) { // Hold short of active runway
                    au.waitTimer -= stepDt;
                    if (au.waitTimer <= 0.0 && !rwyBusy) {
                        au.phase = 3;
                        au.speedMps = 8.0f;
                        au.headingDeg = au.rwyHdg;
                        rwyBusy = true;
                    }
                } else if (au.phase == 3) { // Takeoff roll
                    au.speedMps += 7.5f * stepDt;
                    float dx = au.rwyEndX - au.wx, dz = au.rwyEndZ - au.wz;
                    float d = hypotf(dx, dz);
                    float rRad = au.rwyHdg * 0.01745329f;
                    au.wx += sinf(rRad) * au.speedMps * stepDt;
                    au.wz += cosf(rRad) * au.speedMps * stepDt;
                    if (au.speedMps > 62.0f || d < 400.0f) {
                        au.phase = 4;
                        au.pitchDeg = 9.0f;
                    }
                } else if (au.phase == 4) { // Climb out
                    float rRad = au.rwyHdg * 0.01745329f;
                    au.wx += sinf(rRad) * 78.0f * stepDt;
                    au.wz += cosf(rRad) * 78.0f * stepDt;
                    au.wy += 10.5f * stepDt;
                    if (au.wy > au.baseWy + 1800.0f) {
                        // Recycle back onto 8 NM final approach
                        au.phase = 5;
                        au.wx = au.rwyStartX - sinf(rRad) * 14000.0f;
                        au.wz = au.rwyStartZ - cosf(rRad) * 14000.0f;
                        au.wy = au.baseWy + 14000.0f * 0.0524f;
                        au.pitchDeg = -2.5f;
                        au.speedMps = 68.0f;
                    }
                } else if (au.phase == 5) { // Final approach
                    float dx = au.rwyStartX - au.wx, dz = au.rwyStartZ - au.wz;
                    float d = hypotf(dx, dz);
                    if (d < 40.0f || au.wy <= au.baseWy + 1.0f) {
                        au.phase = 6;
                        au.wy = au.baseWy;
                        au.pitchDeg = 0.0f;
                    } else {
                        au.wx += (dx / d) * au.speedMps * stepDt;
                        au.wz += (dz / d) * au.speedMps * stepDt;
                        au.wy = au.baseWy + d * 0.0524f;
                    }
                } else if (au.phase == 6) { // Landing rollout
                    au.speedMps -= 6.5f * stepDt;
                    if (au.speedMps < 10.0f) au.speedMps = 10.0f;
                    float rRad = au.rwyHdg * 0.01745329f;
                    au.wx += sinf(rRad) * au.speedMps * stepDt;
                    au.wz += cosf(rRad) * au.speedMps * stepDt;
                    if (hypotf(au.wx - au.rwyEndX, au.wz - au.rwyEndZ) < 250.0f) {
                        au.phase = 5;
                        au.wx = au.rwyStartX - sinf(rRad) * 14000.0f;
                        au.wz = au.rwyStartZ - cosf(rRad) * 14000.0f;
                        au.wy = au.baseWy + 14000.0f * 0.0524f;
                        au.pitchDeg = -2.5f;
                        au.speedMps = 68.0f;
                    }
                } else if (au.phase == 7 && !au.taxiWpts.empty()) { // Ground service vehicle patrol
                    if (au.taxiIdx >= au.taxiWpts.size()) {
                        std::reverse(au.taxiWpts.begin(), au.taxiWpts.end());
                        au.taxiIdx = 0;
                    }
                    auto tgt = au.taxiWpts[au.taxiIdx];
                    float dx = tgt.first - au.wx, dz = tgt.second - au.wz;
                    float d = hypotf(dx, dz);
                    if (d < 4.0f) {
                        ++au.taxiIdx;
                    } else {
                        au.headingDeg = atan2f(dx, dz) * 57.2957795f;
                        au.wx += (dx / d) * au.speedMps * stepDt;
                        au.wz += (dz / d) * au.speedMps * stepDt;
                    }
                }
                drawAi.push_back({au.slot, au.wx, au.wy, au.wz, au.pitchDeg, au.bankDeg, au.headingDeg});
            }
            if (!mpPeers.empty()) {
                double mpMetersPerDegLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);
                for (const auto& mp : mpPeers) {
                    float px = static_cast<float>((mp.lonDeg - originLon) * mpMetersPerDegLon);
                    float pz = static_cast<float>((mp.latDeg - originLat) * 111130.55);
                    drawAi.push_back({mp.aircraftSlot, px, static_cast<float>(mp.altMeters), pz,
                                      mp.pitchDeg, mp.bankDeg, mp.headingDeg});
                }
            }
            // Ctrl+J toggles nearest telescoping jetway dock/undock
            {
                bool jDown = !automatedD3D11 && ((GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0) &&
                             ((GetAsyncKeyState('J') & 0x8000) != 0);
                if (jDown && !jwKeyWasDown) {
                    float ux = haveState ? static_cast<float>((st.lonDeg - originLon) * 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0)) : 0.0f;
                    float uz = haveState ? static_cast<float>((st.latDeg - originLat) * 111130.55) : 0.0f;
                    livingWorld.toggleNearestJetway(ux, uz);
                }
                jwKeyWasDown = jDown;
            }
            // Update road traffic cars, ocean ships & animated jetways
            {
                std::vector<FSX_LivingDrawState> lwDraws;
                livingWorld.update(stepDt, originLat, originLon, pTerrElev, lwDraws);
                for (const auto& ld : lwDraws) {
                    drawAi.push_back({ld.slot, ld.wx, ld.wy, ld.wz, ld.pitchDeg, ld.bankDeg, ld.headingDeg});
                }
                if (pG3dJetways) {
                    const auto& jws = livingWorld.jetways();
                    std::vector<FSX_JetwayDrawStateHost> jwSend;
                    jwSend.reserve(jws.size());
                    for (const auto& jw : jws) {
                        jwSend.push_back({jw.wx, jw.wy, jw.wz, jw.headingDeg, jw.progress});
                    }
                    pG3dJetways(jwSend.data(), static_cast<int>(jwSend.size()));
                }
            }
            // Poll precomputed traffic positions from dedicated background CPU thread (non-blocking)
            std::vector<FSX_TrafficSnapshotItem> bgSnap;
            trafficEngine.pollSnapshot(bgSnap);
            for (const auto& it : bgSnap) {
                drawAi.push_back({it.slot, it.wx, it.wy, it.wz, it.pitchDeg, it.bankDeg, it.headingDeg});
            }
            if (pG3dUpdAi) pG3dUpdAi(drawAi.data(), static_cast<int>(drawAi.size()));
            if (pSndSpat && haveState) {
                std::vector<FSX_SpatialSoundSource> sp;
                sp.reserve(bgSnap.size());
                for (const auto& it : bgSnap) {
                    if (it.slot >= 0 && it.slot <= 2) {
                        sp.push_back({it.slot == 0 ? 0 : 1, it.wx, it.wy, it.wz, it.slot == 0 ? 110.0 : 220.0});
                    }
                }
                pSndSpat(sp.data(), static_cast<int>(sp.size()), st.headingDeg);
            }
            atcState.aiTrafficCount = static_cast<int>(drawAi.size());
        }

        FSX_LauncherState uiState = {};
        if (showLauncher) {
            if (!aircraftList.empty()) {
                const auto& ac = aircraftList[static_cast<size_t>(activeAcIdx % static_cast<int>(aircraftList.size()))];
                _snprintf_s(uiState.aircraftTitle, sizeof(uiState.aircraftTitle), _TRUNCATE, "%s", ac.title);
                _snprintf_s(uiState.aircraftFolder, sizeof(uiState.aircraftFolder), _TRUNCATE, "%s", ac.folder);
            }
            _snprintf_s(uiState.airportIcao, sizeof(uiState.airportIcao), _TRUNCATE, "%s", activeIcao);
            static const char* kWxFullNames[10] = {
                "Clear Skies", "Building Storms", "Cold Fronts", "Fair Weather", "Fogged In",
                "Gray and Rainy", "Heavy Snows", "Major Thunderstorm", "Stormy Weather", "Winter Wonderland"
            };
            static const char* kTodNames[5]    = {"Afternoon (15:00)", "Dusk (18:24)", "Night (22:00)", "Dawn (06:12)", "Noon (12:00)"};
            _snprintf_s(uiState.weatherName, sizeof(uiState.weatherName), _TRUNCATE, "%s", kWxFullNames[wxPresetIdx % 10]);
            _snprintf_s(uiState.todLabel, sizeof(uiState.todLabel), _TRUNCATE, "%s", kTodNames[todIdx % 5]);
            uiState.shadowsOn = shadowsOn ? 1 : 0;
            uiState.approachLightsOn = approachLightsOn ? 1 : 0;
            uiState.hudOn = showHud ? 1 : 0;
        }
        if (pG3dVcTel) pG3dVcTel(&gState);
        if (pG3dApExtra) pG3dApExtra(apAtArm, apSpdHold, apSpdTargetKts, apVsTargetFpm, apFdActive);
        const bool isFinalAutoFrame = automatedD3D11 && (renderedFrames + 1 == d3d11Frames);
        if (verifyRender && isFinalAutoFrame && pG2dReqCap) {
            pG2dReqCap();
        }
        if (hasDumpFrame && (isFinalAutoFrame || (!automatedD3D11 && renderedFrames == 2)) && pG2dReqBmp) {
            pG2dReqBmp(dumpFramePath);
        }
        if (showPanel2D && hasGaugeHost32 && multiGaugeLoadedAcIdx != activeAcIdx && !aircraftList.empty()) {
            const auto& ac = aircraftList[static_cast<size_t>(activeAcIdx)];
            multiGaugeHost.loadForAircraft(gaugeHost32Exe, g_fsxRoot, ac.folder);
            multiGaugeLoadedAcIdx = activeAcIdx;
        }
        if (showPanel2D) {
            multiGaugeHost.updateAll(static_cast<double>(gState.airspeedKts) / 200.0);
        }
        auto drawGlassAndTooltip = [&]() -> int {
            FSX_G2dDrawApi g2dApi = {pG2dRect, pG2dLine, pG2dText};
            if (showGlassAvionics) {
                FSX_GlassTelemetry gt = {};
                gt.pitchDeg = gState.pitchDeg; gt.bankDeg = gState.bankDeg;
                gt.airspeedKts = gState.airspeedKts; gt.altMeters = gState.altMeters;
                gt.headingDeg = gState.headingDeg; gt.verticalSpeedFpm = gState.verticalSpeedFpm;
                gt.rpm = gState.rpm; gt.throttle = gState.throttle; gt.flaps = gState.flaps;
                gt.kollsmanHpa = gState.kollsmanHpa; gt.headingBugDeg = gState.headingBugDeg;
                gt.brakesOn = gState.brakesOn; gt.isStalling = gState.isStalling;
                gt.masterBat = gState.masterBat; gt.avionicsOn = gState.avionicsOn;
                gt.gearDown = (sysState.gearPos > 0.5) ? 1 : 0;
                gt.com1Khz = gState.com1Khz; gt.nav1Khz = gState.nav1Khz;
                gt.com1StbyKhz = gState.com1StbyKhz; gt.nav1StbyKhz = gState.nav1StbyKhz;
                gt.xpdrCode = gState.xpdrCode; gt.adfKhz = gState.adfKhz;
                gt.obs1Deg = gState.obs1Deg; gt.nav1Cdi = gState.nav1Cdi; gt.nav1DmeNm = gState.nav1DmeNm;
                _snprintf_s(gt.nav1Ident, sizeof(gt.nav1Ident), _TRUNCATE, "%s", gState.nav1Ident);
                gt.apMaster = gState.apMaster; gt.apHdgHold = gState.apHdgHold;
                gt.apNavHold = gState.apNavHold; gt.apAprHold = gState.apAprHold;
                gt.apAltHold = gState.apAltHold; gt.navGpsMode = gState.navGpsMode;
                gt.apAltTargetFt = gState.apAltTargetFt;
                gt.fuelLeftGal = static_cast<float>(sysState.fuelLeftGal);
                gt.fuelRightGal = static_cast<float>(sysState.fuelRightGal);
                gt.fuelFlowGph = static_cast<float>(sysState.fuelFlowGph);
                gt.oilPressPsi = static_cast<float>(sysState.oilPressPsi);
                gt.egtDegC = static_cast<float>(sysState.egtDegC);
                gt.busVolts = static_cast<float>(sysState.busVolts);
                _snprintf_s(gt.gpsWpt, sizeof(gt.gpsWpt), _TRUNCATE, "%s", gpsMap.activeWptIdent);
                gt.gpsDistNm = gpsMap.activeWptDistNm;
                gt.gpsBrgDeg = gpsMap.activeWptBrgDeg;
                gt.gpsXteNm = gpsMap.activeWptXteNm;
                fsx_draw_glass_avionics(g2dApi, gt);
            }
            if (camMode == 1 && !showPanel2D && vcTooltipText[0]) {
                fsx_draw_vc_tooltip(g2dApi, g_mouseX, g_mouseY, vcTooltipWinW, vcTooltipWinH, vcTooltipText);
            }
            return 0;
        };
        if (pG2dBegin(0.16f, 0.34f, 0.58f, 1.0f) == 0 &&
            pG3dRender() == 0 &&
            (!showPanel2D || !pG2dDrawPn || pG2dDrawPn(&gState) == 0) &&
            (!showPanel2D || (multiGaugeHost.renderAll(pG2dBlit, pG2dRect, pG2dText), true)) &&
            (!showGps || !pG2dGpsMap || pG2dGpsMap(&gpsMap) == 0) &&
            (!showAtc || !pG2dAtc || pG2dAtc(&atcState) == 0) &&
            (!showHud || !pG2dHud || pG2dHud(gState.pitchDeg, gState.bankDeg, gState.airspeedKts,
                                             gState.altMeters, gState.headingDeg, gState.verticalSpeedFpm) == 0) &&
            drawGlassAndTooltip() == 0 &&
            (!showLauncher || !pG2dDrawSetup || pG2dDrawSetup(&uiState) == 0) &&
            pG2dPres(automatedD3D11 ? 0 : 1) == 0) {
            ++renderedFrames;
        } else {
            running = false;
        }

        if (automatedD3D11 && renderedFrames >= d3d11Frames) {
            running = false;
        }
    }

    trafficEngine.stop();
    multiGaugeHost.stopAll();
    int renderCheckFail = 0;
    if (verifyRender) {
        FSX_FrameStats fs = {};
        const bool gotStats = (pG2dGetStats && pG2dGetStats(&fs) == 0);
        const float skyGroundDelta = gotStats
            ? (fabsf(fs.skyR - fs.groundR) + fabsf(fs.skyG - fs.groundG) + fabsf(fs.skyB - fs.groundB))
            : 0.0f;
        const bool pass = gotStats &&
                          fs.sampledPixels > 0 &&
                          fs.nonBlackFraction > 0.50f &&
                          fs.distinctColors >= 16 &&
                          skyGroundDelta > 0.05f &&
                          fs.checksum != 0;
        printf("[%s] %ux%u samples=%u nonBlack=%.3f distinct=%u mean=(%.3f,%.3f,%.3f) "
               "sky=(%.3f,%.3f,%.3f) ground=(%.3f,%.3f,%.3f) skyGroundDelta=%.3f crc=%016llx\n",
               pass ? "PASS" : "FAIL",
               fs.width, fs.height, fs.sampledPixels, fs.nonBlackFraction, fs.distinctColors,
               fs.meanR, fs.meanG, fs.meanB,
               fs.skyR, fs.skyG, fs.skyB,
               fs.groundR, fs.groundG, fs.groundB,
               skyGroundDelta, static_cast<unsigned long long>(fs.checksum));
        fflush(stdout);
        if (!pass) renderCheckFail = 7;
    }

    if (hPhysThread) {
        InterlockedExchange(&bridge.stop, 1);
        WaitForSingleObject(hPhysThread, 1000);
        CloseHandle(hPhysThread);
        hPhysThread = nullptr;
    }
    mpNode.stop();
    simConnectSrv.stop();
    if (pSndDeinit) pSndDeinit();
    if (pTerrDeinit) pTerrDeinit();
    if (pPanDeinit) pPanDeinit();
    if (pWxDeinit) pWxDeinit();
    if (pSimDeinit) pSimDeinit();
    g_pG2dResize = nullptr;
    pG3dDeinit();
    pG2dDeinit();
    DestroyWindow(hwnd);
    if (hSound) FreeLibrary(hSound);
    if (hTerr) FreeLibrary(hTerr);
    if (hPanels) FreeLibrary(hPanels);
    if (hWx) FreeLibrary(hWx);
    if (hSim1) FreeLibrary(hSim1);
    FreeLibrary(hG3d);
    FreeLibrary(hG2d);
    app->Shutdown();
    FreeLibrary(hApi);
    if (automatedD3D11 && renderedFrames != d3d11Frames) return 6;
    if (renderCheckFail != 0) return renderCheckFail;
    return 0;
}
