// Clean-room Win32 host stub reconstructing fsx.exe (10.0.62615.0)
// Decoupled from MFC80.DLL; supports --headless-ticks=N, --d3d11-frames=N, --vertical-slice=N, and interactive 3D flight.
#include "shims/simconnect_server.h"
#include <windows.h>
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
};

struct FSX_BGLApron {
    float   altMeters;
    int32_t vertexCount;
    double  latDeg[16];
    double  lonDeg[16];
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

static LRESULT CALLBACK FS98MainWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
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
        g_prevRMouseX = static_cast<int>(static_cast<short>(LOWORD(lParam)));
        g_prevRMouseY = static_cast<int>(static_cast<short>(HIWORD(lParam)));
        return 0;
    case WM_RBUTTONUP:
        g_rBtnDown = false;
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

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR lpCmdLine, int nCmdShow) {
    int headlessTicks = parse_flag_int(lpCmdLine, "--headless-ticks=", 10);
    if (lpCmdLine && strstr(lpCmdLine, "--headless") != nullptr) {
        g_headlessMode = true;
    }
    int d3d11Frames = parse_flag_int(lpCmdLine, "--d3d11-frames=", 5);
    int verticalSliceFrames = parse_flag_int(lpCmdLine, "--vertical-slice=", 10);
    if (verticalSliceFrames > 0) {
        d3d11Frames = verticalSliceFrames;
    }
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

    HWND hwnd = app->GetMainWnd(0);
    if (!hwnd) {
        hwnd = create_fs98main_window(hInstance, 1280, 720, !automatedD3D11);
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
    using G3DRegStaticMdlFn = int(__cdecl*)(const uint8_t[16], const void*, uint32_t, const char*);
    using G3DAddStaticMdlFn = void(__cdecl*)(const uint8_t[16], float, float, float, float, float, float, float);
    using G3DAddGenBldgFn   = void(__cdecl*)(const FSX_GenericBldgDesc*);
    using G3DAddWindsockFn  = void(__cdecl*)(float, float, float, float, float);
    using G3DAddVecStripFn  = void(__cdecl*)(const float*, int, float, const char*, float);

    using SimInitFn       = int(__cdecl*)(void);
    using SimDeinitFn     = void(__cdecl*)(void);
    using SimStepFn       = int(__cdecl*)(double);
    using SimGetStateFn   = int(__cdecl*)(FSX_AircraftState*);
    using SimSetCtrlFn    = void(__cdecl*)(double, double, double, double);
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
    using WxInitFn        = void(__cdecl*)(void);
    using WxDeinitFn      = void(__cdecl*)(void);
    using WxAtAltFn       = int(__cdecl*)(double, FSX_Atmosphere*);
    using WxSetTodFn      = int(__cdecl*)(double);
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
    auto pG3dRegSMdl  = reinterpret_cast<G3DRegStaticMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(24))));
    auto pG3dAddSMdl  = reinterpret_cast<G3DAddStaticMdlFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(25))));
    auto pG3dAddGenB  = reinterpret_cast<G3DAddGenBldgFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(26))));
    auto pG3dAddSock  = reinterpret_cast<G3DAddWindsockFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(27))));
    auto pG3dAddVec   = reinterpret_cast<G3DAddVecStripFn>(reinterpret_cast<void*>(GetProcAddress(hG3d, MAKEINTRESOURCEA(28))));

    auto pSimInit   = hSim1 ? reinterpret_cast<SimInitFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pSimDeinit = hSim1 ? reinterpret_cast<SimDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pSimStep   = hSim1 ? reinterpret_cast<SimStepFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(3)))) : nullptr;
    auto pSimState  = hSim1 ? reinterpret_cast<SimGetStateFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(4)))) : nullptr;
    auto pSimCtrl   = hSim1 ? reinterpret_cast<SimSetCtrlFn>(reinterpret_cast<void*>(GetProcAddress(hSim1, MAKEINTRESOURCEA(5)))) : nullptr;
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

    auto pWxInit     = hWx ? reinterpret_cast<WxInitFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(1)))) : nullptr;
    auto pWxDeinit   = hWx ? reinterpret_cast<WxDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(2)))) : nullptr;
    auto pWxAtAlt    = hWx ? reinterpret_cast<WxAtAltFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(39)))) : nullptr;
    auto pWxSetTod   = hWx ? reinterpret_cast<WxSetTodFn>(reinterpret_cast<void*>(GetProcAddress(hWx, MAKEINTRESOURCEA(40)))) : nullptr;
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
    if (!automatedD3D11) {
        simConnectSrv.start(5050);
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
                    float xz[32];
                    for (int32_t v = 0; v < apr.vertexCount; ++v) {
                        xz[v * 2]     = static_cast<float>((apr.lonDeg[v] - originLon) * mPerLon);
                        xz[v * 2 + 1] = static_cast<float>((apr.latDeg[v] - originLat) * 111130.55);
                    }
                    if (xz[0] * xz[0] + xz[1] * xz[1] < 60000.0f * 60000.0f) {
                        pG3dAddApron(xz, apr.vertexCount, apr.altMeters);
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
    char c172Mdl[MAX_PATH] = {0}, c172VcMdl[MAX_PATH] = {0};
    char c172PanelDay[MAX_PATH] = {0}, c172PanelNight[MAX_PATH] = {0};
    fsx_path(c172Mdl, sizeof(c172Mdl), "SimObjects\\Airplanes\\C172\\model\\Cessna172SP.mdl");
    fsx_path(c172VcMdl, sizeof(c172VcMdl), "SimObjects\\Airplanes\\C172\\model\\Cessna172SP_interior.mdl");
    fsx_path(c172PanelDay, sizeof(c172PanelDay), "SimObjects\\Airplanes\\C172\\panel\\cessna_172_background.bmp");
    fsx_path(c172PanelNight, sizeof(c172PanelNight), "SimObjects\\Airplanes\\C172\\panel\\cessna_172_background_night.bmp");
    if (pG3dLoadMdl) pG3dLoadMdl(c172Mdl);
    if (pG3dLoadVc)  pG3dLoadVc(c172VcMdl);
    if (pG2dLoadPn)  pG2dLoadPn(c172PanelDay, c172PanelNight);

    int camMode = 1; // 1 = 3D Virtual Cockpit (default), 0 = 3D Chase, 2 = 2D Cockpit (hotkey P/F10)
    if (pG3dCockpit) pG3dCockpit(camMode);
    bool showPanel2D = false;
    bool pKeyWasDown = false;
    bool cKeyWasDown = false;
    bool showHud = false;
    bool hKeyWasDown = false;
    int masterBat = 1, avionicsOn = 1, panelLightsOn = 0, parkBrakeOn = 0;
    float kollsmanHpa = 1013.25f, headingBugDeg = 360.0f;
    float obs1Deg = 340.0f;
    int com1Khz = 118500, nav1Khz = 110300, adfKhz = 350, xpdrCode = 1200;
    bool nKeyWasDown = false, mKeyWasDown = false;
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
    double flapsSetting = 0.0;
    bool fKeyWasDown = false;
    bool rKeyWasDown = false;
    bool tKeyWasDown = false;
    bool gKeyWasDown = false;
    static const double kTodPresets[5] = {15.0, 18.4, 22.0, 6.2, 12.0};
    int todIdx = 0;
    const double metersPerDegLon = 111130.55 * cos(originLat * 3.14159265358979323846 / 180.0);

    LARGE_INTEGER qpcFreq = {}, qpcPrev = {};
    QueryPerformanceFrequency(&qpcFreq);
    QueryPerformanceCounter(&qpcPrev);

    double throttle = 0.75;
    int renderedFrames = 0;
    bool running = true;

    struct SharedSimBridge {
        SRWLOCK lock = SRWLOCK_INIT;
        volatile LONG stop = 0;
        double throttle = 0.75, elevator = 0.0, aileron = 0.0, rudder = 0.0;
        double flaps = 0.0;
        int brakes = 0;
        int flapsTrig = 0;
        bool resetReq = false;
        FSX_AircraftState state = {};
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
                FSX_AircraftState cur = {};
                if (b->pTerrElev && b->pSimSetGnd && b->pSimState(&cur) == 0) {
                    double gnd = 0.0;
                    if (b->pTerrElev(cur.latDeg, cur.lonDeg, &gnd) == 0) b->pSimSetGnd(gnd);
                }
                if (b->pSimCtrl) b->pSimCtrl(thr, elv, ail, rud);
                b->pSimStep(dt);
                if (b->pSimState(&cur) == 0) {
                    int onGnd = b->pSimOnGnd ? b->pSimOnGnd() : 0;
                    int stall = b->pSimStall ? b->pSimStall() : 0;
                    int td = b->pSimTd ? b->pSimTd() : 0;
                    if (b->pSndEng) b->pSndEng(cur.rpm, thr);
                    if (b->pSndWarn) b->pSndWarn(stall, flpTrig, td);
                    if (b->srv) b->srv->pump(cur.latDeg, cur.lonDeg, cur.altMeters, cur.airspeedKts,
                                             cur.headingDeg, cur.pitchDeg, cur.bankDeg, cur.verticalSpeedFpm, cur.rpm);
                    AcquireSRWLockExclusive(&b->lock);
                    b->state = cur;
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

        double elevator = 0.0;
        double aileron = 0.0;
        double rudder = 0.0;
        int flapsTrig = 0;
        if (!automatedD3D11) {
            if (GetAsyncKeyState(VK_DOWN) & 0x8000 || GetAsyncKeyState('S') & 0x8000) elevator += 0.5;
            if (GetAsyncKeyState(VK_UP) & 0x8000   || GetAsyncKeyState('W') & 0x8000) elevator -= 0.5;
            if (GetAsyncKeyState(VK_LEFT) & 0x8000 || GetAsyncKeyState('A') & 0x8000) aileron  -= 0.6;
            if (GetAsyncKeyState(VK_RIGHT) & 0x8000|| GetAsyncKeyState('D') & 0x8000) aileron  += 0.6;
            if (GetAsyncKeyState('E') & 0x8000) throttle = (throttle + 0.01 > 1.0) ? 1.0 : throttle + 0.01;
            if (GetAsyncKeyState('Q') & 0x8000) throttle = (throttle - 0.01 < 0.0) ? 0.0 : throttle - 0.01;
            bool cDown = (GetAsyncKeyState('C') & 0x8000) != 0;
            if (cDown && !cKeyWasDown) {
                camMode = (camMode == 1) ? 0 : 1; // Cycle only 3D VC (1) <-> External Chase (0)
                if (pG3dCockpit) pG3dCockpit(camMode);
                else if (pG3dChase) pG3dChase(camMode == 0 ? 1 : 0);
                showPanel2D = false;
                camYawOff = 0.0f;
                camPitchOff = 0.0f;
                if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
            }
            cKeyWasDown = cDown;
            bool pDown = ((GetAsyncKeyState('P') & 0x8000) != 0) || ((GetAsyncKeyState(VK_F10) & 0x8000) != 0);
            if (pDown && !pKeyWasDown) {
                camMode = (camMode == 2) ? 1 : 2;
                if (pG3dCockpit) pG3dCockpit(camMode);
                else if (pG3dChase) pG3dChase(0);
                showPanel2D = (camMode == 2);
                camYawOff = 0.0f;
                camPitchOff = 0.0f;
                if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
            }
            pKeyWasDown = pDown;
            bool hDown = (GetAsyncKeyState('H') & 0x8000) != 0;
            if (hDown && !hKeyWasDown) {
                showHud = !showHud;
            }
            hKeyWasDown = hDown;
            bool fDown = (GetAsyncKeyState('F') & 0x8000) != 0;
            if (fDown && !fKeyWasDown) {
                flapsSetting = (flapsSetting < 0.25) ? 0.5 : (flapsSetting < 0.75 ? 1.0 : 0.0);
                flapsTrig = 1;
            }
            fKeyWasDown = fDown;
            bool doReset = false;
            bool rDown = (GetAsyncKeyState('R') & 0x8000) != 0;
            if (rDown && !rKeyWasDown) {
                doReset = true;
                throttle = 0.10;
            }
            rKeyWasDown = rDown;
            bool tDown = (GetAsyncKeyState('T') & 0x8000) != 0;
            if (tDown && !tKeyWasDown && pWxSetTod) {
                todIdx = (todIdx + 1) % 5;
                pWxSetTod(kTodPresets[todIdx]);
            }
            tKeyWasDown = tDown;
            bool gDown = (GetAsyncKeyState('G') & 0x8000) != 0;
            if (gDown && !gKeyWasDown) {
                char chosenIcao[16] = {};
                _snprintf_s(chosenIcao, sizeof(chosenIcao), _TRUNCATE, "%s", activeIcao);
                if (prompt_airport_icao(hwnd, chosenIcao, sizeof(chosenIcao))) {
                    if (load_airport_worldwide(chosenIcao, false)) {
                        auto_tune_radios(chosenIcao, rwySpawnLat, rwySpawnLon, rwySpawnHdg);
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
            }
            gKeyWasDown = gDown;
            if (GetAsyncKeyState(VK_OEM_4) & 0x8000) {
                obs1Deg -= 1.5f;
                if (obs1Deg <= 0.0f) obs1Deg += 360.0f;
            }
            if (GetAsyncKeyState(VK_OEM_6) & 0x8000) {
                obs1Deg += 1.5f;
                if (obs1Deg > 360.0f) obs1Deg -= 360.0f;
            }
            bool nDown = (GetAsyncKeyState('N') & 0x8000) != 0;
            if (nDown && !nKeyWasDown && pTerrNavCt && pTerrNav) {
                std::vector<int> freqs;
                double cLat = bridge.state.latDeg != 0.0 ? bridge.state.latDeg : rwySpawnLat;
                double cLon = bridge.state.lonDeg != 0.0 ? bridge.state.lonDeg : rwySpawnLon;
                double cosL = cos(cLat * 3.14159265358979323846 / 180.0);
                int32_t nc = pTerrNavCt();
                for (int32_t i = 0; i < nc; ++i) {
                    FSX_BGLNavaid nv = {};
                    if (pTerrNav(i, &nv) == 0 && nv.type >= 1 && nv.type <= 6) {
                        double dNm = hypot((nv.latDeg - cLat) * 60.0, (nv.lonDeg - cLon) * 60.0 * cosL);
                        if (dNm < 90.0) freqs.push_back(static_cast<int>(nv.freqKhz + 0.5f));
                    }
                }
                if (!freqs.empty()) {
                    std::sort(freqs.begin(), freqs.end());
                    freqs.erase(std::unique(freqs.begin(), freqs.end()), freqs.end());
                    auto it = std::upper_bound(freqs.begin(), freqs.end(), nav1Khz);
                    nav1Khz = (it != freqs.end()) ? *it : freqs.front();
                }
            }
            nKeyWasDown = nDown;
            bool mDown = (GetAsyncKeyState('M') & 0x8000) != 0;
            if (mDown && !mKeyWasDown && pTerrNavCt && pTerrNav) {
                std::vector<int> freqs;
                double cLat = bridge.state.latDeg != 0.0 ? bridge.state.latDeg : rwySpawnLat;
                double cLon = bridge.state.lonDeg != 0.0 ? bridge.state.lonDeg : rwySpawnLon;
                double cosL = cos(cLat * 3.14159265358979323846 / 180.0);
                int32_t nc = pTerrNavCt();
                for (int32_t i = 0; i < nc; ++i) {
                    FSX_BGLNavaid nv = {};
                    if (pTerrNav(i, &nv) == 0 && nv.type == 7) {
                        double dNm = hypot((nv.latDeg - cLat) * 60.0, (nv.lonDeg - cLon) * 60.0 * cosL);
                        if (dNm < 90.0) freqs.push_back(static_cast<int>(nv.freqKhz + 0.5f));
                    }
                }
                if (!freqs.empty()) {
                    std::sort(freqs.begin(), freqs.end());
                    freqs.erase(std::unique(freqs.begin(), freqs.end()), freqs.end());
                    auto it = std::upper_bound(freqs.begin(), freqs.end(), adfKhz);
                    adfKhz = (it != freqs.end()) ? *it : freqs.front();
                }
            }
            mKeyWasDown = mDown;
            int brakesOn = ((GetAsyncKeyState('B') & 0x8000) || parkBrakeOn) ? 1 : 0;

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
            if (showPanel2D && pG2dMapPn && (g_lBtnClicked || g_lBtnDown)) {
                float px = 0.0f, py = 0.0f;
                if (pG2dMapPn(g_mouseX, g_mouseY, &px, &py)) {
                    // Continuous drag on throttle vernier (375..456, 425..480)
                    if (px >= 375.0f && px <= 456.0f && py >= 425.0f && py <= 480.0f) {
                        double t = (px - 385.0f) / 60.0f;
                        if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
                        throttle = t;
                    }
                    if (g_lBtnClicked) {
                        if (px >= 121.0f && px <= 161.0f && py >= 425.0f && py <= 470.0f) {
                            masterBat = !masterBat;
                        } else if (px >= 288.0f && px <= 325.0f && py >= 426.0f && py <= 473.0f) {
                            avionicsOn = !avionicsOn;
                        } else if (px >= 342.0f && px <= 372.0f && py >= 418.0f && py <= 452.0f) {
                            panelLightsOn = !panelLightsOn;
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
                        }
                    }
                }
            }
            g_lBtnClicked = false;

            if (pXInputGetState) {
                XINPUT_STATE xst = {};
                bool gotPad = false;
                for (DWORD u = 0; u < 4; ++u) {
                    if (pXInputGetState(u, &xst) == ERROR_SUCCESS) { gotPad = true; break; }
                }
                if (gotPad) {
                    auto normStick = [](SHORT raw, int dz) -> double {
                        if (raw > -dz && raw < dz) return 0.0;
                        double v = (raw > 0) ? (raw - dz) / (32767.0 - dz) : (raw + dz) / (32768.0 - dz);
                        return (v < -1.0) ? -1.0 : (v > 1.0 ? 1.0 : v);
                    };
                    auto normTrig = [](BYTE raw) -> double {
                        if (raw <= XINPUT_GAMEPAD_TRIGGER_THRESHOLD) return 0.0;
                        return static_cast<double>(raw - XINPUT_GAMEPAD_TRIGGER_THRESHOLD) / (255.0 - XINPUT_GAMEPAD_TRIGGER_THRESHOLD);
                    };
                    const auto& gp = xst.Gamepad;
                    aileron  += normStick(gp.sThumbLX, XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE) * 0.85;
                    elevator -= normStick(gp.sThumbLY, XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE) * 0.85;
                    rudder   += (normTrig(gp.bLeftTrigger) - normTrig(gp.bRightTrigger)) * 0.85;

                    double rx = normStick(gp.sThumbRX, XINPUT_GAMEPAD_RIGHT_THUMB_DEADZONE);
                    double ry = normStick(gp.sThumbRY, XINPUT_GAMEPAD_RIGHT_THUMB_DEADZONE);
                    if (rx != 0.0 || ry != 0.0) {
                        camYawOff += static_cast<float>(-rx * 120.0 * dt);
                        if (camYawOff >  180.0f) camYawOff -= 360.0f;
                        if (camYawOff < -180.0f) camYawOff += 360.0f;
                        camPitchOff += static_cast<float>(ry * 80.0 * dt);
                        if (camPitchOff >  60.0f) camPitchOff =  60.0f;
                        if (camPitchOff < -60.0f) camPitchOff = -60.0f;
                        if (pG3dCamLook) pG3dCamLook(camYawOff, camPitchOff);
                    }

                    double thrStep = 0.0;
                    if (gp.wButtons & XINPUT_GAMEPAD_DPAD_UP)   thrStep =  0.55;
                    if (gp.wButtons & XINPUT_GAMEPAD_DPAD_DOWN) thrStep = -0.55;
                    if (thrStep != 0.0) {
                        throttle += thrStep * dt;
                        if (throttle < 0.0) throttle = 0.0;
                        if (throttle > 1.0) throttle = 1.0;
                    }
                    if (gp.wButtons & XINPUT_GAMEPAD_X) brakesOn = 1;

                    WORD pressed = static_cast<WORD>(gp.wButtons & ~prevPadBtns);
                    if (pressed & XINPUT_GAMEPAD_RIGHT_THUMB) {
                        camYawOff = 0.0f;
                        camPitchOff = 0.0f;
                        if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                    }
                    if (pressed & XINPUT_GAMEPAD_Y) {
                        camMode = (camMode == 1) ? 0 : 1;
                        if (pG3dCockpit) pG3dCockpit(camMode);
                        else if (pG3dChase) pG3dChase(camMode == 0 ? 1 : 0);
                        showPanel2D = false;
                        camYawOff = 0.0f;
                        camPitchOff = 0.0f;
                        if (pG3dCamLook) pG3dCamLook(0.0f, 0.0f);
                    }
                    if (pressed & XINPUT_GAMEPAD_BACK) {
                        showHud = !showHud;
                    }
                    if (pressed & XINPUT_GAMEPAD_RIGHT_SHOULDER) {
                        flapsSetting = (flapsSetting < 0.25) ? 0.5 : (flapsSetting < 0.75 ? 1.0 : 0.0);
                        flapsTrig = 1;
                    }
                    if (pressed & XINPUT_GAMEPAD_LEFT_SHOULDER) {
                        flapsSetting = (flapsSetting > 0.75) ? 0.5 : 0.0;
                        flapsTrig = 1;
                    }
                    if (pressed & XINPUT_GAMEPAD_START) {
                        doReset = true;
                        throttle = 0.10;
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

            if (pJoyGetPosEx) {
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
            bridge.elevator = elevator;
            bridge.aileron = aileron;
            bridge.rudder = rudder;
            bridge.flaps = flapsSetting;
            bridge.brakes = brakesOn;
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
            haveState = bridge.haveState;
            isStall = bridge.isStalling;
            onGnd = bridge.onGround;
            ReleaseSRWLockShared(&bridge.lock);
        } else if (pSimCtrl && pSimStep && pSimState) {
            if (pTerrElev && pSimSetGnd && pSimState(&st) == 0) {
                double gnd = 0.0;
                if (pTerrElev(st.latDeg, st.lonDeg, &gnd) == 0) pSimSetGnd(gnd);
            }
            pSimCtrl(throttle, elevator, aileron, rudder);
            pSimStep(dt);
            if (pSimState(&st) == 0) {
                haveState = true;
                isStall = pSimStall ? pSimStall() : 0;
                onGnd = pSimOnGnd ? pSimOnGnd() : 0;
                if (pSndEng) pSndEng(st.rpm, throttle);
                int tdTrig = pSimTd ? pSimTd() : 0;
                if (pSndWarn) pSndWarn(isStall, flapsTrig, tdTrig);
                simConnectSrv.pump(st.latDeg, st.lonDeg, st.altMeters, st.airspeedKts,
                                   st.headingDeg, st.pitchDeg, st.bankDeg, st.verticalSpeedFpm, st.rpm);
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
            if (pPanSync) pPanSync(st.altMeters, st.airspeedKts, st.headingDeg,
                                   st.pitchDeg, st.bankDeg, st.verticalSpeedFpm);
            if (pPanCockpit) pPanCockpit(st.rpm, throttle, flapsSetting, parkBrakeOn, masterBat, avionicsOn,
                                         panelLightsOn, kollsmanHpa, headingBugDeg, com1Khz, nav1Khz);

            if (!automatedD3D11 && (renderedFrames % 10) == 0) {
                FSX_Atmosphere atmo = {};
                if (pWxAtAlt) pWxAtAlt(st.altMeters, &atmo);
                const char* phaseTag = onGnd ? "GND" : (isStall ? "STALL!" : "AIR");
                const char* camTag = (camMode == 2) ? "2D" : (camMode == 1 ? "VC" : "CHASE");
                double curTod = kTodPresets[todIdx];
                int todH = static_cast<int>(curTod);
                int todM = static_cast<int>((curTod - todH) * 60.0 + 0.5);
                char titleBuf[256];
                _snprintf_s(titleBuf, sizeof(titleBuf), _TRUNCATE,
                            "FSX [%s %s %s %02d:%02d] ALT:%.0fm IAS:%.0fkt HDG:%.0f FLP:%.0f%% | [WASD:Fly Q/E:Thr F:Flp B:Brk C:Cam(%s) P/F10:2D H:HUD G:Ap]",
                            activeIcao, camTag, phaseTag, todH, todM, st.altMeters, st.airspeedKts, st.headingDeg, flapsSetting * 100.0, camTag);
                SetWindowTextA(hwnd, titleBuf);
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
        gState.masterBat = masterBat;
        gState.avionicsOn = avionicsOn;
        gState.panelLightsOn = panelLightsOn;
        gState.com1Khz = com1Khz;
        gState.nav1Khz = nav1Khz;
        gState.xpdrCode = xpdrCode;
        gState.obs1Deg = obs1Deg;
        gState.adfKhz = adfKhz;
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

        if (pG3dVcTel) pG3dVcTel(&gState);
        if (pG2dBegin(0.16f, 0.34f, 0.58f, 1.0f) == 0 &&
            pG3dRender() == 0 &&
            (!showPanel2D || !pG2dDrawPn || pG2dDrawPn(&gState) == 0) &&
            (!showHud || !pG2dHud || pG2dHud(gState.pitchDeg, gState.bankDeg, gState.airspeedKts,
                                             gState.altMeters, gState.headingDeg, gState.verticalSpeedFpm) == 0) &&
            pG2dPres(automatedD3D11 ? 0 : 1) == 0) {
            ++renderedFrames;
        } else {
            running = false;
        }

        if (automatedD3D11 && renderedFrames >= d3d11Frames) {
            running = false;
        }
    }

    if (hPhysThread) {
        InterlockedExchange(&bridge.stop, 1);
        WaitForSingleObject(hPhysThread, 1000);
        CloseHandle(hPhysThread);
        hPhysThread = nullptr;
    }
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
    return (automatedD3D11 && renderedFrames != d3d11Frames) ? 6 : 0;
}
