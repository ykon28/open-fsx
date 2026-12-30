#include "McduWindow.hpp"

#include <objidl.h>
#include <gdiplus.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <vector>

#pragma comment(lib, "gdiplus.lib")

namespace openfsx::nav {

namespace {

constexpr int kWinW = 420;
constexpr int kWinH = 724;
constexpr char kClassName[] = "OpenFsxB737McduWnd";

enum class KeyKind {
    NONE, LSK_L, LSK_R,
    INIT_REF, RTE, DEP_ARR, ATC, VNAV, BRT,
    FIX, LEGS, HOLD, FMC_COMM, PROG, EXEC,
    MENU, N1_LIMIT, PREV_PAGE, NEXT_PAGE,
    CHAR_KEY, PLUS_MINUS, DEL, CLR,
    BTN_LNAV, BTN_VNAV
};

struct HitBtn {
    int     x, y, w, h;
    KeyKind kind;
    int     idx; // LSK index 0..5
    char    ch;
    bool    isRound;
    const wchar_t* label;
    const wchar_t* label2;
};

std::wstring toWide(const std::string& s) {
    std::wstring w;
    w.reserve(s.size());
    for (unsigned char c : s) w.push_back(static_cast<wchar_t>(c));
    return w;
}

std::string toUpperStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

void addRoundRect(Gdiplus::GraphicsPath& path, float x, float y, float w, float h, float r) {
    const float d = r * 2.0f;
    path.AddArc(x, y, d, d, 180.0f, 90.0f);
    path.AddArc(x + w - d, y, d, d, 270.0f, 90.0f);
    path.AddArc(x + w - d, y + h - d, d, d, 0.0f, 90.0f);
    path.AddArc(x, y + h - d, d, d, 90.0f, 90.0f);
    path.CloseFigure();
}

std::vector<HitBtn> buildButtons() {
    std::vector<HitBtn> b;
    // 6 Left & 6 Right Line Select Keys (LSK) aligned dead-center with screen rows
    for (int i = 0; i < 6; ++i) {
        int y = 80 + i * 30;
        b.push_back({10,  y, 34, 20, KeyKind::LSK_L, i, 0, false, L"", L""});
        b.push_back({376, y, 34, 20, KeyKind::LSK_R, i, 0, false, L"", L""});
    }
    // Function Row 1 (photo layout: INIT REF, RTE, DEP ARR, ATC, VNAV, BRT)
    b.push_back({36,  330, 52, 28, KeyKind::INIT_REF, 0, 0, false, L"INIT", L"REF"});
    b.push_back({94,  330, 52, 28, KeyKind::RTE,      0, 0, false, L"RTE",  L""});
    b.push_back({152, 330, 52, 28, KeyKind::DEP_ARR,  0, 0, false, L"DEP",  L"ARR"});
    b.push_back({210, 330, 52, 28, KeyKind::ATC,      0, 0, false, L"ATC",  L""});
    b.push_back({268, 330, 52, 28, KeyKind::VNAV,     0, 0, false, L"VNAV", L""});
    b.push_back({338, 330, 44, 28, KeyKind::BRT,      0, 0, true,  L"BRT",  L""});

    // Function Row 2 (FIX, LEGS, HOLD, FMC COMM, PROG, EXEC)
    b.push_back({36,  366, 52, 28, KeyKind::FIX,      0, 0, false, L"FIX",  L""});
    b.push_back({94,  366, 52, 28, KeyKind::LEGS,     0, 0, false, L"LEGS", L""});
    b.push_back({152, 366, 52, 28, KeyKind::HOLD,     0, 0, false, L"HOLD", L""});
    b.push_back({210, 366, 52, 28, KeyKind::FMC_COMM, 0, 0, false, L"FMC",  L"COMM"});
    b.push_back({268, 366, 52, 28, KeyKind::PROG,     0, 0, false, L"PROG", L""});
    b.push_back({332, 366, 56, 28, KeyKind::EXEC,     0, 0, false, L"EXEC", L""});

    // Left Mid Function Keys (MENU, N1 LIMIT, PREV PAGE, NEXT PAGE)
    b.push_back({36,  408, 52, 30, KeyKind::MENU,      0, 0, false, L"MENU", L""});
    b.push_back({94,  408, 52, 30, KeyKind::N1_LIMIT,  0, 0, false, L"N1",   L"LIMIT"});
    b.push_back({36,  446, 52, 30, KeyKind::PREV_PAGE, 0, 0, false, L"PREV", L"PAGE"});
    b.push_back({94,  446, 52, 30, KeyKind::NEXT_PAGE, 0, 0, false, L"NEXT", L"PAGE"});

    // Circular Numeric Keypad (1-9, ., 0, +/-)
    const wchar_t* numLabels[4][3] = {
        {L"1", L"2", L"3"}, {L"4", L"5", L"6"}, {L"7", L"8", L"9"}, {L".", L"0", L"+/-"}
    };
    const char numChars[4][3] = {
        {'1','2','3'}, {'4','5','6'}, {'7','8','9'}, {'.','0',' '}
    };
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 3; ++c) {
            int x = 36 + c * 39;
            int y = 492 + r * 39;
            KeyKind k = (r == 3 && c == 2) ? KeyKind::PLUS_MINUS : KeyKind::CHAR_KEY;
            b.push_back({x, y, 32, 32, k, 0, numChars[r][c], true, numLabels[r][c], L""});
        }
    }

    // Alphanumeric Keypad (A-Z, SP, DEL, /, CLR)
    const char alphaChars[6][5] = {
        {'A','B','C','D','E'}, {'F','G','H','I','J'}, {'K','L','M','N','O'},
        {'P','Q','R','S','T'}, {'U','V','W','X','Y'}, {'Z',' ',' ','/',' '}
    };
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 5; ++c) {
            int x = 166 + c * 43;
            int y = 414 + r * 39;
            KeyKind k = KeyKind::CHAR_KEY;
            char ch = alphaChars[r][c];
            static wchar_t sLabels[6][5][4];
            if (r == 5 && c == 1)      { k = KeyKind::CHAR_KEY; ch = ' '; wcscpy_s(sLabels[r][c], L"SP"); }
            else if (r == 5 && c == 2) { k = KeyKind::DEL;      ch = 0;   wcscpy_s(sLabels[r][c], L"DEL"); }
            else if (r == 5 && c == 4) { k = KeyKind::CLR;      ch = 0;   wcscpy_s(sLabels[r][c], L"CLR"); }
            else {
                sLabels[r][c][0] = static_cast<wchar_t>(ch);
                sLabels[r][c][1] = 0;
            }
            b.push_back({x, y, 36, 32, k, 0, ch, false, sLabels[r][c], L""});
        }
    }

    // Bottom lit LNAV / VNAV MCP-extension pushbuttons (not on default FSX 737 MCP)
    b.push_back({48,  664, 140, 38, KeyKind::BTN_LNAV, 0, 0, false, L"LNAV", L""});
    b.push_back({232, 664, 140, 38, KeyKind::BTN_VNAV, 0, 0, false, L"VNAV", L""});
    return b;
}

const std::vector<HitBtn>& getButtons() {
    static const std::vector<HitBtn> kBtns = buildButtons();
    return kBtns;
}

} // namespace

McduWindow::~McduWindow() {
    if (m_hwnd && IsWindow(m_hwnd)) {
        DestroyWindow(m_hwnd);
        m_hwnd = nullptr;
    }
    if (m_gdiplusInit) {
        Gdiplus::GdiplusShutdown(m_gdiplusToken);
        m_gdiplusInit = false;
    }
}

void McduWindow::bind(NavDatabase* db, FlightPlan* plan, atc::ATCController* atc,
                      RouteActivatedCb onActivated) {
    m_db = db;
    m_activePlan = plan;
    m_atc = atc;
    m_onActivated = std::move(onActivated);
    loadDraftFromActive();
}

void McduWindow::setLnavVnavCallbacks(ModeToggleCb onLnav, ModeToggleCb onVnav) {
    m_onLnav = std::move(onLnav);
    m_onVnav = std::move(onVnav);
}

void McduWindow::setLnavVnavState(bool lnavOn, bool vnavOn) {
    m_lnavOn = lnavOn;
    m_vnavOn = vnavOn;
}

void McduWindow::loadDraftFromActive() {
    if (m_activePlan && !m_activePlan->originIcao.empty()) {
        m_modPlan = *m_activePlan;
    } else if (m_db) {
        m_db->buildDirectPlan(m_modPlan, m_activeIcao,
                              (m_activeIcao == "LGAV" ? "LGZA" : "LGAV"), 24000);
    }
}

void McduWindow::setTelemetry(double latDeg, double lonDeg, double altFt, double iasKts,
                              double hdgDeg, double grossWtLbs, const std::string& activeIcao) {
    m_latDeg = latDeg;
    m_lonDeg = lonDeg;
    m_altFt = altFt;
    m_iasKts = iasKts;
    m_hdgDeg = hdgDeg;
    m_grossWtLbs = grossWtLbs;
    if (!activeIcao.empty()) m_activeIcao = activeIcao;
}

void McduWindow::toggle(HWND parentHwnd) {
    if (isVisible()) hide();
    else show(parentHwnd);
}

void McduWindow::show(HWND parentHwnd) {
    if (!m_gdiplusInit) {
        Gdiplus::GdiplusStartupInput si;
        if (Gdiplus::GdiplusStartup(&m_gdiplusToken, &si, nullptr) == Gdiplus::Ok) {
            m_gdiplusInit = true;
        }
    }
    if (!m_classReg) {
        WNDCLASSA wc = {};
        wc.lpfnWndProc = McduWindow::wndProc;
        wc.hInstance = GetModuleHandleA(nullptr);
        wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
        wc.lpszClassName = kClassName;
        wc.hbrBackground = nullptr;
        RegisterClassA(&wc);
        m_classReg = true;
    }
    if (!m_hwnd || !IsWindow(m_hwnd)) {
        RECT pr = {100, 100, 1380, 820};
        if (parentHwnd) GetWindowRect(parentHwnd, &pr);
        int x = pr.right - kWinW - 24;
        int y = pr.top + 48;
        if (x < 20) x = 40;
        m_hwnd = CreateWindowExA(
            WS_EX_TOPMOST | WS_EX_TOOLWINDOW,
            kClassName, "B737-800 FMC / MCDU (Ctrl+P)",
            WS_POPUP | WS_CLIPCHILDREN,
            x, y, kWinW, kWinH,
            parentHwnd, nullptr, GetModuleHandleA(nullptr), this);
    }
    loadDraftFromActive();
    ShowWindow(m_hwnd, SW_SHOW);
    SetForegroundWindow(m_hwnd);
    InvalidateRect(m_hwnd, nullptr, FALSE);
}

void McduWindow::hide() {
    if (m_hwnd && IsWindow(m_hwnd)) {
        ShowWindow(m_hwnd, SW_HIDE);
    }
}

void McduWindow::refresh() {
    if (isVisible()) InvalidateRect(m_hwnd, nullptr, FALSE);
}

void McduWindow::setMessage(const std::string& msg) {
    m_scratchpad = msg;
    m_isMessage = true;
    m_msgLit = true;
}

LRESULT CALLBACK McduWindow::wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    McduWindow* self = nullptr;
    if (msg == WM_NCCREATE) {
        auto* cs = reinterpret_cast<CREATESTRUCTA*>(lp);
        self = static_cast<McduWindow*>(cs->lpCreateParams);
        SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
    } else {
        self = reinterpret_cast<McduWindow*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));
    }
    if (self) return self->handleMessage(hwnd, msg, wp, lp);
    return DefWindowProcA(hwnd, msg, wp, lp);
}

LRESULT McduWindow::handleMessage(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);
        HDC mem = CreateCompatibleDC(hdc);
        HBITMAP bmp = CreateCompatibleBitmap(hdc, kWinW, kWinH);
        HGDIOBJ old = SelectObject(mem, bmp);
        paint(mem);
        BitBlt(hdc, 0, 0, kWinW, kWinH, mem, 0, 0, SRCCOPY);
        SelectObject(mem, old);
        DeleteObject(bmp);
        DeleteDC(mem);
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_LBUTTONDOWN: {
        int x = LOWORD(lp);
        int y = HIWORD(lp);
        // Allow dragging by top bezel strip
        if (y < 42) {
            ReleaseCapture();
            SendMessageA(hwnd, WM_NCLBUTTONDOWN, HTCAPTION, 0);
            return 0;
        }
        handleClick(x, y);
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;
    }
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) { hide(); return 0; }
        if (wp == VK_RETURN) { handleExec(); InvalidateRect(hwnd, nullptr, FALSE); return 0; }
        if (wp == VK_BACK) {
            if (m_isMessage) { m_scratchpad.clear(); m_isMessage = false; m_msgLit = false; }
            else if (!m_scratchpad.empty()) m_scratchpad.pop_back();
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;
        }
        return 0;
    case WM_CHAR:
        if (wp >= 32 && wp < 127) {
            handleChar(static_cast<char>(wp));
            InvalidateRect(hwnd, nullptr, FALSE);
        }
        return 0;
    case WM_CLOSE:
        hide();
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wp, lp);
}

void McduWindow::handleChar(char ch) {
    if (m_isMessage) { m_scratchpad.clear(); m_isMessage = false; m_msgLit = false; }
    if (m_scratchpad.size() < 22) {
        m_scratchpad.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
    }
}

void McduWindow::handleExec() {
    if (!m_execLit) return;
    if (m_activePlan) *m_activePlan = m_modPlan;
    m_execLit = false;
    setMessage("ROUTE ACTIVATED");
    if (m_onActivated) m_onActivated(m_modPlan);
}

void McduWindow::handleLsk(int lskIdx) {
    const bool isLeft = (lskIdx < 6);
    const int row = isLeft ? lskIdx : (lskIdx - 6);
    const std::string sp = toUpperStr(m_scratchpad);

    if (m_page == Page::IDENT) {
        if (lskIdx == 5) { m_page = Page::MENU; m_subPage = 1; }
        else if (lskIdx == 11) { m_page = Page::POS_INIT; m_subPage = 1; }
        return;
    }
    if (m_page == Page::POS_INIT) {
        if (lskIdx == 11) { m_page = Page::RTE; m_subPage = 1; }
        else if (lskIdx == 5) { m_page = Page::IDENT; }
        return;
    }
    if (m_page == Page::MENU) {
        if (lskIdx == 0) { m_page = Page::IDENT; }
        else if (lskIdx == 1) { m_page = Page::RTE; }
        else if (lskIdx == 2) { m_page = Page::ATC; }
        else if (lskIdx == 11) { m_page = Page::APPROACH_REF; }
        return;
    }
    if (m_page == Page::RTE) {
        if (row == 0 && isLeft && !sp.empty() && !m_isMessage) {
            if (m_db) m_db->loadAirportFromAirac(sp);
            if (m_db && m_db->findAirport(sp)) {
                m_modPlan.originIcao = sp;
                if (!m_modPlan.destIcao.empty())
                    m_db->buildDirectPlan(m_modPlan, m_modPlan.originIcao, m_modPlan.destIcao, m_modPlan.cruiseAltFt);
                m_scratchpad.clear(); m_execLit = true;
            } else setMessage("NOT IN DATABASE");
        } else if (row == 0 && !isLeft && !sp.empty() && !m_isMessage) {
            if (m_db) m_db->loadAirportFromAirac(sp);
            if (m_db && m_db->findAirport(sp)) {
                m_modPlan.destIcao = sp;
                if (!m_modPlan.originIcao.empty())
                    m_db->buildDirectPlan(m_modPlan, m_modPlan.originIcao, m_modPlan.destIcao, m_modPlan.cruiseAltFt);
                m_scratchpad.clear(); m_execLit = true;
            } else setMessage("NOT IN DATABASE");
        } else if (row == 1 && !isLeft && !sp.empty() && !m_isMessage) {
            int alt = 0;
            if (sp.rfind("FL", 0) == 0) alt = std::atoi(sp.c_str() + 2) * 100;
            else alt = std::atoi(sp.c_str());
            if (alt >= 1000 && alt <= 45000) {
                m_modPlan.cruiseAltFt = alt;
                m_scratchpad.clear(); m_execLit = true;
            } else setMessage("INVALID ENTRY");
        } else if (row == 2 && !isLeft && !sp.empty() && !m_isMessage) {
            // Insert direct waypoint or airway into route
            if (m_db && m_db->insertWaypoint(m_modPlan, sp)) {
                m_scratchpad.clear(); m_execLit = true;
            } else setMessage("NOT IN DATABASE");
        } else if (row == 5 && isLeft) {
            m_page = Page::DEP_ARR; m_depArrMode = DepArrMode::INDEX; m_subPage = 1;
        } else if (row == 5 && !isLeft) {
            handleExec();
            m_page = Page::LEGS; m_subPage = 1;
        }
        return;
    }
    if (m_page == Page::DEP_ARR) {
        if (m_depArrMode == DepArrMode::INDEX) {
            if (lskIdx == 0 && !m_modPlan.originIcao.empty()) {
                if (m_db) m_db->loadAirportFromAirac(m_modPlan.originIcao);
                m_depArrMode = DepArrMode::DEP; m_subPage = 1;
            } else if (lskIdx == 7 && !m_modPlan.destIcao.empty()) {
                if (m_db) m_db->loadAirportFromAirac(m_modPlan.destIcao);
                m_depArrMode = DepArrMode::ARR; m_subPage = 1;
            } else if (lskIdx == 5) { m_page = Page::RTE; }
            return;
        }
        if (lskIdx == 5) { m_depArrMode = DepArrMode::INDEX; m_subPage = 1; return; }
        if (lskIdx == 11) { m_page = Page::RTE; return; }
        if (!m_db) return;
        const bool isDep = (m_depArrMode == DepArrMode::DEP);
        const std::string& icao = isDep ? m_modPlan.originIcao : m_modPlan.destIcao;
        if (isLeft && row < 5) {
            auto procs = m_db->getProcedures(icao, isDep ? ProcedureType::SID : ProcedureType::STAR);
            size_t idx = static_cast<size_t>((m_subPage - 1) * 5 + row);
            if (idx < procs.size()) {
                const std::string& selRwy = isDep ? m_modPlan.depRunway : m_modPlan.arrRunway;
                if (m_db->insertProcedure(m_modPlan, icao, procs[idx].type, procs[idx].name, selRwy)) {
                    if (isDep) m_modPlan.sidName = procs[idx].name;
                    else       m_modPlan.starName = procs[idx].name;
                    m_execLit = true;
                    setMessage(procs[idx].name + " SELECTED");
                } else {
                    setMessage("NO LEGS FOR " + procs[idx].name);
                }
            }
        } else if (!isLeft && row < 5) {
            const NavAirport* apt = m_db->findAirport(icao);
            if (apt && static_cast<size_t>(row) < apt->runways.size()) {
                if (isDep) m_modPlan.depRunway = apt->runways[static_cast<size_t>(row)].ident;
                else m_modPlan.arrRunway = apt->runways[static_cast<size_t>(row)].ident;
                m_execLit = true;
                setMessage("RWY " + apt->runways[static_cast<size_t>(row)].ident);
            }
        }
        return;
    }
    if (m_page == Page::LEGS) {
        if (row == 5 && isLeft) { m_page = Page::RTE; }
        else if (row == 5 && !isLeft) { m_page = Page::PROG; }
        else if (row < 5 && isLeft && !sp.empty() && !m_isMessage && m_db) {
            if (m_db->insertWaypoint(m_modPlan, sp)) {
                m_scratchpad.clear(); m_execLit = true;
            } else setMessage("NOT IN DATABASE");
        }
        return;
    }
    if (m_page == Page::APPROACH_REF || m_page == Page::PROG || m_page == Page::VNAV || m_page == Page::ATC) {
        if (lskIdx == 5) m_page = Page::IDENT;
        if (lskIdx == 11) m_page = Page::LEGS;
        return;
    }
}

void McduWindow::handleClick(int x, int y) {
    // Allow clicking directly on any left/right screen text row (acts as its LSK button)
    if (x >= 58 && x <= 362 && y >= 76 && y < 76 + 6 * 30) {
        const int row = (y - 76) / 30;
        const bool isRight = (x >= 210);
        handleLsk(isRight ? (6 + row) : row);
        return;
    }
    for (const auto& btn : getButtons()) {
        if (x >= btn.x && x <= btn.x + btn.w && y >= btn.y && y <= btn.y + btn.h) {
            switch (btn.kind) {
            case KeyKind::LSK_L: handleLsk(btn.idx); break;
            case KeyKind::LSK_R: handleLsk(6 + btn.idx); break;
            case KeyKind::INIT_REF:
                m_page = (m_page == Page::IDENT) ? Page::APPROACH_REF : Page::IDENT;
                m_subPage = 1; break;
            case KeyKind::RTE:      m_page = Page::RTE; m_subPage = 1; break;
            case KeyKind::DEP_ARR:  m_page = Page::DEP_ARR; m_depArrMode = DepArrMode::INDEX; m_subPage = 1; break;
            case KeyKind::ATC:      m_page = Page::ATC; break;
            case KeyKind::VNAV:     m_page = Page::VNAV; break;
            case KeyKind::LEGS:     m_page = Page::LEGS; m_subPage = 1; break;
            case KeyKind::PROG:     m_page = Page::PROG; break;
            case KeyKind::MENU:     m_page = Page::MENU; break;
            case KeyKind::EXEC:     handleExec(); break;
            case KeyKind::BRT:      m_brightness = (m_brightness > 0.8f) ? 0.65f : 1.0f; break;
            case KeyKind::PREV_PAGE: if (m_subPage > 1) --m_subPage; break;
            case KeyKind::NEXT_PAGE: ++m_subPage; break;
            case KeyKind::CHAR_KEY: handleChar(btn.ch); break;
            case KeyKind::PLUS_MINUS: handleChar('-'); break;
            case KeyKind::DEL:
                if (m_isMessage) { m_scratchpad.clear(); m_isMessage = false; m_msgLit = false; }
                else if (!m_scratchpad.empty()) m_scratchpad.pop_back();
                break;
            case KeyKind::CLR:
                m_scratchpad.clear(); m_isMessage = false; m_msgLit = false;
                break;
            case KeyKind::BTN_LNAV:
                m_lnavOn = !m_lnavOn;
                if (m_onLnav) m_onLnav(m_lnavOn);
                setMessage(m_lnavOn ? "LNAV ENGAGED" : "LNAV OFF");
                break;
            case KeyKind::BTN_VNAV:
                m_vnavOn = !m_vnavOn;
                if (m_onVnav) m_onVnav(m_vnavOn);
                setMessage(m_vnavOn ? "VNAV ENGAGED" : "VNAV OFF");
                break;
            default: break;
            }
            return;
        }
    }
}

void McduWindow::paint(HDC hdc) {
    using namespace Gdiplus;
    Graphics g(hdc);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintClearTypeGridFit);

    // Outer Boeing 737-800 NG grey bezel
    SolidBrush bezelBg(Color(255, 86, 94, 102));
    g.FillRectangle(&bezelBg, 0, 0, kWinW, kWinH);
    Pen edgeHi(Color(255, 130, 140, 148), 2.0f);
    Pen edgeDk(Color(255, 38, 42, 46), 2.0f);
    g.DrawRectangle(&edgeHi, 1, 1, kWinW - 2, kWinH - 2);
    g.DrawLine(&edgeDk, 0, 314, kWinW, 314);

    // Corner Phillips screws (photo detail)
    auto drawScrew = [&](float sx, float sy) {
        SolidBrush sb(Color(255, 118, 124, 130));
        Pen sp(Color(255, 34, 38, 42), 1.5f);
        g.FillEllipse(&sb, sx - 7.0f, sy - 7.0f, 14.0f, 14.0f);
        g.DrawEllipse(&sp, sx - 7.0f, sy - 7.0f, 14.0f, 14.0f);
        g.DrawLine(&sp, sx - 4.0f, sy, sx + 4.0f, sy);
        g.DrawLine(&sp, sx, sy - 4.0f, sx, sy + 4.0f);
    };
    drawScrew(18, 18); drawScrew(kWinW - 18, 18);
    drawScrew(18, kWinH - 18); drawScrew(kWinW - 18, kWinH - 18);
    drawScrew(18, 396); drawScrew(kWinW - 18, 396);

    // Title hint on top bezel
    FontFamily uiFam(L"Segoe UI");
    Font bezelFont(&uiFam, 9.0f, FontStyleBold, UnitPoint);
    SolidBrush bezelTxt(Color(255, 200, 208, 214));
    g.DrawString(L"B737-800 FMC / MCDU  (Ctrl+P)", -1, &bezelFont, PointF(126.0f, 10.0f), &bezelTxt);

    // Recessed CRT / LCD Display Hood & Screen
    SolidBrush hoodBg(Color(255, 42, 46, 52));
    g.FillRectangle(&hoodBg, 48, 38, 324, 260);
    SolidBrush scrBg(Color(255, 6, 9, 14));
    g.FillRectangle(&scrBg, 58, 48, 304, 240);
    Pen scrBevel(Color(255, 24, 28, 34), 2.0f);
    g.DrawRectangle(&scrBevel, 58, 48, 304, 240);

    // Screen fonts & brightness-scaled colors
    BYTE br = static_cast<BYTE>(255 * m_brightness);
    FontFamily mono(L"Consolas");
    Font titleF(&mono, 11.5f, FontStyleBold, UnitPoint);
    Font lblF(&mono, 7.8f, FontStyleRegular, UnitPoint);
    Font dataF(&mono, 10.5f, FontStyleBold, UnitPoint);
    SolidBrush white(Color(255, br, br, br));
    SolidBrush cyan(Color(255, static_cast<BYTE>(br * 0.45f), static_cast<BYTE>(br * 0.88f), br));
    SolidBrush green(Color(255, static_cast<BYTE>(br * 0.35f), br, static_cast<BYTE>(br * 0.45f)));
    SolidBrush magenta(Color(255, br, static_cast<BYTE>(br * 0.38f), br));
    SolidBrush amber(Color(255, br, static_cast<BYTE>(br * 0.72f), static_cast<BYTE>(br * 0.2f)));

    auto drawLine = [&](int row, const std::string& lLbl, const std::string& lVal,
                        const std::string& rLbl, const std::string& rVal,
                        Brush* lBrush = nullptr, Brush* rBrush = nullptr) {
        float y = 80.0f + static_cast<float>(row) * 30.0f;
        StringFormat lf;
        lf.SetAlignment(StringAlignmentNear);
        lf.SetLineAlignment(StringAlignmentCenter);
        StringFormat rf;
        rf.SetAlignment(StringAlignmentFar);
        rf.SetLineAlignment(StringAlignmentCenter);
        if (!lLbl.empty()) g.DrawString(toWide(lLbl).c_str(), -1, &lblF, PointF(66.0f, y - 10.0f), &cyan);
        if (!lVal.empty()) g.DrawString(toWide(lVal).c_str(), -1, &dataF, RectF(66.0f, y, 144.0f, 20.0f), &lf, lBrush ? lBrush : &white);
        if (!rLbl.empty()) g.DrawString(toWide(rLbl).c_str(), -1, &lblF, RectF(210.0f, y - 10.0f, 144.0f, 12.0f), &rf, &cyan);
        if (!rVal.empty()) g.DrawString(toWide(rVal).c_str(), -1, &dataF, RectF(210.0f, y, 144.0f, 20.0f), &rf, rBrush ? rBrush : &white);
    };

    StringFormat cf; cf.SetAlignment(StringAlignmentCenter);
    auto drawTitle = [&](const char* t) {
        g.DrawString(toWide(t).c_str(), -1, &titleF, RectF(58.0f, 50.0f, 304.0f, 20.0f), &cf, &white);
    };

    char buf[64];
    if (m_page == Page::IDENT) {
        drawTitle("IDENT            1/2");
        drawLine(0, "MODEL", "737-800W", "ENG RATING", "26K");
        const std::string cyc = (m_db && m_db->isAiracOpen()) ? ("AIRAC-" + m_db->airacCycle()) : "OPENFSX-BGL";
        drawLine(1, "NAV DATA", cyc, "ACTIVE", m_db && m_db->isAiracOpen() ? "PMDG S3DB" : "BUILTIN", &white, &green);
        drawLine(2, "OP PROGRAM", "3.00.0112-OFX", "", "");
        drawLine(3, "", "", "SUPP DATA", "BUILTIN+FSX");
        drawLine(5, "", "<INDEX", "", "POS INIT>");
    } else if (m_page == Page::POS_INIT) {
        drawTitle("POS INIT");
        drawLine(0, "REF AIRPORT", m_activeIcao, "", "");
        std::snprintf(buf, sizeof(buf), "%.4f %.4f", m_latDeg, m_lonDeg);
        drawLine(1, "GPS POS", buf, "", "");
        std::snprintf(buf, sizeof(buf), "%.0f FT", m_altFt);
        drawLine(2, "ALTITUDE", buf, "HDG", std::to_string(static_cast<int>(m_hdgDeg)) + " DEG");
        drawLine(5, "", "<INDEX", "", "ROUTE>");
    } else if (m_page == Page::RTE) {
        drawTitle("RTE 1");
        drawLine(0, "ORIGIN", m_modPlan.originIcao.empty() ? "----" : m_modPlan.originIcao,
                 "DEST", m_modPlan.destIcao.empty() ? "----" : m_modPlan.destIcao);
        std::snprintf(buf, sizeof(buf), "FL%03d", m_modPlan.cruiseAltFt / 100);
        drawLine(1, "RUNWAY", m_modPlan.depRunway.empty() ? "---" : m_modPlan.depRunway, "CRZ ALT", buf, &white, &green);
        drawLine(2, "SID", m_modPlan.sidName.empty() ? "NONE" : m_modPlan.sidName, "ADD WPT>", "[     ]");
        std::snprintf(buf, sizeof(buf), "%zu WPT", m_modPlan.activeRoute.size());
        drawLine(3, "ROUTE", buf, "ARR RWY", m_modPlan.arrRunway.empty() ? "---" : m_modPlan.arrRunway);
        drawLine(5, "", "<DEP ARR", "", "ACTIVATE>");
    } else if (m_page == Page::DEP_ARR) {
        if (m_depArrMode == DepArrMode::INDEX) {
            drawTitle("DEP/ARR INDEX");
            drawLine(0, "", "<DEP " + m_modPlan.originIcao, "", "");
            drawLine(1, "", "", "", m_modPlan.destIcao + " ARR>");
            drawLine(5, "", "<RTE", "", "");
        } else {
            const bool isDep = (m_depArrMode == DepArrMode::DEP);
            const std::string& icao = isDep ? m_modPlan.originIcao : m_modPlan.destIcao;
            drawTitle((icao + (isDep ? " DEPARTURES" : " ARRIVALS")).c_str());
            if (m_db) {
                auto procs = m_db->getProcedures(icao, isDep ? ProcedureType::SID : ProcedureType::STAR);
                const NavAirport* apt = m_db->findAirport(icao);
                const std::string selProc = isDep ? m_modPlan.sidName : m_modPlan.starName;
                const std::string selRwy  = isDep ? m_modPlan.depRunway : m_modPlan.arrRunway;
                for (int r = 0; r < 5; ++r) {
                    size_t pidx = static_cast<size_t>((m_subPage - 1) * 5 + r);
                    std::string lv = (pidx < procs.size()) ? procs[pidx].name : "";
                    std::string rv = (apt && static_cast<size_t>(r) < apt->runways.size()) ? apt->runways[static_cast<size_t>(r)].ident : "";
                    const bool pSel = (!lv.empty() && lv == selProc);
                    const bool rSel = (!rv.empty() && rv == selRwy);
                    drawLine(r, (r == 0 ? (isDep ? "SID" : "STAR") : ""), lv,
                             (r == 0 ? "RUNWAYS" : ""), rv,
                             pSel ? &green : &white, rSel ? &green : &white);
                }
            }
            drawLine(5, "", "<INDEX", "", "RTE>");
        }
    } else if (m_page == Page::LEGS) {
        drawTitle("ACT RTE LEGS");
        const size_t start = static_cast<size_t>((m_subPage - 1) * 5);
        for (int r = 0; r < 5; ++r) {
            size_t idx = start + static_cast<size_t>(r);
            if (idx < m_modPlan.activeRoute.size()) {
                const auto& leg = m_modPlan.activeRoute[idx];
                std::snprintf(buf, sizeof(buf), "%d/%d", leg.speedKts > 0 ? leg.speedKts : 250,
                              leg.altFt > 0 ? leg.altFt : m_modPlan.cruiseAltFt);
                drawLine(r, "", leg.ident, "", buf, (idx == 0 ? &magenta : &white), &green);
            }
        }
        drawLine(5, "", "<RTE", "", "PROG>");
    } else if (m_page == Page::APPROACH_REF) {
        drawTitle("APPROACH REF");
        const NavAirport* dapt = m_db ? m_db->findAirport(m_modPlan.destIcao) : nullptr;
        ApproachRef ref = computeApproachRef(m_grossWtLbs, dapt, m_modPlan.arrRunway);
        std::snprintf(buf, sizeof(buf), "%.1f", m_grossWtLbs / 1000.0);
        drawLine(0, "GROSS WT", buf, "FLAPS 15", std::to_string(ref.vref15) + "KT");
        drawLine(1, "DEST RWY", ref.rwyIdent.empty() ? "---" : ref.rwyIdent, "FLAPS 30", std::to_string(ref.vref30) + "KT");
        std::snprintf(buf, sizeof(buf), "%dFT %dM", ref.rwyLengthFt, ref.rwyLengthM);
        drawLine(2, "LENGTH", buf, "FLAPS 40", std::to_string(ref.vref40) + "KT");
        std::snprintf(buf, sizeof(buf), "%03d DEG", ref.rwyCourseMag);
        drawLine(3, "CRS MAG", buf, "ILS", ref.ilsFreqMhz > 0.0 ? "ACTIVE" : "NONE", &green, &white);
        drawLine(5, "", "<INDEX", "", "LEGS>");
    } else if (m_page == Page::VNAV || m_page == Page::PROG) {
        drawTitle(m_page == Page::VNAV ? "ACT VNAV" : "PROGRESS");
        std::snprintf(buf, sizeof(buf), "FL%03d", m_modPlan.cruiseAltFt / 100);
        drawLine(0, "CRZ ALT", buf, "ACTIVE LEG", m_modPlan.activeRoute.empty() ? "---" : m_modPlan.activeRoute.front().ident, &green, &magenta);
        std::snprintf(buf, sizeof(buf), "%.0f FT", m_altFt);
        drawLine(1, "ALTITUDE", buf, "IAS", std::to_string(static_cast<int>(m_iasKts)) + "KT");
        drawLine(2, "ORIGIN", m_modPlan.originIcao, "DEST", m_modPlan.destIcao);
        drawLine(5, "", "<INDEX", "", "LEGS>");
    } else if (m_page == Page::ATC) {
        drawTitle("ATC DATALINK");
        if (m_atc) {
            std::snprintf(buf, sizeof(buf), "%.3f MHz", m_atc->activeFreqMhz());
            drawLine(0, "ACTIVE FREQ", buf, "SQUAWK", std::to_string(m_atc->squawk()), &green, &white);
            drawLine(1, "DEP RWY", m_atc->activeRunway(), "ARR RWY", m_atc->destRunway());
            drawLine(2, "PRESS ~", "OPEN ATC MENU", "", "");
        }
        drawLine(5, "", "<INDEX", "", "LEGS>");
    } else {
        drawTitle("MENU");
        drawLine(0, "", "<IDENT", "", "");
        drawLine(1, "", "<RTE", "", "");
        drawLine(2, "", "<ATC", "", "");
        drawLine(5, "", "<INDEX", "", "APP REF>");
    }

    // Bottom scratchpad divider & text
    Pen divPen(Color(255, 65, 75, 86), 1.0f);
    g.DrawLine(&divPen, 64, 266, 356, 266);
    g.DrawString(toWide(m_scratchpad).c_str(), -1, &dataF, PointF(66.0f, 269.0f),
                 m_isMessage ? &amber : &white);

    // Keypad sunken plate
    SolidBrush plateBg(Color(255, 62, 68, 74));
    g.FillRectangle(&plateBg, 28, 322, 364, 328);

    // Render all physical buttons
    Font keyF(&uiFam, 8.2f, FontStyleBold, UnitPoint);
    Font keySmallF(&uiFam, 6.8f, FontStyleBold, UnitPoint);
    Font alphaF(&uiFam, 11.0f, FontStyleBold, UnitPoint);
    SolidBrush keyDark(Color(255, 34, 38, 42));
    SolidBrush keyTxt(Color(255, 224, 230, 236));
    Pen keyRim(Color(255, 110, 118, 126), 1.2f);
    Pen tactileRim(Color(255, 190, 196, 200), 1.6f);
    StringFormat midCf;
    midCf.SetAlignment(StringAlignmentCenter);
    midCf.SetLineAlignment(StringAlignmentCenter);

    for (const auto& btn : getButtons()) {
        RectF rf(static_cast<float>(btn.x), static_cast<float>(btn.y),
                 static_cast<float>(btn.w), static_cast<float>(btn.h));
        if (btn.kind == KeyKind::LSK_L || btn.kind == KeyKind::LSK_R) {
            g.FillRectangle(&keyDark, rf);
            g.DrawRectangle(&keyRim, rf);
            Pen bar(Color(255, 200, 206, 212), 2.0f);
            g.DrawLine(&bar, rf.X + 4, rf.Y + rf.Height * 0.5f, rf.X + rf.Width - 4, rf.Y + rf.Height * 0.5f);
            continue;
        }
        if (btn.isRound) {
            g.FillEllipse(&keyDark, rf);
            g.DrawEllipse(&keyRim, rf);
            g.DrawString(btn.label, -1, (btn.kind == KeyKind::BRT ? &keySmallF : &keyF), rf, &midCf, &keyTxt);
        } else {
            GraphicsPath p;
            addRoundRect(p, rf.X, rf.Y, rf.Width, rf.Height, 4.0f);
            g.FillPath(&keyDark, &p);
            const bool tactile = (btn.ch == 'E' || btn.ch == 'N' || btn.ch == 'S' || btn.ch == 'W');
            g.DrawPath(tactile ? &tactileRim : &keyRim, &p);
            if (btn.kind == KeyKind::EXEC) {
                SolidBrush execBar(m_execLit ? Color(255, 255, 255, 235) : Color(255, 58, 62, 66));
                g.FillRectangle(&execBar, rf.X + 8, rf.Y + 3, rf.Width - 16, 4.0f);
                RectF tf(rf.X, rf.Y + 6, rf.Width, rf.Height - 6);
                g.DrawString(L"EXEC", -1, &keyF, tf, &midCf, &keyTxt);
            } else if (btn.kind == KeyKind::BTN_LNAV || btn.kind == KeyKind::BTN_VNAV) {
                const bool lit = (btn.kind == KeyKind::BTN_LNAV) ? m_lnavOn : m_vnavOn;
                SolidBrush led(lit ? Color(255, 60, 255, 110) : Color(255, 36, 52, 40));
                g.FillRectangle(&led, rf.X + 26, rf.Y + 5, rf.Width - 52, 6.0f);
                if (lit) {
                    Pen glow(Color(200, 110, 255, 150), 2.0f);
                    g.DrawPath(&glow, &p);
                }
                RectF tf(rf.X, rf.Y + 12, rf.Width, rf.Height - 12);
                g.DrawString(btn.label, -1, &alphaF, tf, &midCf, lit ? &green : &keyTxt);
            } else if (btn.label2 && btn.label2[0]) {
                g.DrawString(btn.label, -1, &keySmallF, RectF(rf.X, rf.Y + 2, rf.Width, rf.Height * 0.5f), &midCf, &keyTxt);
                g.DrawString(btn.label2, -1, &keySmallF, RectF(rf.X, rf.Y + rf.Height * 0.45f, rf.Width, rf.Height * 0.5f), &midCf, &keyTxt);
            } else {
                const bool isAlpha = (btn.kind == KeyKind::CHAR_KEY && wcslen(btn.label) == 1);
                g.DrawString(btn.label, -1, isAlpha ? &alphaF : &keySmallF, rf, &midCf, &keyTxt);
            }
        }
    }

    // Side annunciator badges (photo 2: CALL / FAIL on left, MSG / OFST on right)
    SolidBrush msgBrush(m_msgLit ? Color(255, 255, 190, 40) : Color(255, 150, 156, 162));
    g.DrawString(L"MSG", -1, &keySmallF, PointF(2.0f, 520.0f), &msgBrush);
    g.DrawString(L"CALL", -1, &keySmallF, PointF(2.0f, 550.0f), &bezelTxt);
    g.DrawString(L"FAIL", -1, &keySmallF, PointF(390.0f, 520.0f), &bezelTxt);
    g.DrawString(L"OFST", -1, &keySmallF, PointF(390.0f, 550.0f), &bezelTxt);
}

} // namespace openfsx::nav
