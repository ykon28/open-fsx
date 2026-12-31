// 64-bit Interactive 2D Boeing 737-800 NG CDU / MCDU Popup Gauge (GDI+)
// Styled after the real B737-800 NG FMC CDU and integrated with nav_core & atc_core.
#pragma once

#include <windows.h>
#include <functional>
#include <string>

#include "NavDatabase.hpp"
#include "../atc/ATCController.hpp"

namespace openfsx::nav {

class McduWindow {
public:
    using RouteActivatedCb = std::function<void(const FlightPlan& newPlan)>;
    using ModeToggleCb     = std::function<void(bool enabled)>;

    McduWindow() = default;
    ~McduWindow();

    // Non-copyable
    McduWindow(const McduWindow&) = delete;
    McduWindow& operator=(const McduWindow&) = delete;

    // Bind live simulator references
    void bind(NavDatabase* db, FlightPlan* plan, atc::ATCController* atc,
              RouteActivatedCb onActivated);

    // Optional LNAV / VNAV backlit button callbacks (for aircraft without physical MCP buttons)
    void setLnavVnavCallbacks(ModeToggleCb onLnav, ModeToggleCb onVnav);
    void setLnavVnavState(bool lnavOn, bool vnavOn);

    // Extended MCP-style callbacks (Option B+C: LVL CHG, SPD INTV, ALT INTV, BANK, N1 LIMIT)
    using ValueCb = std::function<void(double value)>;
    void setMcpExtensionCallbacks(ModeToggleCb onLvlChg, ModeToggleCb onSpdIntv,
                                  std::function<void()> onAltIntv,
                                  std::function<double()> onCycleBank,
                                  ValueCb onN1Limit);
    void setMcpExtensionState(bool lvlChgOn, bool spdIntvOn, double bankDeg, double n1LimitPct);

    // Toggle popup visibility (Ctrl+P)
    void toggle(HWND parentHwnd);
    void show(HWND parentHwnd);
    void hide();
    bool isVisible() const { return m_hwnd != nullptr && IsWindowVisible(m_hwnd); }

    // Update live telemetry displayed on PROG / VNAV / POS INIT / ATC pages
    void setTelemetry(double latDeg, double lonDeg, double altFt, double iasKts,
                      double hdgDeg, double grossWtLbs, const std::string& activeIcao);

    // Refresh screen if visible (call periodically from main loop)
    void refresh();

private:
    enum class Page {
        IDENT = 0,
        POS_INIT,
        RTE,
        DEP_ARR,
        LEGS,
        VNAV,
        PROG,
        APPROACH_REF,
        ATC,
        N1_LIMIT,
        MENU
    };

    enum class DepArrMode { INDEX, DEP, ARR };

    static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp);
    LRESULT handleMessage(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp);

    void paint(HDC hdc);
    void handleClick(int x, int y);
    void handleChar(char ch);
    void handleLsk(int lskIdx); // 0..5 left, 6..11 right
    void handleExec();
    void setMessage(const std::string& msg);
    void loadDraftFromActive();

    HWND                m_hwnd      = nullptr;
    NavDatabase*        m_db        = nullptr;
    FlightPlan*         m_activePlan = nullptr;
    atc::ATCController* m_atc       = nullptr;
    RouteActivatedCb    m_onActivated;

    // Visual & interaction state
    Page        m_page        = Page::IDENT;
    DepArrMode  m_depArrMode  = DepArrMode::INDEX;
    int         m_subPage     = 1;
    bool        m_execLit     = false;
    bool        m_msgLit      = false;
    bool        m_lnavOn      = false;
    bool        m_vnavOn      = false;
    bool        m_lvlChgOn    = false;
    bool        m_spdIntvOn   = false;
    double      m_bankLimit   = 25.0;
    double      m_n1LimitPct  = 90.0;
    ModeToggleCb m_onLnav;
    ModeToggleCb m_onVnav;
    ModeToggleCb m_onLvlChg;
    ModeToggleCb m_onSpdIntv;
    std::function<void()>   m_onAltIntv;
    std::function<double()> m_onCycleBank;
    ValueCb                 m_onN1Limit;
    float       m_brightness  = 1.0f;
    std::string m_scratchpad;
    bool        m_isMessage   = false;
    FlightPlan  m_modPlan;

    // Live telemetry
    double      m_latDeg      = 37.9364;
    double      m_lonDeg      = 23.9445;
    double      m_altFt       = 308.0;
    double      m_iasKts      = 0.0;
    double      m_hdgDeg      = 34.0;
    double      m_grossWtLbs  = 135000.0;
    std::string m_activeIcao  = "LGAV";

    // GDI+ startup token
    ULONG_PTR   m_gdiplusToken = 0;
    bool        m_gdiplusInit  = false;
    bool        m_classReg     = false;
};

} // namespace openfsx::nav
