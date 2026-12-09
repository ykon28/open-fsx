#include <windows.h>
#include "gauges.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Standard C++ gauge ImportTable bound at runtime via panels.dll Ordinal 93
extern "C" DECLSPEC_EXPORT GAUGESIMPORT ImportTable = {};

static ID32 g_lastEventId = 0;
static UINT32 g_lastEventVal = 0;
static int g_eventHits = 0;

static void __cdecl OnKeyEvent(ID32 event, UINT32 evdata, PVOID userdata) {
    int* multiplier = static_cast<int*>(userdata);
    g_lastEventId = event;
    g_lastEventVal = evdata * (multiplier ? *multiplier : 1);
    ++g_eventHits;
}

int main() {
    HMODULE hPanels = LoadLibraryA("panels.dll");
    assert(hPanels != nullptr);

    using PanelsInitFn   = void(__cdecl*)(void);
    using PanelsDeinitFn = void(__cdecl*)(void);
    using GetSdkTableFn  = PPANELS(__cdecl*)(void);

    auto pInit   = reinterpret_cast<PanelsInitFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(1))));
    auto pDeinit = reinterpret_cast<PanelsDeinitFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(2))));
    auto pGetSdk = reinterpret_cast<GetSdkTableFn>(reinterpret_cast<void*>(GetProcAddress(hPanels, MAKEINTRESOURCEA(93))));
    assert(pInit && pDeinit && pGetSdk);

    pInit();
    ImportTable.PANELSentry.fnptr = pGetSdk();
    assert(ImportTable.PANELSentry.fnptr != nullptr);
    assert(ImportTable.PANELSentry.fnptr->ModuleVersion == FS9LINK_VERSION);
    assert(is_master() == true);

    // 1. Named variables (L:vars) via gauges.h macros
    assert(check_named_variable("L:FSX_TEST_RPM") == -1);
    ID rpmId = register_named_variable("L:FSX_TEST_RPM");
    assert(rpmId >= 0);
    assert(check_named_variable("L:FSX_TEST_RPM") == rpmId);
    assert(strcmp(get_name_of_named_variable(rpmId), "L:FSX_TEST_RPM") == 0);

    set_named_variable_value(rpmId, 2450.5);
    assert(fabs(get_named_variable_value(rpmId) - 2450.5) < 1e-6);

    // 2. Panel window visibility
    assert(is_panel_window_visible_ident(100) == FALSE);
    assert(panel_window_open_ident(100) == TRUE);
    assert(is_panel_window_visible_ident(100) == TRUE);
    assert(panel_window_toggle(100) == FALSE);
    assert(is_panel_window_visible_ident(100) == FALSE);

    // 3. Key event handler registration & dispatch
    int mult = 2;
    register_key_event_handler(OnKeyEvent, &mult);
    trigger_key_event(0x10001, 21);
    assert(g_eventHits == 1 && g_lastEventId == 0x10001 && g_lastEventVal == 42);
    unregister_key_event_handler(OnKeyEvent, &mult);
    trigger_key_event(0x10001, 99);
    assert(g_eventHits == 1);

    // 4. Aircraft SimVar query
    ENUM airspeedVar = get_aircraft_var_enum("AIRSPEED INDICATED");
    ENUM knotsUnit   = get_units_enum("knots");
    assert(airspeedVar != 0 && knotsUnit != 0);
    assert(fabs(aircraft_varget(airspeedVar, knotsUnit, 0) - 120.0) < 1e-6);

    pDeinit();
    FreeLibrary(hPanels);
    printf("[PASS] panels.dll Ordinal 93 PANELS SDK & C++ gauge test\n");
    return 0;
}
