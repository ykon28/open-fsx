// Clean-room implementation of panels.dll exporting the gauges.h PANELS SDK table at Ordinal 93
#include <windows.h>
#include "gauges.h"
#include <stdint.h>
#include <string.h>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

struct NamedVarEntry {
    std::string name;
    FLOAT64 value = 0.0;
};

std::vector<NamedVarEntry> g_namedVars;
std::map<std::string, ID> g_namedVarIndex;
std::set<UINT32> g_visiblePanels;
std::map<std::string, IPanelCCallback*> g_cCallbacks;
std::map<std::string, FLAGS32> g_gaugeFlags;
std::vector<std::pair<GAUGE_KEY_EVENT_HANDLER, PVOID>> g_keyHandlers;
bool g_panelsInitialized = false;
double g_liveAirspeedKts = 120.0;
double g_liveAltitudeFt  = 3500.0;

void FSAPI shim_nop(void) {}

BOOL FSAPI shim_is_panel_window_visible_ident(UINT32 panel_id) {
    return g_visiblePanels.count(panel_id) ? TRUE : FALSE;
}

BOOL FSAPI shim_panel_window_open_ident(UINT32 panel_id) {
    g_visiblePanels.insert(panel_id);
    return TRUE;
}

BOOL FSAPI shim_panel_window_close_ident(UINT32 panel_id) {
    g_visiblePanels.erase(panel_id);
    return TRUE;
}

BOOL FSAPI shim_panel_window_toggle(UINT32 panel_id) {
    if (g_visiblePanels.count(panel_id)) {
        g_visiblePanels.erase(panel_id);
        return FALSE;
    }
    g_visiblePanels.insert(panel_id);
    return TRUE;
}

ERR FSAPI shim_trigger_key_event(ID32 event_id, UINT32 value) {
    for (const auto& h : g_keyHandlers) {
        if (h.first) {
            h.first(event_id, value, h.second);
        }
    }
    return 0;
}

void FSAPI shim_send_key_event(ID32 event_id, UINT32 value) {
    shim_trigger_key_event(event_id, value);
}

void FSAPI shim_register_key_event_handler(GAUGE_KEY_EVENT_HANDLER handler, PVOID userdata) {
    if (!handler) return;
    g_keyHandlers.emplace_back(handler, userdata);
}

void FSAPI shim_unregister_key_event_handler(GAUGE_KEY_EVENT_HANDLER handler, PVOID userdata) {
    for (auto it = g_keyHandlers.begin(); it != g_keyHandlers.end();) {
        if (it->first == handler && it->second == userdata) {
            it = g_keyHandlers.erase(it);
        } else {
            ++it;
        }
    }
}

ID FSAPI shim_check_named_variable(PCSTRINGZ name) {
    if (!name) return -1;
    auto it = g_namedVarIndex.find(name);
    return (it != g_namedVarIndex.end()) ? it->second : -1;
}

ID FSAPI shim_register_named_variable(PCSTRINGZ name) {
    if (!name) return -1;
    auto it = g_namedVarIndex.find(name);
    if (it != g_namedVarIndex.end()) return it->second;
    ID id = static_cast<ID>(g_namedVars.size());
    g_namedVars.push_back(NamedVarEntry{name, 0.0});
    g_namedVarIndex[name] = id;
    return id;
}

FLOAT64 FSAPI shim_get_named_variable_value(ID id) {
    if (id < 0 || static_cast<size_t>(id) >= g_namedVars.size()) return 0.0;
    return g_namedVars[static_cast<size_t>(id)].value;
}

FLOAT64 FSAPI shim_get_named_variable_typed_value(ID id, ENUM units) {
    (void)units;
    return shim_get_named_variable_value(id);
}

void FSAPI shim_set_named_variable_value(ID id, FLOAT64 value) {
    if (id < 0 || static_cast<size_t>(id) >= g_namedVars.size()) return;
    g_namedVars[static_cast<size_t>(id)].value = value;
}

void FSAPI shim_set_named_variable_typed_value(ID id, FLOAT64 value, ENUM units) {
    (void)units;
    shim_set_named_variable_value(id, value);
}

PCSTRINGZ FSAPI shim_get_name_of_named_variable(ID id) {
    if (id < 0 || static_cast<size_t>(id) >= g_namedVars.size()) return nullptr;
    return g_namedVars[static_cast<size_t>(id)].name.c_str();
}

void FSAPI shim_unregister_all_named_vars(void) {
    g_namedVars.clear();
    g_namedVarIndex.clear();
}

void FSAPI shim_set_gauge_flags(PCSTRINGZ name, FLAGS32 newflags) {
    if (name) g_gaugeFlags[name] = newflags;
}

FLAGS32 FSAPI shim_get_gauge_flags(PCSTRINGZ name) {
    if (!name) return 0;
    auto it = g_gaugeFlags.find(name);
    return (it != g_gaugeFlags.end()) ? it->second : 0;
}

ENUM FSAPI shim_get_units_enum(PCSTRINGZ unitname) {
    if (!unitname) return 0;
    if (_stricmp(unitname, "knots") == 0) return 1;
    if (_stricmp(unitname, "feet") == 0) return 2;
    if (_stricmp(unitname, "rpm") == 0) return 3;
    return 0;
}

ENUM FSAPI shim_get_aircraft_var_enum(PCSTRINGZ simvar) {
    if (!simvar) return 0;
    if (_stricmp(simvar, "AIRSPEED INDICATED") == 0) return 1;
    if (_stricmp(simvar, "INDICATED ALTITUDE") == 0) return 2;
    return 0;
}

FLOAT64 FSAPI shim_aircraft_varget(ENUM simvar, ENUM units, SINT32 index) {
    (void)units; (void)index;
    if (simvar == 1) return g_liveAirspeedKts;
    if (simvar == 2) return g_liveAltitudeFt;
    return 0.0;
}

BOOL FSAPI shim_panel_register_c_callback(PCSTRINGZ name, IPanelCCallback* pcallback) {
    if (!name) return FALSE;
    g_cCallbacks[name] = pcallback;
    return TRUE;
}

IPanelCCallback* FSAPI shim_panel_get_registered_c_callback(PCSTRINGZ name) {
    if (!name) return nullptr;
    auto it = g_cCallbacks.find(name);
    return (it != g_cCallbacks.end()) ? it->second : nullptr;
}

bool FSAPI shim_is_master(void) {
    return true;
}

PANELS g_panelsTable = {
    0,                                      // ModuleID
    shim_nop,                               // ModuleInit
    shim_nop,                               // ModuleDeinit
    0,                                      // ModuleFlags
    0,                                      // ModulePriority
    FS9LINK_VERSION,                        // ModuleVersion
    nullptr, nullptr, nullptr, nullptr, nullptr, // reserved1..5
    shim_is_panel_window_visible_ident,     // is_panel_window_visible_ident
    nullptr,                                // tooltip_units_getset
    nullptr, nullptr, nullptr, nullptr, nullptr, // reserved7..11
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, // reserved12..17
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, // element_list_*
    nullptr, nullptr, nullptr,              // mouse_list_*
    shim_panel_window_toggle,               // panel_window_toggle
    shim_trigger_key_event,                 // trigger_key_event
    nullptr, nullptr, nullptr, nullptr, nullptr, // var_by_name / module_var
    shim_unregister_all_named_vars,         // unregister_all_named_vars
    nullptr, nullptr,                       // reserved18..19
    shim_panel_window_close_ident,          // panel_window_close_ident
    shim_panel_window_open_ident,           // panel_window_open_ident
    nullptr, nullptr,                       // toggle_hud_*
    nullptr, nullptr,                       // radio_stack_*
    shim_check_named_variable,              // check_named_variable
    shim_register_named_variable,           // register_named_variable
    shim_get_named_variable_value,          // get_named_variable_value
    shim_get_named_variable_typed_value,    // get_named_variable_typed_value
    shim_set_named_variable_value,          // set_named_variable_value
    shim_set_named_variable_typed_value,    // set_named_variable_typed_value
    nullptr, nullptr,                       // reserved26..27
    shim_get_name_of_named_variable,        // get_name_of_named_variable
    nullptr,                                // reserved29
    nullptr,                                // panel_resource_string_get
    nullptr,                                // panel_window_toggle_menu_id
    nullptr, nullptr,                       // reserved30..31
    nullptr,                                // element_use_color
    shim_set_gauge_flags,                   // set_gauge_flags
    shim_get_gauge_flags,                   // get_gauge_flags
    nullptr,                                // gauge_calculator_code_precompile
    nullptr,                                // execute_calculator_code
    nullptr,                                // format_calculator_string
    nullptr, nullptr,                       // reserved32..33
    shim_get_units_enum,                    // get_units_enum
    shim_get_aircraft_var_enum,             // get_aircraft_var_enum
    shim_aircraft_varget,                   // aircraft_varget
    shim_panel_register_c_callback,         // panel_register_c_callback
    shim_panel_get_registered_c_callback,   // panel_get_registered_c_callback
    nullptr,                                // panel_get_aircraft_c_callback
    shim_send_key_event,                    // send_key_event
    shim_register_key_event_handler,        // register_key_event_handler
    shim_unregister_key_event_handler,      // unregister_key_event_handler
    nullptr, nullptr,                       // reserved34..35
    nullptr,                                // process_shared_event_out
    shim_is_master                          // is_master
};

} // namespace

extern "C" {

void __cdecl Panels_Init(void) {
    g_panelsInitialized = true;
}

void __cdecl Panels_Deinit(void) {
    g_panelsInitialized = false;
    g_visiblePanels.clear();
    g_cCallbacks.clear();
    g_gaugeFlags.clear();
    g_keyHandlers.clear();
    shim_unregister_all_named_vars();
}

void __cdecl Panels_LoadAircraft(void* simObject, uint8_t flag) {
    (void)simObject; (void)flag;
}

void __cdecl Panels_UnloadAircraft(void) {
    g_visiblePanels.clear();
}

PPANELS __cdecl Panels_GetSDKTable(void) {
    return &g_panelsTable;
}

void __cdecl Panels_SyncTelemetry(double altMeters, double iasKts, double headingDeg,
                                  double pitchDeg, double bankDeg, double vsiFpm) {
    g_liveAirspeedKts = iasKts;
    g_liveAltitudeFt  = altMeters * 3.28084;
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_ALT_MSL"), altMeters);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_IAS_KTS"), iasKts);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_HDG_DEG"), headingDeg);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_PITCH_DEG"), pitchDeg);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_BANK_DEG"), bankDeg);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_VSI_FPM"), vsiFpm);
}

void __cdecl Panels_SyncCockpitState(double rpm, double throttle, double flaps,
                                     int brakesOn, int masterBat, int avionicsOn,
                                     int panelLightsOn, double kollsmanHpa,
                                     double headingBugDeg, int com1Khz, int nav1Khz) {
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_RPM"), rpm);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_THROTTLE"), throttle);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_FLAPS"), flaps);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_BRAKES"), brakesOn ? 1.0 : 0.0);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_MASTER_BAT"), masterBat ? 1.0 : 0.0);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_AVIONICS"), avionicsOn ? 1.0 : 0.0);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_PANEL_LIGHTS"), panelLightsOn ? 1.0 : 0.0);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_KOLLSMAN_HPA"), kollsmanHpa);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_HDG_BUG"), headingBugDeg);
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_COM1_KHZ"), static_cast<double>(com1Khz));
    shim_set_named_variable_value(shim_register_named_variable("L:FSX_NAV1_KHZ"), static_cast<double>(nav1Khz));
}

} // extern "C"
