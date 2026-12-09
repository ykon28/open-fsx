# Phase 2: Shared Header & Ordinal Interface Map

## 1. `API.DLL` Core Services (`1,341,504` B)

| Ordinal | Address | Callers | Recovered Signature / Behavior |
| :---: | :--- | :---: | :--- |
| **1** | `0x201ceea0` | 1+ | `IsSteamCoExistence()` — reads `HKCU\SOFTWARE\Microsoft\Microsoft Games\Flight Simulator - Steam Edition\Co-Existence` |
| **2** | `0x201cc400` | 1+ | `API_SetHostCallbacks(const HostCallbacks* cb)` — registers 4 global host pointers |
| **104** | `0x201d6060` | **28** | `MemInit()` — creates 8 MiB private heap (`HeapCreate(0, 0x800000, 0)`), enables LFH (`HeapCompatibilityInformation = 2`) on private/process/CRT heaps, increments refcount |
| **105** | `0x201d60f0` | **28** | `MemShutdown()` — decrements heap refcount and calls `HeapDestroy` at 0 |
| **107** | `0x201d5b90` | **28** | `MemAlloc(int flags, SIZE_T size, void** out_ptr, int zero_init)` — allocates from private heap; retries once, fatal exit if `flags != 4` |
| **109** | `0x201d5d20` | **28** | `MemFree(void** ptr)` — `HeapFree` + zeroes `*ptr` |
| **111** | `0x201d5d80` | **25** | `MemMove(void* dst, const void* src, size_t size)` |
| **158** | `0x201d7d80` | **25** | `StrNCopyMBCS(LPSTR dst, const char* src, int max_bytes)` — MBCS-aware bounded string copy (`_ismbblead` / `lstrcpynA`) |
| **160** | `0x201d7f40` | 10+ | `SafeStrLen(const char* s)` — null-safe `strlen` |
| **163** | `0x201d7fd0` | 10+ | `StrICmpMBCS(const uchar* a, const uchar* b)` — `_mbsicmp` wrapper |
| **232** | `0x20187980` | 10+ | `Event_Dispatch(int id, ...)` — dispatches into `DAT_20208d80` event table |
| **280** | `0x2018cf60` | Host | `GetApplication()` — named export, returns `CApplication*` singleton (vtable `0x200e478c`, `Init` at `0x201bcfd0`) |

## 2. `UTIL.DLL` Geodesic, Math & COM Helpers (`243,776` B, `495` exports)

| Ordinal | Address | Callers | Recovered Signature / Behavior |
| :---: | :--- | :---: | :--- |
| **1** | `0x20e4fa90` | 10+ | `FSQueryInterface(IUnknown* obj, const IID* expected, const IID* actual, void** out)` |
| **100** | `0x20e56ab0` | **13** | `FSShowFormattedAlert(...)` — formats alert, calls `FSShowAlert`, frees via `API.DLL::Ordinal_109` |
| **109** | `0x20e5bb90` | **14** | `LatLonAlt_ToMetersOffset(const LATLONALT* a, const LATLONALT* b, XYZF64* out)` — 48-bit fixed-point geodesic delta |
| **114** | `0x20e5c8d0` | **14** | `MetersToLatLonAlt(const XYZF64* meters, LATLONALT* out_lla)` |
| **116** | `0x20e5ca00` | **11** | `LatLonAlt_ToDegrees(const LATLONALT* lla, double* out_deg)` |
| **117** | `0x20e5bc70` | **11** | `LatLonAlt_AddMetersOffset(const XYZF64* offset_m, const LATLONALT* base, LATLONALT* out)` |
| **210** | `0x20e52ac0` | **12** | `ParseGUID(const char* str, UUID* out_guid)` |

## 3. `MAIN.DLL` Simulation Loop & Time (`844,864` B, `65` exports)

| Ordinal | Address | Callers | Recovered Signature / Behavior |
| :---: | :--- | :---: | :--- |
| **19** | `0x209afff0` | **11** | `IsSimulationActive()` — returns `DAT_209c2114 < 0xb` |
| **52** | `0x209a3d80` | **14** | `GetSimTimeStruct()` — returns `&PTR_PTR_209bfae0` |
| **60** | `0x209a5080` | **9** | `GetSimTimeVar(int var_id, int unit_id, double* out_val)` — reads time/season/sim-rate fields (`1..0x12`) and converts units via `util.dll::Ordinal_201` |
| **61** | `0x209a5060` | **10** | `GetSimTickState()` — returns `DAT_209c1df4` |

## 4. `SIMPROP.DLL` Named Property Interface (`179,264` B, `136` named exports)
All 136 exports are named (`SimProp_ModuleInit`, `module_init_SIMPROP`, `SimPropertySet_CreateInstance`, `SimPropertySet_ReadFile`, `SimPropertySet_WriteXMLFile`, `SimPropertySet_GetBool/Long/ULong/Double/Float2/Float4/Text/GUID/Enum/FileTime`, `SimPropertyID_*`).

## 5. `SIM1.DLL` & `G3D.DLL` Status
* **`g3d.dll`** (`88` exports): Named C++ interface anchors recovered (`ISimSystemObject` inheriting `ISimEventHost`, `ISimUnknown`, `IVarGet`; `IRunwayDisplay`; `RUNWAY_TEMPLATE`; `SystemObjectCreationParams`).
* **`sim1.dll`** (`25` exports): Named C++ `CSimCategoryId` recovered (`GetIndex`, `GetName`, `SetCategory`, `operator=`). Note: `sim1.dll` Ghidra cold analysis exceeded the 3-minute MCP tool deadline; for Phase 3/4 deep decompilation of `sim1.dll`, `g3d.dll`, and `terrain.dll`, increase the client `tool_timeout_sec` or use `ghidra.startup_timeout_ms` / cached Ghidra projects.
