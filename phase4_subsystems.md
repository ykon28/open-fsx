# Phase 4: Subsystem Interface Recovery

## 1. Rendering & Windowing (`WINDOW.DLL` + `G3D.DLL`)

### `WINDOW.DLL` (`174,656` B, `52` exports, `879` procedures, PDB `window.pdb`)
| Ordinal | Address | Callers | Recovered Role |
| :---: | :--- | :---: | :--- |
| **1** | `0x20f23da0` | Host | `Window_Init()` — reads `"ViewCompression"`, registers `API.DLL` events `0x10`, `9`, `8`, registers command handlers (`20000`, `0x7531`), initializes camera/view manager (`FUN_20f3b5f0`, `FUN_20f2eae0`) |
| **23** | `0x20f26680` | **7** | `GetActive3DWindow()` — scans `DAT_20f45088` window list for `type == 3 && (flags & 0x1000)` |
| **24** | `0x20f243f0` | **9** | `CreateViewWindow(...)` — allocates `0x50`-byte `DAT_20f46164`, calls `Ordinal_325`, dispatches `vtable[4]` |
| **28** | `0x20f24510` | **4** | `AllocWindowObject(flags, params)` — allocates `0x50`-byte window object (vtable `0x20f2114c`) |
| **38** | `0x20f2c730` | **8** | `GetMainWindowObj()` — returns `DAT_20f4637c` |

### `G3D.DLL` (`933,952` B, `88` exports)
* **Direct3D 9 Boundary:** Imports `D3DXVec4CatmullRom`, `D3DXVec2CatmullRom`, `D3DXMatrixMultiply` from `d3dx9_34.dll`.
* **Named Interface Anchors:** `ISimSystemObject` (inherits `ISimEventHost`, `ISimUnknown`, `IVarGet`), `IRunwayDisplay`, `RUNWAY_TEMPLATE`, `SystemObjectCreationParams`.

---

## 2. World, Scenery & Facilities (`FACILITIES.DLL`)

### `FACILITIES.DLL` (`270,400` B, `42` exports, PDB `facilities.pdb`)
| Ordinal | Address | Callers | Recovered Role |
| :---: | :--- | :---: | :--- |
| **1** | `0x203206e0` | Host | `Facilities_Init()` — registers UI/callback bindings for `"COUNTRY"`, `"STATE"`, `"GTL_BUTTON"` (`70000`, `0x2711`) |
| **17** | `0x20309f90` | **5** | `Facility_LookupByICAO(key, ...)` — switches on facility type (`'A'` Airport `0x41`, `'N'` NDB `0x4e`, `'R'` Route/Runway `0x52`, `'V'` VOR `0x56`, `'W'` Waypoint `0x57`) and queries BGL index |
| **30** | `0x2030ce20` | **4** | `Facility_InvalidateOrUnregister(int id)` — walks `DAT_203281fc` facility cache |
| **31** | `0x20304750` | **4** | `Facility_FindNearest(const LATLONALT* pos, ...)` — spatial nearest-facility query |

---

## 3. SimObjects & Physics (`ACONTAIN.DLL` + `SIM1.DLL`)

### `ACONTAIN.DLL` (`184,896` B, `24` exports, `17` callers, PDB `acontain.pdb`)
| Ordinal | Address | Callers | Recovered Role |
| :---: | :--- | :---: | :--- |
| **1** | `0x20066e60` | Host | `AContain_Init()` — allocates SimObject pools, registers `API.DLL` event `0x10` (`FUN_20066db0`), reads `"User Objects"` (default `"Airplane, Helicopter"`) |
| **5** | `0x200698d0` | **7** | `SimObject_Create(...)` — delegates to `FUN_20069200` |
| **17** | `0x20069010` | **7** | `GetUserSimObjectPosition(void** out_pos)` — fetches user SimObject via `DAT_20088890->vtable[0x1b]()` and calls `vtable[5](out_pos)` |
| **18** | `0x20068fd0` | **11** | `GetUserSimObject()` — returns active user SimObject (`DAT_20088890->vtable[0x1b]()`, verified active via `vtable[10](1)`) |
| **19** | `0x20069070` | **6** | `GetSimObjectById(uint32 id)` — returns `DAT_20088890->vtable[0x1c](id)` |

### `SIM1.DLL` (`875,584` B, `25` exports)
* Exports named `CSimCategoryId` (`GetIndex`, `GetName`, `SetCategory`, `operator=`). Requires extended Ghidra timeout (`>3m`) for full C++ vtable decompilation.
