# Phase 3: Core Engine, Scheduler & Host Reconstruction

## 1. `SIMSCHEDULER.DLL` (`42,560` B, `9` Exports)

`simscheduler.dll` manages the simulation tick state, target/effective rates, delta time, and the `SimConnectFallback` task on `CSimScheduler` (`0x20be8380`).

| Ordinal | Address | Recovered Role |
| :---: | :--- | :--- |
| **1** | `0x20be1d50` | `SimScheduler_Init()` — registers `API.DLL` event `0x20` (`&LAB_20be1c80`) and `0x10` (`FUN_20be1cb0`) via `API.DLL::Ordinal_232` |
| **2** | `0x20be1d70` | `SimScheduler_Deinit()` — unregisters events `0x10`, `0x20` via `Ordinal_233`, walks `DAT_20be8358` list calling `vtable[1]()` |
| **3** | `0x20be1db0` | `SimScheduler_GetScheduler()` — returns `&DAT_20be8380` (`CSimScheduler*`) |
| **4** | `0x20be1dc0` | `SimScheduler_SetCallback(void* cb)` — sets `DAT_20be8368` |
| **5** | `0x20be1de0` | `CSimScheduler::SetSimObject(int* obj)` — calls `FUN_20be24c0` (manages `"SimConnectFallback"` task) and stores `DAT_20be8360` |
| **6** | `0x20be1e10` | `SimScheduler_GetDeltaTime()` — returns `float10 _DAT_20be8384` |
| **7** | `0x20be1e20` | `SimScheduler_GetEffectiveRate()` — returns `min(DAT_20be83a0, DAT_20be839c)` |
| **8** | `0x20be1e40` | `SimScheduler_SetTargetRate(int rate)` — sets `DAT_20be839c` |
| **9** | `0x20be1e60` | `SimScheduler_GetTargetRate()` — returns `DAT_20be839c` |

* **Event Handler `FUN_20be1cb0(event_id, param)`:** Dispatches `0x25` (`FUN_20be4ed0`), `0x26` (`FUN_20be5010`), and `0x171` (pause/step state toggling `DAT_20be83a4` and snapshotting `_DAT_20be8384` into `_DAT_20be83a8`).

---

## 2. `API.DLL` Bootstrap, Steam DLC & `DLL.xml` Loader

1. **`CApplication::Init` (`0x201bcfd0`, vtable `0x200e478c[0]`):**
   * Initializes `.cab` decompression (`_FDICreate`).
   * Calls `FUN_201b94c0()` — **Steam DLC Discovery** (`SteamApps()->GetDLCCount()` / `GetDLCDataByIndex()`), mounting installed DLC folders.
   * Calls `FUN_201e8bf0(FUN_201bd3a0)` — **Core Environment & Window Startup**:
     * Single-instance check via `FindWindowA("FS98MAIN", NULL)`.
     * Checks `[MAIN] ALLOW_REMOTE_SESSION` vs `GetSystemMetrics(SM_REMOTESESSION)`.
     * Validates >= 64 MiB physical RAM (`GlobalMemoryStatusEx`) and disk space.
     * Validates core paths: `terrain`, `scenery`, `Scenery\BASE\Scenery\Dem4km`, `lclookup`, `Seasons`, `worldlc`.
     * Starts 50 ms multimedia timer (`timeBeginPeriod(0x32)` + `timeSetEvent(0x32, 0x14, &LAB_201bf9a0, ...)`), activates window `DAT_202082e4`, and posts `0x46b`.
2. **`DLL.xml` Add-on Loader (`FUN_2018e3f0`):**
   * Reads `%APPDATA%\Microsoft\FSX\DLL.xml` via `SimPropertySet_ReadFile`.
   * Resolves `SimConnectStart`/`SimConnectStop` (for `SimConnect` type) or `DLLStart`/`DLLStop`, checks Authenticode trust & SimConnect SDK version (`10.0.60905.0`–`10.0.62615.0`), optionally binds `"Panels"` export to `panels.dll::Ordinal_93()`, and calls the start proc.

---

## 3. Clean-Room Host Stub

[fsx_host_stub.cpp](file:///c:/tmp/FSX/fsx_host_stub.cpp) reconstructs `fsx.exe` (`7,680` bytes of `.text`) without `MFC80.DLL`, preserving the `GetApplication()` → `IApplication::Init()` → `GetMainWnd()` ABI.
