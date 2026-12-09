# Phase 6 (Continued): `terrain.dll` & `sim1.dll`

## 1. `terrain.dll` — Terrain Mesh, LOD & Surface Queries
- **Image Base:** `0x20c50000` (`881,728` B on disk; `.text`: `822,272` B; `4,581` procedures; `305` strings; `25` ordinal-only exports; PDB `terrain.pdb`).
- **Decompiled Exports:**
  - **Ordinal 1 (`0x20c59e60`) — `Terrain_Init()`**: Sets `_DAT_20d1a5b8 = 0xd` (13 LOD levels) and constructs the primary terrain manager `DAT_20d1c220` via `FUN_20c59f10()`.
  - **Ordinal 2 (`0x20c59e80`) — `Terrain_Deinit()`**: Destroys `DAT_20d1e678` and `DAT_20d1c220` (`FUN_20c5c410` + `API.DLL::Ordinal_109`), releases COM interface `DAT_20d1def0`, and walks cleanup list `DAT_20d1c214`.
  - **Ordinal 10 (`0x20c5a1c0`) & Ordinal 11 (`0x20c5a230`)**: Surface/elevation query entry points accepting `(double lat, double lon, ...)`, converting coordinates via `FUN_20c5a110` into a `0x44`-byte query struct and dispatching to `DAT_20d1c220->vtable[0x2c/4]` and `vtable[0x30/4]`.
  - **Ordinal 20 (`0x20c877d0`)**: Unrolled 4×3-float (`12`-byte stride) vertex/mesh transform/copy loop.
  - **Ordinal 21 (`0x20c88ed0`)**: Zero-initializes output counts and delegates to `FUN_20c88f10`.
  - **Ordinal 22 (`0x20ca25a0`)**: Singleton factory for `DAT_20d1def0` (`100`-byte COM object via `API.DLL::Ordinal_107`, vtable `0x20c5407c`).
  - **Ordinal 25 (`0x20c8a4c0`)**: Wrapper forwarding `(float, float, float)` to `FUN_20c887e0`.

---

## 2. `sim1.dll` — Flight Dynamics & Simulation Objects
- **Binary:** `875,584` B (`PE32` x86; `25` exports; `imphash` inspected via `inspect_pe_imports`).
- **Note on Decompilation:** Ghidra auto-analysis on `sim1.dll` timed out at the 3-minute MCP limit (and `rizin` is not installed locally), so `sim1.dll` was analyzed via its PE export and import directories rather than full Ghidra pseudocode.
- **Exports (`25` total):**
  - Named `CSimCategoryId` methods:
    - Ordinal 6 (`0x20aeb130`): `CSimCategoryId::operator=`
    - Ordinal 23 (`0x20aefda0`): `CSimCategoryId::GetIndex`
    - Ordinal 24 (`0x20aefdb0`): `CSimCategoryId::GetName`
    - Ordinal 25 (`0x20aefd20`): `CSimCategoryId::SetCategory`
  - Plus `21` ordinal-only exports (`1..5, 7..22`).
- **PE Import Profile (`inspect_pe_imports`):**
  - Core runtime: `api.dll` (`59` imports), `util.dll` (`38`), `simscheduler.dll` (`4`), `main.dll` (`3`), `KERNEL32.dll` (`31`), `MSVCR80.dll` (`48`), `MSVCP80.dll` (`6`).
  - Simulation & world subsystems: `visualfx.dll` (`11`), `ablscpt.dll` (`10`), `acontain.dll` (`7`), `flight.dll` (`7`), `g3d.dll` (`7`), `window.dll` (`4`), `fe.dll` (`3`), `controls.dll` (`2`), `facilities.dll` (`2`), `panels.dll` (`2`), `multiplayer.dll` (`2`), `ai_player.dll` (`1`), `weather.dll` (`1`).
