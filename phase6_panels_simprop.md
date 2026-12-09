# Phase 6 (Final): `panels.dll` & `simprop.dll`

## 1. `panels.dll` — 2D/VC Panel System & C++ Gauge SDK Host
- **Image Base:** `0x20a50000` (`463,424` B on disk; `.text`: `397,312` B; `1,512` procedures; `660` strings; `93` ordinal-only exports; PDB `panels.pdb`).
- **Decompiled Exports:**
  - **Ordinal 1 (`0x20a58e60`) — `Panels_Init()`**: Sets vtable `0x20a56ca8`, loads localized resource string `0x9053` via `Ordinal_155`, and initializes panel/gauge arrays (`DAT_20ab8c74`, `DAT_20ab8c58`).
  - **Ordinal 2 (`0x20a59240`) — `Panels_Deinit()`**: Releases active panel resources (`DAT_20ab863c`, `FS9VIEW`).
  - **Ordinal 3 (`0x20a59520`) — `Panels_LoadAircraft(ISimObject* obj, bool)`**: Queries `obj->vtable[0xd8/4](7, ...)` and `(6, ...)` for `panel.cfg` / aircraft path, initializes gauges (`FUN_20a8f9a0`, `FUN_20a59650`), and registers `API.DLL` events `5`, `2`, `1`, `8` and `Ordinal_234(0x10, 0x70, 0)`.
  - **Ordinal 4 (`0x20a59a50`) — `Panels_UnloadAircraft()`**: Iterates `DAT_20ab8b50[0..DAT_20ab8c54-1]` unloading panels and unregistering event handlers.
  - **Ordinal 10 (`0x20a5a2e0`) & Ordinal 11 (`0x20a5a360`)**: Syncs panel visibility/flags across `DAT_20ab8b50` and calls `window.dll::Ordinal_26`.
  - **Ordinal 93 (`0x20a63720`) — `Panels_GetSDKTable()`**: Returns `&DAT_20a53678`, the Gauge SDK `PANELS` function table bound to C++ `.gau`/`.dll` add-ons by `API.DLL::FUN_2018e3f0` (`DLL.xml` loader).

---

## 2. `simprop.dll` — `.spb` Binary & AceXML Property Deserialization
- **Image Base:** `0x20bb0000` (`163,840` B on disk; `.text`: `146,432` B; `903` procedures; `572` strings; `136` named exports; PDB `simprop.pdb`).
- **Decompiled Exports:**
  - **Ordinal 15 (`0x20bbc5e0`) — `SimProp_ModuleInit(HMODULE)`**: Refcounted `CoInitialize(NULL)`, initializes symbol tables (`FUN_20bb62f0`), XML parser (`FUN_20bbc770`), and the `0x7c`-byte property schema registry (`DAT_20bd6a54`).
  - **Ordinal 52 (`0x20bbcfa0`) — `SimPropertySet_ReadFile(...)`**: Forces XML if `flags & 2`, otherwise checks file extension (`PathFindExtensionA`) and defaults extensionless paths to `.spb`.
  - **Ordinal 53 (`0x20bbcc00`) — `SimPropertySet_ReadStream(...)`**: Peeks the first 2 bytes of `IStream*`:
    - If `0xEBAC` (`-0x1454` signed 16-bit) and `(flags & 2) == 0`, dispatches to the binary `.spb` reader (`FUN_20bce7c0`).
    - Otherwise seeks back `-2` bytes and calls `SimPropertySet_ReadXMLStream`.
  - **Ordinals 54–55 (`0x20bbbc60`, `0x20bbbb60`) — `SimPropertySet_ReadXMLFile` / `ReadXMLStream`**: Wraps the AceXML / MSXML parser (`"AceXML Parser Error"`).
  - **Ordinal 8 (`0x20bbb330`) — `SimPropertySet_WriteFile(...)`**: Writes binary `.spb` (`FUN_20bce9c0`) when `flags & 0x200` is set, or XML via `SimPropertySet_WriteXMLStream` otherwise.
  - **Ordinal 117 (`0x20bba0c0`) — `SimProperty_ReadXml(...)`**: Looks up schema metadata in `DAT_20bd6a54` and deserializes individual typed properties.
