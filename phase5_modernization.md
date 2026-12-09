# Phase 5: Reimplementation, Testing & 64-Bit Modernization Guide

## 1. Incremental Drop-In DLL Replacement

Because FSX is cleanly partitioned across 29+ DLLs, each subsystem can be replaced incrementally using **ordinal-compatible `.def` shims**:

* [shims/util_shim.def](file:///c:/tmp/FSX/shims/util_shim.def) — `util.dll` ordinal exports (`@1`, `@100`, `@109`, `@114`, `@116`, `@117`, `@210`)
* [shims/api_shim.def](file:///c:/tmp/FSX/shims/api_shim.def) — `API.DLL` core memory/string/host exports + `GetApplication`
* [shims/simscheduler_shim.def](file:///c:/tmp/FSX/shims/simscheduler_shim.def) — `simscheduler.dll` (`@1..@9`)

To replace a single function in `util.dll` while keeping all other 488 exports intact:
1. Rename the original `util.dll` to `util_orig.dll`.
2. Add forwarder lines in `util_shim.def` for unimplemented ordinals (e.g., `Ord_2 = util_orig.#2 @2 NONAME`).
3. Compile your C++ replacement functions with `util_shim.def` as `util.dll` (32-bit x86).

---

## 2. 64-Bit (`x86_64`) Porting Audit

Moving from 32-bit `PE32` (`VC80` / `MFC80`) to native 64-bit `x86_64` requires addressing these observed ABI boundaries:

1. **Host & MFC Removal:** Replace `fsx.exe` (`MFC80.DLL` + `steam_api.dll`) with [fsx_host_stub.cpp](file:///c:/tmp/FSX/fsx_host_stub.cpp) (plain Win32).
2. **48-Bit Fixed-Point Geodesy (`LATLONALT`):** Already uses 64-bit integers (`int64_t`), so `LATLONALT` and `XYZF64` are **64-bit clean** (`24` bytes on both x86 and x64).
3. **Vtable & Calling Convention Cleanup:**
   * All internal FSX C++ interfaces (`IApplication`, `CSimScheduler`, `ISimSystemObject`, `SimObject` in `acontain.dll`) use `__thiscall` / `__stdcall` on x86. On x64, `__thiscall` and `__stdcall` unify into the Microsoft x64 ABI.
   * Pointer-sized fields in `DLL.xml` add-on records (`{type, HMODULE, startProc, stopProc}` in `API.DLL!FUN_2018e3f0`) and `window.dll` `0x50`-byte window objects must be widened from `uint32_t` to `uintptr_t`.
4. **32-Bit Gauge / Add-on Ecosystem:** Existing `.gau` / `.dll` gauges and `DLL.xml` add-ons are 32-bit x86. A 64-bit port must either recompile add-ons from source or bridge them out-of-process via **SimConnect** (`\\.\pipe\Microsoft Flight Simulator\SimConnect` / IPv4 / IPv6).

---

## 3. Graphics Modernization (`D3D9` → `D3D11` / `D3D12` / `Vulkan`)

* **Swap Boundary:** `fsx.exe` only checks `D3DX9_34.DLL!D3DXCheckVersion(0x20, 0x22)`. All 3D rendering lives behind `g3d.dll` (`ISimSystemObject`, `IRunwayDisplay`, `D3DXMatrixMultiply`), `g2d.dll`, `panels.dll`, and `window.dll` (`GetActive3DWindow`).
* **Short-Term Preservation:** Wrap `d3d9.dll` with **DXVK** (D3D9 → Vulkan) for modern Windows/Linux/Wine compatibility without modifying FSX binaries.
* **Long-Term Reimplementation:** Replace `g3d.dll` + `g2d.dll` behind their `88` / `87` ordinal exports with a modern D3D11/D3D12/Vulkan backend.
