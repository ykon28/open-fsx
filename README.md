# Microsoft Flight Simulator X — Clean-Room Decompilation & 64-Bit / DX11 Modernization

Target analyzed: `Microsoft Flight Simulator X: Steam Edition` (`10.0.62615.0`, 32-bit `PE32`, `VC80` / `MFC80.DLL` / `MSVCR80.dll`).

---

## 1. What Has Been Achieved So Far

### A. Full-Suite Reverse Engineering (`Phases 1–7`)
- **Phase 1 — Dependency Graph & Inventory:** [phase1_dependency_graph.json](file:///c:/tmp/FSX/phase1_dependency_graph.json) (31 native PE32 modules + `Microsoft.FlightSimulator.SimConnect.dll` C++/CLI wrapper).
- **Phase 2 — Shared Types & Core Ordinals:** [fsx_shared_types.h](file:///c:/tmp/FSX/fsx_shared_types.h), [phase2_ordinal_map.md](file:///c:/tmp/FSX/phase2_ordinal_map.md) (`API.DLL`, `util.dll`, `main.dll`, `simprop.dll`).
- **Phase 3 — Core Engine, Scheduler & Host Bootstrap:** [phase3_core_scheduler.md](file:///c:/tmp/FSX/phase3_core_scheduler.md) (`simscheduler.dll` 9 exports, `CApplication::Init`, Steam DLC discovery, `DLL.xml` add-on loader).
- **Phase 4 — World & Window Subsystems:** [phase4_subsystems.md](file:///c:/tmp/FSX/phase4_subsystems.md) (`window.dll`, `facilities.dll`, `acontain.dll`).
- **Phase 5 — Modernization & ABI Shims:** [phase5_modernization.md](file:///c:/tmp/FSX/phase5_modernization.md).
- **Phase 6 — Rendering, Terrain, Flight Dynamics & Gauges:**
  - [phase6_rendering.md](file:///c:/tmp/FSX/phase6_rendering.md) — `g2d.dll` (`CGraphicsDevice` 20-slot D3D9/D3D10 vtable) & `g3d.dll` (material/render queues, volume shadows).
  - [phase6_terrain_sim1.md](file:///c:/tmp/FSX/phase6_terrain_sim1.md) — `terrain.dll` (LOD/elevation queries) & `sim1.dll` (`CSimCategoryId` + PE import map).
  - [phase6_panels_simprop.md](file:///c:/tmp/FSX/phase6_panels_simprop.md) — `panels.dll` (Ordinal `93` `PANELS` SDK table) & `simprop.dll` (`0xEBAC` `.spb` + AceXML parser).
- **Phase 7 — Remaining Modules:** [phase7_remaining_modules.md](file:///c:/tmp/FSX/phase7_remaining_modules.md) (`weather.dll`, `sound.dll`, `ui.dll`, `fsui.dll`, `multiplayer.dll`).

### B. Working Clean-Room CMake Build & Shims (`build-msvc32`, 32-bit MSVC `x86`)
- **Build System:** [CMakeLists.txt](file:///c:/tmp/FSX/CMakeLists.txt) (supports both 32-bit MSVC `x86` and 64-bit MinGW/MSVC, plus Prepar3D 1.4 SDK integration).
- **Host & Shims:**
  - `fsx_host_stub.exe` ([fsx_host_stub.cpp](file:///c:/tmp/FSX/fsx_host_stub.cpp)) — MFC-free Win32 host supporting GUI mode and `--headless-ticks=N` wired to `API.DLL` → `simscheduler.dll`.
  - `util.dll` ([util_shim.cpp](file:///c:/tmp/FSX/shims/util_shim.cpp), [util_shim.def](file:///c:/tmp/FSX/shims/util_shim.def)) — 48-bit fixed-point `LATLONALT` geodesy, `FSX_ParseGUID`, `FSX_QueryInterface`.
  - `API.dll` ([api_shim.cpp](file:///c:/tmp/FSX/shims/api_shim.cpp), [api_shim.def](file:///c:/tmp/FSX/shims/api_shim.def)) — refcounted LFH private heap, MBCS string helpers, `IApplication` 4-slot vtable driving `simscheduler.dll`.
  - `simscheduler.dll` ([simscheduler_shim.cpp](file:///c:/tmp/FSX/shims/simscheduler_shim.cpp), [simscheduler_shim.def](file:///c:/tmp/FSX/shims/simscheduler_shim.def)) — tick rate clamping (`maxRate=60`), callback dispatch, `SimScheduler_Step`.
  - `g2d.dll` ([g2d_shim.cpp](file:///c:/tmp/FSX/shims/g2d_shim.cpp), [g2d_shim.def](file:///c:/tmp/FSX/shims/g2d_shim.def)) — `CGraphicsDeviceD3D11` (`D3D11CreateDevice` with `WARP` fallback + `CreateDXGIFactory1`).
  - `simprop.dll` ([simprop_shim.cpp](file:///c:/tmp/FSX/shims/simprop_shim.cpp), [simprop_shim.def](file:///c:/tmp/FSX/shims/simprop_shim.def)) — parses both clean-room and production `SimPropCompiler.exe` `.spb` (`0xEBAC`, version `0x0300`) + XML property sets.
  - `panels.dll` ([panels_shim.cpp](file:///c:/tmp/FSX/shims/panels_shim.cpp), [panels_shim.def](file:///c:/tmp/FSX/shims/panels_shim.def)) — exports `PANELS` SDK table at Ordinal `93` (`gauges.h` L:vars, panel toggles, key events, SimVars).
- **Verified CTest Suite (`6/6` Passing in `1.03s`):**
  1. `util_geodesy_test` ([util_geodesy_test.cpp](file:///c:/tmp/FSX/util_geodesy_test.cpp))
  2. `shim_verification_test` ([shim_verification_test.cpp](file:///c:/tmp/FSX/tests/shim_verification_test.cpp))
  3. `g2d_simprop_test` ([g2d_simprop_test.cpp](file:///c:/tmp/FSX/tests/g2d_simprop_test.cpp), validated against [sample_simprop.spb](file:///c:/tmp/FSX/tests/fixtures/sample_simprop.spb))
  4. `headless_tick_loop_test` (`fsx_host_stub --headless-ticks=10`)
  5. `panels_gauge_test` ([panels_gauge_test.cpp](file:///c:/tmp/FSX/tests/panels_gauge_test.cpp))
  6. `simconnect_client_test` ([simconnect_client_test.cpp](file:///c:/tmp/FSX/tests/simconnect_client_test.cpp), linked against Prepar3D 1.4 SDK `SimConnect.lib`)

---

## 2. Updated Plan: 64-Bit FSX + DirectX 11 Graphics Engine

### Stage 1: 64-Bit (`x64`) Core Build & ABI Cleanup
1. **Remove 32-bit assumptions:**
   - Replace `__cdecl` / `__stdcall` / `__thiscall` ABI assumptions in [fsx_shared_types.h](file:///c:/tmp/FSX/fsx_shared_types.h) with a portable `FSX_API` macro (`x64` uses unified calling convention).
   - Ensure all vtable/handle types (`HWND`, `HINSTANCE`, `SIZE_T`, `uintptr_t`) use 64-bit-safe widths (already mostly done in shims; verify `build64` with MSVC `x64` and MinGW64).
2. **Decouple 32-bit-only SDK binaries:**
   - Prepar3D 1.4 `SimConnect.lib` is 32-bit (`_MSC_VER=1600`). For `x64`, implement a clean-room 64-bit `SimConnect` named-pipe/TCP client & server library matching `SimConnect.h`.
   - Keep `gauges.h` (`panels.dll`) compiling on `x64` for 64-bit C++ gauges (note: legacy 32-bit `.gau`/`.dll` add-ons require an optional out-of-process IPC bridge if needed).

### Stage 2: DirectX 11 Graphics Engine (`g2d.dll` + `g3d.dll`)
1. **Swapchain & Windowing (`g2d_shim.cpp` + `window.dll`):**
   - Extend `CGraphicsDeviceD3D11` with `IDXGISwapChain` creation bound to `HWND`, backbuffer `ID3D11RenderTargetView`, depth-stencil buffer (`DXGI_FORMAT_D24_UNORM_S8_UINT`), resize handling (`ResizeBuffers`), and `Present()`.
   - Wire `fsx_host_stub.cpp` GUI mode to create a real `FS98MAIN` Win32 window and run `CGraphicsDeviceD3D11::Present()` in the frame loop.
2. **2D & Gauge Surface Pipeline (`g2d.dll`):**
   - Implement `DAT_206d919c` (2D renderer) on D3D11 (textured quads / Direct2D-on-DXGI interop or D3D11 sprite batch) for gauges, HUDs, and UI overlays.
3. **3D Scene, Shaders & Terrain/Aircraft Rendering (`g3d.dll`):**
   - Replace `d3dx9_34.dll` math/effects with DirectXMath + HLSL Shader Model 4.0/5.0 (`D3DCompile`).
   - Implement `g3d.dll`'s 5 render-queue maps (`FUN_207a4fc0` / `DAT_20806e78`) as sorted D3D11 draw-call buckets (terrain, opaque models, transparent/particles, shadows, UI).

### Stage 3: World, Terrain & Flight Simulation (`terrain.dll`, `sim1.dll`, `weather.dll`, `sound.dll`)
1. **Terrain (`terrain.dll`):** Implement `.bgl` / `Dem4km` elevation & texture tile streaming feeding D3D11 vertex/index buffers and `Ordinal_10`/`Ordinal_11` surface height queries.
2. **Flight Dynamics (`sim1.dll`):** Implement `ISimObject` state integration driven by `simscheduler.dll::SimScheduler_Step(dt)`, feeding `panels.dll::aircraft_varget` and `g3d.dll` camera/aircraft transforms.
3. **Atmosphere & Audio (`weather.dll`, `sound.dll`):** Implement ISA + METAR weather state and XAudio2 / WASAPI replacement for DirectSound.

### Stage 4: End-to-End 64-Bit Vertical Slice
- Boot `fsx_host_stub.exe` (`x64`) → `API.dll` → `simscheduler.dll` + `g2d.dll` (D3D11 swapchain) + `g3d.dll` + `terrain.dll` + `sim1.dll` + `panels.dll`, rendering a flyable 64-bit D3D11 terrain + aircraft + gauge frame.
"# open-fsx" 
