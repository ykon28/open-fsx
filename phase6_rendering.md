# Phase 6: Rendering Pipeline (`g3d.dll` & `g2d.dll`)

## 1. `g2d.dll` — Graphics Device Abstraction, D3D9 / D3D10 Backend & 2D Engine
- **Image Base:** `0x20640000` (`669,248` B on disk; `.text`: `614,912` B; `3,115` procedures; `1,278` strings; `87` ordinal-only exports; PDB `g2d.pdb`).
- **Key Exports:**
  - **Ordinal 1 (`0x206873a0`) — `G2D_Init()`**:
    - Reads `[GRAPHICS]` settings from `fsx.cfg` via `API.DLL::Ordinal_40`:
      - `ALLOW_SHADER_30`, `ALLOW_SHADER_20`, `D3D10`
      - `MultiSamplesPerPixel`, `MultiSampleQuality`
      - `DPUPBUFFERSIZE` (shifted `<< 0x14` MiB, capped at `0x4000000` = 64 MiB)
    - **Backend Selection:** Probes D3D10 capability (`FUN_2067be10()`); if enabled (`DAT_206dabc4 != 0`), initializes `DAT_206d9198` via `FUN_20687660()`. Otherwise tears down and falls back to D3D9 (`FUN_206722e0()` → `FUN_206876e0()`).
  - **Ordinal 2 (`0x20687590`) — `G2D_Deinit()`**: Releases COM/graphics interfaces (`vtable[2]` / `Release`) and tears down `DAT_206e00a8`, `DAT_206dabc0`, `DAT_206dabbc`, `DAT_206db35c`, `DAT_206dabcc`, and linked cleanup list `DAT_206d91a0`.
  - **Ordinal 3 (`0x20687390`) — `G2D_IsD3D10Active()`**: Returns `DAT_206dabc8`.
  - **Ordinal 4 (`0x20680610`) — `G2D_GetGraphicsDevice()`**: Returns `DAT_206d9198` (the active D3D9/D3D10 device wrapper).
  - **Ordinal 6 (`0x206a56c0`)**: Allocates `0x23524`-byte 2D surface/canvas object (`FUN_20694460`) and invokes `vtable[0x1dc/4]()`.
  - **Ordinals 8, 12, 13 (`0x20658920`, `0x2066a430`, `0x20675b70`)**: Initialize and dispatch to `DAT_206d919c` (2D renderer/sprite interface; registers `API.DLL` event `0x16`).

### 1.1 `CGraphicsDevice` Vtable Layout (`DAT_206d9198`)
Both backends inherit from a shared `CGraphicsDevice` base (`0x2c` B for D3D9 via `FUN_20672360`, `0x30` B for D3D10 via `FUN_2067be80`) and share vtable slots `0, 1, 3..14`, overriding only slots `2` and `15..19`:

| Slot | Offset | D3D9 (`0x20648760`) | D3D10 (`0x20648b0c`) | Role |
| :---: | :---: | :--- | :--- | :--- |
| **0–1, 3–14** | `+0x00..+0x38` | Shared (`0x20680b10`, `0x20680cb0` at `+0x10`, ...) | Same | Common device/adapter state (`[4]` = capability/status check) |
| **2** | `+0x08` | `0x20661d50` | `0x20658af0` | Backend-specific query/dispatch |
| **15** | `+0x3c` | `0x20672550` | `0x2067bff0` | `Shutdown()` — releases D3D9/D3D10 device & DLLs |
| **16** | `+0x40` | `0x206724b0` | `0x2067bed0` | `Init()` — loads `D3D9.DLL` (`Direct3DCreate9(0x20)`) or `dxgi.dll` + `d3d10.dll` (`FUN_20667890` + `CreateDXGIFactory` into `this+0x2c`) |
| **17** | `+0x44` | `0x2066b870` | `0x206694a0` | Backend-specific resource/present hook |
| **18** | `+0x48` | `0x20672400` | `0x20672280` | Scalar deleting destructor |
| **19** | `+0x4c` | `0x20672590` | `0x2067c090` | Backend-specific reset/cleanup |

---

## 2. `g3d.dll` — 3D Scene, Shader/Material Queues & Volume Shadows
- **Image Base:** `0x206f0000` (`933,952` B on disk; `.text`: `850,432` B; `3,815` procedures; `882` strings; `88` exports including `IRunwayDisplay`, `ISimSystemObject`, `RUNWAY_TEMPLATE`; PDB `g3d.pdb`).
- **Imports `d3dx9_34.dll`:** `D3DXVec2CatmullRom`, `D3DXVec4CatmullRom`, `D3DXMatrixMultiply`.
- **Key Exports:**
  - **Ordinal 1 (`0x2074f0f0`) — `G3D_Init()`**:
    - Allocates scene/state structures via `API.DLL::Ordinal_107`.
    - Constructs:
      - `DAT_20806e78` (`FUN_207a4fc0`, `0xc0` B): **Render-Queue / Material Manager** with 5 red-black tree maps (`FUN_20799170`) and `API.DLL` event hooks `0x22`, `0xd`, `0x24`, `0x10`.
      - `DAT_20806e68` (`FUN_2079eb30`, `0xa0` B): **Volume Shadow Manager** — reads `[GRAPHICS] HideVolumeShadowErrors` and allocates 3 shadow/render-target objects via `Ordinal_26()` (`vtable[0x74/4]` with `2`, `3`, `1`).
      - `DAT_20806e08` (`FUN_207992f0`, `0x18` B).
    - Registers `API.DLL` events `0x10` (`FUN_2074f8e0` — frame/reset/resize), `5` (`&LAB_2073f590`), `1` (`&LAB_20792c70`), and a `60000` ms periodic timer (`Ordinal_47(60000, FUN_2074f840, 0)`).
  - **Ordinal 2 (`0x2074f2d0`) — `G3D_Deinit()`**: Unregisters timer/events, releases COM interfaces (`DAT_20806544`, `DAT_20806548`), destroys `DAT_20806e08`, `DAT_20806e68`, `DAT_20806e78`, and walks `DAT_207c6918`.
  - **Ordinal 12 (`0x2073d770`)**: Raycast / mesh intersection stepper (up to `50` steps, fixed-point scale `683565275.4172766`).
  - **Ordinal 16 (`0x20749bf0`)**: Case-insensitive (`Ordinal_163`) material/technique lookup, allocating a `0x9c`-byte descriptor registered with `DAT_20806e78->vtable[0x20/4](0x16, ...)`.

---

## 3. Modernization Takeaway
Because `g2d.dll::Ordinal_4` (`G2D_GetGraphicsDevice`) already centralizes the D3D9 vs. D3D10 device behind a virtual interface (`DAT_206d9198`), a clean-room **D3D11 / Vulkan** backend can replace `FUN_20687660` / `FUN_206876e0` behind `DAT_206d9198` while keeping `g3d.dll`'s scene/material queues and `g2d.dll`'s 2D canvas API intact.
