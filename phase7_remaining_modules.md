# Phase 7: Remaining Core Modules (`weather.dll`, `sound.dll`, `ui.dll`, `fsui.dll`, `multiplayer.dll`)

## 1. `weather.dll` — Atmosphere, METAR & Weather Themes
- **Image Base:** `0x20ec0000` (`336,448` B on disk; `.text`: `276,480` B; `1,407` procedures; `628` strings; `85` ordinal-only exports; PDB `weather.pdb`).
- **Key Exports:**
  - **Ordinal 2 (`0x20ec69d0`) — `Weather_Deinit()`**: Tears down `DAT_20f07028`, `DAT_20f05fdc`, `DAT_20f05fd8`, and unregisters `API.DLL` events `6`, `0x21`, `0x10`, `0xd`, `0x17`, `3`, `1`, `9`.
  - **Ordinal 3 (`0x20ec6ac0`)**: Initializes weather grid/buffer regions at `iVar1 + 0x448` and `iVar1 + 0x1a448`.
  - **Ordinal 4 (`0x20ec6b50`)**: Initializes default ISA atmosphere struct (`15.0` °C / `0x402e000000000000`, `1013.2` hPa / `0x408fa999d2a47d22`).
  - **Ordinal 35 (`0x20ecd8b0`)**: METAR / weather theme parser (`MFC80` `CStringT`).
  - **Ordinal 39 (`0x20eed1f0`)**: Dispatches weather query to `DAT_20f05fd4` (`FUN_20eec560`).

---

## 2. `sound.dll` — Audio & 3D Listener Engine
- **Image Base:** `0x20bf0000` (`189,504` B on disk; `.text`: `155,136` B; `1,156` procedures; `317` strings; `25` ordinal-only exports; PDB `sound.pdb`).
- **Key Exports:**
  - **Ordinals 1 & 2 (`0x20bf7760`)**: No-op stubs.
  - **Ordinal 3 (`0x20bfe3e0`) — `Sound_Init()`**: Reads `"PrimaryDevice"` and `"VoiceDevice"` GUIDs, checks `waveOutGetNumDevs()` (sets `DAT_20c17418 = 1` if no audio hardware), and registers `API.DLL` events `3`, `0x22`, `0x10`.
  - **Ordinal 4 (`0x20bfe4e0`) — `Sound_Deinit()`**: Unregisters events `3`, `0x22`, `0x10`, releases DirectSound device `DAT_20c174d4` and buffers `DAT_20c174cc`, `DAT_20c174c8`.
  - **Ordinal 5 (`0x20bfe6a0`) — `Sound_UpdateListener()`**: Queries camera/listener state (`Ordinal_30`) and global mute/pause flag (`Ordinal_305_exref + 0x2ec`).

---

## 3. `ui.dll` & `fsui.dll` — MFC80 UI Framework & Dialogs
- **`ui.dll`** (`872,000` B; `2,316` exports): C++ / `MFC80` UI widget and window class library exporting `CAircraftWnd`, `CAllMsgHook`, `CAutoCursorArr`, `CAutoImgArr`, `CImage`, etc.
- **`fsui.dll`** (`1,416,768` B; `255` ordinal-only exports): High-level FSX dialog, menu, flight planner, and settings UI screens built on `ui.dll` and `MFC80`.

---

## 4. `multiplayer.dll` — Steamworks Lobby & Network Pump
- **Image Base:** `0x209e0000` (`306,240` B on disk; `.text`: `266,752` B; `1,844` procedures; `434` strings; `6` ordinal-only exports; PDB `multiplayer.pdb`).
- **All 6 Exports:**
  - **Ordinal 1 (`0x209e3f30`) — `Multiplayer_Init()`**: Registers `API.DLL` events `0x10` and `0x18`, initializes `DAT_20a23500` via `Ordinal_21`.
  - **Ordinal 2 (`0x209e3f90`) — `Multiplayer_Deinit()`**: Releases `DAT_20a23500` and unregisters events `0x10`, `0x18`.
  - **Ordinal 3 (`0x209e4200`) / Ordinal 4 (`0x209e4210`)**: Return multiplayer session/interface pointers (`&DAT_20a23590`, `&PTR_PTR_20a23104`).
  - **Ordinal 5 (`0x209e4220`) — `Multiplayer_GetPlayerName()`**: Reads Steam persona name via `SteamUser()` / `SteamFriends()`.
  - **Ordinal 6 (`0x209e4230`) — `Multiplayer_PumpCallbacks()`**: Throttled (10 ms `GetTickCount()` guard) loop calling `SteamAPI_RunCallbacks()` and `SteamGameServer_RunCallbacks()`.
