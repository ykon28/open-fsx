# Open-FSX (64-bit Clean-Room Reimplementation)

Open-FSX is a clean-room 64-bit (and 32-bit) Direct3D 11 + JSBSim reimplementation of Microsoft Flight Simulator X (`fsx.exe` and its core engine DLLs). **No original Microsoft/Dovetail copyrighted assets are included in this repository or release.**

---

## Running a Release on Another Computer (Windows 10/11 x64)

### 1. Prerequisites
1. **An existing installation of Microsoft Flight Simulator X** (Steam Edition or Boxed/Acceleration) on that computer for the original scenery (`Scenery\`), textures (`Texture\`), aircraft (`SimObjects\Airplanes\`), and sound files (`Sound\`).
2. **Microsoft Visual C++ Redistributable (x64)** (2015–2022): included on most Windows PCs; install `vc_redist.x64.exe` from Microsoft if `VCRUNTIME140.dll` / `MSVCP140.dll` is missing.
3. **DirectX 11 GPU**.

### 2. Installation
1. Download and extract `open-fsx-v0.2.0-win64.zip` to any folder (e.g. `D:\Games\Open-FSX\`).
   - Make sure the extracted folder keeps `fsx_host_stub.exe`, the DLLs (`API.dll`, `g2d.dll`, `g3d.dll`, `panels.dll`, `sim1.dll`, `simprop.dll`, `simscheduler.dll`, `sound.dll`, `terrain.dll`, `util.dll`, `weather.dll`), and the `third_party\jsbsim\` folder together.
2. **Locate FSX Assets**:
   - Open-FSX automatically checks standard FSX Steam Edition and boxed FSX paths (such as `C:\Program Files (x86)\Steam\steamapps\common\FSX`).
   - If your FSX is installed elsewhere, set the `FSX_ROOT` environment variable before launching:
     - **PowerShell**: `$env:FSX_ROOT = "D:\SteamLibrary\steamapps\common\FSX"; .\fsx_host_stub.exe`
     - **Command Prompt (`cmd`)**: `set FSX_ROOT=D:\SteamLibrary\steamapps\common\FSX && fsx_host_stub.exe`
     - Or copy the extracted files directly into a subfolder or set `FSX_ROOT` permanently in Windows Environment Variables.

### 3. Launching a Flight
1. Run `fsx_host_stub.exe`.
2. The **Free Flight** launcher window opens before entering the 3D world:
   - **1. Current Aircraft**: Choose any installed FSX aircraft.
   - **2. Departure & Flight Plan**: Enter a Departure ICAO (e.g. `LGAD`, `LGAV`, `LGSK`, `EGLL`) and optional Destination ICAO for GPS Direct-To.
   - **3. Weather & Time of Day**: Pick a weather preset (`Fair Weather`, `Scattered Clouds`, `Overcast`, `Thunderstorms`, `Snow`, `Clear Skies`) and time of day.
   - **4. Flight & Graphics Options**:
     - Toggle ATC window, Aircraft Ground Shadows, PAPI & Approach Lights, and Flight HUD.
     - Choose **Clouds**: `Volumetric 3D` or `Classic FSX` (original FSX bitmap clouds).
3. Click **FLY NOW!** (or press `Enter`).

---

## Controls (FSX Steam Edition Mapping)

### Keyboard
- **Pitch / Roll**: `Arrow Keys` or `Numpad 2/8/4/6`
- **Rudder & Nosewheel Steering**: `Numpad 0` (Left) / `Enter` (Right)
- **Elevator Trim**: `Numpad 1` (Nose Up) / `Numpad 7` (Nose Down)
- **Throttle**: `F1` (Cut), `F2` (Decrease), `F3` (Increase), `F4` (Full)
- **Flaps**: `F5` (Retract), `F6` (Retract Increment), `F7` (Extend Increment), `F8` (Full)
- **Landing Gear**: `G`
- **Brakes**: `.` (Period)
- **Views**: `S` (Cycle 3D VC / External), `F9` (3D Virtual Cockpit), `F10` (2D Panel), `F11` (External Chase), `Space + Mouse` or `POV Hat` (Look around)
- **UI / Simulation**: `P` (Pause), `Shift+Z` (Toggle HUD), `F5` (Cycle Weather), `` ` `` (ATC Menu), `Esc` (Exit)

### Xbox Controller (`XInput`)
- **Left Stick**: Ailerons & Elevator
- **Left / Right Triggers**: Rudder & Nosewheel Steering (Left / Right)
- **Right Stick / D-Pad**: Pan Camera
- **A**: Brakes | **B**: Landing Gear | **X / Y**: Flaps Up / Down | **LB / RB**: Throttle Down / Up

---

## Optional: Aircraft & Gauge Converter (`fsx_aircraft_converter.exe`)
To convert FSX aircraft (`.air` + `aircraft.cfg`) into JSBSim XML models and extract 32-bit `.gau`/`.dll` bitmaps + 64-bit gauge shims:
```powershell
# Single aircraft
.\fsx_aircraft_converter.exe "C:\Program Files (x86)\Steam\steamapps\common\FSX\SimObjects\Airplanes\Grumman_Goose_G21A"

# All aircraft in an FSX installation
.\fsx_aircraft_converter.exe "C:\Program Files (x86)\Steam\steamapps\common\FSX" --all
```

---

## Building from Source
Requires CMake 3.20+, Ninja, and Visual Studio 2022/2026 C++ Build Tools:
```powershell
cmake -S . -B build-msvc64 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-msvc64 --config Release -j
ctest --test-dir build-msvc64 --output-on-failure
```
