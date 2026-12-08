# Vaile-Sim

**GitHub:** https://github.com/THEREDNECK1/-Vail-

Real-time **1D compressible exhaust gas dynamics** and **SM57 cardioid acoustic synthesizer** for a race-tuned **45° Harley-Davidson Evo V-Twin**, paired with an industrial CAD visualization bench and standalone Windows installer.

---

## Features

- **1D Finite-Volume CFD Solver (`src/gas_dynamics.hpp`)**
  - Dual `64`-cell straight pipes solved at 48 kHz with Van Leer MUSCL reconstruction, Rusanov/HLLC Riemann flux, and open-end acoustic reflection (`conservation_error < 1e-6`).
- **45° Harley-Davidson Race V-Twin (`src/engine.hpp`)**
  - `1,202 cc` (`88.9 mm × 96.8 mm`), `11.4:1` default compression ratio (adjustable `8.0:1 – 13.5:1`), `15.5 mm` race cam lift, and `7,500 RPM` rev cut.
  - True `0° / 315° / 405°` common-crankpin firing cadence, `C2`-smooth valve lift curves, 5-speed transmission, and progressive clutch slip.
- **SM57 Microphone & Acoustic Environment (`src/audio.hpp`)**
  - Lock-free 48 kHz audio engine with live **SM57 Distance** (`0.25 – 3.50 m`), **SM57 Angle** (`0 – 75°`), and **Acoustic Space** (`Shop Reverb`, `Open Air Ground Bounce`, `Dry`).
- **Industrial CAD Bench & Live Diagnostics (`src/main.cpp`, `src/spectrograph.hpp`)**
  - **Live 45° V-Twin Cutaway:** Rotating overhead cam lobes, valve springs, intake/exhaust poppet valves, cooling fins, ringed pistons, I-beam connecting rods, shared crankpin, and counterweighted crank web driven by live engine crank angle and cylinder pressure.
  - **1D Pipe & Valve Lift View:** Real-time cell pressure traces, 64-cell pipe heatmaps, and `0–720°` C2 exhaust lift markers.
  - **Melodic Spectrogram:** `35 – 1,250 Hz` 60-second rolling STFT spectrogram with `FREEZE` and `SAVE 60S PNG` export.
- **Standalone Windows Installer (`tools/installer/`)**
  - Self-contained `installer.exe` embedding `vaile-sim.exe` and custom typography (`Bebas Neue`, `Gagalin`, `Segoe UI`), with Desktop/Start Menu shortcut creation and clean uninstall support.

---

## Controls

| Input | Action |
| :--- | :--- |
| `R` / `SPACE` / `W` | Hold for WOT throttle (`SPACE` also triggers single-puff in puff mode) |
| `Left` / `Right` | Fine throttle adjust |
| `Up` / `Down` (or `X` / `Z`) | Shift gear up / down (`N, 1–5`) |
| `N` | Shift to Neutral |
| `Shift` / `C` | Hold Clutch |
| `-` / `+` (or `[` / `]`) | Adjust Compression Ratio (`8.0:1 – 13.5:1`) |
| `M` | Toggle `4-Stroke` / `Single-Puff` mode |
| `P` | Toggle `Dual Straight Pipes` / `2-into-1 Collector` |
| `V` | Cycle Acoustic Environment (`Shop Reverb` / `Open Air` / `Dry`) |
| `F11` / `Alt+Enter` | Toggle borderless fullscreen |

Interactive sliders at the bottom of the window also control **Compression Ratio**, **SM57 Distance**, and **SM57 Angle**, alongside clickable **Gear**, **Neutral**, **Clutch**, **Freeze**, and **Save 60s PNG** buttons.

---

## Building from Source

### Prerequisites
- C++20 compiler (MSVC / Visual Studio 2022+ on Windows, or GCC/Clang)
- CMake `3.20+`
- Internet access on first configure (CMake fetches **raylib 5.5** and **miniaudio.h** automatically)

### Build (`vaile-sim` & `installer`)

```powershell
cmake -B build -S .
cmake --build build --config Release
```

Outputs on Windows:
- `build/Release/vaile-sim.exe` — Main simulator
- `build/Release/installer.exe` (copied to `installer.exe`) — Self-contained Windows setup executable

### Headless Verification & Diagnostics

```powershell
# 200-step shock-tube mass conservation check (error < 1e-6)
.\build\Release\vaile-sim.exe --verify

# Headless idle, WOT, decel, and in-gear shift diagnostics + PNG spectrogram
.\build\Release\vaile-sim.exe --diag
```

---

## Project Structure

```text
vaile-sim/
├── CMakeLists.txt              # CMake build for vaile-sim & Windows installer
├── src/
│   ├── main.cpp                # Raylib CAD UI, V-Twin cutaway, CLI --verify / --diag
│   ├── engine.hpp              # 45-deg V-Twin thermo, crank dynamics, transmission
│   ├── gas_dynamics.hpp        # 1D compressible Euler solver (MUSCL / Riemann)
│   ├── audio.hpp               # 48 kHz lock-free audio engine & SM57 modeling
│   ├── spectrograph.hpp        # 35-1,250 Hz rolling STFT spectrogram & PNG export
│   ├── win_res.hpp / .cpp      # Embedded RCDATA font loader (Win32)
│   └── vaile_sim.rc            # Embedded UI font resources
└── tools/installer/
    ├── installer_main.cpp      # Standalone Windows GUI installer
    ├── win_install.hpp / .cpp  # Payload extraction, shortcuts, folder picker, uninstall
    └── installer.rc.in         # Embedded vaile-sim.exe + font resources
```

---

## License

MIT License — see [LICENSE](LICENSE).
