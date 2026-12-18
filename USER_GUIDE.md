# TrueWake User Guide

**TrueWake** brings realistic 24-car dirty air, wake turbulence, multi-surface downforce loss, slipstream drag reduction, ground-effect sensitivity, and thermal/aero feedback to **Assetto Corsa** via **Custom Shaders Patch (CSP)** — running completely inside the game with zero background windows open while racing.

---

## Key Features

- **24-Car Wake & Slipstream Pack Simulation:** Every car on track emits and receives wake effects based on its speed, ride height, yaw, DRS state, and aerodynamics — both in front of you and behind you.
- **4-Surface Wind-Tunnel LUTs + Live Auto-Calibration:** Pre-bakes per-car 4-surface aerodynamics (`Front Wing`, `Floor`, `Diffuser`, `Rear Wing`) from each car's `.kn5` geometry, and continuously adapts live in clean air using an online Recursive Least Squares (RLS) estimator — even on encrypted mod cars.
- **Full 6-DOF Force Injection (333 Hz):** Injects lift, drag, pitch, roll, yaw moments, and unsprung wheel-hub forces across all 4 chassis corners and hubs at 333 Hz physics rate.
- **Ground Effect, Porpoising & Stall:** Models front/rear ride-height compression, bottoming choke hysteresis, Venturi diffuser-seal loss in turbulent air, kerb impulse hits, and asymmetric corner roll.
- **Tyres, Brakes & Engine Thermals:** Simulates turbulent tyre heating, front-duct cooling blockage with physical brake fade & L/R pull, and radiator cooling deficit in dirty air (engine damage only applies if AC's Mechanical Damage is enabled).
- **2.5D GPU Fluid Shader & Pre-Baked 3D LBM Wake:** Runs a live 256×256 HLSL vorticity fluid grid and built-in 4-layer 3D LBM wake evaluator directly inside CSP with Zero-GC Lua memory management.
- **Sensory Feedback:** Optional turbulent wake audio, subtle dirty-air steering FFB lightness, 3D wake ribbon visualizer, live GPU wake heatmap, and a top-down 24-car wake radar.

---

## Requirements

- **Assetto Corsa** (PC / Steam)
- **Custom Shaders Patch (CSP)** build **2144+** (v0.2.3 or newer recommended)
- **Content Manager** (recommended for track/assists management and car physics settings)
- **Hardware:** Works on any GPU and any CPU (universal HLSL shader + LuaJIT + optional pre-baked CPU evaluator).

---

## Safety & Compatibility Guarantee

- **Zero Game File Edits:** TrueWake **never** unpacks, modifies, renames, or touches any files inside `assettocorsa/content/cars/` or any `data.acd` archive. Both `.kn5` scanning and live telemetry are 100% read-only.
- **Self-Contained Install:** Installs only into `apps/lua/TrueWake/` and `extension/config/cars/common/truewake_*`.
- **Reversible Per-Track Physics Opt-In:** Track compatibility only appends a marked `; --- TrueWake Start ---` block to that track's `extension/ext_config.ini`, which you can revert in 1 click at any time.
- **Instant Vanilla Failsafe:** Unchecking **Enable TrueWake Dirty Air & Slipstream** immediately cuts force injection (`0.15 s` worker heartbeat timeout) and restores 100% vanilla AC physics.

---

## Storage Footprint

TrueWake is very lightweight:

- **Installed App Total:** **~9.0 MB** (includes core Lua modules, procedural wake audio, 7 pre-baked 3D LBM wake classes, and 312 pre-baked 4-surface car LUTs at ~27 KB per car).
- **Adaptive Per-Car RLS Cache:** **~0.5 KB per car** driven, saved cleanly outside the app folder in `Documents\Assetto Corsa\logs\TrueWake_rls_cache\`. Driving 100 different cars takes only ~50 KB total.
- **Telemetry CSV Logs (Optional):** Uses **0 MB** unless you enable **Auto-Record Live** or click **Record CSV Telemetry**. When enabled, TrueWake overwrites the same two files (`truewake_telemetry.csv` and `truewake_multicar.csv` in `Documents\Assetto Corsa\logs\`) each session so log files never accumulate endlessly across runs.

---

## 1-Minute Installation

1. Extract the TrueWake folder anywhere convenient.
2. Double-click **`TrueWake_Launcher.bat`**.
3. Press **`1`** (Full One-Time Prep & Install).
   - Auto-detects your Assetto Corsa folder, verifies `acs.exe`, generates any missing audio WAVs / 3D wake fields / per-car `.kn5` LUTs (read-only), and copies TrueWake into AC.
4. Close the launcher when finished. **You never need to leave any external script open while racing.**

*(To remove TrueWake cleanly later, double-click **`uninstall.bat`** or choose option **`9`** in the launcher.)*

---

## First-Time In-Game Setup

1. Launch Assetto Corsa (Practice, Track Day, or Race — **Track Day** or **Race** with AI opponents is ideal so you have wakes to follow).
2. Move your mouse to the right-side **App Bar** and enable **TrueWake**.
3. Check **Physics Status** near the top of the TrueWake window:
   - If it shows **`Active (333 Hz Physics Worker)`** — you are ready to drive immediately!
   - If it shows **`Read-Only Telemetry (Physics Restricted)`** — click **`Enable Physics on This Track (<track>)`** right under Physics Status, then **restart the session once**. That track is now permanently enabled for TrueWake physics.
4. *(Optional Slipstream Setting)*: TrueWake automatically detects and **de-biases** AC's built-in scalar slipstream (`De-Bias Native AC Slipstream` is ON by default) so you do not get double slipstream. Both AC default (`1x`) and `0x` slipstream in Content Manager work cleanly with TrueWake.

> **Hotlap Note:** Because CSP invalidates official timed hotlap submissions whenever a Lua app uses `physics.addForce`, disable **Inject Physics Forces (333 Hz)** if you are attempting an official hotlap leaderboard time, or simply uncheck the master toggle.

---

## Using the In-Game App (4 Tabs)

The top header of **TrueWake** always keeps your **Master Toggle**, **Physics Status** (plus **Enable Physics on This Track**), **Player Car**, and the 4 tabs one click away:

### 1. `Live` (Default Driving HUD)
- Shows real-time progress bars for **Front Wash**, **Floor Wash (Venturi Seal Loss)**, **Rear Wash**, and **Total Slipstream (`TW + AC`)**.
- Displays **Wake Deficit / Upwash / Turbulence Intensity (TI)**, **Buffeting**, **Floor Stall & Front/Rear Ride Heights**, **DRS Lag / Brake / Wheel / Tyre Squirt**, **Dominant Emitter**, **Track Sector / Elevation / Grade / Bank**, **Behind You** (the AI car feeling *your* wake), and **AI Pack** status.
- Toggle **Show Detailed Force & Tyre Breakdown** at the bottom when you want deep 6-DOF corner forces, pitch/roll/yaw moments, individual wind-tunnel surface values (`FW`, `Floor`, `Diff`, `RW`), VPM filaments, plank wear, and thermal breakdowns.

### 2. `Tuning`
- **Quick Feel Presets:** One-click switching between **`Realistic (100%)`**, **`Mild (65%)`**, **`Strong (135%)`**, and **`Reset Defaults`**.
- **8 Tuning Multipliers:** Fine-tune **Downforce Loss %**, **Slipstream Gain %**, **Turbulence Buffeting %**, **Ground Effect %**, **Yaw & Crosswind %**, **Wheel & Brake Aero %**, **Thermal & Rain Scale %**, and **Wake Length (s)**.
- **Physics & Sensory Modules:** Toggle individual subsystems such as **Inject Physics Forces (333 Hz)**, **Inject Wake to AI Cars (Pack)**, **Active Radiator Thermal**, **De-Bias Native AC Slipstream**, **3D VPM Wake**, **Online RLS / KN5 LUT**, **4-Corner + Wheel Hubs**, **Physical Brake Fade**, **Tyre Dirty Heat**, **Wake Audio**, and **FFB Feel**.

### 3. `Visuals & Car`
- **Visualizers & GPU Fluid:** Enable/disable **3D Wake Debug Visualizer**, **GPU Fluid Shader**, **Show Heatmap**, **Wake Radar**, and **CFD Sidecar** mode, and preview the live GPU Heatmap & 24-car Wake Radar.
- **Car Geometry & Live Aero:** View measured car dimensions, wheelbase, mass, aero source (`Live CSP` vs `Geometry Est.`), live air density (`rho`), downforce, drag, and tyre aero loads.
- **Wind-Tunnel & Per-Car Adaptation:** Inspect your car's live **Wind-Tunnel Surfaces (`CL*A`)** (`FW`, `Floor`, `Diff`, `RW`) and adaptive RLS multiplier (`RLS x...`). Use **`Clear Car Cache`** to reset only the current car's learned aero fit, or **`Clear All Caches`** to wipe all learned car caches cleanly.

### 4. `Tests & Logs`
- **Capability & Track Auto-Check:** Verifies track compatibility, 333 Hz injection, aero sensors (`RH`, `DRS`, `BrakeT`), and grid emitters (`PASS`/`WARN`).
- **Automated On-Track Tests (Track Day / Race with AI):**
  - **Hands-Free Real-Car Sim:** Drives autopilot A/B runs (Vanilla vs TrueWake) behind a real AI car (and with an AI car trailing behind you).
  - **v4.0 Auto-Test Suite (~56s):** Runs a 6-check automated verification scorecard (clean RLS convergence, 6-DOF corner forces, floor porpoising/stall, brake thermal fade, AI pack wake, and GPU/visual checks).
  - **Calibration Benchmark (~38s):** Tests steady-state 220 km/h front wash, rear wash + slipstream, lateral offset L/R split, and 12 m vs 25 m spatial decay.
- **Auto A/B Validation Bench:** Cycles Clean Air vs a virtual Ghost Wake every few seconds while you drive to measure real tyre load deltas on any track.
- **Telemetry Logger (`20Hz` / `60Hz` / `120Hz` / `MAX`):** Optional Dual CSV logger (`288` player columns + `64` multi-car columns per active slot) saved to `Documents\Assetto Corsa\logs\`.

---

## Adding New Mod Cars Later

- **Automatic (Zero Steps Required):** Drive any newly installed car immediately — TrueWake's online RLS learns its real downforce curve within 1–2 clean-air corners and caches it (~0.5 KB) automatically.
- **Optional Full 4-Surface Pre-Bake:** Re-run **`TrueWake_Launcher.bat`** -> press **`1`** (or option **`5`** to bake `.kn5` LUTs) any time you install new mod cars to pre-compute their static 4-surface wind-tunnel tables (`~27 KB`/car).

---

## Troubleshooting & FAQ

- **"Physics Status" stays on `Read-Only Telemetry (Physics Restricted)`:**
  Click **`Enable Physics on This Track (<track>)`** in the TrueWake header and **restart the session once** (a full session restart is required for CSP to reload the track's `ext_config.ini`). You can also batch-enable tracks outside the game via **`track_compat.bat`** or option **`6`** in **`TrueWake_Launcher.bat`**.
- **Want to reset learned aerodynamics for one car?**
  Open the **`Visuals & Car`** tab and click **`Clear Car Cache`**.
- **Does TrueWake modify AI driving lines or corrupt replays/saves?**
  No. TrueWake only injects physical aero forces during live simulation; existing game files and track folders outside optional opt-in `ext_config.ini` blocks remain untouched.
- **How do I uninstall completely?**
  Double-click **`uninstall.bat`** in the TrueWake folder (or press **`9`** inside `TrueWake_Launcher.bat`). Optionally use **`track_compat.bat`** to revert all track config blocks first if desired.
