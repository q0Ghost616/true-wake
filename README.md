# TrueWake v5.3

**TrueWake** is a 100% self-contained Assetto Corsa (Custom Shaders Patch) 24-car aerodynamic wake, slipstream, 3D vortex-particle, 256x256 GPU fluid shader, 4-surface `.kn5` wind-tunnel LUT + online RLS adaptation, sensory wake audio/FFB/radar, and 6-DOF aero simulation mod.

> **Quick Start & Publishable Manual:** Double-click [`TrueWake_Launcher.bat`](TrueWake_Launcher.bat), press **`1`**, close it, and launch Assetto Corsa normally — zero scripts need to stay open while racing. See [`USER_GUIDE.md`](USER_GUIDE.md) for the complete end-user manual ready for publication.

## Core Safety Guarantees

- **Zero Game File Modification:** Never unpacks, edits, renames, or touches any files inside `assettocorsa/content/cars/` or any `data.acd` archives. Both the `.kn5` pre-baker and live telemetry operate strictly read-only on car content.
- **Self-Contained Runtime & Cache:** Mod code lives inside `apps/lua/TrueWake/` (plus optional pre-baked `car_luts/*.lua`) and `extension/config/cars/common/truewake_*`. Per-car adaptive RLS caches live cleanly in `Documents\Assetto Corsa\logs\TrueWake_rls_cache\*.dat` (~0.5 KB/car) so AC/CSP never hot-reloads scripts during driving.
- **Instant Vanilla Failsafe:** Disabling TrueWake in-game stops the shared-memory heartbeat (`0.15 s` timeout), immediately restoring 100% vanilla physics.
- **Lightweight Storage (~9.0 MB Total):** Core Lua + audio + 7 baked 3D LBM wake classes + 312 pre-baked 4-surface car LUTs total ~9.0 MB; optional CSV telemetry logs overwrite the same two files per session (`0 MB` when `Auto-Record Live` is OFF).

## Project Structure

```text
TrueWake/
├── TrueWake_Launcher.bat           # ALL-IN-ONE installer, wind-tunnel baker & telemetry launcher
├── USER_GUIDE.md                   # Publishable end-user guide & FAQ (OverTake / RaceDepartment / GitHub)
├── README.md
├── uninstall.bat
├── track_compat.bat
├── track_compat.ps1
├── tools/
│   ├── cfd_sidecar.py              # Optional hidden auto-sleeping GPU 4-layer 3D LBM daemon
│   ├── start_cfd_sidecar.bat       # Manual foreground launcher for CFD daemon
│   ├── bake_wake_fields.py         # Offline GPU 256x256x4 3D LBM wake field pre-baker
│   ├── bake_car_aero.py            # Strictly read-only .kn5 3D-panel -> 4-surface 490-pt 4D LUT baker
│   ├── bake_car_aero.bat           # Interactive/CLI pre-baker wrapper (--car / --all)
│   ├── run_physics_benchmark.py    # Offline closed-form wake & slipstream calibration benchmark
│   ├── generate_audio_assets.py    # Procedural wake_buffet.wav & wake_hiss.wav generator
│   └── analyze_telemetry.py        # Post-run interactive HTML dashboard + porpoise FFT
├── tests/
│   └── run_v4_tests.py             # Offline static, FFI, struct, CSV parity, LuaJIT & deploy checks
└── src/
    ├── apps/
    │   └── lua/
    │       └── TrueWake/
    │           ├── manifest.ini
    │           ├── TrueWake.lua            # 4-tab Zero-GC UI (Live / Tuning / Visuals & Car / Tests & Logs)
    │           ├── wake_math.lua           # 24-car wake transport, VPM, AC slip de-bias & bow-wave math
    │           ├── car_profiles.lua        # Dynamic CSP/geometry aero profiles & LUT+RLS hookup
    │           ├── aero_advanced.lua       # Per-surface 4-area GE/porpoise, yaw, DRS lag, brake/rad thermals
    │           ├── vpm_solver.lua          # Multi-filament 3D VPM wake solver
    │           ├── aero_sysid.lua          # 4-surface KN5 LUT loader + online clean-air RLS + .dat cache
    │           ├── gpu_fluid.lua           # 256x256 24-car 2.5D HLSL GPU fluid shader
    │           ├── baked_cfd.lua           # Built-in zero-window pre-baked 3D LBM evaluator
    │           ├── sensory_fx.lua          # Procedural wake audio, FFB feel & 24-car wake radar
    │           ├── telemetry_logger.lua    # High-rate chunked Dual CSV (288 + 64 cols)
    │           ├── truewake_worker.lua     # 333 Hz 24-car 6-DOF 4-corner + hub worker
    │           ├── auto_sim.lua            # 3-car A/B, v4.0 Suite & 220 km/h Calibration Benchmark
    │           ├── audio/                  # Procedural wake_buffet.wav & wake_hiss.wav
    │           ├── wake_fields/            # Pre-baked 256x256x4 GPU 3D LBM wake fields (7 classes)
    │           └── car_luts/               # Pre-baked 4-surface 490-pt 4D per-car LUT modules
    └── extension/
        └── config/
            └── cars/
                └── common/
                    ├── truewake_hook.ini
                    └── truewake_bridge.lua
```

## v5.3 Physics, Wind-Tunnel & UI Upgrades (24 Simultaneous Cars)

- **Clean Zero-GC 4-Tab UI (`TrueWake.lua`):** Persistent top header with **Master Toggle**, **Physics Status**, unconditional **Enable Physics on This Track**, and 4 quick tabs (**`Live`**, **`Tuning`** with `Realistic` / `Mild` / `Strong` / `Reset Defaults` presets, **`Visuals & Car`** with live wind-tunnel surface readout + `Clear Car Cache` / `Clear All Caches`, and **`Tests & Logs`**).
- **4-Surface `.kn5` Wind-Tunnel Pre-Baker + Online RLS (`tools/bake_car_aero.py` + `aero_sysid.lua`):**
  - Strictly read-only `.kn5` triangle surface classifier splits lift into **Front Wing (`clFrontWing`)**, **Floor (`clFloor`)**, **Diffuser (`clDiffuser`)**, and **Rear Wing (`clRearWing`)** across **490-point (`7x7x5x2`)** 4D LUTs (`car_luts/`), feeding directly into ground-effect stall and diffuser/wing emitter splits.
  - **Online Clean-Air RLS (`aero_sysid.lua`):** Continuously adapts clean-air downforce (`0.40x–2.50x`) per car—even on encrypted mods—and saves tiny ~0.5 KB `.dat` caches per car in `Documents\Assetto Corsa\logs\TrueWake_rls_cache\`.
- **Multi-Filament 3D VPM + 256x256 GPU Shader Fluid + Pre-Baked 3D LBM (`vpm_solver.lua`, `gpu_fluid.lua`, `baked_cfd.lua`):** Mutual Biot–Savart vortex filaments, ping-pong HLSL GPU vorticity grid, and `< 0.2 ms` pre-baked 3D LBM evaluation for all 24 cars with zero external scripts running.
- **288 + 64 Column Dual High-Rate CSV Telemetry (`telemetry_logger.lua`):** Logs full 6-DOF corner forces, pitch/roll/yaw moments, per-surface aero, suspension travel, inner/core/outer tyre temperatures, camber, `mz`, drivetrain effort, and 24-car pack wake slots at `20 / 60 / 120 / MAX Hz`.

## Making Tracks Compatible (Enabling Live 333 Hz Force Injection)

By default, CSP blocks Lua apps from calling the Physics API unless a track's `extension/ext_config.ini` includes `[_SCRIPTING_PHYSICS] ALLOW_APPS = 1`:

1. **In-Game (1 Click):** Open **TrueWake** on any restricted track, click **`Enable Physics on This Track (<track>)`** in the header, and restart the session once (reversible with **Revert Track**).
2. **Track Manager (`track_compat.bat`):** Double-click [`track_compat.bat`](track_compat.bat) to inspect, enable, or revert one/all tracks cleanly.

## Installation & Removal

1. **Install (Once Before Driving):** Double-click [`TrueWake_Launcher.bat`](TrueWake_Launcher.bat) and press **`1`** (or run `TrueWake_Launcher.bat --prep "C:\Path\To\assettocorsa"`).
2. **Uninstall:** Double-click [`uninstall.bat`](uninstall.bat) (or press **`9`** in `TrueWake_Launcher.bat`).

## Verification

- **Offline Physics Benchmark:** `python tools/run_physics_benchmark.py` (`BENCHMARK_SIM_OK=PASS`)
- **Static, LuaJIT, FFI, CSV Parity & Deploy Checks:** `python tests/run_v4_tests.py` (`288 == 288` main cols, `64 == 64` multicar cols)
- **In-Game Suites (`Tests & Logs` tab):** **Start v4.0 Auto-Test Suite (~56s)** (6-check scorecard), **Start Calibration Benchmark (~38s)** (4-check 220 km/h scorecard), and **Hands-Free Real-Car Sim**.
