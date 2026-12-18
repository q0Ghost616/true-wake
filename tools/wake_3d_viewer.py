"""
TrueWake Standalone 3D Wake Map Viewer (Zero-Dependency Offline WebGL 1.0)
Reads TrueWake recorded CSV logs (truewake_telemetry.csv + optional truewake_multicar.csv),
downsamples to up to --max-frames frames, builds a self-contained interactive 3D HTML viewer,
and opens it in the user's browser without modifying any game or TrueWake runtime files.
"""

import argparse
import bisect
import csv
import json
import math
import os
import tempfile
import webbrowser
from pathlib import Path


def _default_logs_dir() -> Path:
    return Path(os.path.expandvars(r"%USERPROFILE%\Documents\Assetto Corsa\logs"))


def _safe_float(val, default: float = 0.0) -> float:
    try:
        v = float(val)
        return v if math.isfinite(v) else default
    except Exception:
        return default


def _load_trail_series(multi_path: Path):
    """Load TRAIL car telemetry from truewake_multicar.csv sorted by sim_time_s."""
    times = []
    dists = []
    fws = []
    defs = []
    if not multi_path or not multi_path.is_file():
        return times, dists, fws, defs

    rows = []
    with open(multi_path, "r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return times, dists, fws, defs
        for row in reader:
            if (row.get("role") or "").strip().upper() == "TRAIL":
                t = _safe_float(row.get("sim_time_s"), -1.0)
                if t >= 0.0:
                    rows.append((
                        t,
                        _safe_float(row.get("emitter_dist_m"), 999.0),
                        _safe_float(row.get("front_wash_n"), 0.0),
                        _safe_float(row.get("wake_deficit_pct"), 0.0),
                    ))
    rows.sort(key=lambda r: r[0])
    for t, d, fw, df in rows:
        times.append(t)
        dists.append(d)
        fws.append(fw)
        defs.append(df)
    return times, dists, fws, defs


def _nearest_trail(t: float, times, dists, fws, defs):
    if not times:
        return 999.0, 0.0, 0.0
    idx = bisect.bisect_left(times, t)
    best = idx
    if idx >= len(times):
        best = len(times) - 1
    elif idx > 0 and abs(times[idx - 1] - t) < abs(times[idx] - t):
        best = idx - 1
    if abs(times[best] - t) > 0.6:
        return 999.0, 0.0, 0.0
    return dists[best], fws[best], defs[best]


def build_dataset_from_csv(main_path: Path, multi_path: Path = None, max_frames: int = 1200) -> dict:
    """Read main + optional multicar CSVs and return compact column arrays for WebGL."""
    with open(main_path, "r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"Empty or invalid CSV header in {main_path}")
        all_rows = list(reader)

    if not all_rows:
        raise ValueError(f"No telemetry rows found in {main_path}")

    total_rows = len(all_rows)
    if total_rows > max_frames:
        step = (total_rows - 1) / float(max_frames - 1)
        indices = [int(round(i * step)) for i in range(max_frames)]
    else:
        indices = list(range(total_rows))

    sampled = [all_rows[i] for i in indices]
    trail_times, trail_dists, trail_fws, trail_defs = _load_trail_series(multi_path)

    first = sampled[0]
    meta = {
        "track_id": (first.get("track_id") or "unknown").strip(),
        "player_car": (first.get("player_car") or "Car").strip(),
        "player_class": (first.get("player_class") or "formula").strip(),
        "width_m": round(_safe_float(first.get("width_m"), 1.95), 3),
        "height_m": round(_safe_float(first.get("height_m"), 1.15), 3),
        "length_m": round(_safe_float(first.get("length_m"), 5.10), 3),
        "raw_rows": total_rows,
        "frames": len(sampled),
    }

    xs = [_safe_float(r.get("pos_x"), 0.0) for r in sampled]
    ys = [_safe_float(r.get("pos_y"), 0.0) for r in sampled]
    zs = [_safe_float(r.get("pos_z"), 0.0) for r in sampled]
    cx = sum(xs) / len(xs)
    cy = sum(ys) / len(ys)
    cz = sum(zs) / len(zs)

    sectors = []
    sector_map = {}

    def sec_idx(name: str) -> int:
        s = (name or "Track").strip() or "Track"
        if s not in sector_map:
            sector_map[s] = len(sectors)
            sectors.append(s)
        return sector_map[s]

    cols = {
        "t": [], "spd": [], "x": [], "y": [], "z": [], "sec": [],
        "fw": [], "rw": [], "flp": [], "flr": [], "sl": [],
        "def": [], "ti": [], "upw": [], "plh": [], "fst": [], "str": [], "vort": [],
        "dist": [], "lat": [], "wrad": [], "srad": [], "drs": [], "roll": [], "yaw": [],
        "tdist": [], "tfw": [], "tdef": [],
    }

    for i, r in enumerate(sampled):
        t = _safe_float(r.get("sim_time_s"), float(i) * 0.05)
        sl_tot = r.get("total_slipstream_n")
        if sl_tot is None or sl_tot == "":
            sl_tot = r.get("slipstream_n")
        td, tfw, tdf = _nearest_trail(t, trail_times, trail_dists, trail_fws, trail_defs)

        cols["t"].append(round(t, 3))
        cols["spd"].append(round(_safe_float(r.get("speed_kmh"), 0.0), 1))
        cols["x"].append(round(xs[i] - cx, 2))
        cols["y"].append(round(ys[i] - cy, 2))
        cols["z"].append(round(zs[i] - cz, 2))
        cols["sec"].append(sec_idx(r.get("track_sector")))
        cols["fw"].append(round(_safe_float(r.get("front_wash_n"), 0.0), 1))
        cols["rw"].append(round(_safe_float(r.get("rear_wash_n"), 0.0), 1))
        cols["flp"].append(round(_safe_float(r.get("front_loss_pct"), 0.0), 2))
        cols["flr"].append(round(_safe_float(r.get("floor_loss_pct"), 0.0), 2))
        cols["sl"].append(round(_safe_float(sl_tot, 0.0), 1))
        cols["def"].append(round(_safe_float(r.get("wake_deficit_pct"), 0.0), 2))
        cols["ti"].append(round(_safe_float(r.get("turb_intensity_pct"), 0.0), 1))
        cols["upw"].append(round(_safe_float(r.get("upwash_deg"), 0.0), 2))
        cols["plh"].append(round(_safe_float(r.get("diffuser_plume_h_m"), 0.0), 3))
        cols["fst"].append(round(_safe_float(r.get("floor_stall_pct"), 0.0), 1))
        cols["str"].append(round(_safe_float(r.get("strouhal_hz"), 0.0), 2))
        cols["vort"].append(round(_safe_float(r.get("vpm_vorticity"), 0.0), 2))
        cols["dist"].append(round(_safe_float(r.get("closest_dist_m"), 999.0), 2))
        cols["lat"].append(round(_safe_float(r.get("wake_lat_offset_m"), 0.0), 3))
        cols["wrad"].append(round(_safe_float(r.get("wake_wash_radius_m"), 1.9), 3))
        cols["srad"].append(round(_safe_float(r.get("wake_slip_radius_m"), 1.0), 3))
        cols["drs"].append(1 if _safe_float(r.get("emit_drs"), 0.0) >= 0.5 else 0)
        cols["roll"].append(round(_safe_float(r.get("roll_deg"), 0.0), 2))
        cols["yaw"].append(round(_safe_float(r.get("aero_yaw_deg"), 0.0), 2))
        cols["tdist"].append(round(td, 2))
        cols["tfw"].append(round(tfw, 1))
        cols["tdef"].append(round(tdf, 2))

    return {"meta": meta, "sectors": sectors, "cols": cols}


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>TrueWake 3D Wake Map Viewer</title>
<style>
  :root {
    --bg: #08101c;
    --panel: rgba(11, 20, 36, 0.88);
    --border: rgba(82, 138, 206, 0.28);
    --text: #e6eef8;
    --muted: #8ea7c4;
    --accent: #38bdf8;
    --green: #22ff7a;
    --amber: #ff9d2e;
    --red: #ff4b3e;
  }
  * { box-sizing: border-box; user-select: none; }
  html, body {
    margin: 0; padding: 0; width: 100%; height: 100%;
    overflow: hidden; background: var(--bg); color: var(--text);
    font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
    font-size: 12px;
  }
  #glcanvas {
    position: fixed; inset: 0; width: 100%; height: 100%; display: block;
    cursor: grab;
  }
  #glcanvas:active { cursor: grabbing; }
  .hud-panel {
    position: fixed; background: var(--panel);
    border: 1px solid var(--border); border-radius: 10px;
    backdrop-filter: blur(8px); box-shadow: 0 8px 28px rgba(0, 0, 0, 0.45);
    padding: 10px 12px; z-index: 10;
  }
  #topBar {
    top: 12px; left: 12px; right: 12px;
    display: flex; align-items: center; justify-content: space-between;
    gap: 10px; flex-wrap: wrap; padding: 8px 12px;
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand h1 { margin: 0; font-size: 14px; font-weight: 700; letter-spacing: 0.4px; color: #fff; }
  .badge {
    background: rgba(56, 189, 248, 0.16); border: 1px solid rgba(56, 189, 248, 0.35);
    color: var(--accent); padding: 2px 8px; border-radius: 999px; font-size: 11px;
  }
  .btn-row { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; }
  button {
    background: rgba(27, 46, 76, 0.85); color: var(--text);
    border: 1px solid rgba(98, 152, 220, 0.32); border-radius: 6px;
    padding: 5px 10px; font-size: 11px; cursor: pointer; font-weight: 600;
    transition: background 0.15s, border-color 0.15s;
  }
  button:hover { background: rgba(41, 70, 114, 0.95); border-color: var(--accent); }
  button.active {
    background: rgba(34, 134, 214, 0.92); border-color: #7dd3fc; color: #fff;
  }
  #controlsPanel {
    top: 64px; left: 12px; width: 274px; max-height: calc(100vh - 154px);
    overflow-y: auto;
  }
  #controlsPanel.collapsed { width: auto; max-height: none; }
  #controlsPanel.collapsed .ctrl-body { display: none; }
  .panel-hdr {
    display: flex; align-items: center; justify-content: space-between;
    margin-bottom: 6px; font-weight: 700; color: #fff; font-size: 12px;
  }
  .ctrl-group { margin-top: 8px; padding-top: 8px; border-top: 1px solid rgba(255,255,255,0.08); }
  .slider-row { margin: 6px 0; }
  .slider-lbl {
    display: flex; justify-content: space-between; color: var(--muted);
    margin-bottom: 2px; font-size: 11px;
  }
  .slider-lbl span:last-child { color: #fff; font-weight: 600; font-variant-numeric: tabular-nums; }
  input[type="range"] { width: 100%; accent-color: var(--accent); cursor: pointer; margin: 0; }
  select {
    width: 100%; background: rgba(16, 28, 48, 0.95); color: #fff;
    border: 1px solid var(--border); border-radius: 6px; padding: 4px 6px; font-size: 11px;
  }
  .chk-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 5px 8px; margin-top: 4px; }
  label.chk { display: flex; align-items: center; gap: 5px; color: var(--text); cursor: pointer; font-size: 11px; }
  label.chk input { accent-color: var(--accent); cursor: pointer; }
  #telemetryPanel {
    top: 64px; right: 12px; width: 268px;
    font-variant-numeric: tabular-nums;
  }
  .stat-row {
    display: flex; justify-content: space-between; padding: 2px 0;
    border-bottom: 1px solid rgba(255,255,255,0.05); font-size: 11px;
  }
  .stat-row span:first-child { color: var(--muted); }
  .stat-row span:last-child { color: #fff; font-weight: 600; }
  .legend-bar {
    height: 8px; border-radius: 4px; margin: 8px 0 3px;
    background: linear-gradient(90deg, #0b225c 0%, #0ea5e9 28%, #fde047 58%, #fb923c 80%, #ef4444 100%);
  }
  .legend-lbls { display: flex; justify-content: space-between; color: var(--muted); font-size: 10px; }
  #playbackBar {
    bottom: 12px; left: 12px; right: 12px;
    display: flex; align-items: center; gap: 10px; padding: 8px 12px;
  }
  #scrubSlider { flex: 1; }
  #timeReadout { min-width: 190px; text-align: right; font-variant-numeric: tabular-nums; color: #fff; font-weight: 600; }
  #dropOverlay {
    position: fixed; inset: 0; background: rgba(14, 165, 233, 0.22);
    border: 3px dashed var(--accent); display: none; align-items: center; justify-content: center;
    z-index: 50; font-size: 20px; font-weight: 700; color: #fff; pointer-events: none;
  }
  #errBanner {
    position: fixed; top: 70px; left: 50%; transform: translateX(-50%);
    background: rgba(180, 30, 30, 0.92); color: #fff; padding: 8px 14px;
    border-radius: 8px; display: none; z-index: 60;
  }
  .hint { color: var(--muted); font-size: 10px; margin-top: 6px; line-height: 1.35; }
</style>
</head>
<body>
<canvas id="glcanvas"></canvas>
<div id="dropOverlay">Drop truewake_telemetry.csv to load into 3D Wake Map</div>
<div id="errBanner"></div>

<div id="topBar" class="hud-panel">
  <div class="brand">
    <h1>TrueWake 3D Wake Map</h1>
    <span id="metaBadge" class="badge">Loading...</span>
  </div>
  <div class="btn-row">
    <button id="modeLocalBtn" class="active">3D Local CFD (Car)</button>
    <button id="modeTrackBtn">3D Track Replay</button>
    <span style="width:1px;height:18px;background:rgba(255,255,255,0.14);margin:0 2px;"></span>
    <button id="camTopBtn">Top CFD</button>
    <button id="camChaseBtn">3D Chase</button>
    <button id="camSideBtn">Side Profile</button>
    <button id="camIsoBtn">Isometric</button>
    <button id="camResetBtn">Reset</button>
  </div>
</div>

<div id="controlsPanel" class="hud-panel">
  <div class="panel-hdr">
    <span>Scale &amp; 3D Layers</span>
    <button id="collapseBtn" style="padding:2px 7px;">_</button>
  </div>
  <div class="ctrl-body">
    <div class="slider-row">
      <div class="slider-lbl"><span>Range / Scale (m)</span><span id="rangeVal">90 m</span></div>
      <input id="rangeSlider" type="range" min="25" max="150" step="1" value="90" />
    </div>
    <label class="chk" style="margin-bottom:4px;">
      <input id="autoScaleChk" type="checkbox" checked /> Auto-Scale to Active Cars
    </label>

    <div class="slider-row">
      <div class="slider-lbl"><span>3D Height / Elevation Scale</span><span id="heightScaleVal">1.8x</span></div>
      <input id="heightScaleSlider" type="range" min="0.5" max="5.0" step="0.1" value="1.8" />
    </div>
    <div class="slider-row">
      <div class="slider-lbl"><span>Plume Width Scale</span><span id="widthScaleVal">1.1x</span></div>
      <input id="widthScaleSlider" type="range" min="0.5" max="2.5" step="0.05" value="1.1" />
    </div>
    <div class="slider-row">
      <div class="slider-lbl"><span>Color Intensity Gain</span><span id="gainVal">1.2x</span></div>
      <input id="gainSlider" type="range" min="0.4" max="3.0" step="0.1" value="1.2" />
    </div>

    <div class="ctrl-group">
      <div class="slider-lbl"><span>Color Metric</span><span></span></div>
      <select id="metricSelect">
        <option value="wake">Wake Intensity (Combined)</option>
        <option value="fw">Front Wash (N)</option>
        <option value="def">Wake Deficit (%)</option>
        <option value="ti">Turbulence Intensity (%)</option>
        <option value="sl">Slipstream (N)</option>
      </select>
    </div>

    <div class="ctrl-group">
      <div class="chk-grid">
        <label class="chk"><input id="layerSheetsChk" type="checkbox" checked /> Wake Sheets</label>
        <label class="chk"><input id="layerVortexChk" type="checkbox" checked /> Vortex Ribbons</label>
        <label class="chk"><input id="layerParticlesChk" type="checkbox" checked /> Flow Particles</label>
        <label class="chk"><input id="layerGridChk" type="checkbox" checked /> Range Grid</label>
        <label class="chk"><input id="layerCarsChk" type="checkbox" checked /> 3D Cars</label>
        <label class="chk"><input id="layerCurtainChk" type="checkbox" checked /> Vert Slice</label>
      </div>
    </div>

    <div class="hint">
      Mouse: Left-drag Orbit | Right/Shift-drag Pan | Wheel Zoom<br />
      Keys: Space Play/Pause | Left/Right Step | Drop any CSV to load
    </div>
  </div>
</div>

<div id="telemetryPanel" class="hud-panel">
  <div class="panel-hdr">
    <span>Frame Telemetry</span>
    <span id="sectorLbl" style="color:var(--accent);font-weight:600;font-size:11px;">-</span>
  </div>
  <div class="stat-row"><span>Speed</span><span id="stSpd">0 km/h</span></div>
  <div class="stat-row"><span>Lead Gap / Lat</span><span id="stGap">-</span></div>
  <div class="stat-row"><span>Front / Rear Wash</span><span id="stWash">0 / 0 N</span></div>
  <div class="stat-row"><span>Floor Loss / Stall</span><span id="stFloor">0% / 0%</span></div>
  <div class="stat-row"><span>Slipstream</span><span id="stSlip">0 N</span></div>
  <div class="stat-row"><span>Wake Deficit / TI</span><span id="stDef">0% / 0%</span></div>
  <div class="stat-row"><span>Upwash / Plume H</span><span id="stUpw">0 deg / 0 m</span></div>
  <div class="stat-row"><span>Strouhal / VPM Vort</span><span id="stVort">0 Hz / 0</span></div>
  <div class="stat-row"><span>Behind You (Trail)</span><span id="stTrail">Clear</span></div>
  <div class="legend-bar"></div>
  <div class="legend-lbls"><span>Clean</span><span>Moderate</span><span>Peak Dirty Air</span></div>
</div>

<div id="playbackBar" class="hud-panel">
  <button id="playBtn" class="active">Pause</button>
  <button id="speedBtn">1x</button>
  <label class="chk" style="white-space:nowrap;"><input id="loopChk" type="checkbox" checked /> Loop</label>
  <input id="scrubSlider" type="range" min="0" max="1" step="1" value="0" />
  <span id="timeReadout">0.00 s (1 / 1)</span>
</div>

<script>
const EMBEDDED_DATA = __TRUEWAKE_JSON_DATA__;
</script>
<script>
(function() {
  "use strict";

  const errEl = document.getElementById("errBanner");
  function showError(msg) {
    errEl.textContent = msg;
    errEl.style.display = "block";
  }

  let DATA = EMBEDDED_DATA;
  const canvas = document.getElementById("glcanvas");
  const gl = canvas.getContext("webgl", { antialias: true, alpha: false });
  if (!gl) {
    showError("WebGL 1.0 is unavailable in this browser context.");
    return;
  }

  // ---------------- Matrix Helpers (column-major Float32Array) ----------------
  function mat4Identity(out) {
    out[0]=1; out[1]=0; out[2]=0; out[3]=0;
    out[4]=0; out[5]=1; out[6]=0; out[7]=0;
    out[8]=0; out[9]=0; out[10]=1; out[11]=0;
    out[12]=0; out[13]=0; out[14]=0; out[15]=1;
    return out;
  }
  function mat4Perspective(out, fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad * 0.5);
    const nf = 1.0 / (near - far);
    out[0] = f / Math.max(0.01, aspect); out[1]=0; out[2]=0; out[3]=0;
    out[4]=0; out[5]=f; out[6]=0; out[7]=0;
    out[8]=0; out[9]=0; out[10]=(far+near)*nf; out[11]=-1;
    out[12]=0; out[13]=0; out[14]=2*far*near*nf; out[15]=0;
    return out;
  }
  function mat4LookAt(out, ex, ey, ez, tx, ty, tz, ux, uy, uz) {
    let zx = ex - tx, zy = ey - ty, zz = ez - tz;
    let len = Math.hypot(zx, zy, zz) || 1;
    zx /= len; zy /= len; zz /= len;
    let xx = uy * zz - uz * zy, xy = uz * zx - ux * zz, xz = ux * zy - uy * zx;
    len = Math.hypot(xx, xy, xz);
    if (len < 1e-6) { xx = 1; xy = 0; xz = 0; } else { xx /= len; xy /= len; xz /= len; }
    let yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
    out[0]=xx; out[1]=yx; out[2]=zx; out[3]=0;
    out[4]=xy; out[5]=yy; out[6]=zy; out[7]=0;
    out[8]=xz; out[9]=yz; out[10]=zz; out[11]=0;
    out[12]=-(xx*ex + xy*ey + xz*ez);
    out[13]=-(yx*ex + yy*ey + yz*ez);
    out[14]=-(zx*ex + zy*ey + zz*ez);
    out[15]=1;
    return out;
  }
  function mat4Mul(out, a, b) {
    for (let c = 0; c < 4; c++) {
      const b0=b[c*4], b1=b[c*4+1], b2=b[c*4+2], b3=b[c*4+3];
      out[c*4+0] = a[0]*b0 + a[4]*b1 + a[8]*b2 + a[12]*b3;
      out[c*4+1] = a[1]*b0 + a[5]*b1 + a[9]*b2 + a[13]*b3;
      out[c*4+2] = a[2]*b0 + a[6]*b1 + a[10]*b2 + a[14]*b3;
      out[c*4+3] = a[3]*b0 + a[7]*b1 + a[11]*b2 + a[15]*b3;
    }
    return out;
  }

  // ---------------- Shaders ----------------
  const VS_SRC = `
    attribute vec3 aPos;
    attribute vec3 aNormal;
    attribute vec4 aColor;
    uniform mat4 uMVP;
    uniform mat4 uModel;
    varying vec4 vColor;
    varying vec3 vNormal;
    void main() {
      gl_Position = uMVP * uModel * vec4(aPos, 1.0);
      vColor = aColor;
      vNormal = (uModel * vec4(aNormal, 0.0)).xyz;
    }
  `;
  const FS_SRC = `
    precision mediump float;
    uniform float uUseLit;
    varying vec4 vColor;
    varying vec3 vNormal;
    void main() {
      vec3 col = vColor.rgb;
      if (uUseLit > 0.5) {
        vec3 n = normalize(vNormal + vec3(0.0, 0.0001, 0.0));
        vec3 lightDir = normalize(vec3(0.45, 0.85, 0.35));
        float diff = max(dot(n, lightDir), 0.0);
        col = col * (0.42 + 0.65 * diff);
      }
      gl_FragColor = vec4(col, vColor.a);
    }
  `;

  function compileShader(type, src) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
      throw new Error(gl.getShaderInfoLog(s));
    }
    return s;
  }
  const prog = gl.createProgram();
  gl.attachShader(prog, compileShader(gl.VERTEX_SHADER, VS_SRC));
  gl.attachShader(prog, compileShader(gl.FRAGMENT_SHADER, FS_SRC));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
    showError("Shader link error: " + gl.getProgramInfoLog(prog));
    return;
  }
  gl.useProgram(prog);

  const locPos = gl.getAttribLocation(prog, "aPos");
  const locNrm = gl.getAttribLocation(prog, "aNormal");
  const locCol = gl.getAttribLocation(prog, "aColor");
  const locMVP = gl.getUniformLocation(prog, "uMVP");
  const locModel = gl.getUniformLocation(prog, "uModel");
  const locUseLit = gl.getUniformLocation(prog, "uUseLit");

  const STRIDE = 40; // 10 floats * 4 bytes: x,y,z, nx,ny,nz, r,g,b,a
  function makeMesh() {
    return { vbo: gl.createBuffer(), count: 0, arr: new Float32Array(0) };
  }
  function uploadMesh(mesh, list) {
    const n = list.length;
    if (mesh.arr.length < n) mesh.arr = new Float32Array(Math.max(n, mesh.arr.length * 2));
    mesh.arr.set(list);
    gl.bindBuffer(gl.ARRAY_BUFFER, mesh.vbo);
    gl.bufferData(gl.ARRAY_BUFFER, mesh.arr.subarray(0, n), gl.DYNAMIC_DRAW);
    mesh.count = n / 10;
  }
  function drawMesh(mesh, mode, useLit) {
    if (!mesh.count) return;
    gl.uniform1f(locUseLit, useLit ? 1.0 : 0.0);
    gl.bindBuffer(gl.ARRAY_BUFFER, mesh.vbo);
    gl.enableVertexAttribArray(locPos);
    gl.vertexAttribPointer(locPos, 3, gl.FLOAT, false, STRIDE, 0);
    gl.enableVertexAttribArray(locNrm);
    gl.vertexAttribPointer(locNrm, 3, gl.FLOAT, false, STRIDE, 12);
    gl.enableVertexAttribArray(locCol);
    gl.vertexAttribPointer(locCol, 4, gl.FLOAT, false, STRIDE, 24);
    gl.drawArrays(mode, 0, mesh.count);
  }

  // ---------------- Heatmap Color (matches in-game GPU CFD palette) ----------------
  function heatColor(v, out) {
    const t = Math.max(0.0, Math.min(1.0, v));
    let r = 0, g = 0, b = 0;
    if (t < 0.25) {
      const k = t / 0.25;
      r = 0.04 * (1 - k) + 0.06 * k;
      g = 0.14 * (1 - k) + 0.65 * k;
      b = 0.42 * (1 - k) + 0.96 * k;
    } else if (t < 0.52) {
      const k = (t - 0.25) / 0.27;
      r = 0.06 * (1 - k) + 0.98 * k;
      g = 0.65 * (1 - k) + 0.88 * k;
      b = 0.96 * (1 - k) + 0.22 * k;
    } else if (t < 0.78) {
      const k = (t - 0.52) / 0.26;
      r = 0.98 * (1 - k) + 0.99 * k;
      g = 0.88 * (1 - k) + 0.48 * k;
      b = 0.22 * (1 - k) + 0.09 * k;
    } else {
      const k = (t - 0.78) / 0.22;
      r = 0.99;
      g = 0.48 * (1 - k) + 0.18 * k;
      b = 0.09 * (1 - k) + 0.06 * k;
    }
    out[0] = r; out[1] = g; out[2] = b;
  }

  // ---------------- Stylized 3D Race Car Geometry ----------------
  function pushBox(out, cx, cy, cz, sx, sy, sz, r, g, b, a) {
    const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
    const x0 = cx - hx, x1 = cx + hx;
    const y0 = cy - hy, y1 = cy + hy;
    const z0 = cz - hz, z1 = cz + hz;
    const faces = [
      [0,0,1,  [x0,y0,z1, x1,y0,z1, x1,y1,z1, x0,y0,z1, x1,y1,z1, x0,y1,z1]],
      [0,0,-1, [x1,y0,z0, x0,y0,z0, x0,y1,z0, x1,y0,z0, x0,y1,z0, x1,y1,z0]],
      [0,1,0,  [x0,y1,z1, x1,y1,z1, x1,y1,z0, x0,y1,z1, x1,y1,z0, x0,y1,z0]],
      [0,-1,0, [x0,y0,z0, x1,y0,z0, x1,y0,z1, x0,y0,z0, x1,y0,z1, x0,y0,z1]],
      [1,0,0,  [x1,y0,z1, x1,y0,z0, x1,y1,z0, x1,y0,z1, x1,y1,z0, x1,y1,z1]],
      [-1,0,0, [x0,y0,z0, x0,y0,z1, x0,y1,z1, x0,y0,z0, x0,y1,z1, x0,y1,z0]]
    ];
    for (let fi = 0; fi < faces.length; fi++) {
      const f = faces[fi];
      const nx = f[0], ny = f[1], nz = f[2], pts = f[3];
      for (let i = 0; i < 18; i += 3) {
        out.push(pts[i], pts[i+1], pts[i+2], nx, ny, nz, r, g, b, a);
      }
    }
  }
  function buildCarVerts(bodyR, bodyG, bodyB, w, h, l) {
    const out = [];
    const bw = Math.max(1.5, w || 1.95);
    const bl = Math.max(3.6, l || 5.0);
    const bh = Math.max(0.9, h || 1.15);
    // Floor / diffuser
    pushBox(out, 0, 0.14, -bl*0.04, bw*0.86, 0.08, bl*0.76, 0.14, 0.16, 0.20, 1);
    // Monocoque & nose
    pushBox(out, 0, 0.36, bl*0.06, bw*0.36, bh*0.32, bl*0.74, bodyR, bodyG, bodyB, 1);
    // Sidepods
    pushBox(out, bw*0.26, 0.34, -bl*0.05, bw*0.24, bh*0.28, bl*0.44, bodyR*0.88, bodyG*0.88, bodyB*0.88, 1);
    pushBox(out, -bw*0.26, 0.34, -bl*0.05, bw*0.24, bh*0.28, bl*0.44, bodyR*0.88, bodyG*0.88, bodyB*0.88, 1);
    // Canopy / engine cover
    pushBox(out, 0, 0.56, -bl*0.08, bw*0.22, bh*0.28, bl*0.32, bodyR*0.75, bodyG*0.75, bodyB*0.75, 1);
    // Front wing
    pushBox(out, 0, 0.17, bl*0.44, bw*0.98, 0.08, 0.44, bodyR*0.95, bodyG*0.95, bodyB*0.95, 1);
    // Rear wing
    pushBox(out, 0, bh*0.78, -bl*0.44, bw*0.74, 0.08, 0.42, 0.10, 0.12, 0.16, 1);
    pushBox(out, 0, bh*0.50, -bl*0.44, 0.10, bh*0.54, 0.24, 0.15, 0.17, 0.22, 1);
    // 4 wheels
    const wx = bw * 0.42, wzF = bl * 0.31, wzR = -bl * 0.29;
    pushBox(out,  wx, 0.33, wzF, 0.34, 0.66, 0.66, 0.12, 0.12, 0.14, 1);
    pushBox(out, -wx, 0.33, wzF, 0.34, 0.66, 0.66, 0.12, 0.12, 0.14, 1);
    pushBox(out,  wx, 0.34, wzR, 0.38, 0.68, 0.68, 0.12, 0.12, 0.14, 1);
    pushBox(out, -wx, 0.34, wzR, 0.38, 0.68, 0.68, 0.12, 0.12, 0.14, 1);
    return out;
  }

  // ---------------- State ----------------
  const state = {
    mode: "local", // "local" or "track"
    playing: true,
    loop: true,
    speedMul: 1.0,
    frameFloat: 0.0,
    rangeM: 90.0,
    autoScale: true,
    heightScale: 1.8,
    widthScale: 1.1,
    gain: 1.2,
    metric: "wake",
    layers: {
      sheets: true,
      vortex: true,
      particles: true,
      grid: true,
      cars: true,
      curtain: true,
    },
    cam: {
      yaw: 0.65,
      pitch: 0.58,
      dist: 68.0,
      tx: 0.0, ty: 1.0, tz: 4.0,
    },
    particles: [],
  };

  for (let i = 0; i < 160; i++) {
    state.particles.push({
      u: Math.random(),
      lat: (Math.random() - 0.5) * 2.0,
      h: Math.random(),
      spd: 0.65 + Math.random() * 0.7,
    });
  }

  // GPU meshes
  const meshGround = makeMesh();
  const meshGrid = makeMesh();
  const meshCarPlayer = makeMesh();
  const meshCarLead = makeMesh();
  const meshCarTrail = makeMesh();
  const meshSheets = makeMesh();
  const meshVortex = makeMesh();
  const meshParticles = makeMesh();
  const meshTrack = makeMesh();
  let trackCacheKey = "";

  const mProj = new Float32Array(16);
  const mView = new Float32Array(16);
  const mMVP = new Float32Array(16);
  const mModel = new Float32Array(16);

  function setModelTransform(tx, ty, tz, yawRad, rollRad) {
    const cy = Math.cos(yawRad), sy = Math.sin(yawRad);
    const cr = Math.cos(rollRad), sr = Math.sin(rollRad);
    // Model = Translate * YawY * RollZ
    mModel[0] = cy * cr;   mModel[1] = sr;    mModel[2] = -sy * cr; mModel[3] = 0;
    mModel[4] = -cy * sr;  mModel[5] = cr;    mModel[6] = sy * sr;  mModel[7] = 0;
    mModel[8] = sy;        mModel[9] = 0;     mModel[10] = cy;      mModel[11] = 0;
    mModel[12] = tx;       mModel[13] = ty;   mModel[14] = tz;      mModel[15] = 1;
    gl.uniformMatrix4fv(locModel, false, mModel);
  }

  function rebuildCars() {
    const m = DATA.meta || {};
    uploadMesh(meshCarPlayer, buildCarVerts(0.14, 0.96, 0.46, m.width_m, m.height_m, m.length_m));
    uploadMesh(meshCarLead, buildCarVerts(0.98, 0.56, 0.14, m.width_m, m.height_m, m.length_m));
    uploadMesh(meshCarTrail, buildCarVerts(0.22, 0.74, 0.96, m.width_m, m.height_m, m.length_m));
  }

  function metricStrength(c, i) {
    const met = state.metric;
    let raw = 0.0;
    if (met === "fw") raw = (c.fw[i] || 0) / 1400.0;
    else if (met === "def") raw = (c.def[i] || 0) / 12.0;
    else if (met === "ti") raw = (c.ti[i] || 0) / 55.0;
    else if (met === "sl") raw = (c.sl[i] || 0) / 420.0;
    else {
      const a = (c.fw[i] || 0) / 1400.0;
      const b = (c.def[i] || 0) / 11.0;
      const d = (c.ti[i] || 0) / 55.0;
      raw = Math.max(a, b * 0.85 + d * 0.25);
    }
    return Math.max(0.0, Math.min(1.0, raw * state.gain));
  }

  // Build CFD local ground grid + range rings scaled to R
  function buildLocalGrid(R) {
    const bg = [];
    // Dark navy ground disc (triangle fan)
    const segs = 48;
    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      bg.push(0, -0.02, 0, 0,1,0, 0.04, 0.08, 0.16, 1);
      bg.push(Math.cos(a0)*R, -0.02, Math.sin(a0)*R, 0,1,0, 0.03, 0.06, 0.13, 1);
      bg.push(Math.cos(a1)*R, -0.02, Math.sin(a1)*R, 0,1,0, 0.03, 0.06, 0.13, 1);
    }
    uploadMesh(meshGround, bg);

    const gr = [];
    const ringCount = 4;
    for (let ri = 1; ri <= ringCount; ri++) {
      const rad = (R * ri) / ringCount;
      const alpha = (ri === ringCount) ? 0.55 : 0.25;
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        gr.push(Math.cos(a0)*rad, 0.02, Math.sin(a0)*rad, 0,1,0, 0.28,0.48,0.72,alpha);
        gr.push(Math.cos(a1)*rad, 0.02, Math.sin(a1)*rad, 0,1,0, 0.28,0.48,0.72,alpha);
      }
    }
    // Crosshairs
    gr.push(-R, 0.02, 0, 0,1,0, 0.26,0.44,0.68,0.32,  R, 0.02, 0, 0,1,0, 0.26,0.44,0.68,0.32);
    gr.push(0, 0.02, -R, 0,1,0, 0.26,0.44,0.68,0.32,  0, 0.02, R, 0,1,0, 0.26,0.44,0.68,0.32);
    // Lateral meter ticks along Z
    for (let z = -R; z <= R; z += 15) {
      if (z === 0) continue;
      gr.push(-1.2, 0.03, z, 0,1,0, 0.35,0.60,0.85,0.4,  1.2, 0.03, z, 0,1,0, 0.35,0.60,0.85,0.4);
    }
    uploadMesh(meshGrid, gr);
  }

  // Append a volumetric 3D wake plume behind an emitter at (ex, ez) flowing toward -Z
  const tmpCol = [0, 0, 0];
  function appendWakePlume(sheets, vortices, ex, ez, lenM, washRadiusM, intensity, upwashDeg, plumeHM, strouhalHz, vortMag, timeSec) {
    if (intensity <= 0.02 || lenM <= 1.0) return;
    const stepsZ = 24;
    const stepsX = 8;
    const layersY = 4;
    const wScale = state.widthScale;
    const hScale = state.heightScale;
    const upSlope = Math.tan(Math.max(-5, Math.min(18, upwashDeg)) * Math.PI / 180.0);
    const basePlumeH = Math.max(0.55, plumeHM > 0.1 ? plumeHM : 1.05);
    const freq = Math.max(2.0, strouhalHz || 7.0);

    // 4 stacked horizontal 3D wake sheets
    for (let ly = 0; ly < layersY; ly++) {
      const yNorm = ly / (layersY - 1);
      const sheetAlphaScale = (0.36 - 0.14 * yNorm) * (0.45 + 0.55 * intensity);
      for (let iz = 0; iz < stepsZ; iz++) {
        const u0 = iz / stepsZ, u1 = (iz + 1) / stepsZ;
        const z0 = ez - 2.0 - u0 * lenM;
        const z1 = ez - 2.0 - u1 * lenM;
        const hw0 = Math.max(0.75, washRadiusM * wScale * (0.52 + 0.88 * Math.pow(u0, 0.72)));
        const hw1 = Math.max(0.75, washRadiusM * wScale * (0.52 + 0.88 * Math.pow(u1, 0.72)));
        const decay0 = Math.exp(-u0 * 1.15);
        const decay1 = Math.exp(-u1 * 1.15);
        const wave0 = Math.sin(u0 * 9.0 - timeSec * freq * 0.8) * 0.10 * intensity * u0;
        const wave1 = Math.sin(u1 * 9.0 - timeSec * freq * 0.8) * 0.10 * intensity * u1;
        const yCenter0 = (0.22 + yNorm * basePlumeH + u0 * lenM * Math.max(0, upSlope) * 0.18 + wave0) * hScale;
        const yCenter1 = (0.22 + yNorm * basePlumeH + u1 * lenM * Math.max(0, upSlope) * 0.18 + wave1) * hScale;

        for (let ix = 0; ix < stepsX; ix++) {
          const sx0 = -1.0 + 2.0 * (ix / stepsX);
          const sx1 = -1.0 + 2.0 * ((ix + 1) / stepsX);
          const sm0 = 0.5 * (sx0 + sx1);
          const g0 = Math.exp(-2.1 * sm0 * sm0);
          const val0 = Math.min(1.0, intensity * decay0 * g0 * (1.05 - 0.25 * yNorm));
          const val1 = Math.min(1.0, intensity * decay1 * g0 * (1.05 - 0.25 * yNorm));
          const a0 = Math.max(0.01, sheetAlphaScale * decay0 * g0);
          const a1 = Math.max(0.01, sheetAlphaScale * decay1 * g0);

          const x00 = ex + sx0 * hw0, x10 = ex + sx1 * hw0;
          const x01 = ex + sx0 * hw1, x11 = ex + sx1 * hw1;

          heatColor(val0, tmpCol);
          const r0 = tmpCol[0], gC0 = tmpCol[1], b0 = tmpCol[2];
          heatColor(val1, tmpCol);
          const r1 = tmpCol[0], gC1 = tmpCol[1], b1 = tmpCol[2];

          sheets.push(
            x00, yCenter0, z0, 0,1,0, r0,gC0,b0,a0,
            x10, yCenter0, z0, 0,1,0, r0,gC0,b0,a0,
            x11, yCenter1, z1, 0,1,0, r1,gC1,b1,a1,
            x00, yCenter0, z0, 0,1,0, r0,gC0,b0,a0,
            x11, yCenter1, z1, 0,1,0, r1,gC1,b1,a1,
            x01, yCenter1, z1, 0,1,0, r1,gC1,b1,a1
          );
        }
      }
    }

    // Optional vertical centerline curtain to make 3D height unmistakable
    if (state.layers.curtain) {
      for (let iz = 0; iz < stepsZ; iz++) {
        const u0 = iz / stepsZ, u1 = (iz + 1) / stepsZ;
        const z0 = ez - 2.0 - u0 * lenM;
        const z1 = ez - 2.0 - u1 * lenM;
        const dec0 = Math.exp(-u0 * 1.15), dec1 = Math.exp(-u1 * 1.15);
        const top0 = (0.25 + basePlumeH * (1.0 + u0 * 0.45) + u0 * lenM * Math.max(0, upSlope) * 0.22) * hScale;
        const top1 = (0.25 + basePlumeH * (1.0 + u1 * 0.45) + u1 * lenM * Math.max(0, upSlope) * 0.22) * hScale;
        heatColor(Math.min(1.0, intensity * dec0), tmpCol);
        const r0 = tmpCol[0], g0 = tmpCol[1], b0 = tmpCol[2];
        heatColor(Math.min(1.0, intensity * dec1), tmpCol);
        const r1 = tmpCol[0], g1 = tmpCol[1], b1 = tmpCol[2];
        const a0 = 0.26 * dec0 * intensity, a1 = 0.26 * dec1 * intensity;
        sheets.push(
          ex, 0.12, z0, 1,0,0, r0,g0,b0,a0,
          ex, top0, z0, 1,0,0, r0,g0,b0,a0*0.4,
          ex, top1, z1, 1,0,0, r1,g1,b1,a1*0.4,
          ex, 0.12, z0, 1,0,0, r0,g0,b0,a0,
          ex, top1, z1, 1,0,0, r1,g1,b1,a1*0.4,
          ex, 0.12, z1, 1,0,0, r1,g1,b1,a1
        );
      }
    }

    // Counter-rotating helical wingtip + diffuser vortex ribbons
    if (state.layers.vortex) {
      const tipX = Math.max(0.7, washRadiusM * 0.46 * wScale);
      const twistRate = 0.35 + Math.min(2.5, (vortMag || 30.0) * 0.015);
      for (const side of [-1, 1]) {
        for (let iz = 0; iz < stepsZ; iz++) {
          const u0 = iz / stepsZ, u1 = (iz + 1) / stepsZ;
          const z0 = ez - 2.2 - u0 * lenM;
          const z1 = ez - 2.2 - u1 * lenM;
          const rad0 = 0.18 + 0.28 * u0;
          const rad1 = 0.18 + 0.28 * u1;
          const ph0 = u0 * 10.0 * twistRate - timeSec * 4.5;
          const ph1 = u1 * 10.0 * twistRate - timeSec * 4.5;
          const vx0 = ex + side * (tipX * (1.0 + 0.28 * u0)) + Math.cos(ph0) * rad0 * side;
          const vx1 = ex + side * (tipX * (1.0 + 0.28 * u1)) + Math.cos(ph1) * rad1 * side;
          const vy0 = (0.72 + basePlumeH * 0.35 * u0 + Math.sin(ph0) * rad0) * hScale;
          const vy1 = (0.72 + basePlumeH * 0.35 * u1 + Math.sin(ph1) * rad1) * hScale;
          const a0 = 0.80 * Math.exp(-u0 * 1.1) * Math.max(0.35, intensity);
          const a1 = 0.80 * Math.exp(-u1 * 1.1) * Math.max(0.35, intensity);
          vortices.push(vx0, Math.max(0.08, vy0), z0, 0,1,0, 0.35, 0.90, 1.0, a0);
          vortices.push(vx1, Math.max(0.08, vy1), z1, 0,1,0, 0.98, 0.62, 0.22, a1);
        }
      }
    }
  }

  function appendParticles(partsOut, ex, ez, lenM, washRadiusM, intensity, plumeHM, upwashDeg, dt) {
    if (!state.layers.particles || intensity <= 0.02 || lenM <= 1.0) return;
    const hScale = state.heightScale;
    const wScale = state.widthScale;
    const basePlumeH = Math.max(0.55, plumeHM > 0.1 ? plumeHM : 1.05);
    const upSlope = Math.tan(Math.max(0, Math.min(18, upwashDeg)) * Math.PI / 180.0);

    for (let i = 0; i < state.particles.length; i++) {
      const p = state.particles[i];
      p.u = (p.u + dt * 0.48 * p.spd) % 1.0;
      const u = p.u;
      const hw = Math.max(0.7, washRadiusM * wScale * (0.48 + 0.85 * Math.pow(u, 0.72)));
      const x = ex + p.lat * hw;
      const z = ez - 2.0 - u * lenM;
      const y = (0.18 + p.h * basePlumeH + u * lenM * upSlope * 0.18) * hScale;
      const dec = Math.exp(-u * 1.1);
      const val = Math.min(1.0, intensity * dec * Math.exp(-1.5 * p.lat * p.lat));
      heatColor(val, tmpCol);
      const a = 0.85 * dec * intensity;
      partsOut.push(x, y, z, 0,1,0, tmpCol[0], tmpCol[1], tmpCol[2], a);
      partsOut.push(x, y + 0.05, z - 1.1, 0,1,0, tmpCol[0], tmpCol[1], tmpCol[2], a * 0.35);
    }
  }

  function rebuildTrackMesh() {
    const key = `${DATA.meta.frames}_${state.heightScale.toFixed(2)}_${state.gain.toFixed(2)}_${state.metric}`;
    if (trackCacheKey === key) return;
    trackCacheKey = key;
    const c = DATA.cols;
    const n = c.t.length;
    const verts = [];
    const hs = state.heightScale;
    const halfW = 3.5;

    for (let i = 0; i < n - 1; i++) {
      const x0 = c.x[i], y0 = c.y[i] * hs, z0 = c.z[i];
      const x1 = c.x[i+1], y1 = c.y[i+1] * hs, z1 = c.z[i+1];
      let dx = x1 - x0, dz = z1 - z0;
      const len = Math.hypot(dx, dz) || 1;
      dx /= len; dz /= len;
      const nx = -dz * halfW, nz = dx * halfW;

      heatColor(metricStrength(c, i), tmpCol);
      const r0 = tmpCol[0], g0 = tmpCol[1], b0 = tmpCol[2];
      heatColor(metricStrength(c, i+1), tmpCol);
      const r1 = tmpCol[0], g1 = tmpCol[1], b1 = tmpCol[2];

      verts.push(
        x0 - nx, y0, z0 - nz, 0,1,0, r0,g0,b0, 0.88,
        x0 + nx, y0, z0 + nz, 0,1,0, r0,g0,b0, 0.88,
        x1 + nx, y1, z1 + nz, 0,1,0, r1,g1,b1, 0.88,
        x0 - nx, y0, z0 - nz, 0,1,0, r0,g0,b0, 0.88,
        x1 + nx, y1, z1 + nz, 0,1,0, r1,g1,b1, 0.88,
        x1 - nx, y1, z1 - nz, 0,1,0, r1,g1,b1, 0.88
      );
    }
    uploadMesh(meshTrack, verts);
  }

  // ---------------- DOM Wiring ----------------
  const metaBadge = document.getElementById("metaBadge");
  const scrubSlider = document.getElementById("scrubSlider");
  const playBtn = document.getElementById("playBtn");
  const speedBtn = document.getElementById("speedBtn");
  const loopChk = document.getElementById("loopChk");
  const timeReadout = document.getElementById("timeReadout");
  const rangeSlider = document.getElementById("rangeSlider");
  const rangeVal = document.getElementById("rangeVal");
  const autoScaleChk = document.getElementById("autoScaleChk");
  const heightScaleSlider = document.getElementById("heightScaleSlider");
  const heightScaleVal = document.getElementById("heightScaleVal");
  const widthScaleSlider = document.getElementById("widthScaleSlider");
  const widthScaleVal = document.getElementById("widthScaleVal");
  const gainSlider = document.getElementById("gainSlider");
  const gainVal = document.getElementById("gainVal");
  const metricSelect = document.getElementById("metricSelect");

  let lastBuiltGridR = -1;

  function applyDataset(newData) {
    DATA = newData;
    trackCacheKey = "";
    state.frameFloat = 0.0;
    const n = DATA.cols.t.length;
    scrubSlider.max = Math.max(0, n - 1);
    scrubSlider.value = 0;
    metaBadge.textContent = `${DATA.meta.player_car} | ${DATA.meta.track_id} (${n} frames)`;
    rebuildCars();
  }

  function setCameraPreset(preset) {
    if (preset === "top") {
      state.cam.yaw = 0.0; state.cam.pitch = 1.53; state.cam.dist = Math.max(40, state.rangeM * 1.15);
      state.cam.tx = 0; state.cam.ty = 0; state.cam.tz = 0;
    } else if (preset === "chase") {
      state.cam.yaw = 0.0; state.cam.pitch = 0.34; state.cam.dist = 34.0;
      state.cam.tx = 0; state.cam.ty = 1.2; state.cam.tz = 4.0;
    } else if (preset === "side") {
      state.cam.yaw = 1.57; state.cam.pitch = 0.14; state.cam.dist = Math.max(38, state.rangeM * 0.72);
      state.cam.tx = 0; state.cam.ty = 1.8; state.cam.tz = 2.0;
    } else {
      state.cam.yaw = 0.65; state.cam.pitch = 0.58; state.cam.dist = Math.max(48, state.rangeM * 0.85);
      state.cam.tx = 0; state.cam.ty = 1.0; state.cam.tz = 4.0;
    }
  }

  document.getElementById("modeLocalBtn").onclick = () => {
    state.mode = "local";
    document.getElementById("modeLocalBtn").classList.add("active");
    document.getElementById("modeTrackBtn").classList.remove("active");
    setCameraPreset("iso");
  };
  document.getElementById("modeTrackBtn").onclick = () => {
    state.mode = "track";
    document.getElementById("modeTrackBtn").classList.add("active");
    document.getElementById("modeLocalBtn").classList.remove("active");
    state.cam.tx = 0; state.cam.ty = 0; state.cam.tz = 0;
    state.cam.dist = 520.0; state.cam.pitch = 0.72; state.cam.yaw = 0.6;
  };
  document.getElementById("camTopBtn").onclick = () => setCameraPreset("top");
  document.getElementById("camChaseBtn").onclick = () => setCameraPreset("chase");
  document.getElementById("camSideBtn").onclick = () => setCameraPreset("side");
  document.getElementById("camIsoBtn").onclick = () => setCameraPreset("iso");
  document.getElementById("camResetBtn").onclick = () => setCameraPreset("iso");

  document.getElementById("collapseBtn").onclick = () => {
    const p = document.getElementById("controlsPanel");
    p.classList.toggle("collapsed");
  };

  playBtn.onclick = () => {
    state.playing = !state.playing;
    playBtn.textContent = state.playing ? "Pause" : "Play";
    playBtn.classList.toggle("active", state.playing);
  };
  const speeds = [0.25, 0.5, 1, 2, 4];
  speedBtn.onclick = () => {
    const idx = (speeds.indexOf(state.speedMul) + 1) % speeds.length;
    state.speedMul = speeds[idx];
    speedBtn.textContent = state.speedMul + "x";
  };
  loopChk.onchange = () => { state.loop = loopChk.checked; };
  scrubSlider.oninput = () => { state.frameFloat = parseFloat(scrubSlider.value) || 0; };

  rangeSlider.oninput = () => {
    state.autoScale = false;
    autoScaleChk.checked = false;
    state.rangeM = parseFloat(rangeSlider.value);
    rangeVal.textContent = Math.round(state.rangeM) + " m";
  };
  autoScaleChk.onchange = () => { state.autoScale = autoScaleChk.checked; };
  heightScaleSlider.oninput = () => {
    state.heightScale = parseFloat(heightScaleSlider.value);
    heightScaleVal.textContent = state.heightScale.toFixed(1) + "x";
  };
  widthScaleSlider.oninput = () => {
    state.widthScale = parseFloat(widthScaleSlider.value);
    widthScaleVal.textContent = state.widthScale.toFixed(2) + "x";
  };
  gainSlider.oninput = () => {
    state.gain = parseFloat(gainSlider.value);
    gainVal.textContent = state.gain.toFixed(1) + "x";
  };
  metricSelect.onchange = () => { state.metric = metricSelect.value; };

  document.getElementById("layerSheetsChk").onchange = e => state.layers.sheets = e.target.checked;
  document.getElementById("layerVortexChk").onchange = e => state.layers.vortex = e.target.checked;
  document.getElementById("layerParticlesChk").onchange = e => state.layers.particles = e.target.checked;
  document.getElementById("layerGridChk").onchange = e => state.layers.grid = e.target.checked;
  document.getElementById("layerCarsChk").onchange = e => state.layers.cars = e.target.checked;
  document.getElementById("layerCurtainChk").onchange = e => state.layers.curtain = e.target.checked;

  // ---------------- Mouse & Keyboard Orbit/Pan/Zoom ----------------
  let dragMode = 0, lastX = 0, lastY = 0;
  canvas.addEventListener("contextmenu", e => e.preventDefault());
  canvas.addEventListener("mousedown", e => {
    dragMode = (e.button === 2 || e.shiftKey) ? 2 : 1;
    lastX = e.clientX; lastY = e.clientY;
  });
  window.addEventListener("mouseup", () => { dragMode = 0; });
  window.addEventListener("mousemove", e => {
    if (!dragMode) return;
    const dx = e.clientX - lastX, dy = e.clientY - lastY;
    lastX = e.clientX; lastY = e.clientY;
    if (dragMode === 1) {
      state.cam.yaw -= dx * 0.007;
      state.cam.pitch = Math.max(0.06, Math.min(1.55, state.cam.pitch + dy * 0.007));
    } else {
      const panSpd = state.cam.dist * 0.0018;
      const cy = Math.cos(state.cam.yaw), sy = Math.sin(state.cam.yaw);
      state.cam.tx -= (dx * cy - dy * sy) * panSpd;
      state.cam.tz += (dx * sy + dy * cy) * panSpd;
    }
  });
  canvas.addEventListener("wheel", e => {
    e.preventDefault();
    const factor = e.deltaY > 0 ? 1.10 : 0.90;
    state.cam.dist = Math.max(8.0, Math.min(3500.0, state.cam.dist * factor));
  }, { passive: false });

  window.addEventListener("keydown", e => {
    if (e.code === "Space") {
      e.preventDefault();
      playBtn.click();
    } else if (e.code === "ArrowRight") {
      state.playing = false; playBtn.textContent = "Play"; playBtn.classList.remove("active");
      state.frameFloat = Math.min(DATA.cols.t.length - 1, Math.floor(state.frameFloat) + 1);
    } else if (e.code === "ArrowLeft") {
      state.playing = false; playBtn.textContent = "Play"; playBtn.classList.remove("active");
      state.frameFloat = Math.max(0, Math.floor(state.frameFloat) - 1);
    }
  });

  // ---------------- Drag & Drop CSV Parser ----------------
  const dropOverlay = document.getElementById("dropOverlay");
  window.addEventListener("dragover", e => { e.preventDefault(); dropOverlay.style.display = "flex"; });
  window.addEventListener("dragleave", () => { dropOverlay.style.display = "none"; });
  window.addEventListener("drop", e => {
    e.preventDefault();
    dropOverlay.style.display = "none";
    const file = e.dataTransfer.files && e.dataTransfer.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = ev => {
      try {
        const parsed = parseMainCsvClient(String(ev.target.result || ""));
        applyDataset(parsed);
      } catch (err) {
        showError("Could not parse dropped CSV: " + err.message);
      }
    };
    reader.readAsText(file);
  });

  function parseMainCsvClient(txt) {
    const lines = txt.split(/\r?\n/).filter(l => l.trim().length > 0);
    if (lines.length < 2) throw new Error("Not enough CSV rows.");
    const hdr = lines[0].split(",");
    const idx = {};
    hdr.forEach((h, i) => idx[h.trim()] = i);
    const total = lines.length - 1;
    const maxF = 1200;
    const pick = [];
    if (total > maxF) {
      const step = (total - 1) / (maxF - 1);
      for (let i = 0; i < maxF; i++) pick.push(lines[1 + Math.round(i * step)].split(","));
    } else {
      for (let i = 1; i < lines.length; i++) pick.push(lines[i].split(","));
    }
    const num = (row, k, def=0) => {
      const p = idx[k]; if (p === undefined) return def;
      const v = parseFloat(row[p]); return Number.isFinite(v) ? v : def;
    };
    const str = (row, k, def="") => {
      const p = idx[k]; return (p !== undefined && row[p]) ? row[p].trim() : def;
    };
    const r0 = pick[0];
    const meta = {
      track_id: str(r0, "track_id", "unknown"),
      player_car: str(r0, "player_car", "Car"),
      player_class: str(r0, "player_class", "formula"),
      width_m: num(r0, "width_m", 1.95),
      height_m: num(r0, "height_m", 1.15),
      length_m: num(r0, "length_m", 5.10),
      raw_rows: total, frames: pick.length,
    };
    let cx=0, cy=0, cz=0;
    pick.forEach(r => { cx += num(r,"pos_x"); cy += num(r,"pos_y"); cz += num(r,"pos_z"); });
    cx /= pick.length; cy /= pick.length; cz /= pick.length;
    const sectors = [], secMap = {};
    const cols = { t:[],spd:[],x:[],y:[],z:[],sec:[],fw:[],rw:[],flp:[],flr:[],sl:[],def:[],ti:[],upw:[],plh:[],fst:[],str:[],vort:[],dist:[],lat:[],wrad:[],srad:[],drs:[],roll:[],yaw:[],tdist:[],tfw:[],tdef:[] };
    pick.forEach((r, i) => {
      const sName = str(r, "track_sector", "Track");
      if (!(sName in secMap)) { secMap[sName] = sectors.length; sectors.push(sName); }
      cols.t.push(num(r,"sim_time_s", i*0.05));
      cols.spd.push(num(r,"speed_kmh"));
      cols.x.push(num(r,"pos_x")-cx); cols.y.push(num(r,"pos_y")-cy); cols.z.push(num(r,"pos_z")-cz);
      cols.sec.push(secMap[sName]);
      cols.fw.push(num(r,"front_wash_n")); cols.rw.push(num(r,"rear_wash_n"));
      cols.flp.push(num(r,"front_loss_pct")); cols.flr.push(num(r,"floor_loss_pct"));
      cols.sl.push(idx["total_slipstream_n"] !== undefined ? num(r,"total_slipstream_n") : num(r,"slipstream_n"));
      cols.def.push(num(r,"wake_deficit_pct")); cols.ti.push(num(r,"turb_intensity_pct"));
      cols.upw.push(num(r,"upwash_deg")); cols.plh.push(num(r,"diffuser_plume_h_m"));
      cols.fst.push(num(r,"floor_stall_pct")); cols.str.push(num(r,"strouhal_hz"));
      cols.vort.push(num(r,"vpm_vorticity")); cols.dist.push(num(r,"closest_dist_m",999));
      cols.lat.push(num(r,"wake_lat_offset_m")); cols.wrad.push(num(r,"wake_wash_radius_m",1.9));
      cols.srad.push(num(r,"wake_slip_radius_m",1.0)); cols.drs.push(num(r,"emit_drs")>=0.5?1:0);
      cols.roll.push(num(r,"roll_deg")); cols.yaw.push(num(r,"aero_yaw_deg"));
      cols.tdist.push(999); cols.tfw.push(0); cols.tdef.push(0);
    });
    return { meta, sectors, cols };
  }

  // ---------------- Telemetry DOM Refs ----------------
  const elSec = document.getElementById("sectorLbl");
  const elSpd = document.getElementById("stSpd");
  const elGap = document.getElementById("stGap");
  const elWash = document.getElementById("stWash");
  const elFloor = document.getElementById("stFloor");
  const elSlip = document.getElementById("stSlip");
  const elDef = document.getElementById("stDef");
  const elUpw = document.getElementById("stUpw");
  const elVort = document.getElementById("stVort");
  const elTrail = document.getElementById("stTrail");

  // ---------------- Main Render Loop ----------------
  applyDataset(DATA);
  let lastTs = performance.now();

  function resizeCanvas() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(canvas.clientWidth * dpr);
    const h = Math.floor(canvas.clientHeight * dpr);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w; canvas.height = h;
    }
    gl.viewport(0, 0, w, h);
  }

  function frameLoop(now) {
    requestAnimationFrame(frameLoop);
    const dt = Math.min(0.05, Math.max(0.001, (now - lastTs) * 0.001));
    lastTs = now;
    resizeCanvas();

    const c = DATA.cols;
    const n = c.t.length;
    if (!n) return;

    if (state.playing && n > 1) {
      const totalSpan = Math.max(0.5, c.t[n - 1] - c.t[0]);
      const avgDt = totalSpan / (n - 1);
      state.frameFloat += (dt * state.speedMul) / Math.max(0.005, avgDt);
      if (state.frameFloat >= n - 1) {
        if (state.loop) state.frameFloat = 0.0;
        else { state.frameFloat = n - 1; state.playing = false; playBtn.textContent = "Play"; playBtn.classList.remove("active"); }
      }
      scrubSlider.value = Math.floor(state.frameFloat);
    }

    const fi = Math.max(0, Math.min(n - 1, Math.floor(state.frameFloat)));
    const timeSec = c.t[fi] || 0;
    const hasLead = (c.dist[fi] < 95.0);
    const hasTrail = (c.tdist[fi] < 95.0);

    // Auto-scale local range cleanly
    if (state.mode === "local" && state.autoScale) {
      const needed = Math.max(36.0, hasLead ? c.dist[fi] * 2.1 : 45.0, hasTrail ? c.tdist[fi] * 2.0 : 36.0);
      const targetR = Math.min(140.0, Math.ceil(needed / 5.0) * 5.0);
      state.rangeM += (targetR - state.rangeM) * Math.min(1.0, dt * 4.0);
      rangeSlider.value = Math.round(state.rangeM);
      rangeVal.textContent = Math.round(state.rangeM) + " m";
    }

    // Update UI Readouts
    timeReadout.textContent = `${timeSec.toFixed(2)} s (${fi + 1} / ${n})`;
    elSec.textContent = DATA.sectors[c.sec[fi]] || "Track";
    elSpd.textContent = `${c.spd[fi].toFixed(1)} km/h`;
    elGap.textContent = hasLead ? `${c.dist[fi].toFixed(1)} m (Lat ${c.lat[fi] >= 0 ? "+" : ""}${c.lat[fi].toFixed(2)}m)` : "Clean Air";
    elWash.textContent = `${c.fw[fi].toFixed(0)} / ${c.rw[fi].toFixed(0)} N (-${c.flp[fi].toFixed(1)}%)`;
    elFloor.textContent = `${c.flr[fi].toFixed(1)}% / ${c.fst[fi].toFixed(0)}%`;
    elSlip.textContent = `${c.sl[fi].toFixed(0)} N`;
    elDef.textContent = `${c.def[fi].toFixed(1)}% / ${c.ti[fi].toFixed(0)}%`;
    elUpw.textContent = `${c.upw[fi] >= 0 ? "+" : ""}${c.upw[fi].toFixed(2)} deg / ${c.plh[fi].toFixed(2)} m`;
    elVort.textContent = `${c.str[fi].toFixed(1)} Hz / ${c.vort[fi].toFixed(1)}`;
    elTrail.textContent = hasTrail ? `${c.tdist[fi].toFixed(1)} m (${c.tfw[fi].toFixed(0)} N)` : "Clear";

    // Camera matrices
    const aspect = canvas.width / Math.max(1, canvas.height);
    mat4Perspective(mProj, 48.0 * Math.PI / 180.0, aspect, 0.5, 8000.0);

    let focusX = state.cam.tx, focusY = state.cam.ty, focusZ = state.cam.tz;
    if (state.mode === "track") {
      focusX = c.x[fi] + state.cam.tx;
      focusY = c.y[fi] * state.heightScale + state.cam.ty;
      focusZ = c.z[fi] + state.cam.tz;
    }

    const ex = focusX + state.cam.dist * Math.cos(state.cam.pitch) * Math.sin(state.cam.yaw);
    const ey = focusY + state.cam.dist * Math.sin(state.cam.pitch);
    const ez = focusZ + state.cam.dist * Math.cos(state.cam.pitch) * Math.cos(state.cam.yaw);
    mat4LookAt(mView, ex, ey, ez, focusX, focusY, focusZ, 0, 1, 0);
    mat4Mul(mMVP, mProj, mView);
    gl.uniformMatrix4fv(locMVP, false, mMVP);

    // Clear
    gl.clearColor(0.03, 0.06, 0.11, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

    if (state.mode === "local") {
      const roundedR = Math.round(state.rangeM);
      if (Math.abs(roundedR - lastBuiltGridR) >= 1) {
        buildLocalGrid(roundedR);
        lastBuiltGridR = roundedR;
      }

      // Pass 1: Opaque
      gl.depthMask(true);
      setModelTransform(0, 0, 0, 0, 0);
      drawMesh(meshGround, gl.TRIANGLES, false);
      if (state.layers.grid) {
        drawMesh(meshGrid, gl.LINES, false);
      }

      const leadZ = hasLead ? c.dist[fi] : 0.0;
      const leadX = hasLead ? c.lat[fi] : 0.0;
      const trailZ = hasTrail ? -c.tdist[fi] : 0.0;
      const pRoll = (c.roll[fi] || 0) * Math.PI / 180.0;
      const pYaw = (c.yaw[fi] || 0) * Math.PI / 180.0 * 0.4;

      if (state.layers.cars) {
        setModelTransform(0, 0, 0, pYaw, pRoll);
        drawMesh(meshCarPlayer, gl.TRIANGLES, true);
        if (hasLead) {
          setModelTransform(leadX, 0, leadZ, 0, 0);
          drawMesh(meshCarLead, gl.TRIANGLES, true);
        }
        if (hasTrail) {
          setModelTransform(0, 0, trailZ, 0, 0);
          drawMesh(meshCarTrail, gl.TRIANGLES, true);
        }
      }

      // Pass 2: Translucent Volumetric Plumes, Vortices & Particles
      const sheets = [];
      const vortices = [];
      const parts = [];
      const wakeInt = metricStrength(c, fi);
      const R = state.rangeM;

      if (hasLead) {
        const lenLead = Math.min(R * 0.92, Math.max(22.0, c.dist[fi] + 18.0));
        appendWakePlume(sheets, vortices, leadX, leadZ, lenLead, c.wrad[fi], Math.max(0.28, wakeInt), c.upw[fi], c.plh[fi], c.str[fi], c.vort[fi], timeSec);
        appendParticles(parts, leadX, leadZ, lenLead, c.wrad[fi], Math.max(0.30, wakeInt), c.plh[fi], c.upw[fi], dt);
      }

      // Player's own emitted wake downstream toward Trail car / rear boundary
      const playerWakeInt = hasTrail ? Math.max(0.32, (c.tfw[fi] || 400) / 1400.0) : Math.max(0.26, (c.spd[fi] / 300.0) * 0.72 * state.gain);
      const lenPlayer = Math.min(R * 0.85, hasTrail ? (c.tdist[fi] + 12.0) : R * 0.78);
      appendWakePlume(sheets, vortices, 0, 0, lenPlayer, Math.max(1.8, DATA.meta.width_m * 0.95), playerWakeInt, Math.max(1.2, c.upw[fi]), Math.max(0.85, c.plh[fi]), c.str[fi] || 7.5, c.vort[fi] || 35.0, timeSec);

      gl.depthMask(false);
      setModelTransform(0, 0, 0, 0, 0);
      if (state.layers.sheets && sheets.length) {
        uploadMesh(meshSheets, sheets);
        drawMesh(meshSheets, gl.TRIANGLES, false);
      }
      if (state.layers.vortex && vortices.length) {
        uploadMesh(meshVortex, vortices);
        drawMesh(meshVortex, gl.LINES, false);
      }
      if (state.layers.particles && parts.length) {
        uploadMesh(meshParticles, parts);
        drawMesh(meshParticles, gl.LINES, false);
      }
      gl.depthMask(true);

    } else {
      // Track 3D Replay Mode
      rebuildTrackMesh();
      gl.depthMask(true);
      setModelTransform(0, 0, 0, 0, 0);
      drawMesh(meshTrack, gl.TRIANGLES, false);

      // Compute heading tangent along track
      const nextI = Math.min(n - 1, fi + 1);
      const prevI = Math.max(0, fi - 1);
      const tx = c.x[nextI] - c.x[prevI];
      const tz = c.z[nextI] - c.z[prevI];
      const tLen = Math.hypot(tx, tz) || 1;
      const fx = tx / tLen, fz = tz / tLen;
      const yawHeading = Math.atan2(fx, fz);

      const py = c.y[fi] * state.heightScale;
      if (state.layers.cars) {
        setModelTransform(c.x[fi], py + 0.15, c.z[fi], yawHeading, 0);
        drawMesh(meshCarPlayer, gl.TRIANGLES, true);
        if (hasLead) {
          setModelTransform(c.x[fi] + fx * c.dist[fi] - fz * c.lat[fi], py + 0.15, c.z[fi] + fz * c.dist[fi] + fx * c.lat[fi], yawHeading, 0);
          drawMesh(meshCarLead, gl.TRIANGLES, true);
        }
      }
    }
  }

  requestAnimationFrame(frameLoop);
})();
</script>
</body>
</html>
"""


def generate_html(data: dict, out_path: Path):
    payload = json.dumps(data, separators=(",", ":"))
    html = HTML_TEMPLATE.replace("__TRUEWAKE_JSON_DATA__", payload)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")


def run_self_test() -> int:
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        main_csv = td_path / "truewake_telemetry.csv"
        multi_csv = td_path / "truewake_multicar.csv"
        out_html = td_path / "truewake_3d_wake_map.html"

        with open(main_csv, "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow([
                "sim_time_s", "track_id", "speed_kmh", "player_car", "player_class",
                "width_m", "height_m", "length_m", "front_wash_n", "rear_wash_n",
                "front_loss_pct", "floor_loss_pct", "total_slipstream_n", "wake_deficit_pct",
                "turb_intensity_pct", "upwash_deg", "diffuser_plume_h_m", "floor_stall_pct",
                "strouhal_hz", "vpm_vorticity", "closest_dist_m", "wake_lat_offset_m",
                "wake_wash_radius_m", "wake_slip_radius_m", "emit_drs", "roll_deg",
                "aero_yaw_deg", "pos_x", "pos_y", "pos_z", "track_sector",
            ])
            for i in range(60):
                ang = i * 0.05
                w.writerow([
                    f"{10.0 + i * 0.05:.3f}", "spa", f"{240.0 + i * 0.5:.1f}", "Test Formula", "formula",
                    "1.95", "1.15", "5.10", f"{850.0 + 300 * math.sin(ang):.1f}", "720.0",
                    "24.5", "19.2", "310.0", "6.8",
                    "38.0", "1.45", "1.12", "4.0",
                    "8.2", "42.0", f"{14.0 + 4 * math.sin(ang):.2f}", f"{0.4 * math.cos(ang):.3f}",
                    "2.25", "0.95", "0", "0.3",
                    "-0.4", f"{math.sin(ang) * 80.0:.2f}", f"{i * 0.15:.2f}", f"{math.cos(ang) * 80.0:.2f}", "Kemmel",
                ])

        with open(multi_csv, "w", encoding="utf-8", newline="") as f:
            w = csv.writer(f)
            w.writerow(["sim_time_s", "role", "emitter_dist_m", "front_wash_n", "wake_deficit_pct"])
            for i in range(30):
                w.writerow([f"{10.0 + i * 0.10:.3f}", "TRAIL", "16.5", "620.0", "5.1"])

        data = build_dataset_from_csv(main_csv, multi_csv, max_frames=1200)
        assert data["meta"]["frames"] == 60
        assert len(data["cols"]["t"]) == 60
        assert data["cols"]["tdist"][0] == 16.5
        generate_html(data, out_html)
        html_text = out_html.read_text(encoding="utf-8")
        assert "TrueWake 3D Wake Map" in html_text
        assert "__TRUEWAKE_JSON_DATA__" not in html_text
        assert "gl.getContext" not in html_text and 'getContext("webgl"' in html_text
        print(f"WAKE_3D_VIEWER_SELF_TEST=PASS frames={data['meta']['frames']} bytes={len(html_text)}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="TrueWake Standalone 3D Wake Map Viewer")
    parser.add_argument("--main", type=str, default=str(_default_logs_dir() / "truewake_telemetry.csv"))
    parser.add_argument("--multi", type=str, default=str(_default_logs_dir() / "truewake_multicar.csv"))
    parser.add_argument("--out", type=str, default=str(_default_logs_dir() / "truewake_3d_wake_map.html"))
    parser.add_argument("--max-frames", type=int, default=1200)
    parser.add_argument("--no-open", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    main_path = Path(args.main)
    if not main_path.is_file():
        print(f"[TrueWake 3D] Telemetry CSV not found: {main_path}")
        print("[TrueWake 3D] Record a session first in TrueWake -> Tests & Logs -> Record CSV Telemetry.")
        return 1

    multi_path = Path(args.multi) if args.multi else None
    data = build_dataset_from_csv(main_path, multi_path, max_frames=max(60, args.max_frames))
    out_path = Path(args.out)
    generate_html(data, out_path)
    kb = out_path.stat().st_size / 1024.0
    print(f"[TrueWake 3D] Built 3D Wake Map: {out_path} ({kb:.1f} KB | {data['meta']['frames']} frames from {data['meta']['raw_rows']} rows)")
    if not args.no_open:
        webbrowser.open(out_path.resolve().as_uri())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
