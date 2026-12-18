"""
TrueWake v5.0 Interactive Post-Run HTML Telemetry Analyzer
Reads TrueWake dual CSV telemetry (230 main cols + 64 multi-car cols), computes
porpoising FFT spectra and binned wake-gap statistics with NumPy, and generates
a self-contained interactive HTML5 Canvas dashboard (zero external CDN scripts).
"""

import argparse
import csv
import json
import math
import os
import tempfile
import webbrowser
from pathlib import Path
import numpy as np


def _default_logs_dir() -> Path:
    return Path(os.path.expandvars(r"%USERPROFILE%\Documents\Assetto Corsa\logs"))


def _read_csv_cols(path: Path):
    cols = {}
    with open(path, "r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return {}, 0
        for name in reader.fieldnames:
            cols[name] = []
        n = 0
        for row in reader:
            n += 1
            for name in reader.fieldnames:
                val = row.get(name, "")
                cols[name].append(val)
    return cols, n


def _to_float_arr(cols, key: str, n: int, default: float = 0.0) -> np.ndarray:
    raw = cols.get(key)
    if not raw:
        return np.full(n, default, dtype=np.float64)
    out = np.empty(n, dtype=np.float64)
    for i, s in enumerate(raw):
        try:
            v = float(s)
            out[i] = v if math.isfinite(v) else default
        except Exception:
            out[i] = default
    return out


def _pick_float_arr(cols, keys, n: int, default: float = 0.0, scale: float = 1.0) -> np.ndarray:
    for k, mul in keys:
        if k in cols:
            return _to_float_arr(cols, k, n, default) * mul
    return np.full(n, default, dtype=np.float64)


def compute_analysis(main_csv: Path, multi_csv: Path = None):
    cols, n = _read_csv_cols(main_csv)
    if n < 5:
        raise ValueError(f"CSV has too few rows ({n}): {main_csv}")

    t = _to_float_arr(cols, "sim_time_s", n)
    t_rel = t - t[0]
    spd = _pick_float_arr(cols, [("speed_kmh", 1.0), ("player_speed_kmh", 1.0)], n)
    gap = _to_float_arr(cols, "closest_dist_m", n, 999.0)
    fw = _to_float_arr(cols, "front_wash_n", n)
    rw = _to_float_arr(cols, "rear_wash_n", n)
    slip = _to_float_arr(cols, "slipstream_n", n)
    bal = _to_float_arr(cols, "aero_balance_front_pct", n)
    stall = _to_float_arr(cols, "floor_stall_pct", n)
    rh_f = _pick_float_arr(cols, [("front_rh_mm", 1.0), ("front_rh_m", 1000.0)], n)
    rh_r = _pick_float_arr(cols, [("rear_rh_mm", 1.0), ("rear_rh_m", 1000.0)], n)
    f_load = _to_float_arr(cols, "front_tyre_load_n", n)
    r_load = _to_float_arr(cols, "rear_tyre_load_n", n)
    deficit = _to_float_arr(cols, "wake_deficit_pct", n)
    m_roll = _pick_float_arr(cols, [("aero_roll_nm", 1.0), ("aero_roll_moment_nm", 1.0)], n)
    m_pitch = _pick_float_arr(cols, [("aero_pitch_nm", 1.0), ("aero_pitch_moment_nm", 1.0)], n)
    m_yaw = _pick_float_arr(cols, [("aero_yaw_nm", 1.0), ("aero_yaw_moment_nm", 1.0)], n)
    c_fl = _to_float_arr(cols, "cmd_fl_lift_n", n)
    c_fr = _to_float_arr(cols, "cmd_fr_lift_n", n)
    water = _pick_float_arr(cols, [("water_temp_c", 1.0), ("sim_water_temp_c", 1.0)], n, 90.0)
    brk_fade = _to_float_arr(cols, "brake_fade_pct", n)
    tyre_heat = _to_float_arr(cols, "tyre_dirty_heat_c", n)
    plank = _to_float_arr(cols, "plank_wear_mm", n)
    wall_p = _pick_float_arr(cols, [("wall_prox_pct", 1.0), ("wall_proximity_pct", 1.0)], n)

    dt_med = float(np.median(np.diff(t))) if n > 2 else 0.05
    hz = (1.0 / dt_med) if dt_med > 1e-4 else 20.0

    # Downsample time series cleanly to <= 600 points for crisp fast HTML canvas charts
    stride = max(1, n // 600)
    idx_ds = np.arange(0, n, stride)

    # 1) Binned Follow Gap (2m..50m) -> Avg DF Loss & Aero Balance
    gap_bins = list(range(4, 52, 4))
    gap_labels, gap_fw, gap_rw, gap_bal, gap_slip = [], [], [], [], []
    for gb in gap_bins:
        mask = (gap >= gb - 2) & (gap < gb + 2) & (spd > 60.0)
        gap_labels.append(f"{gb}m")
        if np.any(mask):
            gap_fw.append(round(float(np.mean(fw[mask])), 1))
            gap_rw.append(round(float(np.mean(rw[mask])), 1))
            gap_bal.append(round(float(np.mean(bal[mask])), 2))
            gap_slip.append(round(float(np.mean(slip[mask])), 1))
        else:
            gap_fw.append(0.0)
            gap_rw.append(0.0)
            gap_bal.append(0.0)
            gap_slip.append(0.0)

    # 2) Porpoising FFT on Front Ride Height (>80 km/h)
    fft_freqs, fft_mag_f, fft_mag_r = [], [], []
    hi_spd = np.where(spd > 80.0)[0]
    fft_peak_hz = 0.0
    if len(hi_spd) >= 16 and hz > 2.0:
        sig_f = rh_f[hi_spd] - np.mean(rh_f[hi_spd])
        sig_r = rh_r[hi_spd] - np.mean(rh_r[hi_spd])
        win = np.hanning(len(sig_f))
        spec_f = np.abs(np.fft.rfft(sig_f * win)) / max(1.0, len(sig_f) * 0.5)
        spec_r = np.abs(np.fft.rfft(sig_r * win)) / max(1.0, len(sig_r) * 0.5)
        freqs = np.fft.rfftfreq(len(sig_f), d=1.0 / hz)
        keep = (freqs >= 0.4) & (freqs <= min(25.0, hz * 0.49))
        if np.any(keep):
            fk = freqs[keep]
            mf = spec_f[keep]
            mr = spec_r[keep]
            step_f = max(1, len(fk) // 80)
            fft_freqs = [round(float(x), 2) for x in fk[::step_f]]
            fft_mag_f = [round(float(x), 3) for x in mf[::step_f]]
            fft_mag_r = [round(float(x), 3) for x in mr[::step_f]]
            fft_peak_hz = float(fk[int(np.argmax(mf + mr))])

    # 3) Multi-car summary table
    pack_rows = []
    if multi_csv and multi_csv.exists():
        mcols, mn = _read_csv_cols(multi_csv)
        if mn > 0 and ("car_index" in mcols or "car_idx" in mcols):
            cids = mcols.get("car_index") or mcols.get("car_idx")
            names = mcols.get("car_name", [""] * mn)
            roles = mcols.get("role", ["AI"] * mn)
            m_sp = _to_float_arr(mcols, "speed_kmh", mn)
            m_fw = _to_float_arr(mcols, "front_wash_n", mn)
            m_rw = _to_float_arr(mcols, "rear_wash_n", mn)
            m_sl = _to_float_arr(mcols, "slipstream_n", mn)
            m_def = _to_float_arr(mcols, "wake_deficit_pct", mn)
            m_wt = _to_float_arr(mcols, "water_temp_c", mn, 90.0)

            seen = {}
            for i in range(mn):
                cid = str(cids[i])
                if cid not in seen:
                    seen[cid] = {"name": names[i], "role": roles[i], "idx": []}
                seen[cid]["idx"].append(i)
            for cid, info in seen.items():
                ix = np.array(info["idx"], dtype=np.int32)
                pack_rows.append({
                    "carIdx": cid,
                    "name": info["name"],
                    "role": info["role"],
                    "samples": len(ix),
                    "avgSpeed": round(float(np.mean(m_sp[ix])), 1),
                    "peakFrontWash": round(float(np.max(m_fw[ix])), 0),
                    "peakRearWash": round(float(np.max(m_rw[ix])), 0),
                    "peakSlip": round(float(np.max(m_sl[ix])), 0),
                    "avgDeficit": round(float(np.mean(m_def[ix])), 1),
                    "peakWaterC": round(float(np.max(m_wt[ix])), 1),
                })

    kpis = {
        "samples": n,
        "durationSec": round(float(t_rel[-1]), 1),
        "sampleHz": round(hz, 1),
        "peakSpeedKmh": round(float(np.max(spd)), 1),
        "peakFrontWashN": round(float(np.max(fw)), 0),
        "peakRearWashN": round(float(np.max(rw)), 0),
        "peakSlipN": round(float(np.max(slip)), 0),
        "maxStallPct": round(float(np.max(stall)), 1),
        "fftPeakHz": round(fft_peak_hz, 2),
        "peakWaterC": round(float(np.max(water)), 1),
        "maxBrakeFadePct": round(float(np.max(brk_fade)), 1),
        "maxTyreHeatC": round(float(np.max(tyre_heat)), 2),
        "maxPlankWearMm": round(float(np.max(plank)), 3),
        "maxWallProxPct": round(float(np.max(wall_p)), 1),
        "packCars": len(pack_rows),
    }

    payload = {
        "kpis": kpis,
        "time": [round(float(x), 2) for x in t_rel[idx_ds]],
        "speed": [round(float(x), 1) for x in spd[idx_ds]],
        "frontWash": [round(float(x), 1) for x in fw[idx_ds]],
        "rearWash": [round(float(x), 1) for x in rw[idx_ds]],
        "slipstream": [round(float(x), 1) for x in slip[idx_ds]],
        "deficit": [round(float(x), 1) for x in deficit[idx_ds]],
        "frontLoad": [round(float(x), 0) for x in f_load[idx_ds]],
        "rearLoad": [round(float(x), 0) for x in r_load[idx_ds]],
        "rollNm": [round(float(x), 0) for x in m_roll[idx_ds]],
        "pitchNm": [round(float(x), 0) for x in m_pitch[idx_ds]],
        "yawNm": [round(float(x), 0) for x in m_yaw[idx_ds]],
        "cmdFL": [round(float(x), 0) for x in c_fl[idx_ds]],
        "cmdFR": [round(float(x), 0) for x in c_fr[idx_ds]],
        "waterC": [round(float(x), 1) for x in water[idx_ds]],
        "brakeFade": [round(float(x), 1) for x in brk_fade[idx_ds]],
        "tyreHeat": [round(float(x), 2) for x in tyre_heat[idx_ds]],
        "plankMm": [round(float(x), 3) for x in plank[idx_ds]],
        "gapLabels": gap_labels,
        "gapFrontWash": gap_fw,
        "gapRearWash": gap_rw,
        "gapBal": gap_bal,
        "gapSlip": gap_slip,
        "fftFreqs": fft_freqs,
        "fftMagF": fft_mag_f,
        "fftMagR": fft_mag_r,
        "packRows": pack_rows,
    }
    return payload


def render_html(payload: dict, out_html: Path):
    data_json = json.dumps(payload)
    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>TrueWake v5.0 Post-Run Telemetry Dashboard</title>
<style>
  body {{ font-family: system-ui, -apple-system, Segoe UI, sans-serif; background:#0d1117; color:#e6edf3; margin:0; padding:24px; }}
  h1 {{ margin:0 0 6px; font-size:22px; color:#58a6ff; }}
  .sub {{ color:#8b949e; margin-bottom:20px; font-size:13px; }}
  .kpis {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(160px,1fr)); gap:10px; margin-bottom:20px; }}
  .kpi {{ background:#161b22; border:1px solid #30363d; border-radius:8px; padding:12px; }}
  .kpi .lbl {{ font-size:11px; color:#8b949e; text-transform:uppercase; }}
  .kpi .val {{ font-size:20px; font-weight:700; margin-top:4px; color:#f0f6fc; }}
  .grid {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(520px,1fr)); gap:16px; }}
  .card {{ background:#161b22; border:1px solid #30363d; border-radius:8px; padding:14px; }}
  .card h2 {{ margin:0 0 10px; font-size:14px; color:#79c0ff; }}
  canvas {{ width:100%; height:240px; background:#0b0e14; border-radius:6px; display:block; }}
  table {{ width:100%; border-collapse:collapse; font-size:12px; margin-top:6px; }}
  th, td {{ border-bottom:1px solid #21262d; padding:6px 8px; text-align:left; }}
  th {{ color:#8b949e; font-weight:600; }}
</style>
</head>
<body>
<h1>TrueWake v5.0 Post-Run Aerodynamic Telemetry Report</h1>
<div class="sub" id="subtitle"></div>
<div class="kpis" id="kpis"></div>
<div class="grid">
  <div class="card"><h2>1. Dirty Air &amp; Slipstream vs. Follow Gap</h2><canvas id="cGap"></canvas></div>
  <div class="card"><h2>2. Porpoising Ride-Height FFT Spectrum</h2><canvas id="cFft"></canvas></div>
  <div class="card"><h2>3. Speed &amp; Axle Loads vs. Wake Deficit</h2><canvas id="cLoad"></canvas></div>
  <div class="card"><h2>4. 6-DOF Aero Moments (Roll / Pitch / Yaw Nm) &amp; FL/FR Lift</h2><canvas id="c6dof"></canvas></div>
  <div class="card"><h2>5. Thermal &amp; Endurance (Water C, Brake Fade %, Tyre Heat, Plank)</h2><canvas id="cTherm"></canvas></div>
  <div class="card"><h2>6. Multi-Car Pack Telemetry Summary (24-Slot Engine)</h2><div id="packTable"></div></div>
</div>
<script>
const D = {data_json};
document.getElementById('subtitle').textContent =
  `Samples: ${{D.kpis.samples}} (${{D.kpis.durationSec}} s @ ~${{D.kpis.sampleHz}} Hz) | Peak Speed: ${{D.kpis.peakSpeedKmh}} km/h | Dominant Porpoise FFT: ${{D.kpis.fftPeakHz}} Hz`;

const kpiDefs = [
  ['Peak Front Wash', D.kpis.peakFrontWashN + ' N'],
  ['Peak Rear Wash', D.kpis.peakRearWashN + ' N'],
  ['Peak Slipstream', D.kpis.peakSlipN + ' N'],
  ['Max Floor Stall', D.kpis.maxStallPct + ' %'],
  ['Porpoise Peak', D.kpis.fftPeakHz + ' Hz'],
  ['Peak Water Temp', D.kpis.peakWaterC + ' C'],
  ['Max Brake Fade', D.kpis.maxBrakeFadePct + ' %'],
  ['Tyre Dirty Heat', '+' + D.kpis.maxTyreHeatC + ' C'],
  ['Plank Wear', D.kpis.maxPlankWearMm + ' mm'],
  ['Pack Cars Logged', String(D.kpis.packCars)]
];
document.getElementById('kpis').innerHTML = kpiDefs.map(([l,v]) =>
  `<div class="kpi"><div class="lbl">${{l}}</div><div class="val">${{v}}</div></div>`).join('');

function drawSeries(id, xArr, seriesList) {{
  const c = document.getElementById(id);
  const w = c.width = 640, h = c.height = 240;
  const ctx = c.getContext('2d');
  ctx.clearRect(0,0,w,h);
  const padL=48, padR=14, padT=22, padB=24, pw=w-padL-padR, ph=h-padT-padB;
  let ymin=Infinity, ymax=-Infinity;
  seriesList.forEach(s => s.data.forEach(v => {{ if(v<ymin)ymin=v; if(v>ymax)ymax=v; }}));
  if(!isFinite(ymin) || ymin===ymax){{ ymin=(ymin||0)-1; ymax=(ymax||0)+1; }}
  ctx.strokeStyle='#21262d'; ctx.lineWidth=1;
  for(let g=0;g<=4;g++){{
    const y=padT+(ph*g/4);
    ctx.beginPath(); ctx.moveTo(padL,y); ctx.lineTo(w-padR,y); ctx.stroke();
    ctx.fillStyle='#8b949e'; ctx.font='10px sans-serif';
    ctx.fillText((ymax-(ymax-ymin)*g/4).toFixed(0), 4, y+3);
  }}
  seriesList.forEach((s, si) => {{
    ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.beginPath();
    s.data.forEach((v, i) => {{
      const px = padL + (i / Math.max(1, s.data.length - 1)) * pw;
      const py = padT + (1 - (v - ymin) / (ymax - ymin)) * ph;
      if(i===0) ctx.moveTo(px,py); else ctx.lineTo(px,py);
    }});
    ctx.stroke();
    ctx.fillStyle = s.color; ctx.font='11px sans-serif';
    ctx.fillText(s.label, padL + si*135, 14);
  }});
}}

drawSeries('cGap', D.gapLabels, [
  {{label:'Front Wash (N)', data:D.gapFrontWash, color:'#f85149'}},
  {{label:'Rear Wash (N)', data:D.gapRearWash, color:'#d29922'}},
  {{label:'Slipstream (N)', data:D.gapSlip, color:'#58a6ff'}}
]);
drawSeries('cFft', D.fftFreqs, [
  {{label:'Front RH FFT (mm)', data:D.fftMagF, color:'#3fb950'}},
  {{label:'Rear RH FFT (mm)', data:D.fftMagR, color:'#a371f7'}}
]);
drawSeries('cLoad', D.time, [
  {{label:'Speed (km/h)', data:D.speed, color:'#58a6ff'}},
  {{label:'Front Load (N)', data:D.frontLoad, color:'#f85149'}},
  {{label:'Rear Load (N)', data:D.rearLoad, color:'#d29922'}}
]);
drawSeries('c6dof', D.time, [
  {{label:'Roll (Nm)', data:D.rollNm, color:'#79c0ff'}},
  {{label:'Pitch (Nm)', data:D.pitchNm, color:'#3fb950'}},
  {{label:'FL Wash (N)', data:D.cmdFL, color:'#f85149'}},
  {{label:'FR Wash (N)', data:D.cmdFR, color:'#d29922'}}
]);
drawSeries('cTherm', D.time, [
  {{label:'Water (C)', data:D.waterC, color:'#f85149'}},
  {{label:'Brake Fade (%)', data:D.brakeFade, color:'#d29922'}},
  {{label:'Tyre Heat (+C)', data:D.tyreHeat, color:'#3fb950'}}
]);

const pt = document.getElementById('packTable');
if (D.packRows.length === 0) {{
  pt.innerHTML = '<div style="color:#8b949e;padding:10px;">No multicar CSV rows found in this run.</div>';
}} else {{
  pt.innerHTML = '<table><tr><th>Idx</th><th>Role</th><th>Car</th><th>Avg Spd</th><th>Peak F Wash</th><th>Peak Slip</th><th>Peak Water</th></tr>' +
    D.packRows.slice(0, 12).map(r => `<tr><td>${{r.carIdx}}</td><td>${{r.role}}</td><td>${{r.name}}</td><td>${{r.avgSpeed}}</td><td>${{r.peakFrontWash}} N</td><td>${{r.peakSlip}} N</td><td>${{r.peakWaterC}} C</td></tr>`).join('') +
    '</table>';
}}
</script>
</body>
</html>"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html, encoding="utf-8")


def run_self_test():
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        main_p = td / "truewake_telemetry.csv"
        multi_p = td / "truewake_multicar.csv"
        out_p = td / "truewake_report.html"

        main_cols = [
            "sim_time_s", "player_speed_kmh", "closest_dist_m", "front_wash_n", "rear_wash_n",
            "slipstream_n", "aero_balance_front_pct", "floor_stall_pct", "front_rh_mm", "rear_rh_mm",
            "front_tyre_load_n", "rear_tyre_load_n", "wake_deficit_pct", "aero_roll_moment_nm",
            "aero_pitch_moment_nm", "aero_yaw_moment_nm", "cmd_fl_lift_n", "cmd_fr_lift_n",
            "sim_water_temp_c", "brake_fade_pct", "tyre_dirty_heat_c", "plank_wear_mm", "wall_proximity_pct"
        ]
        with open(main_p, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(main_cols)
            for i in range(120):
                t = i * 0.05
                w.writerow([
                    f"{t:.2f}", f"{240 + 20*math.sin(t):.1f}", f"{8.0 + (i % 20)*1.5:.1f}",
                    f"{1100 + 200*math.sin(t):.1f}", f"{700 + 120*math.cos(t):.1f}", f"{850:.1f}",
                    "41.2", f"{15.0 + 10*math.sin(t*2):.1f}",
                    f"{12.0 + 3.5*math.sin(2*math.pi*4.5*t):.2f}", f"{26.0 + 2.5*math.sin(2*math.pi*4.5*t):.2f}",
                    "6200", "7400", "18.5", "420", "-610", "180", "580", "510",
                    f"{96.0 + t*0.5:.1f}", f"{4.5 + t*0.2:.1f}", "3.2", f"{0.05 + t*0.01:.3f}", "22.0"
                ])

        with open(multi_p, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["car_idx", "car_name", "role", "speed_kmh", "front_wash_n", "rear_wash_n", "slipstream_n", "wake_deficit_pct", "water_temp_c"])
            for i in range(20):
                w.writerow([0, "rss_formula_hybrid_2020", "PLAYER", 245, 1100, 720, 840, 18.0, 99.5])
                w.writerow([1, "ks_ferrari_sf70h", "LEAD", 246, 0, 0, 0, 0.0, 91.0])

        payload = compute_analysis(main_p, multi_p)
        render_html(payload, out_p)
        txt = out_p.read_text(encoding="utf-8")
        assert len(txt) > 3000 and payload["kpis"]["fftPeakHz"] > 3.5 and payload["kpis"]["packCars"] == 2
        print(f"ANALYZER_SELF_TEST=PASS samples={payload['kpis']['samples']} fftPeak={payload['kpis']['fftPeakHz']}Hz htmlBytes={len(txt)}")


def main():
    ap = argparse.ArgumentParser(description="TrueWake v5.0 Post-Run Telemetry Analyzer")
    ap.add_argument("--csv", help="Path to truewake_telemetry.csv")
    ap.add_argument("--multi", help="Path to truewake_multicar.csv")
    ap.add_argument("--out", help="Output HTML report path")
    ap.add_argument("--no-open", action="store_true", help="Do not auto-open browser")
    ap.add_argument("--self-test", action="store_true", help="Verify analyzer on synthetic dual CSV")
    args = ap.parse_args()

    if args.self_test:
        run_self_test()
        return

    logs_dir = _default_logs_dir()
    main_csv = Path(args.csv) if args.csv else (logs_dir / "truewake_telemetry.csv")
    multi_csv = Path(args.multi) if args.multi else (logs_dir / "truewake_multicar.csv")
    out_html = Path(args.out) if args.out else (logs_dir / "truewake_report.html")

    if not main_csv.exists():
        print(f"[ERROR] Telemetry CSV not found: {main_csv}", file=sys.stderr)
        print("Record a session in TrueWake first, or pass --csv <path>.", file=sys.stderr)
        sys.exit(1)

    payload = compute_analysis(main_csv, multi_csv)
    render_html(payload, out_html)
    print(f"REPORT_GENERATED={out_html} (samples={payload['kpis']['samples']}, packCars={payload['kpis']['packCars']})")
    if not args.no_open:
        webbrowser.open(out_html.resolve().as_uri())


if __name__ == "__main__":
    import sys
    main()
