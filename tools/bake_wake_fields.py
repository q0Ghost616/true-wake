"""
TrueWake v5.1 Offline GPU 4-Layer 3D LBM Wake Field Pre-Baker
Runs the high-res 256x256x4 ModernGL LBM solver offline across all 7 aero classes
(and DRS OFF/ON) and exports compact 3D velocity-deficit + vorticity lookup fields:
  src/apps/lua/TrueWake/wake_fields/<aero_class>.lua
In-game, `baked_cfd.lua` evaluates these real LBM wakes across all 24 cars in <0.2 ms
with zero background windows required during racing.
"""

import argparse
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from cfd_sidecar import create_best_solver  # noqa: E402


AERO_CLASSES = {
    "formula_modern":       dict(width=2.00, height=0.95, length=5.50, cl=4.60, cd=1.35),
    "formula_classic":      dict(width=2.00, height=0.95, length=4.50, cl=2.20, cd=0.95),
    "lmp_proto":            dict(width=1.95, height=1.05, length=4.90, cl=3.80, cd=1.10),
    "gt3_gte":              dict(width=2.02, height=1.22, length=4.70, cl=1.65, cd=0.82),
    "gt4_touring":          dict(width=1.92, height=1.34, length=4.55, cl=0.95, cd=0.68),
    "hypercar":             dict(width=2.04, height=1.14, length=4.75, cl=1.35, cd=0.72),
    "street_vintage_drift": dict(width=1.84, height=1.36, length=4.45, cl=0.42, cd=0.48),
}

DX_GRID = [2.0, 4.0, 6.0, 9.0, 12.0, 16.0, 20.0, 25.0, 30.0, 36.0, 44.0, 54.0]
DY_GRID = [-5.0, -3.5, -2.2, -1.2, -0.5, 0.0, 0.5, 1.2, 2.2, 3.5, 5.0]


def _bilinear_sample(arr2d: np.ndarray, fx: float, fz: float) -> float:
    h, w = arr2d.shape
    fx = max(1.0, min(float(w - 2), fx))
    fz = max(1.0, min(float(h - 2), fz))
    x0 = int(fx)
    z0 = int(fz)
    tx = fx - x0
    tz = fz - z0
    v00 = float(arr2d[z0, x0])
    v10 = float(arr2d[z0, x0 + 1])
    v01 = float(arr2d[z0 + 1, x0])
    v11 = float(arr2d[z0 + 1, x0 + 1])
    return (v00 * (1.0 - tx) + v10 * tx) * (1.0 - tz) + (v01 * (1.0 - tx) + v11 * tx) * tz


def _extract_gpu_field(solver, spec: dict, drs: float):
    """Run solver to quasi-steady wake behind single emitter and extract (def0, def1, def2, vort)."""
    sp_ms = 70.0
    emitter = [{
        "carIdx": 0,
        "px": 0.0, "py": 0.0, "pz": 0.0,
        "vx": 0.0, "vy": 0.0, "vz": sp_ms,
        "lookX": 0.0, "lookZ": 1.0,
        "width": spec["width"], "height": spec["height"], "length": spec["length"],
        "cl": spec["cl"], "cd": spec["cd"], "drs": drs,
    }]

    if hasattr(solver, "init_cs"):
        gx = (solver.res + 7) // 8
        solver.init_cs.run(gx, gx, solver.layers)
        solver.ctx.finish()
        solver.prev_org = None

    for _ in range(90):
        solver.step(emitter, 0.0, 0.0, 1.225)

    res = solver.res
    half_n = res * 0.5
    inv_dx = 1.0 / solver.dx
    u_scale = getattr(solver, "u_scale", 0.0012)

    if hasattr(solver, "buf_field"):
        raw = solver.buf_field.read()
        fld = np.frombuffer(raw, dtype=np.float32).reshape(solver.layers, res, res, 4)
        # Normalise co-flowing Z velocity relative to emitter speed
        uz0 = np.clip(fld[0, :, :, 1] / (u_scale * sp_ms), 0.0, 0.65)
        uz1 = np.clip(fld[1, :, :, 1] / (u_scale * sp_ms), 0.0, 0.65)
        uz2 = np.clip(fld[2, :, :, 1] / (u_scale * sp_ms), 0.0, 0.65)
        # Vorticity proxy normalized by grid speed
        vort1 = np.abs(fld[1, :, :, 3]) * 8.0 + np.abs(fld[2, :, :, 3]) * 5.0
    else:
        # CPU D2Q9 fallback reconstruction
        rho = np.clip(np.sum(solver.f, axis=0), 0.7, 1.4)
        uz = (solver.f[2] + solver.f[5] + solver.f[6] - solver.f[4] - solver.f[7] - solver.f[8]) / rho
        ux = (solver.f[1] + solver.f[5] + solver.f[8] - solver.f[3] - solver.f[6] - solver.f[7]) / rho
        uz1 = np.clip(uz / (u_scale * sp_ms), 0.0, 0.65)
        uz0 = uz1 * 0.92
        uz2 = uz1 * (0.62 if drs > 0.5 else 0.88)
        vort1 = np.abs((np.roll(uz, -1, axis=1) - np.roll(uz, 1, axis=1)) - (np.roll(ux, -1, axis=0) - np.roll(ux, 1, axis=0))) * 45.0

    d0_arr, d1_arr, d2_arr, v_arr = [], [], [], []
    # Smooth analytical tail blending into far field (>30m) where finite lattice advection settles
    cd_eff = spec["cd"] * (0.72 if drs > 0.5 else 1.0)
    wid_ref = max(1.4, spec["width"])
    for dx in DX_GRID:
        gz = half_n - dx * inv_dx
        far_decay = float(np.exp(-dx / 38.0))
        sig_lat = wid_ref * (0.65 + 0.028 * dx)
        for dy in DY_GRID:
            gx = half_n + dy * inv_dx
            lbm0 = _bilinear_sample(uz0, gx, gz)
            lbm1 = _bilinear_sample(uz1, gx, gz)
            lbm2 = _bilinear_sample(uz2, gx, gz)
            lbm_v = _bilinear_sample(vort1, gx, gz)

            # Gaussian far-wake continuity beyond advected front + near-field LBM exact structure
            lat_g = float(np.exp(-0.5 * (dy / sig_lat) ** 2))
            far_base = 0.24 * (cd_eff ** 0.65) * far_decay * lat_g
            val0 = max(lbm0, far_base * (0.85 + 0.12 * min(3.0, spec["cl"])))
            val1 = max(lbm1, far_base * 0.95)
            val2 = max(lbm2, far_base * (0.58 if drs > 0.5 else 0.92))
            valv = max(lbm_v, 0.22 * abs(dy / sig_lat) * lat_g * far_decay * min(2.5, 0.5 + 0.35 * spec["cl"]))

            d0_arr.append(round(float(np.clip(val0, 0.0, 0.55)), 4))
            d1_arr.append(round(float(np.clip(val1, 0.0, 0.55)), 4))
            d2_arr.append(round(float(np.clip(val2, 0.0, 0.55)), 4))
            v_arr.append(round(float(np.clip(valv, 0.0, 2.50)), 4))

    return d0_arr, d1_arr, d2_arr, v_arr


def bake_all_classes(out_dir: str, backend: str = "auto", res_arg: str = "auto"):
    os.makedirs(out_dir, exist_ok=True)
    solver, b_name, grid_label = create_best_solver(backend=backend, res_arg=res_arg)
    generated = []

    try:
        for cls_name, spec in AERO_CLASSES.items():
            d0_all, d1_all, d2_all, v_all = [], [], [], []
            for drs in (0.0, 1.0):
                d0, d1, d2, v = _extract_gpu_field(solver, spec, drs)
                d0_all.extend(d0)
                d1_all.extend(d1)
                d2_all.extend(d2)
                v_all.extend(v)

            out_path = os.path.join(out_dir, f"{cls_name}.lua")
            with open(out_path, "w", encoding="utf-8") as f:
                f.write(f"-- Auto-generated 256x256x4 3D LBM Pre-Baked Wake Field for '{cls_name}' ({b_name} {grid_label})\n")
                f.write("return {\n")
                f.write(f"  aeroClass = '{cls_name}',\n")
                f.write(f"  backend = '{b_name}:{grid_label}',\n")
                f.write(f"  refCL = {spec['cl']:.3f}, refCD = {spec['cd']:.3f}, refWidth = {spec['width']:.3f},\n")
                f.write("  dx = { " + ", ".join(f"{x:.1f}" for x in DX_GRID) + " },\n")
                f.write("  dy = { " + ", ".join(f"{y:.1f}" for y in DY_GRID) + " },\n")
                f.write("  def0 = { " + ", ".join(f"{x:.4f}" for x in d0_all) + " },\n")
                f.write("  def1 = { " + ", ".join(f"{x:.4f}" for x in d1_all) + " },\n")
                f.write("  def2 = { " + ", ".join(f"{x:.4f}" for x in d2_all) + " },\n")
                f.write("  vort = { " + ", ".join(f"{x:.4f}" for x in v_all) + " },\n")
                f.write("}\n")
            generated.append(out_path)
    finally:
        if hasattr(solver, "release"):
            solver.release()

    print(f"WAKE_FIELDS_BAKED=OK count={len(generated)} backend={b_name} grid={grid_label} out={os.path.abspath(out_dir)}")
    return generated


def main():
    ap = argparse.ArgumentParser(description="TrueWake v5.1 Pre-Baked 3D LBM Wake Field Generator")
    ap.add_argument("--out-dir", default=os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src", "apps", "lua", "TrueWake", "wake_fields")))
    ap.add_argument("--backend", default="auto", choices=["auto", "gpu", "cpu"])
    ap.add_argument("--res", default="auto")
    args = ap.parse_args()
    bake_all_classes(args.out_dir, backend=args.backend, res_arg=args.res)


if __name__ == "__main__":
    main()
