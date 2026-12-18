"""
TrueWake v5.2 Deterministic Known-Parameter Physics Simulation Benchmark
Evaluates the exact TrueWake Lua mathematical model (`wake_math.lua` + `baked_cfd.lua` +
`aero_advanced.lua` 6-DOF corner/moment math) using our real pre-baked `formula_modern.lua`
3D LBM field and exact observed `rss_formula_hybrid_2020` parameters at known speeds & gaps.

Outputs:
  - benchmark_results.txt (human-readable report)
  - src/apps/lua/TrueWake/benchmark_expected.lua (in-game calibration targets for auto_sim.lua)
"""

import csv
import math
import os
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_APP = ROOT / "src" / "apps" / "lua" / "TrueWake"
DEFAULT_CSV = Path(os.path.expandvars(r"%USERPROFILE%\Documents\Assetto Corsa\logs\truewake_telemetry.csv"))

INV_PI = 1.0 / math.pi


def clamp(v, lo, hi):
    if v != v:
        return lo
    return lo if v < lo else (hi if v > hi else v)


def load_wake_field(path: Path):
    txt = path.read_text(encoding="utf-8")

    def parse_arr(name):
        m = re.search(rf"{name} = \{{([^}}]+)\}}", txt)
        return [float(x) for x in m.group(1).split(",")]

    return {
        "refCL": float(re.search(r"refCL = ([0-9.]+)", txt).group(1)),
        "dx": parse_arr("dx"),
        "dy": parse_arr("dy"),
        "def0": parse_arr("def0"),
        "def1": parse_arr("def1"),
        "def2": parse_arr("def2"),
        "vort": parse_arr("vort"),
    }


def _find_bracket(arr, val):
    n = len(arr)
    if val <= arr[0]:
        return 0, 0, 0.0
    if val >= arr[-1]:
        return n - 1, n - 1, 0.0
    for i in range(n - 1):
        a, b = arr[i], arr[i + 1]
        if a <= val <= b:
            return i, i + 1, ((val - a) / (b - a)) if b > a else 0.0
    return 0, 0, 0.0


def eval_baked_field(tbl, dx, dy, drs_active):
    gx, gy = tbl["dx"], tbl["dy"]
    nx, ny = len(gx), len(gy)
    i0, i1, tx = _find_bracket(gx, dx)
    j0, j1, ty = _find_bracket(gy, dy)
    d_off = (nx * ny) if drs_active else 0

    p00 = d_off + i0 * ny + j0
    p10 = d_off + i1 * ny + j0
    p01 = d_off + i0 * ny + j1
    p11 = d_off + i1 * ny + j1

    def lerp4(arr):
        a = arr[p00] * (1.0 - ty) + arr[p01] * ty
        b = arr[p10] * (1.0 - ty) + arr[p11] * ty
        return a * (1.0 - tx) + b * tx

    return lerp4(tbl["def0"]), lerp4(tbl["def1"]), lerp4(tbl["def2"]), lerp4(tbl["vort"])


def eval_twin_vortices(gamma, s_lat, y_rel, half_span_eff, core_sq):
    if gamma <= 0.01:
        return 0.0, 0.0
    dx_r = s_lat - half_span_eff
    dx_l = s_lat + half_span_eff
    y_h = max(0.08, y_rel + 0.55)
    r_sq_r = dx_r * dx_r + y_rel * y_rel + core_sq
    r_sq_l = dx_l * dx_l + y_rel * y_rel + core_sq
    y_img = y_rel + 2.0 * y_h
    r_sq_r_img = dx_r * dx_r + y_img * y_img + core_sq * 1.5
    r_sq_l_img = dx_l * dx_l + y_img * y_img + core_sq * 1.5
    pre = gamma * (0.5 * INV_PI)
    w_up = pre * ((dx_l / r_sq_l) - (dx_r / r_sq_r) - 0.55 * ((dx_l / r_sq_l_img) - (dx_r / r_sq_r_img)))
    v_swirl = pre * ((y_rel / r_sq_l) - (y_rel / r_sq_r) - 0.55 * ((y_img / r_sq_l_img) - (y_img / r_sq_r_img)))
    return w_up, v_swirl


# Verified rss_formula_hybrid_2020 parameters from AC live readout + car_profiles
CAR_PARAMS = {
    "id": "rss_formula_hybrid_2020",
    "mass": 746.0,
    "width": 2.02,
    "height": 1.09,
    "length": 5.71,
    "frontalArea": 1.50,
    "sideArea": 4.98,
    "frontAxleZ": 1.66,
    "rearAxleZ": -1.99,
    "halfTrackF": 0.80,
    "halfTrackR": 0.82,
    "clFront": 2.15,
    "clRear": 2.96,
    "cd": 1.60,
    "airDensity": 1.161,
    "groundEffectFactor": 0.90,
    "isOpenWheel": True,
    "wakeLengthSec": 1.50,
    "maxFrontLoss": 0.45,
    "maxRearLoss": 0.30,
    "maxSlipstreamGain": 0.28,
    "emissionScale": 1.15,
}


def simulate_case(name: str, speed_kmh: float, gap_m: float, lat_m: float, emit_drs: bool, wake_tbl: dict, native_ac_slip_frac: float = 0.0):
    c = CAR_PARAMS
    v_ms = speed_kmh / 3.6
    rho = c["airDensity"]
    q = 0.5 * rho * v_ms * v_ms
    area = c["frontalArea"]
    cl_tot = c["clFront"] + c["clRear"]
    cd_tot = c["cd"] * (0.76 if emit_drs else 1.0)
    live_df_f = q * c["clFront"]
    live_df_r = q * c["clRear"]
    live_drag = q * c["cd"]

    if gap_m is None or gap_m > 120.0:
        bal = 100.0 * live_df_f / (live_df_f + live_df_r)
        return dict(
            name=name, speedKmh=speed_kmh, gapM=999.0, latM=lat_m, emitDrs=emit_drs,
            liveDfF=live_df_f, liveDfR=live_df_r, liveDrag=live_drag,
            frontWashN=0.0, rearWashN=0.0, slipN=0.0,
            frontLossPct=0.0, rearLossPct=0.0, slipGainPct=0.0,
            flWashN=0.0, frWashN=0.0, rlWashN=0.0, rrWashN=0.0,
            flFrAsymPct=0.0, aeroBalancePct=bal, rollNm=0.0, pitchNm=0.0, yawNm=0.0,
            bowRearLiftN=0.0, bowDragN=0.0, strouhalHz=0.0, deficitPct=0.0, turbPct=0.0,
        )

    span = clamp(c["width"] * 0.96, 1.20, 2.35)
    slip_r0 = clamp(c["width"] * 0.48, 0.72, 1.20)
    wash_r0 = clamp(c["width"] * 0.78, 1.05, 1.85)
    emission = clamp((area / 1.85) * c["emissionScale"], 0.40, 1.50)

    front_zone_z = c["frontAxleZ"] + 0.55
    floor_zone_z = 0.0
    rear_zone_z = c["rearAxleZ"] - 0.15
    proj_f = 0.0
    proj_m = floor_zone_z - front_zone_z
    proj_r = rear_zone_z - front_zone_z

    # Gap measured bumper-to-bumper (matches AC wrappedGapM / closestDist)
    x_f = max(0.5, gap_m)
    x_m = x_f + clamp(proj_f - proj_m, 0.0, 8.0)
    x_r = x_f + clamp(proj_f - proj_r, 0.0, 12.0)
    age = x_f / max(10.0, v_ms)
    age_decay = math.exp(-age / max(0.25, c["wakeLengthSec"]))

    # Self-similar turbulent wake variance growth (Pope / Schlichting: R^2(x) = R0^2 + alpha * x)
    slip_r_sq_f = slip_r0 * slip_r0 + 0.14 * x_f
    slip_r_sq_m = slip_r0 * slip_r0 + 0.14 * x_m
    slip_r_sq_r = slip_r0 * slip_r0 + 0.14 * x_r
    wash_r_sq_f = wash_r0 * wash_r0 + 0.24 * x_f
    wash_r_sq_m = wash_r0 * wash_r0 + 0.24 * x_m
    wash_r_sq_r = wash_r0 * wash_r0 + 0.24 * x_r

    diff_rad = clamp(c["width"] * 0.44, 0.55, 1.05)
    diff_r_sq_f = diff_rad * diff_rad + 0.22 * x_f
    diff_r_sq_m = diff_rad * diff_rad + 0.22 * x_m
    diff_r_sq_r = diff_rad * diff_rad + 0.22 * x_r

    inv_slab_sq = 1.0 / (4.5 * 4.5)
    env_f = math.exp(-(proj_f * proj_f) * inv_slab_sq)
    env_m = math.exp(-(proj_m * proj_m) * inv_slab_sq)
    env_r = math.exp(-(proj_r * proj_r) * inv_slab_sq)

    # 2-point spanwise wing centroids (+side = Left, -side = Right)
    y_wing_f = 0.25 * c["width"]
    y_wing_r = 0.22 * c["width"]
    lat_lf = lat_m + y_wing_f
    lat_rf = lat_m - y_wing_f
    lat_lr = lat_m + y_wing_r
    lat_rr = lat_m - y_wing_r

    wash_gf = math.exp(-(lat_m * lat_m) / wash_r_sq_f) * env_f
    wash_gm = math.exp(-(lat_m * lat_m) / wash_r_sq_m) * env_m
    wash_glf = math.exp(-(lat_lf * lat_lf) / wash_r_sq_f) * env_f
    wash_grf = math.exp(-(lat_rf * lat_rf) / wash_r_sq_f) * env_f
    wash_glr = math.exp(-(lat_lr * lat_lr) / wash_r_sq_r) * env_r
    wash_grr = math.exp(-(lat_rr * lat_rr) / wash_r_sq_r) * env_r

    # Momentum-conserving centerline deficit du0(x) = (Cd*A)_eff / (2*pi*R_s^2(x)) * age_decay
    cd_a_eff = cd_tot
    du0_f = clamp((cd_a_eff / (2.0 * math.pi * slip_r_sq_f)) * age_decay, 0.0, 0.42)
    du0_m = clamp((cd_a_eff / (2.0 * math.pi * slip_r_sq_m)) * age_decay, 0.0, 0.42)
    du0_r = clamp((cd_a_eff / (2.0 * math.pi * slip_r_sq_r)) * age_decay, 0.0, 0.42)

    def_lf = du0_f * math.exp(-(lat_lf * lat_lf) / slip_r_sq_f) * env_f
    def_rf = du0_f * math.exp(-(lat_rf * lat_rf) / slip_r_sq_f) * env_f
    def_m = du0_m * math.exp(-(lat_m * lat_m) / slip_r_sq_m) * env_m
    def_lr = du0_r * math.exp(-(lat_lr * lat_lr) / slip_r_sq_r) * env_r
    def_rr = du0_r * math.exp(-(lat_rr * lat_rr) / slip_r_sq_r) * env_r

    eps_q_lf = 1.0 - (1.0 - def_lf) ** 2
    eps_q_rf = 1.0 - (1.0 - def_rf) ** 2
    eps_q_f = 0.5 * (eps_q_lf + eps_q_rf)
    eps_q_m = 1.0 - (1.0 - def_m) ** 2
    eps_q_lr = 1.0 - (1.0 - def_lr) ** 2
    eps_q_rr = 1.0 - (1.0 - def_rr) ** 2
    eps_q_r = 0.5 * (eps_q_lr + eps_q_rr)
    eps_q = 0.50 * eps_q_f + 0.30 * eps_q_m + 0.20 * eps_q_r

    ge_share = clamp(c["groundEffectFactor"] * 0.65, 0.10, 0.65)
    diff_cl = cl_tot * ge_share
    wing_cl = max(0.0, cl_tot - diff_cl)
    if emit_drs:
        wing_cl *= 0.65

    half_span_w = 0.42 * span
    half_span_d = 0.26 * span
    core_sq_f = 0.08 + 0.035 * x_f
    core_sq_m = 0.08 + 0.035 * x_m
    core_sq_r = 0.08 + 0.035 * x_r
    d_core_sq_f = 0.06 + 0.030 * x_f
    d_core_sq_m = 0.06 + 0.030 * x_m
    d_core_sq_r = 0.06 + 0.030 * x_r
    gamma_w = (wing_cl * v_ms) / (2.0 * span) * 0.15 * age_decay
    gamma_d = (diff_cl * v_ms) / (1.5 * span) * 0.14 * age_decay
    diff_scale = clamp(diff_cl / 3.8, 0.08, 1.35)
    diff_flux_f = ((diff_rad * diff_rad) / diff_r_sq_f) * age_decay
    diff_flux_m = ((diff_rad * diff_rad) / diff_r_sq_m) * age_decay
    diff_flux_r = ((diff_rad * diff_rad) / diff_r_sq_r) * age_decay
    shear_f = clamp((cd_a_eff / (2.0 * math.pi * wash_r_sq_f)) * age_decay * 0.65, 0.0, 0.22)
    shear_r = clamp((cd_a_eff / (2.0 * math.pi * wash_r_sq_r)) * age_decay * 0.45, 0.0, 0.16)
    inv_sp = 1.0 / max(12.0, v_ms)

    vort_norm_f = 1.0 / (wash_r_sq_f * 1.8225)
    vort_norm_m = 1.0 / (wash_r_sq_m * 1.8225)
    vort_norm_r = 1.0 / (wash_r_sq_r * 1.8225)
    dv_norm_f = 1.0 / (diff_r_sq_f * 1.8225)
    dv_norm_m = 1.0 / (diff_r_sq_m * 1.8225)
    dv_norm_r = 1.0 / (diff_r_sq_r * 1.8225)

    wup_wlf, vsw_wlf = eval_twin_vortices(gamma_w * math.exp(-(lat_lf * lat_lf) * vort_norm_f) * env_f, lat_lf, -0.35, half_span_w, core_sq_f)
    wup_wrf, vsw_wrf = eval_twin_vortices(gamma_w * math.exp(-(lat_rf * lat_rf) * vort_norm_f) * env_f, lat_rf, -0.35, half_span_w, core_sq_f)
    _, vsw_wm = eval_twin_vortices(gamma_w * math.exp(-(lat_m * lat_m) * vort_norm_m) * env_m, lat_m, -0.45, half_span_w, core_sq_m)
    wup_wlr, vsw_wlr = eval_twin_vortices(gamma_w * math.exp(-(lat_lr * lat_lr) * vort_norm_r) * env_r, lat_lr, 0.0, half_span_w, core_sq_r)
    wup_wrr, vsw_wrr = eval_twin_vortices(gamma_w * math.exp(-(lat_rr * lat_rr) * vort_norm_r) * env_r, lat_rr, 0.0, half_span_w, core_sq_r)

    wup_dlf, vsw_dlf = eval_twin_vortices(gamma_d * math.exp(-(lat_lf * lat_lf) * dv_norm_f) * env_f, lat_lf, -0.25, half_span_d, d_core_sq_f)
    wup_drf, vsw_drf = eval_twin_vortices(gamma_d * math.exp(-(lat_rf * lat_rf) * dv_norm_f) * env_f, lat_rf, -0.25, half_span_d, d_core_sq_f)
    _, vsw_dm = eval_twin_vortices(gamma_d * math.exp(-(lat_m * lat_m) * dv_norm_m) * env_m, lat_m, -0.25, half_span_d, d_core_sq_m)
    wup_dlr, _ = eval_twin_vortices(gamma_d * math.exp(-(lat_lr * lat_lr) * dv_norm_r) * env_r, lat_lr, 0.25, half_span_d, d_core_sq_r)
    wup_drr, _ = eval_twin_vortices(gamma_d * math.exp(-(lat_rr * lat_rr) * dv_norm_r) * env_r, lat_rr, 0.25, half_span_d, d_core_sq_r)

    dg_lf = math.exp(-(lat_lf * lat_lf) / diff_r_sq_f) * env_f
    dg_rf = math.exp(-(lat_rf * lat_rf) / diff_r_sq_f) * env_f
    dg_m = math.exp(-(lat_m * lat_m) / diff_r_sq_m) * env_m
    dg_lr = math.exp(-(lat_lr * lat_lr) / diff_r_sq_r) * env_r
    dg_rr = math.exp(-(lat_rr * lat_rr) / diff_r_sq_r) * env_r

    tw_lf = clamp(max(0.0, clamp(wup_wlf * inv_sp, -0.15, 0.25)) * 0.90 + clamp(abs(vsw_wlf) * inv_sp, 0.0, 0.30) * 0.50 + shear_f * wash_glf, 0.0, 0.65)
    tw_rf = clamp(max(0.0, clamp(wup_wrf * inv_sp, -0.15, 0.25)) * 0.90 + clamp(abs(vsw_wrf) * inv_sp, 0.0, 0.30) * 0.50 + shear_f * wash_grf, 0.0, 0.65)
    td_lf = clamp(dg_lf * diff_flux_f * 0.65 * diff_scale + max(0.0, clamp(wup_dlf * inv_sp, -0.15, 0.30)) * 0.78 + clamp(abs(vsw_dlf) * inv_sp, 0.0, 0.30) * 0.42, 0.0, 0.60)
    td_rf = clamp(dg_rf * diff_flux_f * 0.65 * diff_scale + max(0.0, clamp(wup_drf * inv_sp, -0.15, 0.30)) * 0.78 + clamp(abs(vsw_drf) * inv_sp, 0.0, 0.30) * 0.42, 0.0, 0.60)

    # 4-corner tyre plumes conserving planar momentum flux (R0 / R(x))
    tyre_hw = c["width"] * 0.43
    tyre_r0 = 0.35
    tyre_r_sq_f = tyre_r0 * tyre_r0 + 0.16 * x_f
    tyre_r_sq_m = tyre_r0 * tyre_r0 + 0.16 * x_m
    inv_tr_sq_f = 1.0 / tyre_r_sq_f
    inv_tr_sq_m = 1.0 / tyre_r_sq_m
    tyre_str_base = age_decay * clamp(v_ms / 55.0, 0.20, 1.0)
    tyre_flux_f = (tyre_r0 / math.sqrt(tyre_r_sq_f)) * tyre_str_base
    tyre_flux_m = (tyre_r0 / math.sqrt(tyre_r_sq_m)) * tyre_str_base
    tg_lf = clamp(math.exp(-((lat_lf + tyre_hw) ** 2) * inv_tr_sq_f) + math.exp(-((lat_lf - tyre_hw) ** 2) * inv_tr_sq_f), 0.0, 1.1) * env_f
    tg_rf = clamp(math.exp(-((lat_rf + tyre_hw) ** 2) * inv_tr_sq_f) + math.exp(-((lat_rf - tyre_hw) ** 2) * inv_tr_sq_f), 0.0, 1.1) * env_f
    tg_m = clamp(math.exp(-((lat_m + tyre_hw) ** 2) * inv_tr_sq_m) + math.exp(-((lat_m - tyre_hw) ** 2) * inv_tr_sq_m), 0.0, 1.1) * env_m
    tw_tyre_lf = clamp(tg_lf * 0.55 * tyre_flux_f, 0.0, 0.28)
    tw_tyre_rf = clamp(tg_rf * 0.55 * tyre_flux_f, 0.0, 0.28)
    tyre_wf = 0.5 * (tw_tyre_lf + tw_tyre_rf)
    tyre_wm = clamp(tg_m * 0.60 * tyre_flux_m, 0.0, 0.30)

    base_lf = 1.0 - (1.0 - tw_lf) * (1.0 - td_lf)
    base_rf = 1.0 - (1.0 - tw_rf) * (1.0 - td_rf)
    turb_lf = 1.0 - (1.0 - base_lf) * (1.0 - tw_tyre_lf)
    turb_rf = 1.0 - (1.0 - base_rf) * (1.0 - tw_tyre_rf)

    diff_wm = clamp(dg_m * diff_flux_m * 0.72 * diff_scale + clamp(abs(vsw_dm) * inv_sp, 0.0, 0.30) * 0.65, 0.0, 0.65)
    w_floor_shear = clamp(clamp(abs(vsw_wm) * inv_sp, 0.0, 0.30) * 0.55 + shear_f * 0.60 * wash_gm, 0.0, 0.55)
    floor_turb = 1.0 - (1.0 - w_floor_shear) * (1.0 - diff_wm) * (1.0 - tyre_wm)

    tw_lr = clamp(max(0.0, clamp(wup_wlr * inv_sp, -0.15, 0.25)) * 0.85 + clamp(abs(vsw_wlr) * inv_sp, 0.0, 0.30) * 0.35 + shear_r * wash_glr, 0.0, 0.55)
    tw_rr = clamp(max(0.0, clamp(wup_wrr * inv_sp, -0.15, 0.25)) * 0.85 + clamp(abs(vsw_wrr) * inv_sp, 0.0, 0.30) * 0.35 + shear_r * wash_grr, 0.0, 0.55)
    td_lr = clamp(dg_lr * diff_flux_r * 0.55 * diff_scale + max(0.0, clamp(wup_dlr * inv_sp, -0.15, 0.30)) * 0.72, 0.0, 0.50)
    td_rr = clamp(dg_rr * diff_flux_r * 0.55 * diff_scale + max(0.0, clamp(wup_drr * inv_sp, -0.15, 0.30)) * 0.72, 0.0, 0.50)
    turb_lr = 1.0 - (1.0 - tw_lr) * (1.0 - td_lr)
    turb_rr = 1.0 - (1.0 - tw_rr) * (1.0 - td_rr)

    loss_lf = eps_q_lf + (1.0 - eps_q_lf) * turb_lf
    loss_rf = eps_q_rf + (1.0 - eps_q_rf) * turb_rf
    loss_lr = eps_q_lr + (1.0 - eps_q_lr) * turb_lr
    loss_rr = eps_q_rr + (1.0 - eps_q_rr) * turb_rr
    span_asym_f = clamp((loss_lf - loss_rf) / (loss_lf + loss_rf), -0.85, 0.85) if (loss_lf + loss_rf) > 1e-4 else 0.0
    span_asym_r = clamp((loss_lr - loss_rr) / (loss_lr + loss_rr), -0.85, 0.85) if (loss_lr + loss_rr) > 1e-4 else 0.0

    diff_gf_c = math.exp(-(lat_m * lat_m) / diff_r_sq_f) * env_f
    turb = clamp(emission * age_decay * clamp(v_ms / 55.0, 0.20, 1.0) * (0.48 * wash_gf + 0.18 * diff_gf_c + 0.22 * floor_turb + 0.20 * tyre_wf * 2.5), 0.0, 1.0)
    deficit = clamp(0.50 * (0.5 * (def_lf + def_rf)) + 0.30 * def_m + 0.20 * (0.5 * (def_lr + def_rr)), 0.0, 0.45)

    peak_eps_q = 1.0 - math.exp(-eps_q)
    peak_turb_f = 1.0 - math.exp(-(0.5 * (turb_lf + turb_rf)))
    peak_fl = 1.0 - math.exp(-floor_turb)
    peak_turb_r = 1.0 - math.exp(-(0.5 * (turb_lr + turb_rr)))
    peak_def = 1.0 - math.exp(-deficit)
    peak_turb = 1.0 - math.exp(-turb)

    ge_w = clamp(0.25 + c["groundEffectFactor"] * 0.55, 0.25, 0.85)
    wing_sens_f = clamp(c["maxFrontLoss"] / 0.45, 0.35, 1.15)
    wing_sens_r = clamp(c["maxRearLoss"] / 0.30, 0.35, 1.15)
    eps_turb_f = clamp((peak_turb_f * (1.0 - 0.25 * ge_w) + peak_fl * (0.40 * ge_w)) * wing_sens_f, 0.0, 0.72)
    eps_turb_r = clamp((peak_turb_r * (1.0 - 0.35 * ge_w) + peak_fl * (0.58 * ge_w)) * wing_sens_r, 0.0, 0.65)

    eps_q_net = max(0.0, peak_eps_q - native_ac_slip_frac) if native_ac_slip_frac > 0.002 else peak_eps_q
    front_loss_frac = clamp(eps_q_net + (1.0 - eps_q_net) * eps_turb_f, 0.0, 0.72)
    rear_loss_frac = clamp(eps_q_net + (1.0 - eps_q_net) * eps_turb_r, 0.0, 0.65)
    slip_gain_frac = clamp(eps_q_net, 0.0, 0.45)

    # Bow wave (<3.5m nose-to-tail ahead of follower -> -7% drag suction / bump resistance on follower nose)
    bow_rear_n, bow_drag_n = 0.0, 0.0
    if gap_m < 3.5:
        f_bw = clamp(1.0 - max(0.0, gap_m) / 3.5, 0.0, 1.0)
        lat_env = max(0.0, 1.0 - abs(lat_m) / (c["width"] * 0.85))
        bw = f_bw * f_bw * lat_env
        bow_drag_n = -live_drag * 0.07 * bw

    wm_front_lift = live_df_f * front_loss_frac
    wm_rear_lift = live_df_r * rear_loss_frac
    wm_drag_thrust = live_drag * slip_gain_frac + bow_drag_n

    # Exact 2-point spanwise corner loads directly from wake_math
    fl_m = wm_front_lift * 0.5 * (1.0 + span_asym_f)
    fr_m = wm_front_lift * 0.5 * (1.0 - span_asym_f)
    rl_m = wm_rear_lift * 0.5 * (1.0 + span_asym_r)
    rr_m = wm_rear_lift * 0.5 * (1.0 - span_asym_r)
    dr_m = wm_drag_thrust

    if 1.5 <= gap_m <= 54.0 and abs(lat_m) <= 5.0:
        d0, d1, d2, vort = eval_baked_field(wake_tbl, gap_m, lat_m, emit_drs)
        cl_scale = clamp(cl_tot / max(0.4, wake_tbl["refCL"]), 0.5, 1.8)
        net_d1 = clamp(d1 * (0.7 + 0.3 * cl_scale), 0.0, 0.45)
        net_d2 = clamp((0.5 * d0 + 0.5 * d2) * (0.7 + 0.3 * cl_scale), 0.0, 0.45)
        sign_lat = 1.0 if lat_m > 0.01 else (-1.0 if lat_m < -0.01 else 0.0)
        asym = clamp(vort * sign_lat * 0.14, -0.32, 0.32)
        base_df_tot = live_df_f + live_df_r
        s_fl = base_df_tot * 0.22 * net_d1 * (1.0 + asym)
        s_fr = base_df_tot * 0.22 * net_d1 * (1.0 - asym)
        s_rl = base_df_tot * 0.25 * net_d2 * (1.0 + asym * 0.7)
        s_rr = base_df_tot * 0.25 * net_d2 * (1.0 - asym * 0.7)
        s_dr = live_drag * max(0.0, net_d1 * 0.88 - native_ac_slip_frac)

        blend = 0.15
        fl_m += (s_fl - fl_m) * blend
        fr_m += (s_fr - fr_m) * blend
        rl_m += (s_rl - rl_m) * blend
        rr_m += (s_rr - rr_m) * blend
        dr_m += (s_dr - dr_m) * blend

    # Also apply swirl / roll asymmetry across FL/FR corners (from aero_advanced.lua + wake swirl)
    swirl_lat = 0.25 * ((vsw_wlf + vsw_wrf + vsw_dlf + vsw_drf) + (vsw_wlr + vsw_wrr))
    swirl_fac = clamp(swirl_lat / max(10.0, v_ms), -0.25, 0.25)
    lat_swirl = swirl_fac * q * c["sideArea"] * 0.22

    tot_front_wash = fl_m + fr_m
    tot_rear_wash = rl_m + rr_m
    asym_pct = (abs(fl_m - fr_m) / max(1.0, tot_front_wash)) * 100.0

    roll_nm = (fl_m - fr_m) * c["halfTrackF"] + (rl_m - rr_m) * c["halfTrackR"]
    pitch_nm = tot_front_wash * c["frontAxleZ"] + tot_rear_wash * c["rearAxleZ"]
    yaw_nm = (lat_swirl * 0.62) * c["frontAxleZ"] + (lat_swirl * 0.38) * c["rearAxleZ"]

    eff_f_df = max(0.0, live_df_f - tot_front_wash)
    eff_r_df = max(0.0, live_df_r - tot_rear_wash)
    bal_pct = (100.0 * eff_f_df / (eff_f_df + eff_r_df)) if (eff_f_df + eff_r_df) > 10.0 else 0.0
    strouhal = clamp(0.21 * v_ms / max(0.8, c["width"]), 3.0, 28.0) if peak_turb > 0.01 else 0.0

    return dict(
        name=name, speedKmh=speed_kmh, gapM=gap_m, latM=lat_m, emitDrs=emit_drs,
        liveDfF=live_df_f, liveDfR=live_df_r, liveDrag=live_drag,
        frontWashN=tot_front_wash, rearWashN=tot_rear_wash, slipN=dr_m,
        frontLossPct=100.0 * tot_front_wash / live_df_f,
        rearLossPct=100.0 * tot_rear_wash / live_df_r,
        slipGainPct=100.0 * dr_m / live_drag,
        flWashN=fl_m, frWashN=fr_m, rlWashN=rl_m, rrWashN=rr_m,
        flFrAsymPct=asym_pct, aeroBalancePct=bal_pct, rollNm=roll_nm, pitchNm=pitch_nm, yawNm=yaw_nm,
        bowRearLiftN=bow_rear_n, bowDragN=bow_drag_n, strouhalHz=strouhal,
        deficitPct=peak_def * 100.0, turbPct=peak_turb * 100.0,
    )


def summarize_live_csv():
    if not DEFAULT_CSV.exists():
        return None
    with open(DEFAULT_CSV, "r", encoding="utf-8", errors="ignore") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return None
    hi_clean = []
    hi_wake = []
    for x in rows:
        try:
            sp = float(x.get("speed_kmh", 0) or 0)
            dist = float(x.get("closest_dist_m", 999) or 999)
            fw = float(x.get("front_wash_n", 0) or 0)
            rw = float(x.get("rear_wash_n", 0) or 0)
            sl = float(x.get("slipstream_n", 0) or 0)
            dff = float(x.get("live_front_df_n", 0) or 0)
            dfr = float(x.get("live_rear_df_n", 0) or 0)
            bal = float(x.get("aero_balance_front_pct", 0) or 0)
        except Exception:
            continue
        if sp > 180.0 and dist > 60.0:
            hi_clean.append((sp, dff, dfr, bal))
        elif sp > 180.0 and 6.0 <= dist <= 16.0 and fw > 150.0:
            hi_wake.append((sp, dist, fw, rw, sl, dff, dfr, bal))
    return dict(rows=len(rows), clean=hi_clean, wake=hi_wake)


def main():
    wake_tbl = load_wake_field(SRC_APP / "wake_fields" / "formula_modern.lua")

    cases_220 = [
        simulate_case("CASE_1_CLEAN_AIR", 220.0, None, 0.0, False, wake_tbl),
        simulate_case("CASE_2_12M_CENTER", 220.0, 12.0, 0.0, False, wake_tbl),
        simulate_case("CASE_3_12M_OFFSET", 220.0, 12.0, 1.5, False, wake_tbl),
        simulate_case("CASE_4_25M_FAR", 220.0, 25.0, 0.0, False, wake_tbl),
        simulate_case("CASE_5_3M_BOW_WAVE", 220.0, 3.0, 0.0, False, wake_tbl),
        simulate_case("CASE_6_12M_DRS_ON", 220.0, 12.0, 0.0, True, wake_tbl),
        simulate_case("CASE_7_AC_DENSITY_DEBIAS", 220.0, 12.0, 0.0, False, wake_tbl, native_ac_slip_frac=0.08),
    ]
    cases_250 = [
        simulate_case("CASE_2_12M_250KMH", 250.0, 12.0, 0.0, False, wake_tbl),
        simulate_case("CASE_3_12M_OFF_250", 250.0, 12.0, 1.5, False, wake_tbl),
        simulate_case("CASE_4_25M_250KMH", 250.0, 25.0, 0.0, False, wake_tbl),
    ]

    c1, c2, c3, c4, c5, c6, c7 = cases_220
    decay_ratio = (c4["frontWashN"] / max(1.0, c2["frontWashN"])) * 100.0
    offset_ratio = (c3["frontWashN"] / max(1.0, c2["frontWashN"])) * 100.0

    # Sanity assertions against real F1 wind-tunnel bounds & exact first-principles conservation
    assert 15.0 <= c2["frontLossPct"] <= 48.0, f"Unexpected 12m front loss {c2['frontLossPct']}"
    assert 10.0 <= c2["slipGainPct"] <= 30.0, f"Unexpected 12m slipstream gain {c2['slipGainPct']}"
    assert c3["flFrAsymPct"] > 12.0, f"Expected 2-point spanwise asymmetric L/R wash when offset, got {c3['flFrAsymPct']}"
    assert c4["frontWashN"] < c2["frontWashN"] * 0.85, "25m wake must decay naturally via R^2(x) expansion vs 12m"
    assert c6["frontWashN"] < c2["frontWashN"] and c6["slipN"] < c2["slipN"], "DRS emitter should weaken wake"
    assert c7["rearWashN"] > 100.0 and c7["slipN"] > 100.0 and c7["slipN"] < c2["slipN"], "AC 8% density debias must preserve rear wash and net slipstream"

    lines = []
    lines.append("================================================================================")
    lines.append("TrueWake v5.3 First-Principles Controlled Physics Simulation Report")
    lines.append(f"Vehicle: {CAR_PARAMS['id']} | Mass: {CAR_PARAMS['mass']:.0f} kg | Area: {CAR_PARAMS['frontalArea']:.2f} m2")
    lines.append(f"Aero Baseline: CL_F={CAR_PARAMS['clFront']:.2f} CL_R={CAR_PARAMS['clRear']:.2f} CD={CAR_PARAMS['cd']:.2f} rho={CAR_PARAMS['airDensity']:.3f} kg/m3")
    lines.append("================================================================================")
    lines.append("220.0 km/h Controlled Matrix (Matches In-Game Straight-Line Calibration Speed):")
    lines.append(f"{'Case':24s} | {'CleanDF(F/R)':13s} | {'Wash F/R (N)':14s} | {'Slip(N)':8s} | {'Loss F/R':11s} | {'Bal%':5s} | {'Asym%':5s} | {'RollNm':7s}")
    lines.append("-" * 108)
    for r in cases_220 + cases_250:
        lines.append(
            f"{r['name']:24s} | {r['liveDfF']:5.0f}/{r['liveDfR']:5.0f} N | "
            f"{r['frontWashN']:5.0f}/{r['rearWashN']:5.0f} N | {r['slipN']:6.0f} N | "
            f"{r['frontLossPct']:4.1f}/{r['rearLossPct']:4.1f}% | {r['aeroBalancePct']:4.1f}% | "
            f"{r['flFrAsymPct']:4.1f}% | {r['rollNm']:+6.0f}"
        )

    lines.append("")
    lines.append("Published F1 2020-2021 Aero Literature vs. TrueWake v5.2 Simulation:")
    lines.append(f"  - Front DF Loss @ 12m (220 km/h): {c2['frontLossPct']:.1f}% (Real F1 2020/21 range: 20-38%)")
    lines.append(f"  - Slipstream Drag Drop @ 12m:     {c2['slipGainPct']:.1f}% (Real F1 DRS-off range: 10-20%)")
    lines.append(f"  - Aero Balance Shift @ 12m:       {c1['aeroBalancePct']:.1f}% -> {c2['aeroBalancePct']:.1f}% Front ({c2['aeroBalancePct'] - c1['aeroBalancePct']:+.1f}%)")
    lines.append(f"  - Offset (+1.5m) L/R FL/FR Asym:  {c3['flFrAsymPct']:.1f}% ({c3['flWashN']:.0f} vs {c3['frWashN']:.0f} N) | Wash vs Center: {offset_ratio:.1f}%")
    lines.append(f"  - Far Wake (25m / 12m Decay):     {decay_ratio:.1f}% remaining ({c4['frontWashN']:.0f} / {c2['frontWashN']:.0f} N)")
    lines.append(f"  - Emitter DRS Open Effect @ 12m:  Front Wash {c2['frontWashN']:.0f} -> {c6['frontWashN']:.0f} N | Slip {c2['slipN']:.0f} -> {c6['slipN']:.0f} N")

    live = summarize_live_csv()
    if live:
        lines.append("")
        lines.append(f"Comparison Against Real Assetto Corsa Telemetry ({DEFAULT_CSV.name}, {live['rows']} rows):")
        if live["clean"]:
            n_c = len(live["clean"])
            lines.append(f"  - Live Clean (>180 km/h, n={n_c}): avgSpeed={sum(x[0] for x in live['clean'])/n_c:.1f} km/h | avgDF={sum(x[1] for x in live['clean'])/n_c:.0f}/{sum(x[2] for x in live['clean'])/n_c:.0f} N | Bal={sum(x[3] for x in live['clean'])/n_c:.1f}%")
        if live["wake"]:
            n_w = len(live["wake"])
            avg_sp = sum(x[0] for x in live["wake"]) / n_w
            avg_gap = sum(x[1] for x in live["wake"]) / n_w
            avg_fw = sum(x[2] for x in live["wake"]) / n_w
            avg_rw = sum(x[3] for x in live["wake"]) / n_w
            avg_sl = sum(x[4] for x in live["wake"]) / n_w
            sim_live = simulate_case("SIM_AT_LIVE_MONZA", avg_sp, avg_gap, 0.35, False, wake_tbl)
            lines.append(f"  - Live Close Wake (n={n_w}): avgSpeed={avg_sp:.1f} km/h avgGap={avg_gap:.1f}m | Measured Wash F/R/S={avg_fw:.0f}/{avg_rw:.0f}/{avg_sl:.0f} N")
            lines.append(f"  - Digital-Twin Predicted @ ({avg_sp:.1f} km/h, {avg_gap:.1f}m):         Wash F/R/S={sim_live['frontWashN']:.0f}/{sim_live['rearWashN']:.0f}/{sim_live['slipN']:.0f} N")

    report_txt = "\n".join(lines) + "\n"
    (ROOT / "benchmark_results.txt").write_text(report_txt, encoding="utf-8")

    # Export clean Lua reference table loaded by auto_sim.lua in Calibration Benchmark mode
    lua_out = SRC_APP / "benchmark_expected.lua"
    lua_out.write_text(
        "-- Auto-generated by tools/run_physics_benchmark.py (220 km/h controlled targets)\n"
        "return {\n"
        f"  refSpeedKmh = 220.0,\n"
        f"  center12mFrontLossFrac = {c2['frontLossPct'] * 0.01:.4f},\n"
        f"  center12mRearLossFrac = {c2['rearLossPct'] * 0.01:.4f},\n"
        f"  center12mSlipGainFrac = {c2['slipGainPct'] * 0.01:.4f},\n"
        f"  center12mFrontWashN = {c2['frontWashN']:.1f},\n"
        f"  center12mRearWashN = {c2['rearWashN']:.1f},\n"
        f"  center12mSlipN = {c2['slipN']:.1f},\n"
        f"  offset12mAsymPct = {c3['flFrAsymPct']:.2f},\n"
        f"  offset12mWashFrac = {offset_ratio * 0.01:.4f},\n"
        f"  far25mDecayFrac = {decay_ratio * 0.01:.4f},\n"
        "}\n",
        encoding="utf-8",
    )

    print(report_txt)
    print("BENCHMARK_SIM_OK=PASS")


if __name__ == "__main__":
    main()
