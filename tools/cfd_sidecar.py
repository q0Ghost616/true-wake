"""
TrueWake v5.0 High-Resolution GPU 4-Layer 3D D2Q9-Coupled LBM CFD Sidecar
Runs a ModernGL 4.30 compute-shader 4-layer fluid solver across 24 simultaneous cars
via Windows named shared memory (Local\\TrueWake_CFD_In & Local\\TrueWake_CFD_Out),
with adaptive max-resolution startup auto-benchmarking and vectorized NumPy fallback.
Zero Assetto Corsa game file edits.
"""

import argparse
import ctypes
import math
import mmap
import struct
import sys
import time
import numpy as np

try:
    import moderngl
except Exception:
    moderngl = None

MAGIC = 0x54574334  # 'TWC4'
VERSION = 4
MAX_CARS = 24
NLAYERS = 4


class CfdCarIn(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("carIdx", ctypes.c_int32),
        ("px", ctypes.c_float),
        ("py", ctypes.c_float),
        ("pz", ctypes.c_float),
        ("vx", ctypes.c_float),
        ("vy", ctypes.c_float),
        ("vz", ctypes.c_float),
        ("lookX", ctypes.c_float),
        ("lookZ", ctypes.c_float),
        ("width", ctypes.c_float),
        ("height", ctypes.c_float),
        ("length", ctypes.c_float),
        ("cl", ctypes.c_float),
        ("cd", ctypes.c_float),
        ("drs", ctypes.c_float),
    ]


class CfdInStruct(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("heartbeat", ctypes.c_double),
        ("simTime", ctypes.c_double),
        ("activeCount", ctypes.c_int32),
        ("windX", ctypes.c_float),
        ("windZ", ctypes.c_float),
        ("airDensity", ctypes.c_float),
        ("cars", CfdCarIn * MAX_CARS),
    ]


class CfdForceOut(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("carIdx", ctypes.c_int32),
        ("flLift", ctypes.c_float),
        ("frLift", ctypes.c_float),
        ("rlLift", ctypes.c_float),
        ("rrLift", ctypes.c_float),
        ("dragThrust", ctypes.c_float),
        ("latForce", ctypes.c_float),
        ("vorticity", ctypes.c_float),
        ("pressurePa", ctypes.c_float),
    ]


class CfdOutStruct(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("heartbeat", ctypes.c_double),
        ("solverFps", ctypes.c_float),
        ("gridRes", ctypes.c_int32),
        ("activeCount", ctypes.c_int32),
        ("forces", CfdForceOut * MAX_CARS),
    ]


INIT_CS_SRC = """
#version 430
layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

layout(std430, binding = 0) buffer BufA { float fA[]; };
layout(std430, binding = 2) buffer BufField { vec4 fieldOut[]; };

uniform int uRes;
uniform int uLayers;

const float W[9] = float[9](
    0.44444444, 0.11111111, 0.11111111, 0.11111111, 0.11111111,
    0.02777778, 0.02777778, 0.02777778, 0.02777778
);

void main() {
    int gx = int(gl_GlobalInvocationID.x);
    int gz = int(gl_GlobalInvocationID.y);
    int lyr = int(gl_GlobalInvocationID.z);
    if (gx >= uRes || gz >= uRes || lyr >= uLayers) return;

    int cell = (lyr * uRes + gz) * uRes + gx;
    int base = cell * 9;
    for (int q = 0; q < 9; q++) {
        fA[base + q] = W[q];
    }
    fieldOut[cell] = vec4(0.0, 0.0, 1.0, 0.0);
}
"""

STEP_CS_SRC = """
#version 430
layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

struct CarGpu {
    vec4 posGrid;   // x=gx, y=gz, z=radGrid, w=carIdxF
    vec4 velLat;    // x=uxLat, y=uzLat, z=cl, w=cdEff
    vec4 lookDim;   // x=lookX, y=lookZ, z=spMs, w=drs
};

layout(std430, binding = 0) readonly buffer BufIn { float fSrc[]; };
layout(std430, binding = 1) writeonly buffer BufOut { float fDst[]; };
layout(std430, binding = 2) buffer BufField { vec4 fieldOut[]; };
layout(std430, binding = 3) readonly buffer BufCars { CarGpu cars[24]; };

uniform int uRes;
uniform int uLayers;
uniform int uNumCars;
uniform int uShiftX;
uniform int uShiftZ;
uniform vec2 uWindBg;
uniform float uOmega;

const int CX[9] = int[9](0, 1, 0, -1, 0, 1, -1, -1, 1);
const int CZ[9] = int[9](0, 0, 1, 0, -1, 1, 1, -1, -1);
const float W[9] = float[9](
    0.44444444, 0.11111111, 0.11111111, 0.11111111, 0.11111111,
    0.02777778, 0.02777778, 0.02777778, 0.02777778
);
const int OPP[9] = int[9](0, 3, 4, 1, 2, 7, 8, 5, 6);

float feqVal(int q, float rho, float ux, float uz) {
    float cu = 3.0 * (float(CX[q]) * ux + float(CZ[q]) * uz);
    float u2 = ux * ux + uz * uz;
    return W[q] * rho * (1.0 + cu + 0.5 * cu * cu - 1.5 * u2);
}

void main() {
    int gx = int(gl_GlobalInvocationID.x);
    int gz = int(gl_GlobalInvocationID.y);
    int lyr = int(gl_GlobalInvocationID.z);
    if (gx >= uRes || gz >= uRes || lyr >= uLayers) return;

    int cell = (lyr * uRes + gz) * uRes + gx;
    int dstBase = cell * 9;

    // Open far-field sponge boundary
    if (gx == 0 || gx == uRes - 1 || gz == 0 || gz == uRes - 1) {
        for (int q = 0; q < 9; q++) {
            fDst[dstBase + q] = feqVal(q, 1.0, uWindBg.x, uWindBg.y);
        }
        fieldOut[cell] = vec4(uWindBg.x, uWindBg.y, 1.0, 0.0);
        return;
    }

    // Pull-scheme streaming anchored to track-space shift
    float fLoc[9];
    float rho = 0.0;
    for (int q = 0; q < 9; q++) {
        int sx = gx + uShiftX - CX[q];
        int sz = gz + uShiftZ - CZ[q];
        float val;
        if (sx <= 0 || sx >= uRes - 1 || sz <= 0 || sz >= uRes - 1) {
            val = feqVal(q, 1.0, uWindBg.x, uWindBg.y);
        } else {
            int sBase = ((lyr * uRes + sz) * uRes + sx) * 9;
            val = fSrc[sBase + q];
        }
        fLoc[q] = val;
        rho += val;
    }
    rho = clamp(rho, 0.70, 1.40);

    float ux = (fLoc[1] + fLoc[5] + fLoc[8] - fLoc[3] - fLoc[6] - fLoc[7]) / rho;
    float uz = (fLoc[2] + fLoc[5] + fLoc[6] - fLoc[4] - fLoc[7] - fLoc[8]) / rho;

    // Vertical inter-layer turbulent coupling across 4 altitude strata
    int upLyr = min(uLayers - 1, lyr + 1);
    int dnLyr = max(0, lyr - 1);
    int sx0 = clamp(gx + uShiftX, 1, uRes - 2);
    int sz0 = clamp(gz + uShiftZ, 1, uRes - 2);
    vec4 fUp = fieldOut[(upLyr * uRes + sz0) * uRes + sx0];
    vec4 fDn = fieldOut[(dnLyr * uRes + sz0) * uRes + sx0];
    float vertMix = (lyr == 0) ? 0.05 : ((lyr == 3) ? 0.08 : 0.07);
    ux += (0.5 * (fUp.x + fDn.x) - ux) * vertMix + uWindBg.x * 0.02;
    uz += (0.5 * (fUp.y + fDn.y) - uz) * vertMix + uWindBg.y * 0.02;

    // Check moving car obstacle / wake forcing in this cell & altitude stratum
    bool solid = false;
    vec2 forceU = vec2(0.0);
    for (int i = 0; i < uNumCars; i++) {
        CarGpu c = cars[i];
        float dx = float(gx) - c.posGrid.x;
        float dz = float(gz) - c.posGrid.y;
        float rad = c.posGrid.z;
        if (abs(dx) <= rad && abs(dz) <= rad) {
            // Altitude weighting: diffusers pump L0->L1, wings force L1/L2, upper wash L3
            float lyrWeight = 1.0;
            if (lyr == 0) lyrWeight = 1.10;
            else if (lyr == 1) lyrWeight = 1.00;
            else if (lyr == 2) lyrWeight = 0.85 * clamp(c.velLat.z * 0.35 + 0.35, 0.35, 1.35);
            else lyrWeight = 0.45 * clamp(c.velLat.z * 0.28 + 0.15, 0.15, 0.90);

            if (lyr <= 2) {
                solid = true;
            }
            forceU = c.velLat.xy * lyrWeight;
            // Subtle trailing vertical upwash impulse behind car center
            float behind = -(dx * c.lookDim.x + dz * c.lookDim.y);
            if (behind > 0.0 && lyr >= 1) {
                forceU += c.velLat.xy * clamp(c.velLat.z * 0.08, 0.0, 0.35);
            }
            break;
        }
    }

    if (solid) {
        ux = forceU.x;
        uz = forceU.y;
    } else if (length(forceU) > 1e-5) {
        ux = mix(ux, forceU.x, 0.35);
        uz = mix(uz, forceU.y, 0.35);
    }

    float sp2 = ux * ux + uz * uz;
    if (sp2 > 0.0225) {
        float sc = 0.15 / sqrt(max(sp2, 1e-6));
        ux *= sc;
        uz *= sc;
    }

    float u2 = ux * ux + uz * uz;
    for (int q = 0; q < 9; q++) {
        float cu = 3.0 * (float(CX[q]) * ux + float(CZ[q]) * uz);
        float feq = W[q] * rho * (1.0 + cu + 0.5 * cu * cu - 1.5 * u2);
        float colVal = fLoc[q] - uOmega * (fLoc[q] - feq);
        if (solid) {
            colVal = fLoc[OPP[q]];
        }
        fDst[dstBase + q] = colVal;
    }

    // Store macro fields & proxy curl/vorticity magnitude
    float vortProxy = (fLoc[2] - fLoc[4]) - (fLoc[1] - fLoc[3]);
    fieldOut[cell] = vec4(ux, uz, rho, vortProxy);
}
"""

SAMPLE_CS_SRC = """
#version 430
layout(local_size_x = 24, local_size_y = 1, local_size_z = 1) in;

struct CarGpu {
    vec4 posGrid;
    vec4 velLat;
    vec4 lookDim;
};

struct ForceOutGpu {
    int carIdx;
    float flLift;
    float frLift;
    float rlLift;
    float rrLift;
    float dragThrust;
    float latForce;
    float vorticity;
    float pressurePa;
};

layout(std430, binding = 2) readonly buffer BufField { vec4 fieldOut[]; };
layout(std430, binding = 3) readonly buffer BufCars { CarGpu cars[24]; };
layout(std430, binding = 4) writeonly buffer BufForces { ForceOutGpu forcesOut[24]; };

uniform int uRes;
uniform int uLayers;
uniform int uNumCars;
uniform float uScaleU;
uniform float uAirRho;

vec4 sampleLayer(int lyr, float fx, float fz) {
    int ix = clamp(int(round(fx)), 1, uRes - 2);
    int iz = clamp(int(round(fz)), 1, uRes - 2);
    return fieldOut[(lyr * uRes + iz) * uRes + ix];
}

void main() {
    int i = int(gl_GlobalInvocationID.x);
    if (i >= uNumCars || i >= 24) return;

    CarGpu c = cars[i];
    ForceOutGpu outF;
    outF.carIdx = int(round(c.posGrid.w));
    outF.flLift = 0.0;
    outF.frLift = 0.0;
    outF.rlLift = 0.0;
    outF.rrLift = 0.0;
    outF.dragThrust = 0.0;
    outF.latForce = 0.0;
    outF.vorticity = 0.0;
    outF.pressurePa = 0.0;

    float gx = c.posGrid.x;
    float gz = c.posGrid.y;
    float spMs = c.lookDim.z;
    if (spMs < 5.0 || gx < 2.0 || gx >= float(uRes - 2) || gz < 2.0 || gz >= float(uRes - 2)) {
        forcesOut[i] = outF;
        return;
    }

    float lx = c.lookDim.x;
    float lz = c.lookDim.y;
    if (abs(lx) + abs(lz) < 0.01) {
        lx = 0.0;
        lz = 1.0;
    }
    float sx = -lz;
    float sz = lx;

    // Sample upstream nose and left/right wing positions across diffuser(L0), front-wing(L1), rear-wing(L2)
    float rad = max(1.2, c.posGrid.z * 0.9);
    float nx = gx + lx * rad;
    float nz = gz + lz * rad;
    vec4 f0 = sampleLayer(0, nx, nz);
    vec4 f1 = sampleLayer(1, nx, nz);
    vec4 f2 = sampleLayer(2, nx, nz);
    vec4 f3 = sampleLayer(3, nx, nz);

    vec4 fL = sampleLayer(1, gx + lx * rad * 0.8 - sx * 0.9, gz + lz * rad * 0.8 - sz * 0.9);
    vec4 fR = sampleLayer(1, gx + lx * rad * 0.8 + sx * 0.9, gz + lz * rad * 0.8 + sz * 0.9);

    vec2 uNose = (f0.xy * 0.30 + f1.xy * 0.40 + f2.xy * 0.22 + f3.xy * 0.08) / uScaleU;
    float coFlow = max(0.0, (uNose.x * lx + uNose.y * lz) / max(5.0, spMs));
    float defFrac = clamp(coFlow * 0.46, 0.0, 0.38);

    // Vorticity from finite curl across L1 & L2
    vec4 dPx = sampleLayer(1, nx + 1.0, nz) - sampleLayer(1, nx - 1.0, nz);
    vec4 dPz = sampleLayer(1, nx, nz + 1.0) - sampleLayer(1, nx, nz - 1.0);
    float curl = abs(dPx.y - dPz.x) * 140.0;

    float vL = (abs(fL.w) + curl * 0.01) * 120.0;
    float vR = (abs(fR.w) + curl * 0.01) * 120.0;
    float asym = clamp((fL.y * sx + fL.x * (-sz) - (fR.y * sx + fR.x * (-sz))) * 4.0 + (vL - vR) * 0.2, -0.35, 0.35);

    float qDyn = 0.5 * uAirRho * spMs * spMs;
    float area = clamp(abs(c.velLat.z) > 0.01 ? 1.50 : 1.50, 0.8, 3.0);
    float cl = c.velLat.z;
    float cdEff = c.velLat.w;
    float baseDf = qDyn * area * cl;
    float baseDr = qDyn * area * cdEff;

    outF.flLift = baseDf * 0.22 * defFrac * (1.0 + asym);
    outF.frLift = baseDf * 0.22 * defFrac * (1.0 - asym);
    outF.rlLift = baseDf * 0.25 * defFrac * (1.0 + asym * 0.7);
    outF.rrLift = baseDf * 0.25 * defFrac * (1.0 - asym * 0.7);
    outF.dragThrust = baseDr * defFrac * 0.88;
    outF.latForce = qDyn * area * 0.16 * asym;
    outF.vorticity = 0.5 * (vL + vR);
    outF.pressurePa = ((f1.z - 1.0) / max(1e-6, uScaleU)) * uAirRho;
    forcesOut[i] = outF;
}
"""


class GpuLbm4LayerSolver:
    def __init__(self, ctx, res: int = 128, domain_m: float = 240.0):
        self.ctx = ctx
        self.res = int(res)
        self.layers = NLAYERS
        self.domain_m = float(domain_m)
        self.dx = self.domain_m / self.res
        self.u_scale = 0.0012
        self.omega = 1.48

        self.init_cs = ctx.compute_shader(INIT_CS_SRC)
        self.step_cs = ctx.compute_shader(STEP_CS_SRC)
        self.sample_cs = ctx.compute_shader(SAMPLE_CS_SRC)

        dist_bytes = self.res * self.res * self.layers * 9 * 4
        field_bytes = self.res * self.res * self.layers * 4 * 4
        self.buf_a = ctx.buffer(reserve=dist_bytes)
        self.buf_b = ctx.buffer(reserve=dist_bytes)
        self.buf_field = ctx.buffer(reserve=field_bytes)
        self.buf_cars = ctx.buffer(reserve=MAX_CARS * 48)
        self.buf_forces = ctx.buffer(reserve=MAX_CARS * 36)

        self.buf_a.bind_to_storage_buffer(0)
        self.buf_b.bind_to_storage_buffer(1)
        self.buf_field.bind_to_storage_buffer(2)
        self.buf_cars.bind_to_storage_buffer(3)
        self.buf_forces.bind_to_storage_buffer(4)

        self.init_cs["uRes"] = self.res
        self.init_cs["uLayers"] = self.layers
        gx = (self.res + 7) // 8
        self.init_cs.run(gx, gx, self.layers)
        ctx.finish()

        self.ping = True
        self.prev_org = None
        self.car_arr = np.zeros((MAX_CARS, 12), dtype=np.float32)

    def release(self):
        for b in (self.buf_a, self.buf_b, self.buf_field, self.buf_cars, self.buf_forces):
            try:
                b.release()
            except Exception:
                pass

    def step(self, cars_data, wind_x: float, wind_z: float, air_rho: float):
        n = min(len(cars_data), MAX_CARS)
        if n == 0:
            return []

        ox = cars_data[0]["px"]
        oz = cars_data[0]["pz"]
        org_ix = int(round(ox / self.dx))
        org_iz = int(round(oz / self.dx))
        if self.prev_org is None:
            shift_x, shift_z = 0, 0
        else:
            shift_x = max(-16, min(16, org_ix - self.prev_org[0]))
            shift_z = max(-16, min(16, org_iz - self.prev_org[1]))
        self.prev_org = (org_ix, org_iz)

        anc_x = org_ix * self.dx
        anc_z = org_iz * self.dx
        half_n = self.res * 0.5
        inv_dx = 1.0 / self.dx

        self.car_arr.fill(0.0)
        for i in range(n):
            c = cars_data[i]
            gx = half_n + (c["px"] - anc_x) * inv_dx
            gz = half_n + (c["pz"] - anc_z) * inv_dx
            rad = max(1.0, max(c["width"], c["length"] * 0.45) * 0.5 * inv_dx)
            cd_eff = c["cd"] * (0.72 if c["drs"] > 0.5 else 1.0)
            ux_l = max(-0.10, min(0.10, c["vx"] * self.u_scale * cd_eff))
            uz_l = max(-0.10, min(0.10, c["vz"] * self.u_scale * cd_eff))
            sp_ms = math.hypot(c["vx"], c["vz"])

            self.car_arr[i, 0] = gx
            self.car_arr[i, 1] = gz
            self.car_arr[i, 2] = rad
            self.car_arr[i, 3] = float(c["carIdx"])
            self.car_arr[i, 4] = ux_l
            self.car_arr[i, 5] = uz_l
            self.car_arr[i, 6] = float(c["cl"])
            self.car_arr[i, 7] = float(cd_eff)
            self.car_arr[i, 8] = float(c["lookX"])
            self.car_arr[i, 9] = float(c["lookZ"])
            self.car_arr[i, 10] = float(sp_ms)
            self.car_arr[i, 11] = float(c["drs"])

        self.buf_cars.write(self.car_arr[:n].tobytes())

        if self.ping:
            self.buf_a.bind_to_storage_buffer(0)
            self.buf_b.bind_to_storage_buffer(1)
        else:
            self.buf_b.bind_to_storage_buffer(0)
            self.buf_a.bind_to_storage_buffer(1)
        self.ping = not self.ping

        ux_bg = max(-0.08, min(0.08, wind_x * self.u_scale))
        uz_bg = max(-0.08, min(0.08, wind_z * self.u_scale))

        self.step_cs["uRes"] = self.res
        if "uLayers" in self.step_cs:
            self.step_cs["uLayers"] = self.layers
        self.step_cs["uNumCars"] = n
        self.step_cs["uShiftX"] = shift_x
        self.step_cs["uShiftZ"] = shift_z
        self.step_cs["uWindBg"] = (ux_bg, uz_bg)
        self.step_cs["uOmega"] = self.omega

        groups = (self.res + 7) // 8
        self.step_cs.run(groups, groups, self.layers)

        self.sample_cs["uRes"] = self.res
        if "uLayers" in self.sample_cs:
            self.sample_cs["uLayers"] = self.layers
        self.sample_cs["uNumCars"] = n
        self.sample_cs["uScaleU"] = self.u_scale
        self.sample_cs["uAirRho"] = float(air_rho)
        self.sample_cs.run(1, 1, 1)
        self.ctx.finish()

        raw = self.buf_forces.read(size=n * 36)
        out = []
        for i in range(n):
            tup = struct.unpack_from("<i8f", raw, i * 36)
            out.append(tup)
        return out


# Vectorized NumPy CPU fallback solver (D2Q9 2-layer proxy)
CX = np.array([0, 1, 0, -1, 0, 1, -1, -1, 1], dtype=np.int32)
CY = np.array([0, 0, 1, 0, -1, 1, 1, -1, -1], dtype=np.int32)
W = np.array([4 / 9, 1 / 9, 1 / 9, 1 / 9, 1 / 9, 1 / 36, 1 / 36, 1 / 36, 1 / 36], dtype=np.float32)
OPP = np.array([0, 3, 4, 1, 2, 7, 8, 5, 6], dtype=np.int32)


class D2Q9PackSolver:
    def __init__(self, res: int = 96, domain_m: float = 220.0):
        self.res = int(res)
        self.domain_m = float(domain_m)
        self.dx = self.domain_m / self.res
        self.f = np.broadcast_to(W[:, None, None], (9, self.res, self.res)).copy()
        self.feq = np.empty_like(self.f)
        self.solid = np.zeros((self.res, self.res), dtype=bool)
        self.omega = np.float32(1.45)

    def _equilibrium(self, rho, ux, uz):
        u2 = ux * ux + uz * uz
        for q in range(9):
            cu = 3.0 * (CX[q] * ux + CY[q] * uz)
            self.feq[q] = W[q] * rho * (1.0 + cu + 0.5 * cu * cu - 1.5 * u2)

    def step(self, cars_data, wind_x: float, wind_z: float, air_rho: float):
        n = len(cars_data)
        if n == 0:
            return []

        ox = cars_data[0]["px"]
        oz = cars_data[0]["pz"]
        u_scale = np.float32(0.0012)
        ux_bg = np.clip(wind_x * u_scale, -0.08, 0.08)
        uz_bg = np.clip(wind_z * u_scale, -0.08, 0.08)

        self.solid.fill(False)
        ux_force = np.zeros((self.res, self.res), dtype=np.float32)
        uz_force = np.zeros((self.res, self.res), dtype=np.float32)

        half_n = self.res * 0.5
        inv_dx = 1.0 / self.dx
        car_grid_pos = []

        for c in cars_data:
            gx = half_n + (c["px"] - ox) * inv_dx
            gz = half_n + (c["pz"] - oz) * inv_dx
            car_grid_pos.append((gx, gz, c))
            if 2 <= gx < self.res - 2 and 2 <= gz < self.res - 2:
                ix = int(round(gx))
                iz = int(round(gz))
                rad = max(1, int(round(max(c["width"], c["length"] * 0.45) * 0.5 * inv_dx)))
                x0, x1 = max(1, ix - rad), min(self.res - 1, ix + rad + 1)
                z0, z1 = max(1, iz - rad), min(self.res - 1, iz + rad + 1)
                self.solid[z0:z1, x0:x1] = True
                cd_eff = c["cd"] * (0.72 if c["drs"] > 0.5 else 1.0)
                ux_force[z0:z1, x0:x1] = np.clip(c["vx"] * u_scale * cd_eff, -0.10, 0.10)
                uz_force[z0:z1, x0:x1] = np.clip(c["vz"] * u_scale * cd_eff, -0.10, 0.10)

        rho = np.clip(np.sum(self.f, axis=0), 0.7, 1.4)
        ux = (self.f[1] + self.f[5] + self.f[8] - self.f[3] - self.f[6] - self.f[7]) / rho
        uz = (self.f[2] + self.f[5] + self.f[6] - self.f[4] - self.f[7] - self.f[8]) / rho

        ux = np.where(self.solid, ux_force, ux + ux_bg * 0.04)
        uz = np.where(self.solid, uz_force, uz + uz_bg * 0.04)
        speed_sq = ux * ux + uz * uz
        too_fast = speed_sq > 0.0225
        if np.any(too_fast):
            fac = np.float32(0.15) / np.sqrt(np.maximum(speed_sq, 1e-6))
            ux = np.where(too_fast, ux * fac, ux)
            uz = np.where(too_fast, uz * fac, uz)

        self._equilibrium(rho, ux, uz)
        f_col = self.f - self.omega * (self.f - self.feq)
        for q in range(9):
            f_col[q] = np.where(self.solid, self.f[OPP[q]], f_col[q])
        for q in range(9):
            self.f[q] = np.roll(np.roll(f_col[q], int(CX[q]), axis=1), int(CY[q]), axis=0)

        self._equilibrium(np.ones_like(rho), np.full_like(ux, ux_bg), np.full_like(uz, uz_bg))
        for q in range(9):
            self.f[q, 0, :] = self.feq[q, 0, :]
            self.f[q, -1, :] = self.feq[q, -1, :]
            self.f[q, :, 0] = self.feq[q, :, 0]
            self.f[q, :, -1] = self.feq[q, :, -1]

        vort_field = (np.roll(uz, -1, axis=1) - np.roll(uz, 1, axis=1)) - (np.roll(ux, -1, axis=0) - np.roll(ux, 1, axis=0))
        p_norm = (rho - 1.0) / np.float32(max(1e-6, u_scale))

        out = []
        for gx, gz, c in car_grid_pos:
            sp_ms = float(np.hypot(c["vx"], c["vz"]))
            if sp_ms < 5.0 or not (2 <= gx < self.res - 2 and 2 <= gz < self.res - 2):
                out.append((c["carIdx"], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
                continue

            lx, lz = c["lookX"], c["lookZ"]
            if abs(lx) + abs(lz) < 0.01:
                lx, lz = 0.0, 1.0
            sx, sz = -lz, lx

            ix = int(np.clip(round(gx + lx * 1.2), 1, self.res - 2))
            iz = int(np.clip(round(gz + lz * 1.2), 1, self.res - 2))
            ix_l = int(np.clip(round(gx + lx * 1.0 - sx * 0.8), 1, self.res - 2))
            iz_l = int(np.clip(round(gz + lz * 1.0 - sz * 0.8), 1, self.res - 2))
            ix_r = int(np.clip(round(gx + lx * 1.0 + sx * 0.8), 1, self.res - 2))
            iz_r = int(np.clip(round(gz + lz * 1.0 + sz * 0.8), 1, self.res - 2))

            u_loc_x = float(ux[iz, ix] / u_scale)
            u_loc_z = float(uz[iz, ix] / u_scale)
            co_flow = max(0.0, (u_loc_x * lx + u_loc_z * lz) / max(5.0, sp_ms))
            def_frac = float(np.clip(co_flow * 0.45, 0.0, 0.35))

            v_l = abs(float(vort_field[iz_l, ix_l])) * 120.0
            v_r = abs(float(vort_field[iz_r, ix_r])) * 120.0
            asym = float(np.clip((v_l - v_r) * 0.5, -0.35, 0.35))

            q_dyn = 0.5 * air_rho * sp_ms * sp_ms
            area = max(0.5, c["width"] * c["height"] * 0.82)
            base_df = q_dyn * area * c["cl"]
            base_dr = q_dyn * area * c["cd"]

            fl = base_df * 0.21 * def_frac * (1.0 + asym)
            fr = base_df * 0.21 * def_frac * (1.0 - asym)
            rl = base_df * 0.24 * def_frac * (1.0 + asym * 0.7)
            rr = base_df * 0.24 * def_frac * (1.0 - asym * 0.7)
            d_th = base_dr * def_frac * 0.85
            lat_f = q_dyn * area * 0.15 * asym
            vort_c = float(0.5 * (v_l + v_r))
            p_pa = float(p_norm[iz, ix] * air_rho)
            out.append((c["carIdx"], fl, fr, rl, rr, d_th, lat_f, vort_c, p_pa))
        return out


def make_test_cars():
    cars = []
    for i in range(MAX_CARS):
        cars.append({
            "carIdx": i,
            "px": 0.0 if i < 2 else (i % 4 - 1.5) * 6.0,
            "py": 0.0,
            "pz": -i * 12.0,
            "vx": 0.0,
            "vy": 0.0,
            "vz": 72.0,
            "lookX": 0.0,
            "lookZ": 1.0,
            "width": 2.0,
            "height": 1.05,
            "length": 5.5,
            "cl": 3.5,
            "cd": 1.2,
            "drs": 0.0,
        })
    return cars


def create_best_solver(backend: str = "auto", res_arg: str = "auto"):
    want_gpu = backend in ("auto", "gpu") and moderngl is not None
    if want_gpu:
        try:
            ctx = moderngl.create_standalone_context(require=430)
            renderer = ctx.info.get("GL_RENDERER", "OpenGL 4.30")
            test_cars = make_test_cars()

            if str(res_arg).lower() == "auto":
                for cand_res in (256, 192, 128, 96):
                    s = GpuLbm4LayerSolver(ctx, res=cand_res, domain_m=240.0)
                    for _ in range(4):
                        s.step(test_cars, 0.0, 0.0, 1.225)
                    t0 = time.perf_counter()
                    for _ in range(12):
                        s.step(test_cars, 0.0, 0.0, 1.225)
                    dt_ms = ((time.perf_counter() - t0) / 12.0) * 1000.0
                    if dt_ms <= 8.0 or cand_res == 96:
                        print(f"[TrueWake GPU CFD] Auto-selected {cand_res}x{cand_res}x{NLAYERS} ({1000.0/max(0.1,dt_ms):.0f} Hz) on {renderer}")
                        return s, "GPU_4LAYER", f"{cand_res}x{cand_res}x{NLAYERS}"
                    s.release()
            else:
                res_val = max(64, int(res_arg))
                res_val = (res_val // 8) * 8
                s = GpuLbm4LayerSolver(ctx, res=res_val, domain_m=240.0)
                print(f"[TrueWake GPU CFD] Initialized {res_val}x{res_val}x{NLAYERS} on {renderer}")
                return s, "GPU_4LAYER", f"{res_val}x{res_val}x{NLAYERS}"
        except Exception as e:
            if backend == "gpu":
                raise
            print(f"[TrueWake CFD] GPU backend unavailable ({e}); using CPU NumPy fallback.")

    res_cpu = 96 if str(res_arg).lower() == "auto" else max(48, int(res_arg))
    return D2Q9PackSolver(res=res_cpu, domain_m=220.0), "CPU_NUMPY", f"{res_cpu}x{res_cpu}"


def run_self_test(backend: str = "auto", res_arg: str = "auto"):
    assert ctypes.sizeof(CfdInStruct) == 1480, f"Unexpected CfdInStruct size {ctypes.sizeof(CfdInStruct)}"
    assert ctypes.sizeof(CfdOutStruct) == 892, f"Unexpected CfdOutStruct size {ctypes.sizeof(CfdOutStruct)}"

    solver, b_name, grid_label = create_best_solver(backend=backend, res_arg=res_arg)
    cars = make_test_cars()

    for _ in range(10):
        solver.step(cars, 0.0, 0.0, 1.225)
    t0 = time.perf_counter()
    res_list = []
    n_bench = 30
    for _ in range(n_bench):
        res_list = solver.step(cars, 0.0, 0.0, 1.225)
    dt_s = time.perf_counter() - t0
    fps = n_bench / max(1e-6, dt_s)
    assert len(res_list) == MAX_CARS
    trail_fl = res_list[1][1]
    trail_drag = res_list[1][5]
    assert math.isfinite(trail_fl) and math.isfinite(trail_drag)
    assert trail_drag > 100.0 and trail_fl > 100.0, f"Unexpected low trail wake: fl={trail_fl}, drag={trail_drag}"

    if hasattr(solver, "release"):
        solver.release()

    tag = "Local\\TrueWake_SelfTest_MMF"
    m_in = mmap.mmap(-1, ctypes.sizeof(CfdInStruct), tagname=tag)
    try:
        pkt = CfdInStruct(magic=MAGIC, version=VERSION, heartbeat=123.456, activeCount=24, airDensity=1.225)
        pkt.cars[1].carIdx = 1
        pkt.cars[1].vz = 72.0
        m_in.seek(0)
        m_in.write(bytes(pkt))
        m_in2 = mmap.mmap(-1, ctypes.sizeof(CfdInStruct), tagname=tag)
        m_in2.seek(0)
        raw = m_in2.read(ctypes.sizeof(CfdInStruct))
        pkt2 = CfdInStruct.from_buffer_copy(raw)
        m_in2.close()
        assert pkt2.magic == MAGIC and pkt2.activeCount == 24 and abs(pkt2.cars[1].vz - 72.0) < 1e-4
    finally:
        m_in.close()

    print(
        f"SIDECAR_SELF_TEST=PASS backend={b_name} grid={grid_label} cars={MAX_CARS} "
        f"fps={fps:.1f}Hz sizeof_in={ctypes.sizeof(CfdInStruct)} sizeof_out={ctypes.sizeof(CfdOutStruct)} "
        f"trail_fl={trail_fl:.1f}N trail_drag={trail_drag:.1f}N"
    )


def main():
    ap = argparse.ArgumentParser(description="TrueWake v5.1 High-Res GPU 4-Layer LBM CFD Sidecar")
    ap.add_argument("--res", default="auto", help="Grid resolution ('auto' or 96/128/192/256)")
    ap.add_argument("--backend", default="auto", choices=["auto", "gpu", "cpu"], help="Compute backend")
    ap.add_argument("--auto-idle", action="store_true", help="Sleep at zero GPU load until AC enters track, then auto-wake/sleep")
    ap.add_argument("--self-test", action="store_true", help="Run 24-car LBM & mmap verification")
    args = ap.parse_args()

    if args.self_test:
        run_self_test(backend=args.backend, res_arg=args.res)
        return

    in_sz = ctypes.sizeof(CfdInStruct)
    out_sz = ctypes.sizeof(CfdOutStruct)
    shm_in = mmap.mmap(-1, in_sz, tagname="Local\\TrueWake_CFD_In")
    shm_out = mmap.mmap(-1, out_sz, tagname="Local\\TrueWake_CFD_Out")

    out_pkt = CfdOutStruct()
    out_pkt.magic = MAGIC
    out_pkt.version = VERSION

    solver = None
    if not args.auto_idle:
        solver, b_name, grid_label = create_best_solver(backend=args.backend, res_arg=args.res)
        out_pkt.gridRes = solver.res
        print(f"[TrueWake CFD Sidecar] Active backend={b_name} grid={grid_label} (24 cars)")
        print("[TrueWake CFD Sidecar] Waiting for Assetto Corsa (Local\\TrueWake_CFD_In)... Press Ctrl+C to stop.")

    try:
        fps_ema = 120.0
        last_in_hb = -1.0
        last_active_wall = time.perf_counter()
        while True:
            t_start = time.perf_counter()
            shm_in.seek(0)
            in_pkt = CfdInStruct.from_buffer_copy(shm_in.read(in_sz))

            hb_ok = (in_pkt.magic == MAGIC and in_pkt.activeCount > 0 and in_pkt.heartbeat != last_in_hb and in_pkt.heartbeat > 0.0)
            if hb_ok:
                last_in_hb = in_pkt.heartbeat
                last_active_wall = t_start

            if args.auto_idle and (t_start - last_active_wall > 5.0 or in_pkt.magic != MAGIC):
                if solver is not None:
                    if hasattr(solver, "release"):
                        solver.release()
                    solver = None
                out_pkt.activeCount = 0
                time.sleep(0.5)
                continue

            if solver is None:
                solver, b_name, grid_label = create_best_solver(backend=args.backend, res_arg=args.res)
                out_pkt.gridRes = solver.res

            now = time.perf_counter()
            if in_pkt.magic == MAGIC and in_pkt.activeCount > 0:
                cnt = min(in_pkt.activeCount, MAX_CARS)
                cars = []
                for i in range(cnt):
                    ci = in_pkt.cars[i]
                    cars.append({
                        "carIdx": int(ci.carIdx),
                        "px": float(ci.px), "py": float(ci.py), "pz": float(ci.pz),
                        "vx": float(ci.vx), "vy": float(ci.vy), "vz": float(ci.vz),
                        "lookX": float(ci.lookX), "lookZ": float(ci.lookZ),
                        "width": float(ci.width), "height": float(ci.height), "length": float(ci.length),
                        "cl": float(ci.cl), "cd": float(ci.cd), "drs": float(ci.drs),
                    })
                results = solver.step(cars, float(in_pkt.windX), float(in_pkt.windZ), float(in_pkt.airDensity or 1.225))
                out_pkt.activeCount = len(results)
                for i, tup in enumerate(results):
                    fo = out_pkt.forces[i]
                    fo.carIdx, fo.flLift, fo.frLift, fo.rlLift, fo.rrLift, fo.dragThrust, fo.latForce, fo.vorticity, fo.pressurePa = tup
            else:
                out_pkt.activeCount = 0

            dt_loop = max(1e-4, time.perf_counter() - t_start)
            fps_ema = fps_ema + ((1.0 / dt_loop) - fps_ema) * 0.1
            out_pkt.heartbeat = now
            out_pkt.solverFps = float(fps_ema)

            shm_out.seek(0)
            shm_out.write(bytes(out_pkt))

            # Cap to ~120 Hz max so AC render/physics keeps full headroom
            if dt_loop < 0.008:
                time.sleep(0.008 - dt_loop)
    except KeyboardInterrupt:
        print("\n[TrueWake CFD Sidecar] Stopped.")
    finally:
        if solver is not None and hasattr(solver, "release"):
            solver.release()
        shm_in.close()
        shm_out.close()


if __name__ == "__main__":
    main()
