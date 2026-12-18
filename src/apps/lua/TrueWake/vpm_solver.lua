-- TrueWake v4.0: Multi-Filament 3D Interacting Vortex Particle Method (VPM)
-- Pure-Lua mesh-free Lagrangian wake solver scaled for 24 simultaneous cars.
-- Emits 4 vortex filament cores per active car (L/R Wingtip + L/R Diffuser/Tyre),
-- applies mutual Biot-Savart induction + ground-mirror reflection (y_img = -y) +
-- vortex stretching, and solves asymmetric FL/FR/RL/RR corner wash for 6-DOF injection.

local carProfiles = require('car_profiles')

local M = {}

M.MAX_SLOTS = 24
local MAX_EMITTERS = 24
local MAX_FILAMENTS = 32
local EMIT_INTERVAL_S = 0.065
local MUTUAL_RADIUS_SQ = 10.0 * 10.0
local EVAL_RADIUS_SQ = 16.0 * 16.0
local INV_4PI = 1.0 / (4.0 * math.pi)
local NU_TURB = 0.08

local function clamp(v, lo, hi)
  if v ~= v then return lo end
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function newFilament()
  return {
    active = false,
    timestamp = 0.0,
    -- Wingtip left / right centers + vorticity circulation
    lx = 0.0, ly = 0.0, lz = 0.0,
    rx = 0.0, ry = 0.0, rz = 0.0,
    -- Lower diffuser/tyre left / right centers
    dlx = 0.0, dly = 0.0, dlz = 0.0,
    drx = 0.0, dry = 0.0, drz = 0.0,
    -- Filament tangent axis (dir) & velocities from self/mutual induction
    dirX = 0.0, dirY = 0.0, dirZ = 1.0,
    gammaWing = 0.0,
    gammaDiff = 0.0,
    sigma0 = 0.24,
    speed = 0.0,
    stretch = 1.0,
  }
end

local function newEmitterBuf()
  local fils = {}
  for k = 1, MAX_FILAMENTS do
    fils[k] = newFilament()
  end
  return {
    fils = fils,
    head = 0,
    count = 0,
    lastEmitTime = -10.0,
    minX = 0.0, maxX = 0.0,
    minZ = 0.0, maxZ = 0.0,
    hasBounds = false,
  }
end

local function newVpmResult()
  return {
    washFL = 0.0,
    washFR = 0.0,
    washRL = 0.0,
    washRR = 0.0,
    asymFrontFrac = 0.0,
    asymRearFrac = 0.0,
    vorticity = 0.0,
    velDeficit = 0.0,
    mutStretch = 1.0,
    activeFilaments = 0,
    smFL = 0.0,
    smFR = 0.0,
    smRL = 0.0,
    smRR = 0.0,
  }
end

local emitters = {}
local allocatedCount = 0
local liveEmit = {
  clTotal = 0, cdTotal = 0, diffuserCL = 0, wingCL = 0,
  emitFrontRH = 0.05, emitRearRH = 0.065, emitRakeMm = 15.0,
  diffuserHeight = 0.22, wingHeight = 0.82, diffuserRadius = 0.78,
  drsActive = false, wheelWakeFactor = 0.35, span = 1.7, wakeHeightOffset = 0.5,
  tyreTrackHalfW = 0.80, tyrePlumeStrength = 0.40, tyrePlumeRadius = 0.32,
  sprayFactor = 0, emitWidth = 1.85, source = 'Geom',
}

local vpmSlots = {}
for s = 0, M.MAX_SLOTS - 1 do
  vpmSlots[s] = newVpmResult()
end

function M.init(carsCount)
  local target = clamp(carsCount or 1, 1, MAX_EMITTERS)
  if target > allocatedCount then
    for i = allocatedCount, target - 1 do
      emitters[i] = newEmitterBuf()
    end
    allocatedCount = target
  end
  M.reset()
end

function M.reset()
  for i = 0, allocatedCount - 1 do
    local eb = emitters[i]
    if eb then
      eb.head = 0
      eb.count = 0
      eb.lastEmitTime = -10.0
      eb.hasBounds = false
      for k = 1, MAX_FILAMENTS do
        eb.fils[k].active = false
      end
    end
  end
  for s = 0, M.MAX_SLOTS - 1 do
    local r = vpmSlots[s]
    r.washFL = 0.0
    r.washFR = 0.0
    r.washRL = 0.0
    r.washRR = 0.0
    r.asymFrontFrac = 0.0
    r.asymRearFrac = 0.0
    r.vorticity = 0.0
    r.velDeficit = 0.0
    r.mutStretch = 1.0
    r.activeFilaments = 0
  end
end

-- Helper: regularized Lamb-Oseen / Biot-Savart 2D-plane cross-induction + ground mirror
-- Computes swirl velocity magnitude (vy, vlat) induced at point (px, py, pz) by core (cx, cy, cz)
local function coreInduceMag(px, py, pz, cx, cy, cz, gamma, sigmaSq)
  local dx = px - cx
  local dy = py - cy
  local dz = pz - cz
  local rSq = dx * dx + dy * dy + dz * dz
  if rSq > 64.0 then
    return 0.0, 0.0
  end
  local denom = rSq + sigmaSq
  -- Real core tangential factor + ground image cancellation/outwash
  local swReal = (gamma * INV_4PI) / denom
  local dyImg = py + math.max(0.05, cy)
  local rImgSq = dx * dx + dyImg * dyImg + dz * dz + sigmaSq
  local swImg = (gamma * INV_4PI) / rImgSq
  local netV = swReal * math.sqrt(rSq + 0.04) - swImg * 0.45
  local horiz = math.sqrt(dx * dx + dz * dz)
  local liftSign = (dy >= 0.0) and 1.0 or -1.0
  return netV * liftSign, (horiz > 0.01) and (swReal - swImg * 0.5) * horiz or 0.0
end

local function emitFilamentPair(eb, carIdx, car, metrics, simTime)
  local okEmit = carProfiles.readEmitterAero(carIdx or 0, liveEmit)
  local speedMs = math.max(5.0, (car.speedKmh or 0.0) / 3.6)
  local span = math.max(1.1, metrics.span or 1.75)
  local halfWingSpan = span * 0.46
  local halfDiffSpan = (metrics.rearTrackHalfW or 0.78) * 0.85
  local wingH = okEmit and liveEmit.wingHeight or (metrics.wakeHeightOffset or 0.72)
  local diffH = okEmit and liveEmit.diffuserHeight or 0.22
  local rearOff = metrics.rearEmitOffset or 2.2

  local pos = car.position
  local look = car.look
  local side = car.side or look
  local up = car.up

  local baseX = pos.x - look.x * rearOff
  local baseY = pos.y - look.y * rearOff
  local baseZ = pos.z - look.z * rearOff

  local nextIdx = (eb.head % MAX_FILAMENTS) + 1
  local f = eb.fils[nextIdx]

  f.lx = baseX + up.x * wingH - side.x * halfWingSpan
  f.ly = math.max(0.08, baseY + up.y * wingH)
  f.lz = baseZ + up.z * wingH - side.z * halfWingSpan

  f.rx = baseX + up.x * wingH + side.x * halfWingSpan
  f.ry = math.max(0.08, baseY + up.y * wingH)
  f.rz = baseZ + up.z * wingH + side.z * halfWingSpan

  f.dlx = baseX + up.x * diffH - side.x * halfDiffSpan
  f.dly = math.max(0.05, baseY + up.y * diffH)
  f.dlz = baseZ + up.z * diffH - side.z * halfDiffSpan

  f.drx = baseX + up.x * diffH + side.x * halfDiffSpan
  f.dry = math.max(0.05, baseY + up.y * diffH)
  f.drz = baseZ + up.z * diffH + side.z * halfDiffSpan

  f.dirX = look.x
  f.dirY = look.y
  f.dirZ = look.z

  local wingCL = okEmit and liveEmit.wingCL or 1.4
  local diffCL = okEmit and liveEmit.diffuserCL or 0.9
  f.gammaWing = clamp(0.5 * wingCL * speedMs / (span * 0.85), 0.5, 55.0)
  f.gammaDiff = clamp(0.5 * diffCL * speedMs / (halfDiffSpan * 1.6), 0.3, 45.0)
  f.sigma0 = clamp(span * 0.14, 0.16, 0.42)
  f.speed = speedMs
  f.stretch = 1.0
  f.timestamp = simTime
  f.active = true

  eb.head = nextIdx
  if eb.count < MAX_FILAMENTS then
    eb.count = eb.count + 1
  end
  eb.lastEmitTime = simTime

  local mnX = math.min(f.lx, f.rx, f.dlx, f.drx)
  local mxX = math.max(f.lx, f.rx, f.dlx, f.drx)
  local mnZ = math.min(f.lz, f.rz, f.dlz, f.drz)
  local mxZ = math.max(f.lz, f.rz, f.dlz, f.drz)
  if eb.hasBounds then
    if mnX < eb.minX then eb.minX = mnX end
    if mxX > eb.maxX then eb.maxX = mxX end
    if mnZ < eb.minZ then eb.minZ = mnZ end
    if mxZ > eb.maxZ then eb.maxZ = mxZ end
  else
    eb.minX, eb.maxX = mnX, mxX
    eb.minZ, eb.maxZ = mnZ, mxZ
    eb.hasBounds = true
  end
end

function M.update(dt, simTime, wakeLengthSec)
  local sim = ac.getSim()
  local carsCount = math.min((sim and sim.carsCount) or 0, allocatedCount)
  local safeDt = clamp(dt or 0.016, 0.001, 0.05)
  local maxAge = clamp(wakeLengthSec or 1.5, 0.5, 3.0)

  -- 1) Self-induced wingtip + ground-mirror advection & expiry per emitter
  for i = 0, carsCount - 1 do
    local eb = emitters[i]
    if eb then
      local minX, maxX = 1e9, -1e9
      local minZ, maxZ = 1e9, -1e9
      local activeN = 0
      local fils = eb.fils
      for k = 1, MAX_FILAMENTS do
        local f = fils[k]
        if f.active then
          local age = simTime - f.timestamp
          if age > maxAge or age < -0.5 then
            f.active = false
          else
            local sigmaSq = f.sigma0 * f.sigma0 + 4.0 * NU_TURB * age
            -- Downwash from opposite tip pushes wingtip vortices down toward ground, mirror pushes outward
            local spanSq = (f.rx - f.lx) * (f.rx - f.lx) + (f.rz - f.lz) * (f.rz - f.lz) + sigmaSq
            local downW = -(f.gammaWing * INV_4PI) / spanSq
            local sideOut = (f.gammaWing * INV_4PI) / (4.0 * f.ly * f.ly + sigmaSq)
            local latX = -f.dirZ
            local latZ = f.dirX

            f.ly = math.max(0.06, f.ly + downW * safeDt * 0.45)
            f.ry = math.max(0.06, f.ry + downW * safeDt * 0.45)
            f.lx = f.lx - latX * sideOut * safeDt * 0.35
            f.lz = f.lz - latZ * sideOut * safeDt * 0.35
            f.rx = f.rx + latX * sideOut * safeDt * 0.35
            f.rz = f.rz + latZ * sideOut * safeDt * 0.35

            -- Diffuser cores rise gently and spread wider by ground-effect mirror
            local upDiff = (f.gammaDiff * INV_4PI) / (spanSq * 0.55 + sigmaSq)
            f.dly = math.min(2.2, f.dly + upDiff * safeDt * 0.35)
            f.dry = math.min(2.2, f.dry + upDiff * safeDt * 0.35)

            local fMinX = math.min(f.lx, f.rx)
            local fMaxX = math.max(f.lx, f.rx)
            local fMinZ = math.min(f.lz, f.rz)
            local fMaxZ = math.max(f.lz, f.rz)
            if fMinX < minX then minX = fMinX end
            if fMaxX > maxX then maxX = fMaxX end
            if fMinZ < minZ then minZ = fMinZ end
            if fMaxZ > maxZ then maxZ = fMaxZ end
            activeN = activeN + 1
          end
        end
      end
      if activeN > 0 then
        eb.minX, eb.maxX = minX, maxX
        eb.minZ, eb.maxZ = minZ, maxZ
        eb.hasBounds = true
      else
        eb.hasBounds = false
      end

      -- Emit new filament pair on cadence when moving > 5 m/s
      local car = ac.getCar(i)
      if car and car.isActive and not car.isInPit then
        local spMs = (car.speedKmh or 0.0) / 3.6
        if spMs > 5.0 and (simTime - eb.lastEmitTime) >= EMIT_INTERVAL_S then
          local metrics = carProfiles.getMetrics(i)
          emitFilamentPair(eb, i, car, metrics, simTime)
        end
      end
    end
  end

  -- 2) Mutual Vortex-to-Vortex induction & stretching between overlapping car packs
  for i = 0, carsCount - 2 do
    local ebA = emitters[i]
    if ebA and ebA.hasBounds then
      local headA = ebA.fils[((ebA.head - 1) % MAX_FILAMENTS) + 1]
      if headA and headA.active then
        for j = i + 1, carsCount - 1 do
          local ebB = emitters[j]
          if ebB and ebB.hasBounds then
            if not (ebA.maxX + 10.0 < ebB.minX or ebA.minX - 10.0 > ebB.maxX or ebA.maxZ + 10.0 < ebB.minZ or ebA.minZ - 10.0 > ebB.maxZ) then
              local headB = ebB.fils[((ebB.head - 1) % MAX_FILAMENTS) + 1]
              if headB and headB.active then
                local dx = headB.lx - headA.lx
                local dz = headB.lz - headA.lz
                local dSq = dx * dx + dz * dz
                if dSq < MUTUAL_RADIUS_SQ then
                  local kStr = clamp(1.0 - dSq / MUTUAL_RADIUS_SQ, 0.0, 1.0) * 0.25
                  headA.stretch = clamp(headA.stretch + kStr * safeDt * 6.0, 1.0, 1.85)
                  headB.stretch = clamp(headB.stretch + kStr * safeDt * 6.0, 1.0, 1.85)
                end
              end
            end
          end
        end
      end
    end
  end
end

function M.solveForCar(targetIdx, slotIdx, dt, simTime, wakeLengthSec)
  local sIdx = clamp(slotIdx or 0, 0, M.MAX_SLOTS - 1)
  local res = vpmSlots[sIdx]
  res.washFL = 0.0
  res.washFR = 0.0
  res.washRL = 0.0
  res.washRR = 0.0
  res.asymFrontFrac = 0.0
  res.asymRearFrac = 0.0
  res.vorticity = 0.0
  res.velDeficit = 0.0
  res.mutStretch = 1.0
  res.activeFilaments = 0

  local target = ac.getCar(targetIdx)
  if not target or not target.isActive or (target.speedKmh or 0.0) < 18.0 then
    res.smFL, res.smFR, res.smRL, res.smRR = 0.0, 0.0, 0.0, 0.0
    return res
  end

  local metrics = carProfiles.getMetrics(targetIdx)
  local pos = target.position
  local look = target.look
  local side = target.side or look
  local hwF = metrics.frontTrackHalfW or 0.78
  local hwR = metrics.rearTrackHalfW or 0.78
  local fZ = metrics.frontZoneZ or 1.8
  local rZ = metrics.rearZoneZ or -1.8

  local flX, flY, flZ = pos.x + look.x * fZ - side.x * hwF, pos.y + 0.35, pos.z + look.z * fZ - side.z * hwF
  local frX, frY, frZ = pos.x + look.x * fZ + side.x * hwF, pos.y + 0.35, pos.z + look.z * fZ + side.z * hwF
  local rlX, rlY, rlZ = pos.x + look.x * rZ - side.x * hwR, pos.y + 0.75, pos.z + look.z * rZ - side.z * hwR
  local rrX, rrY, rrZ = pos.x + look.x * rZ + side.x * hwR, pos.y + 0.75, pos.z + look.z * rZ + side.z * hwR

  local sim = ac.getSim()
  local carsCount = math.min((sim and sim.carsCount) or 0, allocatedCount)
  local maxAge = clamp(wakeLengthSec or 1.5, 0.5, 3.0)

  local sumFL, sumFR, sumRL, sumRR = 0.0, 0.0, 0.0, 0.0
  local peakVort, maxStretch = 0.0, 1.0
  local activeFilCount = 0

  for i = 0, carsCount - 1 do
    if i ~= targetIdx then
      local eb = emitters[i]
      if eb and eb.hasBounds then
        if not (pos.x + 20.0 < eb.minX or pos.x - 20.0 > eb.maxX or pos.z + 20.0 < eb.minZ or pos.z - 20.0 > eb.maxZ) then
          local fils = eb.fils
          for k = 1, MAX_FILAMENTS do
            local f = fils[k]
            if f.active then
              local age = simTime - f.timestamp
              if age >= 0.0 and age <= maxAge then
                local cx = 0.5 * (f.lx + f.rx)
                local cz = 0.5 * (f.lz + f.rz)
                local dSq = (pos.x - cx) * (pos.x - cx) + (pos.z - cz) * (pos.z - cz)
                if dSq < EVAL_RADIUS_SQ then
                  activeFilCount = activeFilCount + 1
                  local ageDecay = math.exp(-age * 1.15)
                  local sigmaSq = f.sigma0 * f.sigma0 + 4.0 * NU_TURB * age
                  local effGWing = f.gammaWing * f.stretch * ageDecay
                  local effGDiff = f.gammaDiff * f.stretch * ageDecay

                  local vyL1, latL1 = coreInduceMag(flX, flY, flZ, f.lx, f.ly, f.lz, effGWing, sigmaSq)
                  local vyL2, latL2 = coreInduceMag(flX, flY, flZ, f.dlx, f.dly, f.dlz, effGDiff, sigmaSq)
                  local vyR1, latR1 = coreInduceMag(frX, frY, frZ, f.rx, f.ry, f.rz, effGWing, sigmaSq)
                  local vyR2, latR2 = coreInduceMag(frX, frY, frZ, f.drx, f.dry, f.drz, effGDiff, sigmaSq)

                  local vyRL1, _ = coreInduceMag(rlX, rlY, rlZ, f.lx, f.ly, f.lz, effGWing, sigmaSq)
                  local vyRR1, _ = coreInduceMag(rrX, rrY, rrZ, f.rx, f.ry, f.rz, effGWing, sigmaSq)

                  local wMagFL = math.sqrt(vyL1 * vyL1 + latL1 * latL1 + vyL2 * vyL2 + latL2 * latL2) * 0.25
                  local wMagFR = math.sqrt(vyR1 * vyR1 + latR1 * latR1 + vyR2 * vyR2 + latR2 * latR2) * 0.25
                  local wMagRL = math.abs(vyRL1) * 0.22
                  local wMagRR = math.abs(vyRR1) * 0.22

                  sumFL = sumFL + wMagFL
                  sumFR = sumFR + wMagFR
                  sumRL = sumRL + wMagRL
                  sumRR = sumRR + wMagRR

                  local vort = (effGWing + effGDiff) / math.max(0.15, sigmaSq * 10.0)
                  if vort > peakVort then peakVort = vort end
                  if f.stretch > maxStretch then maxStretch = f.stretch end
                end
              end
            end
          end
        end
      end
    end
  end

  local safeDt = clamp(dt or 0.016, 0.001, 0.05)
  local alpha = 1.0 - math.exp(-safeDt / 0.06)
  local rawFL = 1.0 - math.exp(-sumFL)
  local rawFR = 1.0 - math.exp(-sumFR)
  local rawRL = 1.0 - math.exp(-sumRL)
  local rawRR = 1.0 - math.exp(-sumRR)
  res.smFL = res.smFL + (rawFL - res.smFL) * alpha
  res.smFR = res.smFR + (rawFR - res.smFR) * alpha
  res.smRL = res.smRL + (rawRL - res.smRL) * alpha
  res.smRR = res.smRR + (rawRR - res.smRR) * alpha
  res.washFL = res.smFL
  res.washFR = res.smFR
  res.washRL = res.smRL
  res.washRR = res.smRR
  res.asymFrontFrac = clamp(res.washFL - res.washFR, -0.65, 0.65)
  res.asymRearFrac = clamp(res.washRL - res.washRR, -0.65, 0.65)
  res.vorticity = peakVort
  res.velDeficit = clamp(0.25 * (res.washFL + res.washFR + res.washRL + res.washRR), 0.0, 1.0)
  res.mutStretch = maxStretch
  res.activeFilaments = activeFilCount
  return res
end

function M.getSlotResult(slotIdx)
  return vpmSlots[clamp(slotIdx or 0, 0, M.MAX_SLOTS - 1)]
end

return M
