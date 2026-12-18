-- TrueWake Reduced-Order CFD Dual-Field Wake Engine (v2.0)
-- Zero-GC ring buffer + Momentum-Deficit & Ground-Mirrored Lamb-Oseen Vortex Solver
-- Samples 3 aero zones on receiver (Front Wing, Floor/Diffuser, Rear Wing)

local carProfiles = require('car_profiles')

local M = {}

M.MAX_NODES = 120
M.MAX_SOLVE_SLOTS = 24
M.GHOST_INDEX = -2
local MAX_CARS_SMOOTH = 64
local EMIT_INTERVAL_S = 0.04
local EMIT_MIN_DIST_SQ = 1.2 * 1.2
local SEARCH_RADIUS_SQ = 16.0 * 16.0
local INV_PI = 1.0 / math.pi

---@class WakeNode
---@field px number
---@field py number
---@field pz number
---@field vx number
---@field vy number
---@field vz number
---@field dirX number
---@field dirY number
---@field dirZ number
---@field sideX number
---@field sideY number
---@field sideZ number
---@field speed number
---@field timestamp number
---@field profileId string
---@field slipRadius number
---@field radius number
---@field emission number
---@field dragArea number
---@field liftArea number
---@field span number
---@field wheelWakeFactor number
---@field drsActive boolean
---@field upwashVy number
---@field outwashVx number
---@field outwashVz number
---@field diffY number
---@field diffBaseY number
---@field diffUpwashVy number
---@field diffCL number
---@field wingCL number
---@field diffRadius number
---@field emitFrontRH number
---@field emitRearRH number
---@field emitRakeMm number
---@field tyreTrackHalfW number
---@field tyrePlumeStrength number
---@field tyrePlumeRadius number
---@field sprayFactor number
---@field emitWidth number
---@field active boolean

---@class WakeBuffer
---@field nodes WakeNode[]
---@field head integer
---@field count integer
---@field lastEmitTime number
---@field lastEmitX number
---@field lastEmitY number
---@field lastEmitZ number
---@field hasLastPos boolean

---@class WakeSolveSettings
---@field enabled boolean
---@field downforceLossScale number
---@field slipstreamScale number
---@field buffetingScale number
---@field wakeLengthSec number
---@field ghostActive boolean
---@field ghostGapM number

---@class WakeSolveResult
---@field frontLift number
---@field rearLift number
---@field frontLeftLift number
---@field frontRightLift number
---@field rearLeftLift number
---@field rearRightLift number
---@field spanAsymF number
---@field spanAsymR number
---@field epsQ number
---@field epsTurbF number
---@field epsTurbR number
---@field dragThrust number
---@field buffetingX number
---@field buffetingY number
---@field wakeFrontLatN number
---@field wakeRearLatN number
---@field frontWashNorm number
---@field floorWashNorm number
---@field rearWashNorm number
---@field slipstreamNorm number
---@field frontLossPct number
---@field floorLossPct number
---@field rearLossPct number
---@field slipGainPct number
---@field wakeDeficitPct number
---@field upwashAngleDeg number
---@field turbulenceIntensity number
---@field emitterCL number
---@field emitterCD number
---@field emitterDRS boolean
---@field emitterSource string
---@field liveFrontDFN number
---@field liveRearDFN number
---@field liveDragN number
---@field liveFrontCL number
---@field liveRearCL number
---@field liveTotalCL number
---@field liveCD number
---@field airDensity number
---@field frontTyreLoadN number
---@field rearTyreLoadN number
---@field tyreAeroDeltaN number
---@field aeroSource string
---@field drsActive boolean
---@field wingAngleDelta number
---@field frontRH number
---@field rearRH number
---@field playerSpeedKmh number
---@field closestCarIndex integer
---@field closestDist number
---@field closestAge number
---@field wakeLatOffsetM number
---@field wakeVertOffsetM number
---@field wakeLongProjM number
---@field wakeNodeDistM number
---@field wakeSlipRadiusM number
---@field wakeWashRadiusM number
---@field wakeGaussF number
---@field wakeGaussM number
---@field wakeGaussR number
---@field wakeEmitterCount integer
---@field diffuserWashF number
---@field diffuserWashM number
---@field diffuserWashR number
---@field wingWakeWashF number
---@field wingWakeWashR number
---@field diffuserUpwashDeg number
---@field wingUpwashDeg number
---@field diffuserPlumeHeightM number
---@field emitDiffuserCL number
---@field emitWingCL number
---@field emitFrontRH number
---@field emitRearRH number
---@field emitRakeMm number
---@field nativeAcSlipPct number
---@field baseAirDensity number
---@field tyrePlumeWashF number
---@field tyrePlumeWashM number
---@field bowWaveRearLiftN number
---@field bowWaveDragThrustN number
---@field strouhalHz number
---@field sprayDragN number

---@type table<integer, WakeBuffer>
local buffers = {}
local allocatedCars = 0

---@type WakeBuffer
local ghostBuffer = {
  nodes = {},
  head = 0,
  count = 0,
  lastEmitTime = -10.0,
  lastEmitX = 0,
  lastEmitY = 0,
  lastEmitZ = 0,
  hasLastPos = false,
  minX = 0,
  maxX = 0,
  minZ = 0,
  maxZ = 0,
  hasBounds = false,
}
for n = 1, M.MAX_NODES do
  ghostBuffer.nodes[n] = {
    px = 0, py = 0, pz = 0,
    vx = 0, vy = 0, vz = 0,
    dirX = 0, dirY = 0, dirZ = 1,
    sideX = 1, sideY = 0, sideZ = 0,
    speed = 0,
    timestamp = 0,
    profileId = 'gt_touring',
    slipRadius = 1.15,
    radius = 1.35,
    emission = 1.0,
    dragArea = 1.35,
    liftArea = 2.0,
    span = 1.75,
    wheelWakeFactor = 0.4,
    drsActive = false,
    upwashVy = 0.4,
    outwashVx = 0,
    outwashVz = 0,
    diffY = 0,
    bodyY = 0,
    diffBaseY = 0,
    diffUpwashVy = 0.5,
    diffCL = 0.8,
    wingCL = 1.2,
    diffRadius = 0.78,
    emitFrontRH = 0.05,
    emitRearRH = 0.065,
    emitRakeMm = 15.0,
    tyreTrackHalfW = 0.80,
    tyrePlumeStrength = 0.40,
    tyrePlumeRadius = 0.32,
    sprayFactor = 0,
    emitWidth = 1.85,
    active = false,
  }
end

local windVec = vec3()

---@type WakeLiveAero
local liveAero = {
  frontDownforceN = 0,
  rearDownforceN = 0,
  dragN = 0,
  frontCL = 0,
  rearCL = 0,
  totalCL = 0,
  cd = 0,
  q = 0,
  airDensity = 1.225,
  frontTyreLoadN = 0,
  rearTyreLoadN = 0,
  tyreAeroDeltaN = 0,
  drsActive = false,
  wingAngleDelta = 0,
  frontRH = 0,
  rearRH = 0,
  source = 'Geometry Est.',
}

---@type WakeEmitterAero
local emitAero = {
  clTotal = 0,
  cdTotal = 0,
  diffuserCL = 0,
  wingCL = 0,
  emitFrontRH = 0.05,
  emitRearRH = 0.065,
  emitRakeMm = 15.0,
  diffuserHeight = 0.22,
  wingHeight = 0.82,
  diffuserRadius = 0.78,
  drsActive = false,
  wheelWakeFactor = 0.35,
  span = 1.7,
  wakeHeightOffset = 0.5,
  tyreTrackHalfW = 0.80,
  tyrePlumeStrength = 0.40,
  tyrePlumeRadius = 0.32,
  sprayFactor = 0,
  emitWidth = 1.85,
  source = 'Geom',
}

---@return WakeSolveResult
local function newEmptyResult()
  return {
    frontLift = 0,
    rearLift = 0,
    frontLeftLift = 0,
    frontRightLift = 0,
    rearLeftLift = 0,
    rearRightLift = 0,
    spanAsymF = 0,
    spanAsymR = 0,
    epsQ = 0,
    epsTurbF = 0,
    epsTurbR = 0,
    dragThrust = 0,
    buffetingX = 0,
    buffetingY = 0,
    wakeFrontLatN = 0,
    wakeRearLatN = 0,
    frontWashNorm = 0,
    floorWashNorm = 0,
    rearWashNorm = 0,
    slipstreamNorm = 0,
    frontLossPct = 0,
    floorLossPct = 0,
    rearLossPct = 0,
    slipGainPct = 0,
    wakeDeficitPct = 0,
    upwashAngleDeg = 0,
    turbulenceIntensity = 0,
    emitterCL = 0,
    emitterCD = 0,
    emitterDRS = false,
    emitterSource = 'None',
    liveFrontDFN = 0,
    liveRearDFN = 0,
    liveDragN = 0,
    liveFrontCL = 0,
    liveRearCL = 0,
    liveTotalCL = 0,
    liveCD = 0,
    airDensity = 1.225,
    frontTyreLoadN = 0,
    rearTyreLoadN = 0,
    tyreAeroDeltaN = 0,
    aeroSource = 'Geometry Est.',
    drsActive = false,
    wingAngleDelta = 0,
    frontRH = 0,
    rearRH = 0,
    playerSpeedKmh = 0,
    closestCarIndex = -1,
    closestDist = 999.0,
    closestAge = 0,
    wakeLatOffsetM = 0,
    wakeVertOffsetM = 0,
    wakeLongProjM = 0,
    wakeNodeDistM = 999.0,
    wakeSlipRadiusM = 0,
    wakeWashRadiusM = 0,
    wakeGaussF = 0,
    wakeGaussM = 0,
    wakeGaussR = 0,
    wakeEmitterCount = 0,
    diffuserWashF = 0,
    diffuserWashM = 0,
    diffuserWashR = 0,
    wingWakeWashF = 0,
    wingWakeWashR = 0,
    diffuserUpwashDeg = 0,
    wingUpwashDeg = 0,
    diffuserPlumeHeightM = 0,
    emitDiffuserCL = 0,
    emitWingCL = 0,
    emitFrontRH = 0,
    emitRearRH = 0,
    emitRakeMm = 0,
    nativeAcSlipPct = 0,
    baseAirDensity = 1.205,
    tyrePlumeWashF = 0,
    tyrePlumeWashM = 0,
    bowWaveRearLiftN = 0,
    bowWaveDragThrustN = 0,
    strouhalHz = 0,
    sprayDragN = 0,
    rawEpsQPct = 0,
    netEpsQPct = 0,
    nativeAcSlipN = 0,
    totalSlipstreamN = 0,
    totalSlipGainPct = 0,
    wakeBodyVertOffsetM = 0,
  }
end

---@type table<integer, WakeSolveResult>
local slotResults = {}
for s = 0, M.MAX_SOLVE_SLOTS - 1 do
  slotResults[s] = newEmptyResult()
end

local carSmooth = {}
for c = 0, MAX_CARS_SMOOTH - 1 do
  carSmooth[c] = {
    frontLift = 0,
    rearLift = 0,
    frontLeftLift = 0,
    frontRightLift = 0,
    rearLeftLift = 0,
    rearRightLift = 0,
    dragThrust = 0,
    buffetingX = 0,
    buffetingY = 0,
    wakeFrontLatN = 0,
    wakeRearLatN = 0,
  }
end

---@type WakeSolveResult
local result = slotResults[0]

-- Per-buffer evaluation scratch record (Zero-GC)
local evalState = {
  deficit = 0,
  epsQ = 0,
  frontWash = 0,
  floorWash = 0,
  rearWash = 0,
  turbF = 0,
  floorTurb = 0,
  turbR = 0,
  lossSpanDiffF = 0,
  lossSpanSumF = 0,
  lossSpanDiffR = 0,
  lossSpanSumR = 0,
  upwash = 0,
  swirlLat = 0,
  turb = 0,
  dist = 999.0,
  age = 0,
  cl = 0,
  cd = 0,
  drs = false,
  src = 'None',
  latOffset = 0,
  vertOffset = 0,
  bodyVertOffset = 0,
  longProj = 0,
  nodeDist = 999.0,
  slipR = 0,
  washR = 0,
  gaussF = 0,
  gaussM = 0,
  gaussR = 0,
  diffWashF = 0,
  diffWashM = 0,
  diffWashR = 0,
  wingWashF = 0,
  wingWashR = 0,
  diffUpDeg = 0,
  wingUpDeg = 0,
  diffPlumeH = 0,
  diffCL = 0,
  wingCL = 0,
  emitFrontRH = 0,
  emitRearRH = 0,
  emitRakeMm = 0,
  tyreWashF = 0,
  tyreWashM = 0,
  emitWidth = 1.85,
  emitSpeed = 0,
  spray = 0,
}

local bowResult = {
  rearLiftN = 0,
  dragThrustN = 0,
}

-- Pre-allocated Zero-GC scratch shared between evaluateBuffer and evalZoneTurbulence
local bufCtx = {
  age = 0, ageDecay = 0, trueGapM = 0, distMeters = 0,
  xF = 0, xM = 0, xR = 0,
  projF = 0, projM = 0, projR = 0,
  latF = 0, latM = 0, latR = 0,
  dfY = 0, dmY = 0, drY = 0, dyBody = 0,
  latPerpF = 0, latPerpM = 0,
  perpSqF = 0, perpSqM = 0, perpSqR = 0,
  envF = 0, envM = 0, envR = 0,
  slipR = 0, washR = 0,
  slipRSqF = 0, slipRSqM = 0, slipRSqR = 0,
  washRSqF = 0, washRSqM = 0, washRSqR = 0,
  diffR0 = 0, diffRSqF = 0, diffRSqM = 0, diffRSqR = 0,
  cdAEff = 0,
  latLF = 0, latRF = 0, latLR = 0, latRR = 0,
  dySqF = 0, dySqR = 0, dySqSlip = 0,
  washGaussF = 0, washGaussM = 0, washGaussR = 0,
  washGaussLF = 0, washGaussRF = 0, washGaussLR = 0, washGaussRR = 0,
  epsQLF = 0, epsQRF = 0, epsQM = 0, epsQLR = 0, epsQRR = 0,
  turbLF = 0, turbRF = 0, floorTurb = 0, turbLR = 0, turbRR = 0,
  wingWashF = 0, wingWashR = 0,
  diffWashF = 0, diffWashM = 0, diffWashR = 0,
  tyreWashF = 0, tyreWashM = 0,
  wingUpF = 0, diffUpF = 0, swirlF = 0,
  avgUpwash = 0, avgSwirl = 0, wingUpDeg = 0, diffUpDeg = 0,
  recvSideX = 1.0, recvSideZ = 0.0,
}

---@param value number
---@param minVal number
---@param maxVal number
---@return number
local function clamp(value, minVal, maxVal)
  if value ~= value then
    return minVal
  end
  if value < minVal then
    return minVal
  elseif value > maxVal then
    return maxVal
  end
  return value
end

---Clear ghost trail buffer.
function M.resetGhost()
  ghostBuffer.head = 0
  ghostBuffer.count = 0
  ghostBuffer.lastEmitTime = -10.0
  ghostBuffer.hasLastPos = false
  ghostBuffer.hasBounds = false
  local nodes = ghostBuffer.nodes
  for n = 1, M.MAX_NODES do
    nodes[n].active = false
  end
end

---@param outRes WakeSolveResult
local function clearWakeOutputs(outRes)
  outRes.frontLift = 0
  outRes.rearLift = 0
  outRes.frontLeftLift = 0
  outRes.frontRightLift = 0
  outRes.rearLeftLift = 0
  outRes.rearRightLift = 0
  outRes.spanAsymF = 0
  outRes.spanAsymR = 0
  outRes.epsQ = 0
  outRes.epsTurbF = 0
  outRes.epsTurbR = 0
  outRes.dragThrust = 0
  outRes.buffetingX = 0
  outRes.buffetingY = 0
  outRes.wakeFrontLatN = 0
  outRes.wakeRearLatN = 0
  outRes.frontWashNorm = 0
  outRes.floorWashNorm = 0
  outRes.rearWashNorm = 0
  outRes.slipstreamNorm = 0
  outRes.frontLossPct = 0
  outRes.floorLossPct = 0
  outRes.rearLossPct = 0
  outRes.slipGainPct = 0
  outRes.wakeDeficitPct = 0
  outRes.upwashAngleDeg = 0
  outRes.turbulenceIntensity = 0
  outRes.emitterCL = 0
  outRes.emitterCD = 0
  outRes.emitterDRS = false
  outRes.emitterSource = 'None'
  outRes.closestCarIndex = -1
  outRes.closestDist = 999.0
  outRes.closestAge = 0
  outRes.wakeLatOffsetM = 0
  outRes.wakeVertOffsetM = 0
  outRes.wakeLongProjM = 0
  outRes.wakeNodeDistM = 999.0
  outRes.wakeSlipRadiusM = 0
  outRes.wakeWashRadiusM = 0
  outRes.wakeGaussF = 0
  outRes.wakeGaussM = 0
  outRes.wakeGaussR = 0
  outRes.wakeEmitterCount = 0
  outRes.diffuserWashF = 0
  outRes.diffuserWashM = 0
  outRes.diffuserWashR = 0
  outRes.wingWakeWashF = 0
  outRes.wingWakeWashR = 0
  outRes.diffuserUpwashDeg = 0
  outRes.wingUpwashDeg = 0
  outRes.diffuserPlumeHeightM = 0
  outRes.emitDiffuserCL = 0
  outRes.emitWingCL = 0
  outRes.emitFrontRH = 0
  outRes.emitRearRH = 0
  outRes.emitRakeMm = 0
  outRes.nativeAcSlipPct = 0
  outRes.baseAirDensity = carProfiles.getBaseAirDensity()
  outRes.tyrePlumeWashF = 0
  outRes.tyrePlumeWashM = 0
  outRes.bowWaveRearLiftN = 0
  outRes.bowWaveDragThrustN = 0
  outRes.strouhalHz = 0
  outRes.sprayDragN = 0
  outRes.rawEpsQPct = 0
  outRes.netEpsQPct = 0
  outRes.nativeAcSlipN = 0
  outRes.totalSlipstreamN = 0
  outRes.totalSlipGainPct = 0
  outRes.wakeBodyVertOffsetM = 0
end

---Clear all node slots and smoothed telemetry values without allocating memory.
function M.reset()
  for i = 0, allocatedCars - 1 do
    local buf = buffers[i]
    if buf then
      buf.head = 0
      buf.count = 0
      buf.lastEmitTime = -10.0
      buf.hasLastPos = false
      buf.hasBounds = false
      local nodes = buf.nodes
      for n = 1, M.MAX_NODES do
        nodes[n].active = false
      end
    end
  end
  M.resetGhost()

  for c = 0, MAX_CARS_SMOOTH - 1 do
    local sm = carSmooth[c]
    sm.frontLift = 0
    sm.rearLift = 0
    sm.frontLeftLift = 0
    sm.frontRightLift = 0
    sm.rearLeftLift = 0
    sm.rearRightLift = 0
    sm.dragThrust = 0
    sm.buffetingX = 0
    sm.buffetingY = 0
    sm.wakeFrontLatN = 0
    sm.wakeRearLatN = 0
  end

  for s = 0, M.MAX_SOLVE_SLOTS - 1 do
    local r = slotResults[s]
    clearWakeOutputs(r)
    r.liveFrontDFN = 0
    r.liveRearDFN = 0
    r.liveDragN = 0
    r.liveFrontCL = 0
    r.liveRearCL = 0
    r.liveTotalCL = 0
    r.liveCD = 0
    r.airDensity = 1.225
    r.frontTyreLoadN = 0
    r.rearTyreLoadN = 0
    r.tyreAeroDeltaN = 0
    r.aeroSource = 'Geometry Est.'
    r.drsActive = false
    r.wingAngleDelta = 0
    r.frontRH = 0
    r.rearRH = 0
    r.playerSpeedKmh = 0
  end
end

---Pre-allocate ring buffers for up to `carsCount` vehicles.
---@param carsCount integer
function M.init(carsCount)
  local target = carsCount or 0
  if target > allocatedCars then
    for i = allocatedCars, target - 1 do
      local nodes = {}
      for n = 1, M.MAX_NODES do
        nodes[n] = {
          px = 0, py = 0, pz = 0,
          vx = 0, vy = 0, vz = 0,
          dirX = 0, dirY = 0, dirZ = 1,
          sideX = 1, sideY = 0, sideZ = 0,
          speed = 0,
          timestamp = 0,
          profileId = 'gt_touring',
          slipRadius = 1.15,
          radius = 1.35,
          emission = 1.0,
          dragArea = 1.35,
          liftArea = 2.0,
          span = 1.75,
          wheelWakeFactor = 0.4,
          drsActive = false,
          upwashVy = 0.4,
          outwashVx = 0,
          outwashVz = 0,
          diffY = 0,
          bodyY = 0,
          diffBaseY = 0,
          diffUpwashVy = 0.5,
          diffCL = 0.8,
          wingCL = 1.2,
          diffRadius = 0.78,
          emitFrontRH = 0.05,
          emitRearRH = 0.065,
          emitRakeMm = 15.0,
          tyreTrackHalfW = 0.80,
          tyrePlumeStrength = 0.40,
          tyrePlumeRadius = 0.32,
          sprayFactor = 0,
          emitWidth = 1.85,
          active = false,
        }
      end
      buffers[i] = {
        nodes = nodes,
        head = 0,
        count = 0,
        lastEmitTime = -10.0,
        lastEmitX = 0,
        lastEmitY = 0,
        lastEmitZ = 0,
        hasLastPos = false,
        minX = 0,
        maxX = 0,
        minZ = 0,
        maxZ = 0,
        hasBounds = false,
      }
    end
    allocatedCars = target
  end
  M.reset()
end

---Compute world wind vector in m/s into reusable `windVec`.
---@return vec3
function M.getWindVector()
  local windSpeedMs = 0
  local windDirDeg = 0

  if ac.getWindSpeed then
    local ws = ac.getWindSpeed()
    if type(ws) == 'number' and ws == ws then
      windSpeedMs = ws / 3.6
    end
  end
  if ac.getWindDirection then
    local wd = ac.getWindDirection()
    if type(wd) == 'number' and wd == wd then
      windDirDeg = wd
    end
  end

  if windSpeedMs == 0 then
    local sim = ac.getSim()
    if sim then
      if type(sim.windSpeedKmh) == 'number' and sim.windSpeedKmh == sim.windSpeedKmh then
        windSpeedMs = sim.windSpeedKmh / 3.6
      end
      if type(sim.windDirectionDeg) == 'number' and sim.windDirectionDeg == sim.windDirectionDeg then
        windDirDeg = sim.windDirectionDeg
      end
    end
  end

  local rad = math.rad(windDirDeg)
  windVec.x = math.sin(rad) * windSpeedMs
  windVec.y = 0
  windVec.z = math.cos(rad) * windSpeedMs
  return windVec
end

---Advance and advect all active nodes in a ring buffer under wind + CFD upwash/outwash.
---@param buf WakeBuffer
---@param dt number
---@param simTime number
---@param maxAgeSec number
---@param wx number
---@param wz number
local function advectBuffer(buf, dt, simTime, maxAgeSec, wx, wz)
  local nodes = buf.nodes
  local bufCount = buf.count
  local head = buf.head
  local minX, maxX = 1e9, -1e9
  local minZ, maxZ = 1e9, -1e9
  local activeCount = 0

  for k = 0, bufCount - 1 do
    local idx = ((head - 1 - k) % M.MAX_NODES) + 1
    local node = nodes[idx]
    if node.active then
      local age = simTime - node.timestamp
      if age > maxAgeSec or age < -0.5 then
        node.active = false
      else
        local decay = math.exp(-age * 1.35)
        local nx = node.px + (wx + node.outwashVx * decay) * dt
        local nz = node.pz + (wz + node.outwashVz * decay) * dt
        node.px = nx
        node.pz = nz
        node.py = node.py + (node.upwashVy * decay) * dt
        node.diffY = node.diffY + (node.diffUpwashVy * decay) * dt
        if nx < minX then minX = nx end
        if nx > maxX then maxX = nx end
        if nz < minZ then minZ = nz end
        if nz > maxZ then maxZ = nz end
        activeCount = activeCount + 1
      end
    end
  end

  if activeCount > 0 then
    buf.minX = minX
    buf.maxX = maxX
    buf.minZ = minZ
    buf.maxZ = maxZ
    buf.hasBounds = true
  else
    buf.hasBounds = false
  end
end

---Push a node into `buf` with full CFD emission parameters.
---@param buf WakeBuffer
---@param px number
---@param py number
---@param pz number
---@param vx number
---@param vy number
---@param vz number
---@param dx number
---@param dy number
---@param dz number
---@param sx number
---@param sy number
---@param sz number
---@param speed number
---@param simTime number
---@param profileId string
---@param slipRadius number
---@param radius number
---@param emission number
---@param dragArea number
---@param liftArea number
---@param span number
---@param wheelWakeFactor number
---@param drsActive boolean
---@param upwashVy number
---@param outwashVx number
---@param outwashVz number
---@param diffY number
---@param diffBaseY number
---@param diffUpwashVy number
---@param diffCL number
---@param wingCL number
---@param diffRadius number
---@param emitFrontRH number
---@param emitRearRH number
---@param emitRakeMm number
---@param tyreTrackHalfW number
---@param tyrePlumeStrength number
---@param tyrePlumeRadius number
---@param sprayFactor number
---@param emitWidth number
local function pushNode(buf, px, py, pz, vx, vy, vz, dx, dy, dz, sx, sy, sz, speed, simTime, profileId, slipRadius, radius, emission, dragArea, liftArea, span, wheelWakeFactor, drsActive, upwashVy, outwashVx, outwashVz, diffY, diffBaseY, diffUpwashVy, diffCL, wingCL, diffRadius, emitFrontRH, emitRearRH, emitRakeMm, tyreTrackHalfW, tyrePlumeStrength, tyrePlumeRadius, sprayFactor, emitWidth)
  local nextIdx = (buf.head % M.MAX_NODES) + 1
  local slot = buf.nodes[nextIdx]

  slot.px = px
  slot.py = py
  slot.pz = pz
  slot.vx = vx
  slot.vy = vy
  slot.vz = vz
  slot.dirX = dx
  slot.dirY = dy
  slot.dirZ = dz
  slot.sideX = sx
  slot.sideY = sy
  slot.sideZ = sz
  slot.speed = speed
  slot.timestamp = simTime
  slot.profileId = profileId
  slot.slipRadius = slipRadius
  slot.radius = radius
  slot.emission = emission
  slot.dragArea = dragArea
  slot.liftArea = liftArea
  slot.span = span
  slot.wheelWakeFactor = wheelWakeFactor
  slot.drsActive = drsActive
  slot.upwashVy = upwashVy
  slot.outwashVx = outwashVx
  slot.outwashVz = outwashVz
  slot.diffY = diffY
  slot.diffBaseY = diffBaseY
  slot.diffUpwashVy = diffUpwashVy
  slot.diffCL = diffCL
  slot.wingCL = wingCL
  slot.diffRadius = diffRadius
  slot.emitFrontRH = emitFrontRH
  slot.emitRearRH = emitRearRH
  slot.emitRakeMm = emitRakeMm
  slot.tyreTrackHalfW = tyreTrackHalfW
  slot.tyrePlumeStrength = tyrePlumeStrength
  slot.tyrePlumeRadius = tyrePlumeRadius
  slot.sprayFactor = sprayFactor
  slot.emitWidth = emitWidth
  slot.active = true

  buf.head = nextIdx
  if buf.count < M.MAX_NODES then
    buf.count = buf.count + 1
  end
  buf.lastEmitTime = simTime
  buf.lastEmitX = px
  buf.lastEmitY = py
  buf.lastEmitZ = pz
  buf.hasLastPos = true
  if buf.hasBounds then
    if px < buf.minX then buf.minX = px end
    if px > buf.maxX then buf.maxX = px end
    if pz < buf.minZ then buf.minZ = pz end
    if pz > buf.maxZ then buf.maxZ = pz end
  else
    buf.minX = px
    buf.maxX = px
    buf.minZ = pz
    buf.maxZ = pz
    buf.hasBounds = true
  end
end

---Advect existing wake nodes with wind + CFD drift and emit fresh nodes from active moving cars.
---@param dt number
---@param simTime number
---@param wakeLengthSec number
function M.updateBuffers(dt, simTime, wakeLengthSec)
  local sim = ac.getSim()
  local carsCount = math.min((sim and sim.carsCount) or 0, allocatedCars)
  local wind = M.getWindVector()
  local wx = wind.x
  local wz = wind.z
  local safeDt = clamp(dt, 0.0, 0.05)

  for i = 0, carsCount - 1 do
    local buf = buffers[i]
    if buf then
      advectBuffer(buf, safeDt, simTime, wakeLengthSec, wx, wz)

      local car = ac.getCar(i)
      if car and car.isActive and not car.isInPit then
        local speedMs = (car.speedKmh or 0) / 3.6
        if speedMs > 5.0 then
          local pos = car.position
          local look = car.look
          local side = car.side or look
          local up = car.up
          local profile = carProfiles.getProfile(i)
          local metrics = carProfiles.getMetrics(i)
          local okEmit = carProfiles.readEmitterAero(i, emitAero)
          local wingHeight = okEmit and emitAero.wingHeight or metrics.wakeHeightOffset
          local diffHeight = okEmit and emitAero.diffuserHeight or clamp(metrics.height * 0.18, 0.14, 0.45)

          local emitX = pos.x - look.x * metrics.rearEmitOffset + up.x * wingHeight
          local emitY = pos.y - look.y * metrics.rearEmitOffset + up.y * wingHeight
          local emitZ = pos.z - look.z * metrics.rearEmitOffset + up.z * wingHeight
          local diffEmitY = pos.y - look.y * metrics.rearEmitOffset + up.y * diffHeight

          local shouldEmit = false
          if (simTime - buf.lastEmitTime) >= EMIT_INTERVAL_S then
            shouldEmit = true
          elseif buf.hasLastPos then
            local dx = emitX - buf.lastEmitX
            local dy = emitY - buf.lastEmitY
            local dz = emitZ - buf.lastEmitZ
            if (dx * dx + dy * dy + dz * dz) >= EMIT_MIN_DIST_SQ then
              shouldEmit = true
            end
          else
            shouldEmit = true
          end

          if shouldEmit then
            local vel = car.velocity
            local clTotal = okEmit and emitAero.clTotal or (metrics.frontalArea * (profile.fallbackFrontCL + profile.fallbackRearCL))
            local cdTotal = okEmit and emitAero.cdTotal or (metrics.frontalArea * profile.fallbackCD)
            local diffCL = okEmit and emitAero.diffuserCL or (clTotal * clamp((metrics.groundEffectFactor or 0.35) * 0.65, 0.10, 0.65))
            local wingCL = okEmit and emitAero.wingCL or math.max(0, clTotal - diffCL)
            local emitRake = okEmit and emitAero.emitRakeMm or ((metrics.nomRearRH - metrics.nomFrontRH) * 1000.0)
            local emitFRH = okEmit and emitAero.emitFrontRH or metrics.nomFrontRH
            local emitRRH = okEmit and emitAero.emitRearRH or metrics.nomRearRH
            local diffRad = okEmit and emitAero.diffuserRadius or clamp(metrics.width * 0.44, 0.55, 1.05)
            local tyreTrackHW = okEmit and emitAero.tyreTrackHalfW or (metrics.width * 0.43)
            local tyrePlumeStr = okEmit and emitAero.tyrePlumeStrength or (metrics.isOpenWheel and 1.0 or 0.32)
            local tyrePlumeRad = okEmit and emitAero.tyrePlumeRadius or clamp(math.max(metrics.frontTyreWidth, metrics.rearTyreWidth) * 1.15, 0.25, 0.65)
            local sprayFac = okEmit and emitAero.sprayFactor or 0
            local emitW = okEmit and emitAero.emitWidth or metrics.width
            local span = math.max(1.1, metrics.span or 1.7)

            -- Diffuser plume upwash: low-rake Venturi diffusers loft strongly upward
            local venturiLoft = clamp(1.0 - math.max(0, emitRake - 40.0) / 70.0, 0.45, 1.15)
            local diffUpwashVy = clamp((diffCL * speedMs * venturiLoft) / (9.5 * span * span + 1.0), 0.15, 3.4)

            -- Upper wing wake upwash
            local wingUpwashVy = clamp((wingCL * speedMs) / (18.0 * span * span + 1.0), 0.05, 2.0)
            if emitAero.drsActive then
              wingUpwashVy = wingUpwashVy * 0.65
            end

            -- Cornering outwash in world X/Z (velocity minus nose-aligned speed pushes outward)
            local outVx = clamp((vel.x - look.x * speedMs) * 0.45, -3.0, 3.0)
            local outVz = clamp((vel.z - look.z * speedMs) * 0.45, -3.0, 3.0)

            pushNode(
              buf,
              emitX, emitY, emitZ,
              vel.x, vel.y, vel.z,
              look.x, look.y, look.z,
              side.x, side.y, side.z,
              speedMs, simTime,
              profile.id,
              metrics.slipRadius,
              metrics.washRadius,
              metrics.emissionStrength,
              cdTotal,
              clTotal,
              span,
              emitAero.wheelWakeFactor,
              emitAero.drsActive,
              wingUpwashVy,
              outVx,
              outVz,
              diffEmitY,
              pos.y,
              diffUpwashVy,
              diffCL,
              wingCL,
              diffRad,
              emitFRH,
              emitRRH,
              emitRake,
              tyreTrackHW,
              tyrePlumeStr,
              tyrePlumeRad,
              sprayFac,
              emitW
            )
            local bodyHeight = clamp(metrics.height * 0.42, 0.25, 0.70)
            buf.nodes[buf.head].bodyY = pos.y - look.y * metrics.rearEmitOffset + up.y * bodyHeight
          end
        end
      end
    end
  end
end

---Seed a smooth multi-node wake trail directly ahead of the player for Auto A/B Bench.
---@param simTime number
---@param gapM number
---@param overrideCarIndex integer|nil
function M.seedGhostTrail(simTime, gapM, overrideCarIndex)
  local playerIdx = overrideCarIndex or 0
  local player = ac.getCar(playerIdx)
  if not player or not player.isActive then
    M.resetGhost()
    return
  end

  local profile = carProfiles.getProfile(playerIdx)
  local metrics = carProfiles.getMetrics(playerIdx)
  local pPos = player.position
  local pLook = player.look
  local pSide = player.side or pLook
  local pUp = player.up
  local pVel = player.velocity
  local pSpeed = math.max(25.0, (player.speedKmh or 0) / 3.6)

  local seedGap = clamp(gapM or 12.0, 4.0, 30.0)
  local ghostRearDist = seedGap + metrics.frontAxleZ
  local clTotal = (metrics.staticAeroFrontCL > 0.05 or metrics.staticAeroRearCL > 0.05)
    and (metrics.staticAeroFrontCL + metrics.staticAeroRearCL)
    or (metrics.frontalArea * (profile.fallbackFrontCL + profile.fallbackRearCL))
  local cdTotal = (metrics.staticAeroCD > 0.10)
    and metrics.staticAeroCD
    or (metrics.frontalArea * profile.fallbackCD)
  local upwashVy = clamp((clTotal * pSpeed) / (18.0 * metrics.span * metrics.span + 1.0), 0.15, 2.2)
  local diffShare = clamp((metrics.groundEffectFactor or 0.35) * 0.65, 0.10, 0.65)
  local diffCL = clTotal * diffShare
  local wingCL = math.max(0, clTotal - diffCL)
  local diffHeight = clamp(metrics.height * 0.18, 0.14, 0.45)
  local wingHeight = clamp(metrics.height * 0.72, 0.55, 1.20)
  local diffRad = clamp(metrics.width * 0.44, 0.55, 1.05)
  local gRake = (metrics.nomRearRH - metrics.nomFrontRH) * 1000.0
  local diffUpwashVy = clamp((diffCL * pSpeed) / (9.5 * metrics.span * metrics.span + 1.0), 0.20, 3.2)

  M.resetGhost()
  for k = 28, 0, -1 do
    local aheadDist = ghostRearDist - k * 1.15
    local ageOffset = (k * 1.15) / pSpeed
    local px = pPos.x + pLook.x * aheadDist + pUp.x * wingHeight
    local py = pPos.y + pLook.y * aheadDist + pUp.y * wingHeight + upwashVy * ageOffset * 0.65
    local pz = pPos.z + pLook.z * aheadDist + pUp.z * wingHeight
    local dyDiff = pPos.y + pLook.y * aheadDist + pUp.y * diffHeight + diffUpwashVy * ageOffset * 0.65
    pushNode(
      ghostBuffer,
      px, py, pz,
      pVel.x, pVel.y, pVel.z,
      pLook.x, pLook.y, pLook.z,
      pSide.x, pSide.y, pSide.z,
      pSpeed,
      simTime - ageOffset,
      profile.id,
      metrics.slipRadius,
      metrics.washRadius,
      metrics.emissionStrength,
      cdTotal,
      clTotal,
      metrics.span,
      metrics.isOpenWheel and 1.0 or 0.40,
      false,
      upwashVy,
      0, 0,
      dyDiff,
      pPos.y,
      diffUpwashVy,
      diffCL,
      wingCL,
      diffRad,
      metrics.nomFrontRH,
      metrics.nomRearRH,
      gRake,
      0.5 * ((metrics.frontTrackHalfW or 0.80) + (metrics.rearTrackHalfW or 0.82)),
      metrics.isOpenWheel and 1.0 or 0.32,
      clamp(math.max(metrics.frontTyreWidth, metrics.rearTyreWidth) * 1.15, 0.25, 0.65),
      0,
      metrics.width
    )
    local gBodyHeight = clamp(metrics.height * 0.42, 0.25, 0.70)
    ghostBuffer.nodes[ghostBuffer.head].bodyY = pPos.y + pLook.y * aheadDist + pUp.y * gBodyHeight
  end
end

---Keep updating synthetic ghost wake ahead of player for Auto A/B validation.
---@param dt number
---@param simTime number
---@param wakeLengthSec number
---@param gapM number
---@param overrideCarIndex integer|nil
function M.updateGhostBuffer(dt, simTime, wakeLengthSec, gapM, overrideCarIndex)
  local playerIdx = overrideCarIndex or 0
  local player = ac.getCar(playerIdx)
  if not player or not player.isActive then
    return
  end

  local wind = M.getWindVector()
  advectBuffer(ghostBuffer, clamp(dt, 0.0, 0.05), simTime, wakeLengthSec, wind.x, wind.z)

  local profile = carProfiles.getProfile(playerIdx)
  local metrics = carProfiles.getMetrics(playerIdx)
  local pPos = player.position
  local pLook = player.look
  local pSide = player.side or pLook
  local pUp = player.up
  local pVel = player.velocity
  local pSpeed = math.max(1.0, (player.speedKmh or 0) / 3.6)

  local seedGap = clamp(gapM or 12.0, 4.0, 30.0)
  local aheadDist = seedGap + metrics.frontAxleZ
  local wingHeight = clamp(metrics.height * 0.72, 0.55, 1.20)
  local diffHeight = clamp(metrics.height * 0.18, 0.14, 0.45)
  local emitX = pPos.x + pLook.x * aheadDist + pUp.x * wingHeight
  local emitY = pPos.y + pLook.y * aheadDist + pUp.y * wingHeight
  local emitZ = pPos.z + pLook.z * aheadDist + pUp.z * wingHeight
  local diffEmitY = pPos.y + pLook.y * aheadDist + pUp.y * diffHeight

  if ghostBuffer.count == 0 then
    M.seedGhostTrail(simTime, seedGap, playerIdx)
    return
  end

  if (simTime - ghostBuffer.lastEmitTime) >= EMIT_INTERVAL_S then
    local clTotal = (metrics.staticAeroFrontCL > 0.05 or metrics.staticAeroRearCL > 0.05)
      and (metrics.staticAeroFrontCL + metrics.staticAeroRearCL)
      or (metrics.frontalArea * (profile.fallbackFrontCL + profile.fallbackRearCL))
    local cdTotal = (metrics.staticAeroCD > 0.10)
      and metrics.staticAeroCD
      or (metrics.frontalArea * profile.fallbackCD)
    local upwashVy = clamp((clTotal * math.max(25.0, pSpeed)) / (18.0 * metrics.span * metrics.span + 1.0), 0.15, 2.2)
    local diffShare = clamp((metrics.groundEffectFactor or 0.35) * 0.65, 0.10, 0.65)
    local diffCL = clTotal * diffShare
    local wingCL = math.max(0, clTotal - diffCL)
    local diffRad = clamp(metrics.width * 0.44, 0.55, 1.05)
    local gRake = (metrics.nomRearRH - metrics.nomFrontRH) * 1000.0
    local diffUpwashVy = clamp((diffCL * math.max(25.0, pSpeed)) / (9.5 * metrics.span * metrics.span + 1.0), 0.20, 3.2)

    pushNode(
      ghostBuffer,
      emitX, emitY, emitZ,
      pVel.x, pVel.y, pVel.z,
      pLook.x, pLook.y, pLook.z,
      pSide.x, pSide.y, pSide.z,
      math.max(25.0, pSpeed),
      simTime,
      profile.id,
      metrics.slipRadius,
      metrics.washRadius,
      metrics.emissionStrength,
      cdTotal,
      clTotal,
      metrics.span,
      metrics.isOpenWheel and 1.0 or 0.40,
      false,
      upwashVy,
      0, 0,
      diffEmitY,
      pPos.y,
      diffUpwashVy,
      diffCL,
      wingCL,
      diffRad,
      metrics.nomFrontRH,
      metrics.nomRearRH,
      gRake,
      0.5 * ((metrics.frontTrackHalfW or 0.80) + (metrics.rearTrackHalfW or 0.82)),
      metrics.isOpenWheel and 1.0 or 0.32,
      clamp(math.max(metrics.frontTyreWidth, metrics.rearTyreWidth) * 1.15, 0.25, 0.65),
      0,
      metrics.width
    )
    local gBodyHeight = clamp(metrics.height * 0.42, 0.25, 0.70)
    ghostBuffer.nodes[ghostBuffer.head].bodyY = pPos.y + pLook.y * aheadDist + pUp.y * gBodyHeight
  end
end

---Lamb-Oseen twin trailing-vortex velocity magnitude induced at offset (sLat, dY).
---Includes image vortices across ground plane y = 0 for realistic ground-effect spreading.
---@param gamma number
---@param sLat number
---@param yRel number
---@param halfSpanEff number
---@param coreSq number
---@return number wUp, number vSwirl
local function evalTwinVortices(gamma, sLat, yRel, halfSpanEff, coreSq)
  if gamma <= 0.01 then
    return 0, 0
  end
  local dxR = sLat - halfSpanEff
  local dxL = sLat + halfSpanEff
  local yH = math.max(0.08, yRel + 0.55)
  local rSqR = dxR * dxR + yRel * yRel + coreSq
  local rSqL = dxL * dxL + yRel * yRel + coreSq

  -- Real vortices (+R, -L) + ground mirror vortices (-R_img, +L_img at -2*yH)
  local yImg = yRel + 2.0 * yH
  local rSqRImg = dxR * dxR + yImg * yImg + coreSq * 1.5
  local rSqLImg = dxL * dxL + yImg * yImg + coreSq * 1.5

  local pre = gamma * (0.5 * INV_PI)
  -- Downforce wings shed center UPWASH (+) between trailing vortex cores
  local wUp = pre * ((dxL / rSqL) - (dxR / rSqR) - 0.55 * ((dxL / rSqLImg) - (dxR / rSqRImg)))
  local vSwirl = pre * ((yRel / rSqL) - (yRel / rSqR) - 0.55 * ((yImg / rSqLImg) - (yImg / rSqRImg)))
  return wUp, vSwirl
end

---Evaluate Field B vorticity/upwash + Stream 2 diffuser shear + Stream 3 wheel plumes using pre-allocated bufCtx.
---@param bestNode WakeNode
---@param fY number
---@param mY number
---@param rY number
local function evalZoneTurbulence(bestNode, fY, mY, rY)
  local c = bufCtx
  local ageDecay = c.ageDecay
  local span = math.max(1.1, bestNode.span or 1.7)
  local halfSpanWing = 0.42 * span
  local halfSpanDiff = 0.26 * span
  local wingCLVal = bestNode.wingCL or (bestNode.liftArea * 0.55)
  local diffCLVal = bestNode.diffCL or (bestNode.liftArea * 0.45)
  local gammaWing = (wingCLVal * bestNode.speed) / (2.0 * span) * 0.15 * ageDecay
  local gammaDiff = (diffCLVal * bestNode.speed) / (1.5 * span) * 0.14 * ageDecay
  local diffScale = clamp(diffCLVal / 3.8, 0.08, 1.35)
  local invEmitSpd = 1.0 / math.max(12.0, bestNode.speed)
  local diffNodeY = bestNode.diffY or bestNode.py
  local dfYDiff = fY - diffNodeY
  local dmYDiff = mY - diffNodeY
  local drYDiff = rY - diffNodeY
  local shearF = clamp((c.cdAEff / (6.2831853 * c.washRSqF)) * ageDecay * 0.65, 0, 0.22)

  -- Front wing spanwise Left & Right + 4-wheel wake plumes
  do
    local coreSqF = 0.08 + 0.035 * c.xF
    local diffCoreSqF = 0.06 + 0.030 * c.xF
    local vortNormF = 1.0 / (c.washRSqF * 1.8225)
    local diffVortNormF = 1.0 / (c.diffRSqF * 1.8225)
    local diffFluxF = (c.diffR0 * c.diffR0 / c.diffRSqF) * ageDecay
    local envF = c.envF
    local latLF, latRF = c.latLF, c.latRF

    local wUpWLF, vSwWLF = evalTwinVortices(gammaWing * math.exp(-(latLF * latLF) * vortNormF) * envF, latLF, c.dfY, halfSpanWing, coreSqF)
    local wUpWRF, vSwWRF = evalTwinVortices(gammaWing * math.exp(-(latRF * latRF) * vortNormF) * envF, latRF, c.dfY, halfSpanWing, coreSqF)
    local wUpDLF, vSwDLF = evalTwinVortices(gammaDiff * math.exp(-(latLF * latLF + dfYDiff * dfYDiff * 1.35) * diffVortNormF) * envF, latLF, dfYDiff, halfSpanDiff, diffCoreSqF)
    local wUpDRF, vSwDRF = evalTwinVortices(gammaDiff * math.exp(-(latRF * latRF + dfYDiff * dfYDiff * 1.35) * diffVortNormF) * envF, latRF, dfYDiff, halfSpanDiff, diffCoreSqF)

    local dGLF = math.exp(-(latLF * latLF + dfYDiff * dfYDiff * 1.35) / c.diffRSqF) * envF
    local dGRF = math.exp(-(latRF * latRF + dfYDiff * dfYDiff * 1.35) / c.diffRSqF) * envF
    local twLF = clamp(math.max(0, clamp(wUpWLF * invEmitSpd, -0.15, 0.25)) * 0.90 + clamp(math.abs(vSwWLF) * invEmitSpd, 0, 0.30) * 0.50 + shearF * c.washGaussLF, 0, 0.65)
    local twRF = clamp(math.max(0, clamp(wUpWRF * invEmitSpd, -0.15, 0.25)) * 0.90 + clamp(math.abs(vSwWRF) * invEmitSpd, 0, 0.30) * 0.50 + shearF * c.washGaussRF, 0, 0.65)
    local tdLF = clamp(dGLF * diffFluxF * 0.65 * diffScale + math.max(0, clamp(wUpDLF * invEmitSpd, -0.15, 0.30)) * 0.78 + clamp(math.abs(vSwDLF) * invEmitSpd, 0, 0.30) * 0.42, 0, 0.60)
    local tdRF = clamp(dGRF * diffFluxF * 0.65 * diffScale + math.max(0, clamp(wUpDRF * invEmitSpd, -0.15, 0.30)) * 0.78 + clamp(math.abs(vSwDRF) * invEmitSpd, 0, 0.30) * 0.42, 0, 0.60)

    local tyreHW = bestNode.tyreTrackHalfW or (0.43 * (bestNode.emitWidth or 1.85))
    local tyreR0 = math.max(0.24, bestNode.tyrePlumeRadius or 0.35)
    local tyreRSqF = tyreR0 * tyreR0 + 0.16 * c.xF
    local tyreRSqM = tyreR0 * tyreR0 + 0.16 * c.xM
    local invTyreRSqF = 1.0 / tyreRSqF
    local invTyreRSqM = 1.0 / tyreRSqM
    local tyreBaseY = (bestNode.diffBaseY or bestNode.py) + 0.38
    local dyTyreF = fY - tyreBaseY
    local dyTyreM = mY - tyreBaseY
    local tyreStrBase = (bestNode.tyrePlumeStrength or (bestNode.wheelWakeFactor or 0.35)) * ageDecay * clamp(bestNode.speed / 55.0, 0.20, 1.0)
    local tyreFluxF = (tyreR0 / math.sqrt(tyreRSqF)) * tyreStrBase
    local tyreFluxM = (tyreR0 / math.sqrt(tyreRSqM)) * tyreStrBase
    local tGLF = clamp(math.exp(-((latLF + tyreHW) * (latLF + tyreHW) + dyTyreF * dyTyreF * 1.2) * invTyreRSqF) + math.exp(-((latLF - tyreHW) * (latLF - tyreHW) + dyTyreF * dyTyreF * 1.2) * invTyreRSqF), 0, 1.1) * envF
    local tGRF = clamp(math.exp(-((latRF + tyreHW) * (latRF + tyreHW) + dyTyreF * dyTyreF * 1.2) * invTyreRSqF) + math.exp(-((latRF - tyreHW) * (latRF - tyreHW) + dyTyreF * dyTyreF * 1.2) * invTyreRSqF), 0, 1.1) * envF
    local tGM = clamp(math.exp(-((c.latM + tyreHW) * (c.latM + tyreHW) + dyTyreM * dyTyreM * 1.2) * invTyreRSqM) + math.exp(-((c.latM - tyreHW) * (c.latM - tyreHW) + dyTyreM * dyTyreM * 1.2) * invTyreRSqM), 0, 1.1) * c.envM
    local tWLF = clamp(tGLF * 0.55 * tyreFluxF, 0, 0.28)
    local tWRF = clamp(tGRF * 0.55 * tyreFluxF, 0, 0.28)

    local baseLF = 1.0 - (1.0 - twLF) * (1.0 - tdLF)
    local baseRF = 1.0 - (1.0 - twRF) * (1.0 - tdRF)
    c.turbLF = 1.0 - (1.0 - baseLF) * (1.0 - tWLF)
    c.turbRF = 1.0 - (1.0 - baseRF) * (1.0 - tWRF)
    c.wingWashF = 0.5 * (twLF + twRF)
    c.diffWashF = 0.5 * (tdLF + tdRF)
    c.tyreWashF = 0.5 * (tWLF + tWRF)
    c.tyreWashM = clamp(tGM * 0.60 * tyreFluxM, 0, 0.30)
    c.wingUpF = 0.5 * (clamp(wUpWLF * invEmitSpd, -0.15, 0.25) + clamp(wUpWRF * invEmitSpd, -0.15, 0.25))
    c.diffUpF = 0.5 * (clamp(wUpDLF * invEmitSpd, -0.15, 0.30) + clamp(wUpDRF * invEmitSpd, -0.15, 0.30))
    c.swirlF = vSwWLF + vSwWRF + vSwDLF + vSwDRF
  end

  -- Floor center turbulence
  do
    local coreSqM = 0.08 + 0.035 * c.xM
    local diffCoreSqM = 0.06 + 0.030 * c.xM
    local vortNormM = 1.0 / (c.washRSqM * 1.8225)
    local diffVortNormM = 1.0 / (c.diffRSqM * 1.8225)
    local diffFluxM = (c.diffR0 * c.diffR0 / c.diffRSqM) * ageDecay
    local _, vSwWM = evalTwinVortices(gammaWing * math.exp(-c.perpSqM * vortNormM) * c.envM, c.latM, c.dmY, halfSpanWing, coreSqM)
    local _, vSwDM = evalTwinVortices(gammaDiff * math.exp(-(c.latPerpM + dmYDiff * dmYDiff * 1.35) * diffVortNormM) * c.envM, c.latM, dmYDiff, halfSpanDiff, diffCoreSqM)
    local dGM = math.exp(-(c.latPerpM + dmYDiff * dmYDiff * 1.35) / c.diffRSqM) * c.envM
    local dWashM = clamp(dGM * diffFluxM * 0.72 * diffScale + clamp(math.abs(vSwDM) * invEmitSpd, 0, 0.30) * 0.65, 0, 0.65)
    local wFloorShear = clamp(clamp(math.abs(vSwWM) * invEmitSpd, 0, 0.30) * 0.55 + shearF * 0.60 * c.washGaussM, 0, 0.55)
    c.diffWashM = dWashM
    c.floorTurb = 1.0 - (1.0 - wFloorShear) * (1.0 - dWashM) * (1.0 - c.tyreWashM)
  end

  -- Rear wing spanwise Left & Right evaluation
  do
    local coreSqR = 0.08 + 0.035 * c.xR
    local diffCoreSqR = 0.06 + 0.030 * c.xR
    local vortNormR = 1.0 / (c.washRSqR * 1.8225)
    local diffVortNormR = 1.0 / (c.diffRSqR * 1.8225)
    local diffFluxR = (c.diffR0 * c.diffR0 / c.diffRSqR) * ageDecay
    local shearR = clamp((c.cdAEff / (6.2831853 * c.washRSqR)) * ageDecay * 0.45, 0, 0.16)
    local envR = c.envR
    local latLR, latRR = c.latLR, c.latRR

    local wUpWLR, vSwWLR = evalTwinVortices(gammaWing * math.exp(-(latLR * latLR + c.dySqR) * vortNormR) * envR, latLR, c.drY, halfSpanWing, coreSqR)
    local wUpWRR, vSwWRR = evalTwinVortices(gammaWing * math.exp(-(latRR * latRR + c.dySqR) * vortNormR) * envR, latRR, c.drY, halfSpanWing, coreSqR)
    local wUpDLR, vSwDLR = evalTwinVortices(gammaDiff * math.exp(-(latLR * latLR + drYDiff * drYDiff * 1.35) * diffVortNormR) * envR, latLR, drYDiff, halfSpanDiff, diffCoreSqR)
    local wUpDRR, vSwDRR = evalTwinVortices(gammaDiff * math.exp(-(latRR * latRR + drYDiff * drYDiff * 1.35) * diffVortNormR) * envR, latRR, drYDiff, halfSpanDiff, diffCoreSqR)

    local dGLR = math.exp(-(latLR * latLR + drYDiff * drYDiff * 1.35) / c.diffRSqR) * envR
    local dGRR = math.exp(-(latRR * latRR + drYDiff * drYDiff * 1.35) / c.diffRSqR) * envR
    local twLR = clamp(math.max(0, clamp(wUpWLR * invEmitSpd, -0.15, 0.25)) * 0.85 + clamp(math.abs(vSwWLR) * invEmitSpd, 0, 0.30) * 0.35 + shearR * c.washGaussLR, 0, 0.55)
    local twRR = clamp(math.max(0, clamp(wUpWRR * invEmitSpd, -0.15, 0.25)) * 0.85 + clamp(math.abs(vSwWRR) * invEmitSpd, 0, 0.30) * 0.35 + shearR * c.washGaussRR, 0, 0.55)
    local tdLR = clamp(dGLR * diffFluxR * 0.55 * diffScale + math.max(0, clamp(wUpDLR * invEmitSpd, -0.15, 0.30)) * 0.72, 0, 0.50)
    local tdRR = clamp(dGRR * diffFluxR * 0.55 * diffScale + math.max(0, clamp(wUpDRR * invEmitSpd, -0.15, 0.30)) * 0.72, 0, 0.50)

    c.turbLR = 1.0 - (1.0 - twLR) * (1.0 - tdLR)
    c.turbRR = 1.0 - (1.0 - twRR) * (1.0 - tdRR)
    c.wingWashR = 0.5 * (twLR + twRR)
    c.diffWashR = 0.5 * (tdLR + tdRR)

    local wingUpR = 0.5 * (clamp(wUpWLR * invEmitSpd, -0.15, 0.25) + clamp(wUpWRR * invEmitSpd, -0.15, 0.25))
    local diffUpR = 0.5 * (clamp(wUpDLR * invEmitSpd, -0.15, 0.30) + clamp(wUpDRR * invEmitSpd, -0.15, 0.30))
    c.avgUpwash = 0.5 * (math.max(c.wingUpF, c.diffUpF) + math.max(wingUpR, diffUpR))
    c.avgSwirl = 0.25 * (c.swirlF + (vSwWLR + vSwWRR + vSwDLR + vSwDRR))
    c.wingUpDeg = math.deg(math.atan(0.5 * (c.wingUpF + wingUpR)))
    c.diffUpDeg = math.deg(math.atan(0.5 * (c.diffUpF + diffUpR)))
  end
end

---Evaluate CFD dual-field wake contribution from a single buffer across receiver 3 zones.
---@param buf WakeBuffer
---@param fX number
---@param fY number
---@param fZ number
---@param mX number
---@param mY number
---@param mZ number
---@param rX number
---@param rY number
---@param rZ number
---@param pLookX number
---@param pLookZ number
---@param hasEmitRef boolean
---@param emitRearX number
---@param emitRearZ number
---@param emitLookX number
---@param emitLookZ number
---@param emitGapM number
---@param headingDot number
---@param frontAhead number
---@param simTime number
---@param wakeLengthSec number
---@param recvWidth number|nil
local function evaluateBuffer(buf, fX, fY, fZ, mX, mY, mZ, rX, rY, rZ, pLookX, pLookZ, hasEmitRef, emitRearX, emitRearZ, emitLookX, emitLookZ, emitGapM, headingDot, frontAhead, simTime, wakeLengthSec, recvWidth)
  evalState.deficit = 0
  evalState.epsQ = 0
  evalState.frontWash = 0
  evalState.floorWash = 0
  evalState.rearWash = 0
  evalState.turbF = 0
  evalState.floorTurb = 0
  evalState.turbR = 0
  evalState.lossSpanDiffF = 0
  evalState.lossSpanSumF = 0
  evalState.lossSpanDiffR = 0
  evalState.lossSpanSumR = 0
  evalState.upwash = 0
  evalState.swirlLat = 0
  evalState.turb = 0
  evalState.dist = 999.0
  evalState.age = 0
  evalState.cl = 0
  evalState.cd = 0
  evalState.drs = false
  evalState.src = 'None'
  evalState.latOffset = 0
  evalState.vertOffset = 0
  evalState.bodyVertOffset = 0
  evalState.longProj = 0
  evalState.nodeDist = 999.0
  evalState.slipR = 0
  evalState.washR = 0
  evalState.gaussF = 0
  evalState.gaussM = 0
  evalState.gaussR = 0
  evalState.diffWashF = 0
  evalState.diffWashM = 0
  evalState.diffWashR = 0
  evalState.wingWashF = 0
  evalState.wingWashR = 0
  evalState.diffUpDeg = 0
  evalState.wingUpDeg = 0
  evalState.diffPlumeH = 0
  evalState.diffCL = 0
  evalState.wingCL = 0
  evalState.emitFrontRH = 0
  evalState.emitRearRH = 0
  evalState.emitRakeMm = 0
  evalState.tyreWashF = 0
  evalState.tyreWashM = 0
  evalState.emitWidth = 1.85
  evalState.emitSpeed = 0
  evalState.spray = 0

  local bufCount = buf.count
  if bufCount == 0 then
    return
  end

  local nodes = buf.nodes
  local head = buf.head

  local bestNode = nil
  local bestDistSq = SEARCH_RADIUS_SQ
  local bestIsHead = false
  local bestK = -1

  for k = 0, bufCount - 1 do
    local idx = ((head - 1 - k) % M.MAX_NODES) + 1
    local node = nodes[idx]
    if node.active then
      local age = simTime - node.timestamp
      if age >= 0 and age <= wakeLengthSec then
        local dirDot = node.dirX * pLookX + node.dirZ * pLookZ
        if dirDot >= -0.25 then
          local dx = fX - node.px
          local dz = fZ - node.pz
          local proj = dx * node.dirX + dz * node.dirZ
          local slabOk = (k == 0) and (proj <= 0.25) or (k > 0 and proj <= 2.8 and proj >= -4.5)
          if slabOk then
            local dy = fY - node.py
            local dSq = dx * dx + dy * dy + dz * dz
            if dSq < bestDistSq then
              bestDistSq = dSq
              bestNode = node
              bestIsHead = (k == 0)
              bestK = k
            end
          end
        end
      end
    end
  end

  if not bestNode then
    return
  end

  local c = bufCtx
  do
    local age = simTime - bestNode.timestamp
    local trueGapM = hasEmitRef and emitGapM or math.max(math.sqrt(bestDistSq), bestNode.speed * age)
    c.age = age
    c.ageDecay = math.exp(-age / math.max(0.25, wakeLengthSec))
    c.trueGapM = trueGapM
    c.distMeters = math.sqrt(bestDistSq)

    -- 1) Continuous front chord interpolation along curved wake path (eliminates discrete node stepping in turns)
    local cxF, cyF, czF = bestNode.px, bestNode.py, bestNode.pz
    local dXF, dZF = bestNode.dirX, bestNode.dirZ
    local sXF, sZF = bestNode.sideX, bestNode.sideZ
    do
      local rawProjF = (fX - cxF) * dXF + (fZ - czF) * dZF
      local kNext = (rawProjF < 0) and (bestK + 1) or (bestK - 1)
      if kNext >= 0 and kNext < bufCount then
        local nbr = nodes[((head - 1 - kNext) % M.MAX_NODES) + 1]
        if nbr and nbr.active then
          local ux, uz = nbr.px - cxF, nbr.pz - czF
          local segSq = ux * ux + uz * uz
          if segSq > 0.01 and segSq < 144.0 then
            local tSeg = clamp(((fX - cxF) * ux + (fZ - czF) * uz) / segSq, 0.0, 1.0)
            cxF = cxF + ux * tSeg
            cyF = cyF + (nbr.py - cyF) * tSeg
            czF = czF + uz * tSeg
            dXF = dXF + (nbr.dirX - dXF) * tSeg
            dZF = dZF + (nbr.dirZ - dZF) * tSeg
            sXF = sXF + (nbr.sideX - sXF) * tSeg
            sZF = sZF + (nbr.sideZ - sZF) * tSeg
          end
        end
      end
      local dLen = math.sqrt(dXF * dXF + dZF * dZF)
      if dLen > 0.001 then
        local invD = 1.0 / dLen
        dXF, dZF = dXF * invD, dZF * invD
      end
      local sLen = math.sqrt(sXF * sXF + sZF * sZF)
      if sLen > 0.001 then
        local invS = 1.0 / sLen
        sXF, sZF = sXF * invS, sZF * invS
      end
    end

    -- 2) Curved-arc local nodes for Floor (nodeM) & Rear Wing (nodeR) up to 6 older steps along wake arc
    local nodeM, nodeR = bestNode, bestNode
    do
      local bestMSq = (mX - bestNode.px) ^ 2 + (mY - bestNode.py) ^ 2 + (mZ - bestNode.pz) ^ 2
      local bestRSq = (rX - bestNode.px) ^ 2 + (rY - bestNode.py) ^ 2 + (rZ - bestNode.pz) ^ 2
      local prevN = bestNode
      local maxWalk = math.min(bufCount - 1, bestK + 6)
      for kk = bestK + 1, maxWalk do
        local cn = nodes[((head - 1 - kk) % M.MAX_NODES) + 1]
        if (not cn) or (not cn.active) or (simTime - cn.timestamp > wakeLengthSec) then
          break
        end
        local jdx, jdz = cn.px - prevN.px, cn.pz - prevN.pz
        if (jdx * jdx + jdz * jdz) > 144.0 then
          break
        end
        local dmSq = (mX - cn.px) ^ 2 + (mY - cn.py) ^ 2 + (mZ - cn.pz) ^ 2
        if dmSq < bestMSq then
          bestMSq = dmSq
          nodeM = cn
        end
        local drSq = (rX - cn.px) ^ 2 + (rY - cn.py) ^ 2 + (rZ - cn.pz) ^ 2
        if drSq < bestRSq then
          bestRSq = drSq
          nodeR = cn
        end
        prevN = cn
      end
    end

    local sXM, sZM = nodeM.sideX, nodeM.sideZ
    local dXM, dZM = nodeM.dirX, nodeM.dirZ
    local sXR, sZR = nodeR.sideX, nodeR.sideZ
    local dXR, dZR = nodeR.dirX, nodeR.dirZ
    local dfX, dfZ = fX - cxF, fZ - czF
    local dmX, dmZ = mX - nodeM.px, mZ - nodeM.pz
    local drX, drZ = rX - nodeR.px, rZ - nodeR.pz
    c.dfY = fY - cyF
    c.dmY = mY - nodeM.py
    c.drY = rY - nodeR.py
    c.projF = dfX * dXF + dfZ * dZF
    c.latF = dfX * sXF + dfZ * sZF
    c.projM = dmX * dXM + dmZ * dZM
    c.latM = dmX * sXM + dmZ * sZM
    c.projR = drX * dXR + drZ * dZR
    c.latR = drX * sXR + drZ * sZR

    -- Self-similar turbulent wake variance growth (Pope / Schlichting: R^2(x) = R0^2 + alpha * x)
    local xF = math.max(0.5, trueGapM)
    local xM = xF + clamp(c.projF - c.projM, 0, 8.0)
    local xR = xF + clamp(c.projF - c.projR, 0, 12.0)
    c.xF, c.xM, c.xR = xF, xM, xR

    local slipR0 = math.max(0.72, bestNode.slipRadius or (bestNode.radius * 0.65))
    local washR0 = math.max(0.95, bestNode.radius)
    c.slipRSqF = slipR0 * slipR0 + 0.14 * xF
    c.slipRSqM = slipR0 * slipR0 + 0.14 * xM
    c.slipRSqR = slipR0 * slipR0 + 0.14 * xR
    c.washRSqF = washR0 * washR0 + 0.24 * xF
    c.washRSqM = washR0 * washR0 + 0.24 * xM
    c.washRSqR = washR0 * washR0 + 0.24 * xR
    c.slipR = math.sqrt(c.slipRSqF)
    c.washR = math.sqrt(c.washRSqF)
    c.dyBody = mY - ((bestNode.bodyY and bestNode.bodyY ~= 0) and bestNode.bodyY or mY)
    c.dySqSlip = c.dyBody * c.dyBody * 1.15

    local diffR0 = math.max(0.50, bestNode.diffRadius or (bestNode.radius * 0.56))
    if (bestNode.emitRakeMm or 0) > 55 then
      diffR0 = diffR0 * (1.0 + clamp((bestNode.emitRakeMm - 50.0) / 140.0, 0, 0.30))
    end
    c.diffR0 = diffR0
    c.diffRSqF = diffR0 * diffR0 + 0.22 * xF
    c.diffRSqM = diffR0 * diffR0 + 0.22 * xM
    c.diffRSqR = diffR0 * diffR0 + 0.22 * xR

    local invSlabSq = 1.0 / (4.5 * 4.5)
    local envF = math.exp(-(c.projF * c.projF) * invSlabSq)
    if bestIsHead and c.projF > 0 then
      envF = envF * clamp(1.0 - c.projF / 0.35, 0, 1)
    end
    if hasEmitRef and headingDot > 0.35 and frontAhead > 0.25 then
      envF = 0
    end
    c.envF = envF

    local envM = math.exp(-(c.projM * c.projM) * invSlabSq)
    if bestIsHead and c.projM > 0 then
      envM = envM * clamp(1.0 - c.projM / 0.35, 0, 1)
    end
    if hasEmitRef and headingDot > 0.35 then
      local floorAhead = (mX - emitRearX) * emitLookX + (mZ - emitRearZ) * emitLookZ
      if floorAhead > 0.25 then
        envM = 0
      end
    end
    c.envM = envM

    local envR = math.exp(-(c.projR * c.projR) * invSlabSq)
    if bestIsHead and c.projR > 0 then
      envR = envR * clamp(1.0 - c.projR / 0.35, 0, 1)
    end
    c.envR = envR

    -- True 3D world-space 2-point wingtip projection onto curved wake local lateral frames
    local wRecv = math.max(1.10, recvWidth or 1.85)
    local yWingF = 0.25 * wRecv
    local yWingR = 0.22 * wRecv
    local rsX, rsZ = c.recvSideX, c.recvSideZ
    c.latLF = ((fX + rsX * yWingF) - cxF) * sXF + ((fZ + rsZ * yWingF) - czF) * sZF
    c.latRF = ((fX - rsX * yWingF) - cxF) * sXF + ((fZ - rsZ * yWingF) - czF) * sZF
    c.latLR = ((rX + rsX * yWingR) - nodeR.px) * sXR + ((rZ + rsZ * yWingR) - nodeR.pz) * sZR
    c.latRR = ((rX - rsX * yWingR) - nodeR.px) * sXR + ((rZ - rsZ * yWingR) - nodeR.pz) * sZR

    local dySqF = c.dfY * c.dfY * 1.15
    local dySqM = c.dmY * c.dmY * 1.15
    local dySqR = c.drY * c.drY * 0.90
    c.dySqF, c.dySqR = dySqF, dySqR
    c.latPerpF = math.max(0, (dfX * dfX + dfZ * dfZ) - c.projF * c.projF)
    c.latPerpM = math.max(0, (dmX * dmX + dmZ * dmZ) - c.projM * c.projM)
    c.perpSqF = c.latPerpF + dySqF
    c.perpSqM = c.latPerpM + dySqM
    c.perpSqR = math.max(0, (drX * drX + drZ * drZ) - c.projR * c.projR) + dySqR

    c.washGaussF = math.exp(-c.perpSqF / c.washRSqF) * envF
    c.washGaussM = math.exp(-c.perpSqM / c.washRSqM) * envM
    c.washGaussR = math.exp(-c.perpSqR / c.washRSqR) * envR
    c.washGaussLF = math.exp(-(c.latLF * c.latLF + dySqF) / c.washRSqF) * envF
    c.washGaussRF = math.exp(-(c.latRF * c.latRF + dySqF) / c.washRSqF) * envF
    c.washGaussLR = math.exp(-(c.latLR * c.latLR + dySqR) / c.washRSqR) * envR
    c.washGaussRR = math.exp(-(c.latRR * c.latRR + dySqR) / c.washRSqR) * envR
  end

  if c.washGaussF <= 0.002 and c.washGaussLF <= 0.002 and c.washGaussRF <= 0.002
      and c.washGaussM <= 0.002 and c.washGaussR <= 0.002
      and c.washGaussLR <= 0.002 and c.washGaussRR <= 0.002 then
    return
  end

  -- Field A: Momentum-conserving centerline deficit du0(x) = (Cd*A)_eff / (2*pi*R_s^2(x)) * ageDecay
  -- Note: readEmitterAero() already accounts for emitter DRS on both CSP/Wings and Geom fallback.
  do
    local cdAEff = math.max(0.25, bestNode.dragArea)
    c.cdAEff = cdAEff
    local du0F = clamp((cdAEff / (6.2831853 * c.slipRSqF)) * c.ageDecay, 0, 0.42)
    local du0M = clamp((cdAEff / (6.2831853 * c.slipRSqM)) * c.ageDecay, 0, 0.42)
    local du0R = clamp((cdAEff / (6.2831853 * c.slipRSqR)) * c.ageDecay, 0, 0.42)

    local dySqSlip = c.dySqSlip or 0
    local defLF = du0F * math.exp(-(c.latLF * c.latLF + dySqSlip) / c.slipRSqF) * c.envF
    local defRF = du0F * math.exp(-(c.latRF * c.latRF + dySqSlip) / c.slipRSqF) * c.envF
    local defM = du0M * math.exp(-(c.latPerpM + dySqSlip) / c.slipRSqM) * c.envM
    local defLR = du0R * math.exp(-(c.latLR * c.latLR + dySqSlip) / c.slipRSqR) * c.envR
    local defRR = du0R * math.exp(-(c.latRR * c.latRR + dySqSlip) / c.slipRSqR) * c.envR

    c.epsQLF = 1.0 - (1.0 - defLF) * (1.0 - defLF)
    c.epsQRF = 1.0 - (1.0 - defRF) * (1.0 - defRF)
    c.epsQM = 1.0 - (1.0 - defM) * (1.0 - defM)
    c.epsQLR = 1.0 - (1.0 - defLR) * (1.0 - defLR)
    c.epsQRR = 1.0 - (1.0 - defRR) * (1.0 - defRR)
    evalState.epsQ = 0.25 * (c.epsQLF + c.epsQRF) + 0.30 * c.epsQM + 0.10 * (c.epsQLR + c.epsQRR)
    evalState.deficit = clamp(0.25 * (defLF + defRF) + 0.30 * defM + 0.10 * (defLR + defRR), 0, 0.45)
  end

  evalZoneTurbulence(bestNode, fY, mY, rY)

  do
    local lossLF = c.epsQLF + (1.0 - c.epsQLF) * c.turbLF
    local lossRF = c.epsQRF + (1.0 - c.epsQRF) * c.turbRF
    local lossLR = c.epsQLR + (1.0 - c.epsQLR) * c.turbLR
    local lossRR = c.epsQRR + (1.0 - c.epsQRR) * c.turbRR
    local diffNodeY = bestNode.diffY or bestNode.py
    local dfYDiff = fY - diffNodeY
    local diffGaussFCenter = math.exp(-(c.latPerpF + dfYDiff * dfYDiff * 1.35) / c.diffRSqF) * c.envF

    evalState.frontWash = 0.5 * (lossLF + lossRF)
    evalState.floorWash = c.epsQM + (1.0 - c.epsQM) * c.floorTurb
    evalState.rearWash = 0.5 * (lossLR + lossRR)
    evalState.turbF = 0.5 * (c.turbLF + c.turbRF)
    evalState.floorTurb = c.floorTurb
    evalState.turbR = 0.5 * (c.turbLR + c.turbRR)
    evalState.lossSpanDiffF = lossLF - lossRF
    evalState.lossSpanSumF = lossLF + lossRF
    evalState.lossSpanDiffR = lossLR - lossRR
    evalState.lossSpanSumR = lossLR + lossRR
    evalState.upwash = c.avgUpwash
    evalState.swirlLat = c.avgSwirl
    evalState.spray = (bestNode.sprayFactor or 0) * c.washGaussF * c.ageDecay
    evalState.turb = clamp(
      bestNode.emission * c.ageDecay * clamp(bestNode.speed / 55.0, 0.20, 1.0) * (0.48 * c.washGaussF + 0.18 * diffGaussFCenter + 0.22 * c.floorTurb + 0.20 * c.tyreWashF * 2.5) * (1.0 + 0.35 * (bestNode.sprayFactor or 0)),
      0,
      1.0
    )
  end

  evalState.dist = hasEmitRef and emitGapM or math.max(c.distMeters, bestNode.speed * c.age)
  evalState.age = c.age
  evalState.cl = bestNode.liftArea
  evalState.cd = bestNode.dragArea
  evalState.drs = bestNode.drsActive
  evalState.src = bestNode.profileId
  evalState.latOffset = c.latF
  evalState.vertOffset = c.dfY
  evalState.bodyVertOffset = c.dyBody or 0
  evalState.longProj = c.projF
  evalState.nodeDist = c.distMeters
  evalState.slipR = c.slipR
  evalState.washR = c.washR
  evalState.gaussF = c.washGaussF
  evalState.gaussM = c.washGaussM
  evalState.gaussR = c.washGaussR
  evalState.diffWashF = c.diffWashF
  evalState.diffWashM = c.diffWashM
  evalState.diffWashR = c.diffWashR
  evalState.wingWashF = c.wingWashF
  evalState.wingWashR = c.wingWashR
  evalState.diffUpDeg = c.diffUpDeg
  evalState.wingUpDeg = c.wingUpDeg
  local diffNodeYOut = bestNode.diffY or bestNode.py
  evalState.diffPlumeH = diffNodeYOut - (bestNode.diffBaseY or diffNodeYOut)
  evalState.diffCL = bestNode.diffCL or (bestNode.liftArea * 0.45)
  evalState.wingCL = bestNode.wingCL or (bestNode.liftArea * 0.55)
  evalState.emitFrontRH = bestNode.emitFrontRH or 0
  evalState.emitRearRH = bestNode.emitRearRH or 0
  evalState.emitRakeMm = bestNode.emitRakeMm or 0
  evalState.tyreWashF = c.tyreWashF
  evalState.tyreWashM = c.tyreWashM
  evalState.emitWidth = bestNode.emitWidth or 1.85
  evalState.emitSpeed = bestNode.speed or 0
end

---Evaluate close-proximity (< 3.5 m) action-reaction aerodynamic pressure bow-wave.
---@param targetIdx integer
---@param targetCar ac.StateCar
---@param targetMetrics WakeCarMetrics
---@param targetLive WakeLiveAero
---@param carsCount integer
local function evalBowWave(targetIdx, targetCar, targetMetrics, targetLive, carsCount)
  bowResult.rearLiftN = 0
  bowResult.dragThrustN = 0

  local speedMs = (targetCar.speedKmh or 0) / 3.6
  if speedMs < 15.0 then
    return
  end

  local tPos = targetCar.position
  local tLook = targetCar.look
  local tSide = targetCar.side or tLook
  local tFrontHalf = targetMetrics.frontEmitOffset or (targetMetrics.length * 0.5)
  local tRearHalf = targetMetrics.rearEmitOffset or (targetMetrics.length * 0.5)

  for j = 0, carsCount - 1 do
    if j ~= targetIdx then
      local other = ac.getCar(j)
      if other and other.isActive and not other.isInPit then
        local dx = other.position.x - tPos.x
        local dz = other.position.z - tPos.z
        if (dx * dx + dz * dz) <= 225.0 then
          local hDot = tLook.x * other.look.x + tLook.z * other.look.z
          if hDot > 0.50 then
            local oMetrics = carProfiles.getMetrics(j)
            local dy = math.abs(other.position.y - tPos.y)
            if dy < 2.2 then
              local lat = math.abs(dx * tSide.x + dz * tSide.z)
              local latGate = math.max(targetMetrics.width, oMetrics.width) * 0.85
              if lat < latGate then
                local latEnv = 1.0 - (lat / latGate)
                local longCenter = dx * tLook.x + dz * tLook.z
                local oFrontHalf = oMetrics.frontEmitOffset or (oMetrics.length * 0.5)
                local oRearHalf = oMetrics.rearEmitOffset or (oMetrics.length * 0.5)
                if longCenter < 0 then
                  -- Other car is right behind target's rear bumper
                  local gapBehind = (-longCenter) - tRearHalf - oFrontHalf
                  if gapBehind >= -0.4 and gapBehind < 3.5 then
                    local f = clamp(1.0 - math.max(0, gapBehind) / 3.5, 0, 1.0)
                    local bw = f * f * latEnv
                    bowResult.rearLiftN = bowResult.rearLiftN + targetLive.rearDownforceN * 0.14 * bw
                    bowResult.dragThrustN = bowResult.dragThrustN + targetLive.dragN * 0.08 * bw
                  end
                else
                  -- Other car is right ahead of target's front nose
                  local gapAhead = longCenter - tFrontHalf - oRearHalf
                  if gapAhead >= -0.4 and gapAhead < 3.5 then
                    local f = clamp(1.0 - math.max(0, gapAhead) / 3.5, 0, 1.0)
                    local bw = f * f * latEnv
                    bowResult.dragThrustN = bowResult.dragThrustN - targetLive.dragN * 0.07 * bw
                  end
                end
              end
            end
          end
        end
      end
    end
  end
end

---Solve full CFD wake, tyre plumes, bow-wave, Strouhal & spray forces for any car into a pre-allocated slot.
---@param targetIdx integer
---@param slotIdx integer
---@param dt number
---@param simTime number
---@param settings WakeSolveSettings
---@return WakeSolveResult
function M.solveForCar(targetIdx, slotIdx, dt, simTime, settings)
  local safeSlot = (slotIdx >= 0 and slotIdx < M.MAX_SOLVE_SLOTS) and slotIdx or 0
  local outRes = slotResults[safeSlot]
  local sm = carSmooth[(targetIdx >= 0 and targetIdx < MAX_CARS_SMOOTH) and targetIdx or 0]

  local player = ac.getCar(targetIdx)
  if not player or not player.isActive then
    clearWakeOutputs(outRes)
    outRes.playerSpeedKmh = 0
    return outRes
  end

  local playerProfile = carProfiles.getProfile(targetIdx)
  local playerMetrics = carProfiles.getMetrics(targetIdx)
  carProfiles.readLiveAero(targetIdx, liveAero)

  outRes.liveFrontDFN = liveAero.frontDownforceN
  outRes.liveRearDFN = liveAero.rearDownforceN
  outRes.liveDragN = liveAero.dragN
  outRes.liveFrontCL = liveAero.frontCL
  outRes.liveRearCL = liveAero.rearCL
  outRes.liveTotalCL = liveAero.totalCL
  outRes.liveCD = liveAero.cd
  outRes.airDensity = liveAero.airDensity
  outRes.frontTyreLoadN = liveAero.frontTyreLoadN
  outRes.rearTyreLoadN = liveAero.rearTyreLoadN
  outRes.tyreAeroDeltaN = liveAero.tyreAeroDeltaN
  outRes.aeroSource = liveAero.source
  outRes.drsActive = liveAero.drsActive
  outRes.wingAngleDelta = liveAero.wingAngleDelta
  outRes.frontRH = liveAero.frontRH
  outRes.rearRH = liveAero.rearRH

  local playerSpeedMs = math.max(0, (player.speedKmh or 0) / 3.6)
  outRes.playerSpeedKmh = player.speedKmh or 0

  if (not settings.enabled) or playerSpeedMs < 5.0 then
    clearWakeOutputs(outRes)
    return outRes
  end

  local pPos = player.position
  local pLook = player.look
  local pUp = player.up

  -- 3 Aero Sampling Zones in world coordinates
  local fX = pPos.x + pLook.x * playerMetrics.frontZoneZ + pUp.x * playerMetrics.frontZoneY
  local fY = pPos.y + pLook.y * playerMetrics.frontZoneZ + pUp.y * playerMetrics.frontZoneY
  local fZ = pPos.z + pLook.z * playerMetrics.frontZoneZ + pUp.z * playerMetrics.frontZoneY

  local mX = pPos.x + pLook.x * playerMetrics.floorZoneZ + pUp.x * playerMetrics.floorZoneY
  local mY = pPos.y + pLook.y * playerMetrics.floorZoneZ + pUp.y * playerMetrics.floorZoneY
  local mZ = pPos.z + pLook.z * playerMetrics.floorZoneZ + pUp.z * playerMetrics.floorZoneY

  local rX = pPos.x + pLook.x * playerMetrics.rearZoneZ + pUp.x * playerMetrics.rearZoneY
  local rY = pPos.y + pLook.y * playerMetrics.rearZoneZ + pUp.y * playerMetrics.rearZoneY
  local rZ = pPos.z + pLook.z * playerMetrics.rearZoneZ + pUp.z * playerMetrics.rearZoneY

  local pSide = player.side or pLook
  local psX, psZ = pSide.x, pSide.z
  local psLen = math.sqrt(psX * psX + psZ * psZ)
  if psLen > 0.001 then
    local invPs = 1.0 / psLen
    bufCtx.recvSideX = psX * invPs
    bufCtx.recvSideZ = psZ * invPs
  else
    bufCtx.recvSideX = pLook.z
    bufCtx.recvSideZ = -pLook.x
  end

  local sim = ac.getSim()
  local carsCount = math.min((sim and sim.carsCount) or 0, allocatedCars)

  -- Multi-car bounded superposition accumulators (separated epsQ vs turbulence)
  local sumEpsQ, sumTurbF, sumFloorTurb, sumTurbR = 0, 0, 0, 0
  local sumDeficit, sumTurb, sumSpray = 0, 0, 0
  local sumSpanDiffF, sumSpanSumF, sumSpanDiffR, sumSpanSumR = 0, 0, 0, 0
  local dominantUpwash = 0
  local dominantSwirl = 0
  local bestScore = 0
  local closestIndex = -1
  local closestDist = 999.0
  local closestAge = 0
  local bestEmitCL = 0
  local bestEmitCD = 0
  local bestEmitDRS = false
  local emitterCount = 0
  local bestLatOff = 0
  local bestVertOff = 0
  local bestBodyVertOff = 0
  local bestLongProj = 0
  local bestNodeDist = 999.0
  local bestSlipR = 0
  local bestWashR = 0
  local bestGaussF = 0
  local bestGaussM = 0
  local bestGaussR = 0
  local bestDiffWashF, bestDiffWashM, bestDiffWashR = 0, 0, 0
  local bestWingWashF, bestWingWashR = 0, 0
  local bestDiffUpDeg, bestWingUpDeg, bestDiffPlumeH = 0, 0, 0
  local bestDiffCL, bestWingCL, bestEmitFrontRH, bestEmitRearRH, bestEmitRake = 0, 0, 0, 0, 0
  local bestTyreWashF, bestTyreWashM = 0, 0
  local bestEmitWidth, bestEmitSpeed = 1.85, 0

  for i = 0, carsCount - 1 do
    if i ~= targetIdx then
      local buf = buffers[i]
      if buf and buf.count > 0 then
        local skipAhead = false
        local hasEmitRef = false
        local emitRearX, emitRearZ = 0, 0
        local emitLookX, emitLookZ = 0, 0
        local headingDot, frontAhead, emitGapM = 0, -1.0, 999.0

        local emitCar = ac.getCar(i)
        if emitCar and emitCar.isActive then
          local emitMetrics = carProfiles.getMetrics(i)
          emitLookX = emitCar.look.x
          emitLookZ = emitCar.look.z
          emitRearX = emitCar.position.x - emitLookX * emitMetrics.rearEmitOffset
          emitRearZ = emitCar.position.z - emitLookZ * emitMetrics.rearEmitOffset
          headingDot = pLook.x * emitLookX + pLook.z * emitLookZ
          frontAhead = (fX - emitRearX) * emitLookX + (fZ - emitRearZ) * emitLookZ
          local rearAhead = (rX - emitRearX) * emitLookX + (rZ - emitRearZ) * emitLookZ
          if headingDot > 0.35 and rearAhead > 0.25 then
            skipAhead = true
          else
            hasEmitRef = true
            local gx = fX - emitRearX
            local gz = fZ - emitRearZ
            emitGapM = math.sqrt(gx * gx + gz * gz)
          end
        end

        local inWakeBox = true
        if buf.hasBounds then
          local fOutside = (fX < buf.minX - 18.0 or fX > buf.maxX + 18.0 or fZ < buf.minZ - 18.0 or fZ > buf.maxZ + 18.0)
          local rOutside = (rX < buf.minX - 18.0 or rX > buf.maxX + 18.0 or rZ < buf.minZ - 18.0 or rZ > buf.maxZ + 18.0)
          if fOutside and rOutside then
            inWakeBox = false
          end
        end

        if (not skipAhead) and inWakeBox then
          evaluateBuffer(buf, fX, fY, fZ, mX, mY, mZ, rX, rY, rZ, pLook.x, pLook.z, hasEmitRef, emitRearX, emitRearZ, emitLookX, emitLookZ, emitGapM, headingDot, frontAhead, simTime, settings.wakeLengthSec, playerMetrics.width)
          local score = math.max(evalState.frontWash, evalState.epsQ * 1.5)
          if score > 0.004 then
            emitterCount = emitterCount + 1
            sumEpsQ = sumEpsQ + evalState.epsQ
            sumTurbF = sumTurbF + evalState.turbF
            sumFloorTurb = sumFloorTurb + evalState.floorTurb
            sumTurbR = sumTurbR + evalState.turbR
            sumDeficit = sumDeficit + evalState.deficit
            sumTurb = sumTurb + evalState.turb
            sumSpray = sumSpray + evalState.spray
            sumSpanDiffF = sumSpanDiffF + evalState.lossSpanDiffF
            sumSpanSumF = sumSpanSumF + evalState.lossSpanSumF
            sumSpanDiffR = sumSpanDiffR + evalState.lossSpanDiffR
            sumSpanSumR = sumSpanSumR + evalState.lossSpanSumR
            if score > bestScore then
              bestScore = score
              dominantUpwash = evalState.upwash
              dominantSwirl = evalState.swirlLat
              closestIndex = i
              closestDist = evalState.dist
              closestAge = evalState.age
              bestEmitCL = evalState.cl
              bestEmitCD = evalState.cd
              bestEmitDRS = evalState.drs
              bestLatOff = evalState.latOffset
              bestVertOff = evalState.vertOffset
              bestBodyVertOff = evalState.bodyVertOffset
              bestLongProj = evalState.longProj
              bestNodeDist = evalState.nodeDist
              bestSlipR = evalState.slipR
              bestWashR = evalState.washR
              bestGaussF = evalState.gaussF
              bestGaussM = evalState.gaussM
              bestGaussR = evalState.gaussR
              bestDiffWashF = evalState.diffWashF
              bestDiffWashM = evalState.diffWashM
              bestDiffWashR = evalState.diffWashR
              bestWingWashF = evalState.wingWashF
              bestWingWashR = evalState.wingWashR
              bestDiffUpDeg = evalState.diffUpDeg
              bestWingUpDeg = evalState.wingUpDeg
              bestDiffPlumeH = evalState.diffPlumeH
              bestDiffCL = evalState.diffCL
              bestWingCL = evalState.wingCL
              bestEmitFrontRH = evalState.emitFrontRH
              bestEmitRearRH = evalState.emitRearRH
              bestEmitRake = evalState.emitRakeMm
              bestTyreWashF = evalState.tyreWashF
              bestTyreWashM = evalState.tyreWashM
              bestEmitWidth = evalState.emitWidth
              bestEmitSpeed = evalState.emitSpeed
            end
          end
        end
      end
    end
  end

  if targetIdx == 0 and settings.ghostActive and ghostBuffer.count > 0 then
    evaluateBuffer(ghostBuffer, fX, fY, fZ, mX, mY, mZ, rX, rY, rZ, pLook.x, pLook.z, false, 0, 0, 0, 0, 0, 1.0, -1.0, simTime, settings.wakeLengthSec, playerMetrics.width)
    local gScore = math.max(evalState.frontWash, evalState.epsQ * 1.5)
    if gScore > 0.004 then
      emitterCount = emitterCount + 1
      sumEpsQ = sumEpsQ + evalState.epsQ
      sumTurbF = sumTurbF + evalState.turbF
      sumFloorTurb = sumFloorTurb + evalState.floorTurb
      sumTurbR = sumTurbR + evalState.turbR
      sumDeficit = sumDeficit + evalState.deficit
      sumTurb = sumTurb + evalState.turb
      sumSpray = sumSpray + evalState.spray
      sumSpanDiffF = sumSpanDiffF + evalState.lossSpanDiffF
      sumSpanSumF = sumSpanSumF + evalState.lossSpanSumF
      sumSpanDiffR = sumSpanDiffR + evalState.lossSpanDiffR
      sumSpanSumR = sumSpanSumR + evalState.lossSpanSumR
      if gScore > bestScore then
        bestScore = gScore
        dominantUpwash = evalState.upwash
        dominantSwirl = evalState.swirlLat
        closestIndex = M.GHOST_INDEX
        closestDist = evalState.dist
        closestAge = evalState.age
        bestEmitCL = evalState.cl
        bestEmitCD = evalState.cd
        bestEmitDRS = evalState.drs
        bestLatOff = evalState.latOffset
        bestVertOff = evalState.vertOffset
        bestBodyVertOff = evalState.bodyVertOffset
        bestLongProj = evalState.longProj
        bestNodeDist = evalState.nodeDist
        bestSlipR = evalState.slipR
        bestWashR = evalState.washR
        bestGaussF = evalState.gaussF
        bestGaussM = evalState.gaussM
        bestGaussR = evalState.gaussR
        bestDiffWashF = evalState.diffWashF
        bestDiffWashM = evalState.diffWashM
        bestDiffWashR = evalState.diffWashR
        bestWingWashF = evalState.wingWashF
        bestWingWashR = evalState.wingWashR
        bestDiffUpDeg = evalState.diffUpDeg
        bestWingUpDeg = evalState.wingUpDeg
        bestDiffPlumeH = evalState.diffPlumeH
        bestDiffCL = evalState.diffCL
        bestWingCL = evalState.wingCL
        bestEmitFrontRH = evalState.emitFrontRH
        bestEmitRearRH = evalState.emitRearRH
        bestEmitRake = evalState.emitRakeMm
        bestTyreWashF = evalState.tyreWashF
        bestTyreWashM = evalState.tyreWashM
        bestEmitWidth = evalState.emitWidth
        bestEmitSpeed = evalState.emitSpeed
      end
    end
  end

  -- Multi-car superposition (1 - exp(-sum)) keeping separated dynamic pressure (epsQ) vs turbulence
  local peakEpsQ = 1.0 - math.exp(-sumEpsQ)
  local peakTurbF = 1.0 - math.exp(-sumTurbF)
  local peakFloor = 1.0 - math.exp(-sumFloorTurb)
  local peakTurbR = 1.0 - math.exp(-sumTurbR)
  local peakDeficit = 1.0 - math.exp(-sumDeficit)
  local peakTurb = 1.0 - math.exp(-sumTurb)
  local peakSpray = 1.0 - math.exp(-sumSpray)

  -- Blend Venturi floor turbulence into front/rear turbulence via ground-effect fraction (40% F / 60% R)
  local geWeight = clamp(0.25 + playerMetrics.groundEffectFactor * 0.55, 0.25, 0.85)
  local wingSensF = clamp((playerProfile.maxFrontLoss or 0.45) / 0.45, 0.35, 1.15)
  local wingSensR = clamp((playerProfile.maxRearLoss or 0.30) / 0.30, 0.35, 1.15)
  local epsTurbF = clamp((peakTurbF * (1.0 - 0.25 * geWeight) + peakFloor * (0.40 * geWeight)) * wingSensF, 0, 0.72)
  local epsTurbR = clamp((peakTurbR * (1.0 - 0.35 * geWeight) + peakFloor * (0.58 * geWeight)) * wingSensR, 0, 0.65)

  -- Exact AC native slipstream de-biasing: AC scales scalar airDensity -> subtract eps_AC ONLY from epsQ
  local baseRho = carProfiles.getBaseAirDensity()
  local nativeAcSlipFrac = clamp(1.0 - (liveAero.airDensity / math.max(0.5, baseRho)), 0, 0.35)
  if (closestIndex < 0 or closestDist > 65.0) and nativeAcSlipFrac < 0.015 then
    nativeAcSlipFrac = 0.0
  end
  local epsQNet = peakEpsQ
  if settings.debiasNativeSlip ~= false and nativeAcSlipFrac > 0.002 then
    epsQNet = math.max(0.0, peakEpsQ - nativeAcSlipFrac)
  end

  local downScale = settings.downforceLossScale or 1.0
  local slipScale = settings.slipstreamScale or 1.0
  local frontLossFrac = clamp((epsQNet + (1.0 - epsQNet) * epsTurbF) * downScale, 0, 0.72)
  local rearLossFrac = clamp((epsQNet + (1.0 - epsQNet) * epsTurbR) * downScale, 0, 0.65)
  local slipGainFrac = clamp(epsQNet * slipScale, 0, 0.45)

  local spanAsymF = (sumSpanSumF > 1e-4) and clamp(sumSpanDiffF / sumSpanSumF, -0.85, 0.85) or 0
  local spanAsymR = (sumSpanSumR > 1e-4) and clamp(sumSpanDiffR / sumSpanSumR, -0.85, 0.85) or 0

  local q = liveAero.q
  evalBowWave(targetIdx, player, playerMetrics, liveAero, carsCount)
  local sprayDragN = peakSpray * q * playerMetrics.frontalArea * 0.14 * (settings.thermalRainScale or 1.0)

  local frontLiftN = liveAero.frontDownforceN * frontLossFrac
  local rearLiftN = liveAero.rearDownforceN * rearLossFrac + bowResult.rearLiftN
  local dragThrustN = liveAero.dragN * slipGainFrac + bowResult.dragThrustN - sprayDragN
  local flLiftN = frontLiftN * 0.5 * (1.0 + spanAsymF)
  local frLiftN = frontLiftN * 0.5 * (1.0 - spanAsymF)
  local rlLiftN = rearLiftN * 0.5 * (1.0 + spanAsymR)
  local rrLiftN = rearLiftN * 0.5 * (1.0 - spanAsymR)

  -- Cross-wash vortex swirl lateral push on front/rear axles
  local swirlFactor = clamp(dominantSwirl / math.max(10.0, playerSpeedMs), -0.25, 0.25)
  local swirlLatForce = swirlFactor * q * playerMetrics.sideArea * 0.22 * settings.downforceLossScale
  local wakeFrontLatN = swirlLatForce * 0.62
  local wakeRearLatN = swirlLatForce * 0.38

  -- Unsteady Strouhal vortex shedding buffeting (f = St * U / D, zero Hz in clean air)
  local strouhalHz = (bestEmitSpeed > 5.0 and peakTurb > 0.01)
    and clamp(0.21 * bestEmitSpeed / math.max(0.8, bestEmitWidth), 3.0, 28.0) or 0
  local bufAmp = clamp(peakTurb * q * 0.13 * playerProfile.buffetingScale * settings.buffetingScale * (1.0 + 0.30 * peakSpray), 0, 120.0)
  local bufX, bufY = 0, 0
  if strouhalHz > 0 then
    local phase = simTime * (6.2831853 * strouhalHz)
    bufX = (math.sin(phase) * 0.62 + math.sin(phase * 1.62 + 1.1) * 0.38) * bufAmp
    bufY = (math.cos(phase * 1.31 + 0.4) * 0.65 + math.sin(phase * 2.17) * 0.35) * bufAmp * 0.60
  end

  -- Smooth per-car output updates cleanly (fast attack ~45ms) & flush subnormals
  local function flushDenormal(v)
    if v ~= v or math.abs(v) < 1e-4 then
      return 0.0
    end
    return v
  end

  local safeDt = clamp(dt, 0.001, 0.05)
  local smooth = 1.0 - math.exp(-safeDt / 0.055)
  sm.frontLift = flushDenormal(sm.frontLift + (frontLiftN - sm.frontLift) * smooth)
  sm.rearLift = flushDenormal(sm.rearLift + (rearLiftN - sm.rearLift) * smooth)
  sm.frontLeftLift = flushDenormal(sm.frontLeftLift + (flLiftN - sm.frontLeftLift) * smooth)
  sm.frontRightLift = flushDenormal(sm.frontRightLift + (frLiftN - sm.frontRightLift) * smooth)
  sm.rearLeftLift = flushDenormal(sm.rearLeftLift + (rlLiftN - sm.rearLeftLift) * smooth)
  sm.rearRightLift = flushDenormal(sm.rearRightLift + (rrLiftN - sm.rearRightLift) * smooth)
  sm.dragThrust = flushDenormal(sm.dragThrust + (dragThrustN - sm.dragThrust) * smooth)
  sm.buffetingX = flushDenormal(sm.buffetingX + (bufX - sm.buffetingX) * smooth)
  sm.buffetingY = flushDenormal(sm.buffetingY + (bufY - sm.buffetingY) * smooth)
  sm.wakeFrontLatN = flushDenormal(sm.wakeFrontLatN + (wakeFrontLatN - sm.wakeFrontLatN) * smooth)
  sm.wakeRearLatN = flushDenormal(sm.wakeRearLatN + (wakeRearLatN - sm.wakeRearLatN) * smooth)

  outRes.frontLift = sm.frontLift
  outRes.rearLift = sm.rearLift
  outRes.frontLeftLift = sm.frontLeftLift
  outRes.frontRightLift = sm.frontRightLift
  outRes.rearLeftLift = sm.rearLeftLift
  outRes.rearRightLift = sm.rearRightLift
  outRes.spanAsymF = spanAsymF
  outRes.spanAsymR = spanAsymR
  outRes.epsQ = epsQNet
  outRes.epsTurbF = epsTurbF
  outRes.epsTurbR = epsTurbR
  outRes.dragThrust = sm.dragThrust
  outRes.buffetingX = sm.buffetingX
  outRes.buffetingY = sm.buffetingY
  outRes.wakeFrontLatN = sm.wakeFrontLatN
  outRes.wakeRearLatN = sm.wakeRearLatN

  outRes.frontWashNorm = clamp(frontLossFrac / math.max(0.15, playerProfile.maxFrontLoss), 0, 1.0)
  outRes.floorWashNorm = peakFloor
  outRes.rearWashNorm = clamp(rearLossFrac / math.max(0.15, playerProfile.maxRearLoss), 0, 1.0)
  outRes.slipstreamNorm = clamp(slipGainFrac / math.max(0.15, playerProfile.maxSlipstreamGain), 0, 1.0)
  outRes.frontLossPct = frontLossFrac * 100.0
  outRes.floorLossPct = peakFloor * 100.0
  outRes.rearLossPct = rearLossFrac * 100.0
  outRes.slipGainPct = slipGainFrac * 100.0
  outRes.wakeDeficitPct = peakDeficit * 100.0
  outRes.upwashAngleDeg = math.deg(math.atan(dominantUpwash))
  outRes.turbulenceIntensity = peakTurb * 100.0

  outRes.emitterCL = bestEmitCL
  outRes.emitterCD = bestEmitCD
  outRes.emitterDRS = bestEmitDRS
  outRes.emitterSource = (closestIndex == M.GHOST_INDEX) and 'GhostBench'
    or ((closestIndex >= 0) and carProfiles.getCarName(closestIndex) or 'None')

  outRes.closestCarIndex = closestIndex
  outRes.closestDist = closestDist
  outRes.closestAge = closestAge
  outRes.wakeLatOffsetM = bestLatOff
  outRes.wakeVertOffsetM = bestVertOff
  outRes.wakeLongProjM = bestLongProj
  outRes.wakeNodeDistM = bestNodeDist
  outRes.wakeSlipRadiusM = bestSlipR
  outRes.wakeWashRadiusM = bestWashR
  outRes.wakeGaussF = bestGaussF
  outRes.wakeGaussM = bestGaussM
  outRes.wakeGaussR = bestGaussR
  outRes.wakeEmitterCount = emitterCount
  outRes.diffuserWashF = bestDiffWashF
  outRes.diffuserWashM = bestDiffWashM
  outRes.diffuserWashR = bestDiffWashR
  outRes.wingWakeWashF = bestWingWashF
  outRes.wingWakeWashR = bestWingWashR
  outRes.diffuserUpwashDeg = bestDiffUpDeg
  outRes.wingUpwashDeg = bestWingUpDeg
  outRes.diffuserPlumeHeightM = bestDiffPlumeH
  outRes.emitDiffuserCL = bestDiffCL
  outRes.emitWingCL = bestWingCL
  outRes.emitFrontRH = bestEmitFrontRH
  outRes.emitRearRH = bestEmitRearRH
  outRes.emitRakeMm = bestEmitRake
  outRes.nativeAcSlipPct = nativeAcSlipFrac * 100.0
  outRes.baseAirDensity = baseRho
  outRes.tyrePlumeWashF = bestTyreWashF
  outRes.tyrePlumeWashM = bestTyreWashM
  outRes.bowWaveRearLiftN = bowResult.rearLiftN
  outRes.bowWaveDragThrustN = bowResult.dragThrustN
  outRes.strouhalHz = strouhalHz
  outRes.sprayDragN = sprayDragN
  local nativeAcSlipN = liveAero.dragN * nativeAcSlipFrac
  outRes.rawEpsQPct = peakEpsQ * 100.0
  outRes.netEpsQPct = epsQNet * 100.0
  outRes.nativeAcSlipN = nativeAcSlipN
  outRes.totalSlipstreamN = sm.dragThrust + nativeAcSlipN
  outRes.totalSlipGainPct = (slipGainFrac + nativeAcSlipFrac) * 100.0
  outRes.wakeBodyVertOffsetM = bestBodyVertOff
  return outRes
end

---Solve full CFD wake & slipstream forces acting on the player vehicle.
---@param dt number
---@param simTime number
---@param settings WakeSolveSettings
---@param overrideCarIndex integer|nil
---@return WakeSolveResult
function M.solveForPlayer(dt, simTime, settings, overrideCarIndex)
  return M.solveForCar(overrideCarIndex or 0, 0, dt, simTime, settings)
end

---@param carIndex integer
---@return WakeBuffer|nil
function M.getBuffer(carIndex)
  if carIndex == M.GHOST_INDEX then
    return ghostBuffer
  end
  return buffers[carIndex]
end

---@return WakeBuffer
function M.getGhostBuffer()
  return ghostBuffer
end

return M
