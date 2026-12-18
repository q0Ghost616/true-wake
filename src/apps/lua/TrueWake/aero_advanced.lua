-- TrueWake v3.0: Per-Car Multi-Slot Advanced Aerodynamics Solver
-- Zero-GC solver pool supporting Car 0 + up to 11 AI slots (12 active slots, 64 car state pool):
--   1) Ground-effect & ride-height sensitivity (bottoming hysteresis, roll asymmetry, kerb strike impulse, LUT-aware)
--   2) Yaw angle & crosswind aero shift (lateral aero wash + induced drag)
--   3) Active aero, DRS closure reattachment lag, front-flap vs. beam-wing stall split & brake-duct drag/fade
--   4) Dynamic rotating-wheel Magnus lift, steered front exposure, rear tyre squirt & wet-track hydrodynamic drag
--   5) Dirty-air radiator cooling deficit, simulated water temperature climb & optional thermal restrictor derate

local M = {}

M.MAX_SOLVE_SLOTS = 24
local MAX_CARS = 64

---@class WakeAdvancedSettings
---@field enabled boolean
---@field groundEffectScale number
---@field yawAeroScale number
---@field activeAeroScale number
---@field wheelWakeScale number
---@field thermalRainScale number

---@class WakeAdvancedResult
---@field frontLift number
---@field rearLift number
---@field dragThrust number
---@field frontLatForce number
---@field rearLatForce number
---@field rhFrontMm number
---@field rhRearMm number
---@field rhFrontBaseMm number
---@field rhRearBaseMm number
---@field floorStallFrac number
---@field floorStallPct number
---@field geBonusFrontN number
---@field geBonusRearN number
---@field yawDeg number
---@field yawDfDropFrac number
---@field yawDragAddN number
---@field drsLagFrac number
---@field drsActive boolean
---@field brakeTempC number
---@field brakeDuctDragN number
---@field wheelWakeDragN number
---@field squirtLossN number
---@field steerDeg number
---@field hasRhData boolean
---@field hasSteerData boolean
---@field rollDeg number
---@field rollAsymLiftN number
---@field kerbImpulseLossN number
---@field frontFlapStallN number
---@field beamWingStallN number
---@field magnusFrontLiftN number
---@field magnusRearLiftN number
---@field simWaterTempC number
---@field radCoolDeficitPct number
---@field engineRestrictorPct number
---@field brakeFadePct number
---@field ownRainDragN number
---@field rainIntensity number
---@field rainWater number

local function clamp(v, lo, hi)
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function newCarState()
  return {
    initialized = false,
    rhFrontBaseMm = 0.0,
    rhRearBaseMm = 0.0,
    rhBaseSamples = 0,
    rhFilteredF = 0.0,
    rhFilteredR = 0.0,
    prevRhF = 0.0,
    prevRhR = 0.0,
    kerbImpulse = 0.0,
    prevDrs = false,
    drsLagTimer = 0.0,
    stallHyst = 0.0,
    smFrontLift = 0.0,
    smRearLift = 0.0,
    simWaterTempC = 90.0,
    cleanWaterBaseC = 90.0,
    cleanWaterLocked = false,
    radDeficit = 0.0,
    brakeHeatExtra = 0.0,
    brakeHeatL = 0.0,
    brakeHeatR = 0.0,
    lastBrakeFade = 0.0,
    plankWearMm = 0.0,
    tyreDirtyHeatC = 0.0,
  }
end

local function newResultSlot()
  return {
    frontLift = 0.0,
    rearLift = 0.0,
    dragThrust = 0.0,
    frontLatForce = 0.0,
    rearLatForce = 0.0,
    rhFrontMm = 0.0,
    rhRearMm = 0.0,
    rhFrontBaseMm = 0.0,
    rhRearBaseMm = 0.0,
    floorStallFrac = 0.0,
    floorStallPct = 0.0,
    geBonusFrontN = 0.0,
    geBonusRearN = 0.0,
    yawDeg = 0.0,
    yawDfDropFrac = 0.0,
    yawDragAddN = 0.0,
    drsLagFrac = 0.0,
    drsActive = false,
    brakeTempC = 0.0,
    brakeDuctDragN = 0.0,
    wheelWakeDragN = 0.0,
    squirtLossN = 0.0,
    steerDeg = 0.0,
    hasRhData = false,
    hasSteerData = false,
    rollDeg = 0.0,
    rollAsymLiftN = 0.0,
    kerbImpulseLossN = 0.0,
    frontFlapStallN = 0.0,
    beamWingStallN = 0.0,
    magnusFrontLiftN = 0.0,
    magnusRearLiftN = 0.0,
    simWaterTempC = 90.0,
    cleanWaterBaseC = 90.0,
    cleanWaterLocked = false,
    radCoolDeficitPct = 0.0,
    engineRestrictorPct = 0.0,
    brakeFadePct = 0.0,
    ownRainDragN = 0.0,
    rainIntensity = 0.0,
    rainWater = 0.0,
    aeroYawDeg = 0.0,
    frontLiftN = 0.0,
    rearLiftN = 0.0,
    dragThrustN = 0.0,
    frontLatN = 0.0,
    rearLatN = 0.0,
    floorStalled = false,
    frontRH = 0.0,
    rearRH = 0.0,
    rakeMm = 0.0,
    frontRHVelMs = 0.0,
    rearRHVelMs = 0.0,
    geFrontLiftN = 0.0,
    geRearLiftN = 0.0,
    geDragThrustN = 0.0,
    yawFrontLiftN = 0.0,
    yawRearLiftN = 0.0,
    yawDragN = 0.0,
    crosswindFrontLatN = 0.0,
    crosswindRearLatN = 0.0,
    crosswindForceN = 0.0,
    drsLagRearLiftN = 0.0,
    drsLagDragThrustN = 0.0,
    brakeFrontLiftN = 0.0,
    tireSquirtLossN = 0.0,
    frontLeftLift = 0.0,
    frontRightLift = 0.0,
    rearLeftLift = 0.0,
    rearRightLift = 0.0,
    wheelHubFL = 0.0,
    wheelHubFR = 0.0,
    wheelHubRL = 0.0,
    wheelHubRR = 0.0,
    wheelDragF = 0.0,
    wheelDragR = 0.0,
    brakeFadeForceN = 0.0,
    brakeFadeLatN = 0.0,
    wallDistL = 50.0,
    wallDistR = 50.0,
    wallProximityPct = 0.0,
    wallSideForceN = 0.0,
    plankWearMm = 0.0,
    aeroRollMomentNm = 0.0,
    aeroPitchMomentNm = 0.0,
    aeroYawMomentNm = 0.0,
    tyreDirtyHeatC = 0.0,
    brakeTempL = 45.0,
    brakeTempR = 45.0,
    brakeFadeDiffPct = 0.0,
    windGustMs = 0.0,
  }
end

local windVecX = 0.0
local windVecZ = 0.0
local windUpdatedFrame = -1
local splineWorldVec = vec3(0, 0, 0)

local carStates = {}
for i = 0, MAX_CARS - 1 do
  carStates[i] = newCarState()
end

local slotResults = {}
for s = 0, M.MAX_SOLVE_SLOTS - 1 do
  slotResults[s] = newResultSlot()
end

local function clearResultForces(res)
  res.frontLift = 0.0
  res.rearLift = 0.0
  res.dragThrust = 0.0
  res.frontLatForce = 0.0
  res.rearLatForce = 0.0
  res.floorStallFrac = 0.0
  res.floorStallPct = 0.0
  res.geBonusFrontN = 0.0
  res.geBonusRearN = 0.0
  res.yawDfDropFrac = 0.0
  res.yawDragAddN = 0.0
  res.drsLagFrac = 0.0
  res.brakeDuctDragN = 0.0
  res.wheelWakeDragN = 0.0
  res.squirtLossN = 0.0
  res.rollAsymLiftN = 0.0
  res.kerbImpulseLossN = 0.0
  res.frontFlapStallN = 0.0
  res.beamWingStallN = 0.0
  res.magnusFrontLiftN = 0.0
  res.magnusRearLiftN = 0.0
  res.ownRainDragN = 0.0
  res.frontLiftN = 0.0
  res.rearLiftN = 0.0
  res.dragThrustN = 0.0
  res.frontLatN = 0.0
  res.rearLatN = 0.0
  res.floorStalled = false
  res.frontRH = res.rhFrontMm * 0.001
  res.rearRH = res.rhRearMm * 0.001
  res.rakeMm = res.rhRearMm - res.rhFrontMm
  res.frontRHVelMs = 0.0
  res.rearRHVelMs = 0.0
  res.geFrontLiftN = 0.0
  res.geRearLiftN = 0.0
  res.geDragThrustN = 0.0
  res.yawFrontLiftN = 0.0
  res.yawRearLiftN = 0.0
  res.yawDragN = 0.0
  res.crosswindFrontLatN = 0.0
  res.crosswindRearLatN = 0.0
  res.crosswindForceN = 0.0
  res.drsLagRearLiftN = 0.0
  res.drsLagDragThrustN = 0.0
  res.brakeFrontLiftN = 0.0
  res.tireSquirtLossN = 0.0
  res.frontLeftLift = 0.0
  res.frontRightLift = 0.0
  res.rearLeftLift = 0.0
  res.rearRightLift = 0.0
  res.wheelHubFL = 0.0
  res.wheelHubFR = 0.0
  res.wheelHubRL = 0.0
  res.wheelHubRR = 0.0
  res.wheelDragF = 0.0
  res.wheelDragR = 0.0
  res.brakeFadeForceN = 0.0
  res.brakeFadeLatN = 0.0
  res.wallDistL = 50.0
  res.wallDistR = 50.0
  res.wallProximityPct = 0.0
  res.wallSideForceN = 0.0
  res.aeroRollMomentNm = 0.0
  res.aeroPitchMomentNm = 0.0
  res.aeroYawMomentNm = 0.0
  res.windGustMs = 0.0
end

local function resetStateObj(st, nomWater)
  st.initialized = false
  st.rhFrontBaseMm = 0.0
  st.rhRearBaseMm = 0.0
  st.rhBaseSamples = 0
  st.rhFilteredF = 0.0
  st.rhFilteredR = 0.0
  st.prevRhF = 0.0
  st.prevRhR = 0.0
  st.kerbImpulse = 0.0
  st.prevDrs = false
  st.drsLagTimer = 0.0
  st.stallHyst = 0.0
  st.smFrontLift = 0.0
  st.smRearLift = 0.0
  st.simWaterTempC = nomWater or 90.0
  st.cleanWaterBaseC = nomWater or 90.0
  st.cleanWaterLocked = false
  st.radDeficit = 0.0
  st.brakeHeatExtra = 0.0
  st.brakeHeatL = 0.0
  st.brakeHeatR = 0.0
  st.lastBrakeFade = 0.0
  st.plankWearMm = 0.0
  st.tyreDirtyHeatC = 0.0
end

function M.resetCar(carIdx)
  local st = carStates[carIdx]
  if st then
    resetStateObj(st, 90.0)
  end
end

function M.reset()
  for i = 0, MAX_CARS - 1 do
    resetStateObj(carStates[i], 90.0)
  end
  for s = 0, M.MAX_SOLVE_SLOTS - 1 do
    clearResultForces(slotResults[s])
    slotResults[s].simWaterTempC = 90.0
    slotResults[s].radCoolDeficitPct = 0.0
    slotResults[s].engineRestrictorPct = 0.0
    slotResults[s].brakeFadePct = 0.0
    slotResults[s].plankWearMm = 0.0
    slotResults[s].tyreDirtyHeatC = 0.0
  end
end

---Solve advanced per-car 6-DOF aero, VPM asymmetry, wall proximity, plank wear, brake fade & thermal terms.
---@param carIdx integer
---@param slotIdx integer
---@param dt number
---@param car ac.StateCar|nil
---@param metrics table|nil
---@param wakeRes table|nil
---@param settings WakeAdvancedSettings|nil
---@param vpmRes table|nil
---@param sysidRes table|nil
---@return WakeAdvancedResult
function M.solveForCar(carIdx, slotIdx, dt, car, metrics, wakeRes, settings, vpmRes, sysidRes)
  local sIdx = clamp(slotIdx or 0, 0, M.MAX_SOLVE_SLOTS - 1)
  local cIdx = clamp(carIdx or 0, 0, MAX_CARS - 1)
  local res = slotResults[sIdx]
  local st = carStates[cIdx]

  if not car then
    clearResultForces(res)
    return res
  end

  local nomWater = math.max(88.0, (metrics and metrics.nomWaterTempC) or 92.0)
  if not st.initialized then
    st.initialized = true
    local initWater = (car.waterTemperature and car.waterTemperature > 35.0) and car.waterTemperature or nomWater
    st.cleanWaterBaseC = clamp(math.min(nomWater, initWater), 84.0, 96.0)
    st.cleanWaterLocked = true
    st.simWaterTempC = math.max(st.cleanWaterBaseC, initWater)
  elseif not st.cleanWaterLocked then
    st.cleanWaterBaseC = clamp(nomWater, 84.0, 96.0)
    st.cleanWaterLocked = true
  end

  local safeDt = clamp(dt or 0.016, 0.001, 0.1)
  local speedMs = math.max(0.0, car.speedMs or 0.0)

  -- Refresh wind and environment once per physics/app tick
  local sim = ac.getSim()
  local simRainI = (sim and sim.rainIntensity) or 0.0
  local simRainW = (sim and sim.rainWater) or 0.0
  local simWetness = (sim and sim.rainWetness) or 0.0
  res.rainIntensity = simRainI
  res.rainWater = simRainW

  if sim and sim.frame ~= windUpdatedFrame then
    windUpdatedFrame = sim.frame or 0
    local wSpd = (type(sim.windSpeedKmh) == 'number' and sim.windSpeedKmh == sim.windSpeedKmh) and (sim.windSpeedKmh / 3.6) or 0.0
    local wDir = (type(sim.windDirectionDeg) == 'number' and sim.windDirectionDeg == sim.windDirectionDeg) and sim.windDirectionDeg or 0.0
    local rad = math.rad(wDir)
    windVecX = math.sin(rad) * wSpd
    windVecZ = math.cos(rad) * wSpd
  end

  -- Passive wheel & ride-height sensors (CSP StateCar.rideHeight is {[0|1]: number} in meters)
  local wheels = car.wheels
  local w0 = wheels and wheels[0] or nil
  local w1 = wheels and wheels[1] or nil
  local w2 = wheels and wheels[2] or nil
  local w3 = wheels and wheels[3] or nil

  local r0 = (car.rideHeight and car.rideHeight[0]) or (wakeRes and wakeRes.frontRH) or 0.0
  local r1 = (car.rideHeight and car.rideHeight[1]) or (wakeRes and wakeRes.rearRH) or 0.0
  local hasRh = (r0 > 0.0005 or r1 > 0.0005)
  local rhF = hasRh and (r0 * 1000.0) or 0.0
  local rhR = hasRh and (r1 * 1000.0) or 0.0
  local rhVelF = 0.0
  local rhVelR = 0.0

  if hasRh then
    if st.rhFilteredF <= 0.0 then
      st.rhFilteredF = rhF
      st.rhFilteredR = rhR
      st.prevRhF = rhF
      st.prevRhR = rhR
    else
      local alpha = clamp(safeDt * 18.0, 0.05, 0.65)
      st.rhFilteredF = st.rhFilteredF + (rhF - st.rhFilteredF) * alpha
      st.rhFilteredR = st.rhFilteredR + (rhR - st.rhFilteredR) * alpha
      rhVelF = clamp((rhF - st.prevRhF) * 0.001 / safeDt, -5.0, 5.0)
      rhVelR = clamp((rhR - st.prevRhR) * 0.001 / safeDt, -5.0, 5.0)
      st.prevRhF = rhF
      st.prevRhR = rhR
    end

    if speedMs >= 8.0 and speedMs <= 24.0 and st.rhBaseSamples < 140 then
      local n = st.rhBaseSamples + 1
      st.rhBaseSamples = n
      local inv = 1.0 / n
      st.rhFrontBaseMm = st.rhFrontBaseMm + (st.rhFilteredF - st.rhFrontBaseMm) * inv
      st.rhRearBaseMm = st.rhRearBaseMm + (st.rhFilteredR - st.rhRearBaseMm) * inv
    elseif st.rhBaseSamples == 0 then
      st.rhFrontBaseMm = st.rhFilteredF
      st.rhRearBaseMm = st.rhFilteredR
    end
  end

  res.hasRhData = hasRh
  res.rhFrontMm = hasRh and st.rhFilteredF or 0.0
  res.rhRearMm = hasRh and st.rhFilteredR or 0.0
  res.rhFrontBaseMm = st.rhFrontBaseMm
  res.rhRearBaseMm = st.rhRearBaseMm
  res.frontRHVelMs = rhVelF
  res.rearRHVelMs = rhVelR

  local rawSteerDeg = car.steer or 0.0
  local steerLockDeg = math.max(90.0, car.steerLock or 180.0)
  local steerNorm = clamp(math.abs(rawSteerDeg) / steerLockDeg, 0.0, 1.0)
  local hasSteer = (math.abs(rawSteerDeg) > 0.05)
  res.hasSteerData = hasSteer
  res.steerDeg = rawSteerDeg

  -- Roll angle estimate from left/right suspensionTravel delta (fallback to lateral G)
  local rollDeg = 0.0
  local trackW = ((metrics and metrics.frontTrackHalfW) or 0.78) * 2.0
  if w0 and w1 and w2 and w3 and trackW > 0.4 then
    local t0 = w0.suspensionTravel or 0.0
    local t1 = w1.suspensionTravel or 0.0
    local t2 = w2.suspensionTravel or 0.0
    local t3 = w3.suspensionTravel or 0.0
    local dh = ((t0 - t1) + (t2 - t3)) * 0.5
    if math.abs(dh) > 0.0001 then
      rollDeg = clamp(math.deg(math.atan(dh / trackW)), -12.0, 12.0)
    elseif car.acceleration then
      rollDeg = clamp((car.acceleration.x or 0.0) * 1.35, -10.0, 10.0)
    end
  elseif car.acceleration then
    rollDeg = clamp((car.acceleration.x or 0.0) * 1.35, -10.0, 10.0)
  end
  res.rollDeg = rollDeg

  -- Brake rotor temperature across 4 corners
  local bSum = 0.0
  local bCnt = 0
  if wheels then
    for wi = 0, 3 do
      local w = wheels[wi]
      if w then
        local bt = w.discTemperature or w.brakeTemperature or 0.0
        if bt > 1.0 then
          bSum = bSum + bt
          bCnt = bCnt + 1
        end
      end
    end
  end
  local brakeTempC = (bCnt > 0) and (bSum / bCnt) or 25.0
  res.brakeTempC = brakeTempC

  local drsNow = (car.drsActive == true) or (wakeRes and wakeRes.drsActive == true)
  res.drsActive = drsNow

  -- Measure trackside wall distances once for both micro-weather shelter & barrier aero
  local wallDistL, wallDistR = 50.0, 50.0
  local wallProxPct, wallSideForceN = 0.0, 0.0
  local look = car.look
  local rightVec = car.side
  if ac.getTrackAISplineSides and ac.trackProgressToWorldCoordinateTo and type(car.splinePosition) == 'number'
      and car.position and rightVec and speedMs > 12.0 then
    local sNorm = car.splinePosition % 1.0
    local sides = ac.getTrackAISplineSides(sNorm)
    if sides then
      ac.trackProgressToWorldCoordinateTo(sNorm, splineWorldVec, false)
      local dxS = car.position.x - splineWorldVec.x
      local dzS = car.position.z - splineWorldVec.z
      local latFromSpline = dxS * rightVec.x + dzS * rightVec.z
      wallDistL = math.max(0.10, math.abs(sides.x) + latFromSpline)
      wallDistR = math.max(0.10, math.abs(sides.y) - latFromSpline)
    end
  end

  -- Spatial micro-weather wind shelter near walls + multi-frequency gust turbulence
  local minWallWind = math.min(wallDistL, wallDistR)
  local wallShelter = clamp((minWallWind - 1.5) / 7.5, 0.25, 1.0)
  local sPhase = (type(car.splinePosition) == 'number') and (car.splinePosition * 37.7) or 0.0
  local windMag = math.sqrt(windVecX * windVecX + windVecZ * windVecZ)
  local gustBase = (math.sin(sPhase) * 0.55 + math.sin(sPhase * 2.3 + 1.1) * 0.45) * (0.45 + windMag * 0.22) * wallShelter
  res.windGustMs = gustBase

  -- Passive local aerodynamic yaw from velocity + sheltered wind + gust
  local lv = car.localVelocity
  local sideVel = lv and lv.x or 0.0
  local fwdVel = lv and lv.z or speedMs
  if look and rightVec then
    local windLocalX = (rightVec.x * windVecX + rightVec.z * windVecZ) * wallShelter + gustBase
    local windLocalZ = (look.x * windVecX + look.z * windVecZ) * wallShelter
    sideVel = sideVel - windLocalX
    fwdVel = fwdVel - windLocalZ
  end
  local yawRad = (speedMs > 5.0) and math.atan2(sideVel, math.max(3.0, math.abs(fwdVel))) or 0.0
  local yawDeg = clamp(math.deg(yawRad), -35.0, 35.0)
  res.yawDeg = yawDeg
  res.aeroYawDeg = yawDeg

  local enabled = settings and settings.enabled
  if not enabled or speedMs < 5.0 then
    clearResultForces(res)
    res.frontRHVelMs = rhVelF
    res.rearRHVelMs = rhVelR
    st.prevDrs = drsNow
    st.drsLagTimer = 0.0
    st.stallHyst = math.max(0.0, st.stallHyst - safeDt * 1.5)
    st.kerbImpulse = math.max(0.0, st.kerbImpulse - safeDt * 4.0)
    st.smFrontLift = 0.0
    st.smRearLift = 0.0
    -- Cool radiator and brakes back toward clean ambient baseline when paused/slow
    st.simWaterTempC = st.simWaterTempC + (st.cleanWaterBaseC - st.simWaterTempC) * clamp(safeDt * 0.25, 0.0, 1.0)
    st.radDeficit = math.max(0.0, st.radDeficit - safeDt * 35.0)
    st.brakeHeatExtra = math.max(0.0, st.brakeHeatExtra - safeDt * 12.0)
    res.simWaterTempC = st.simWaterTempC
    res.radCoolDeficitPct = st.radDeficit
    res.engineRestrictorPct = 0.0
    res.brakeFadePct = clamp(st.brakeHeatExtra / 120.0, 0.0, 0.35) * 100.0
    return res
  end

  local geScale = (settings and settings.groundEffectScale) or 1.0
  local yawScale = (settings and (settings.yawAeroScale or settings.yawCrosswindScale)) or 1.0
  local activeScale = (settings and (settings.activeAeroScale or settings.wheelBrakeAeroScale)) or 1.0
  local wheelScale = (settings and (settings.wheelWakeScale or settings.wheelBrakeAeroScale)) or 1.0
  local thermalRainScale = (settings and settings.thermalRainScale) or 1.0

  local rho = (wakeRes and wakeRes.baseAirDensity and wakeRes.baseAirDensity > 0.5) and wakeRes.baseAirDensity
    or ((wakeRes and wakeRes.airDensity and wakeRes.airDensity > 0.5) and wakeRes.airDensity
    or 1.225)
  local q = 0.5 * rho * speedMs * speedMs

  local frontalArea = (metrics and metrics.frontalArea) or 1.45
  local dfFrontN = (wakeRes and wakeRes.liveFrontDFN and wakeRes.liveFrontDFN > 0.0) and wakeRes.liveFrontDFN
    or ((metrics and metrics.staticAeroFrontCL or 0.5) * frontalArea * q)
  local dfRearN = (wakeRes and wakeRes.liveRearDFN and wakeRes.liveRearDFN > 0.0) and wakeRes.liveRearDFN
    or ((metrics and metrics.staticAeroRearCL or 0.7) * frontalArea * q)
  local dfTotalN = dfFrontN + dfRearN
  local dfBiasF = (dfTotalN > 10.0) and clamp(dfFrontN / dfTotalN, 0.20, 0.70) or 0.42
  local dfBiasR = 1.0 - dfBiasF
  local dragTotalN = (wakeRes and wakeRes.liveDragN and wakeRes.liveDragN > 0.0) and wakeRes.liveDragN
    or ((metrics and metrics.staticAeroCD or 0.85) * frontalArea * q)
  local geSens = (metrics and metrics.groundEffectFactor) or 0.35
  local openWheelF = (metrics and metrics.isOpenWheel) and 1.0 or 0.22

  local rawDef = wakeRes and (wakeRes.deficit or ((wakeRes.wakeDeficitPct or 0.0) * 0.01)) or 0.0
  local rawTurb = wakeRes and (wakeRes.turbulence or ((wakeRes.turbulenceIntensity or 0.0) * 0.01)) or 0.0
  local wakeDeficit = clamp(rawDef, 0.0, 1.0)
  local wakeTurb = clamp(rawTurb + (wakeRes and wakeRes.tyrePlumeWashM or 0.0) * 0.45, 0.0, 1.5)
  local frontWakeFrac = wakeRes and clamp(wakeRes.frontWashFrac or ((wakeRes.frontLossPct or 0.0) * 0.01), 0.0, 1.0) or 0.0
  local rearWakeFrac = wakeRes and clamp(wakeRes.rearWashFrac or ((wakeRes.rearLossPct or 0.0) * 0.01), 0.0, 1.0) or 0.0
  local diffuserWake = wakeRes and clamp(wakeRes.diffuserWash or wakeRes.diffuserWashM or 0.0, 0.0, 1.2) or 0.0
  local frontTyreWake = wakeRes and clamp(wakeRes.tyrePlumeWashF or 0.0, 0.0, 1.2) or 0.0

  -- =========================================================================
  -- 1) Ground-Effect, Ride Height, Roll Asymmetry & Real Kerb-Strike Impulse
  -- =========================================================================
  local geBonusF = 0.0
  local geBonusR = 0.0
  local floorFracF = 0.0
  local floorFracR = 0.0
  local rollFrac = 0.0
  local kerbFrac = 0.0

  if hasRh and geScale > 0.001 and geSens > 0.01 then
    local dRhF = math.abs(rhVelF) * 1000.0
    local dRhR = math.abs(rhVelR) * 1000.0
    local maxSpike = math.max(dRhF, dRhR)
    local wheelsOut = car.wheelsOutside or 0
    local vertG = math.abs((car.acceleration and car.acceleration.y) or 0.0)

    -- Only excite kerb impulse on genuine kerb strikes / heavy vertical impacts (never normal straight ripples)
    local excite = 0.0
    if wheelsOut >= 1 and maxSpike > 320.0 and speedMs > 18.0 then
      excite = clamp((maxSpike - 320.0) / 550.0, 0.0, 0.65)
    elseif maxSpike > 950.0 and vertG > 2.2 and speedMs > 25.0 then
      excite = clamp((maxSpike - 950.0) / 700.0, 0.0, 0.65)
    end
    if excite > st.kerbImpulse then
      st.kerbImpulse = excite
    end
    st.kerbImpulse = math.max(0.0, st.kerbImpulse * math.exp(-safeDt * 8.0))

    -- True Venturi bottoming/choke & reattachment hysteresis (well below normal 5-9mm high-speed cruise RH)
    local chokeF = 3.5 + wakeTurb * 0.8
    local chokeR = 6.0 + wakeTurb * 1.0
    local reattachF = chokeF + 2.5
    local reattachR = chokeR + 3.0
    if speedMs > 48.0 and (st.rhFilteredF < chokeF or st.rhFilteredR < chokeR) then
      st.stallHyst = math.min(1.0, st.stallHyst + safeDt * 8.0)
    elseif speedMs <= 48.0 or (st.rhFilteredF > reattachF and st.rhFilteredR > reattachR) or rhVelF > 0.055 then
      st.stallHyst = math.max(0.0, st.stallHyst - safeDt * 10.0)
    end

    local rollDeadband = (geSens > 0.6) and 0.85 or 1.50
    local rollEdgeFrac = clamp((math.abs(rollDeg) - rollDeadband) / 3.2, 0.0, 0.70) * geSens
    local plankPen = 1.0 + st.plankWearMm * 0.045
    local floorSurfScale = 1.0
    if sysidRes and sysidRes.surfFracFloor and sysidRes.surfFracDiff then
      local sf = sysidRes.surfFracFloor + sysidRes.surfFracDiff
      if sf > 0.05 then
        floorSurfScale = clamp(sf / 0.52, 0.25, 1.35)
      end
    end
    local floorChokeFrac = clamp(0.12 * st.stallHyst * geSens * geScale * plankPen * floorSurfScale, 0.0, 0.14)
    floorFracF = floorChokeFrac * 0.48
    floorFracR = floorChokeFrac * 0.52
    rollFrac = clamp(rollEdgeFrac * 0.05 * geScale * floorSurfScale, 0.0, 0.06)
    kerbFrac = clamp(st.kerbImpulse * 0.08 * geSens * geScale * floorSurfScale, 0.0, 0.08)

    local floorStallFrac = clamp(st.stallHyst * 0.65 + st.kerbImpulse * 0.30 + rollEdgeFrac * 0.25 + clamp(diffuserWake * 0.35 + wakeTurb * 0.20, 0.0, 0.70) * 0.35, 0.0, 0.90)

    -- Mute clean-air RH Venturi compression bonus if car already runs native AC LUT_GH height tables
    if not (metrics and metrics.hasNativeHeightLut) and st.rhFrontBaseMm > 5.0 and st.rhRearBaseMm > 5.0 then
      local avgBase = 0.5 * (st.rhFrontBaseMm + st.rhRearBaseMm)
      local avgNow = 0.5 * (st.rhFilteredF + st.rhFilteredR)
      local compFrac = clamp((avgBase - avgNow) / math.max(12.0, avgBase), -0.35, 0.45)
      local rakeMm = (st.rhFilteredR - st.rhFilteredF) - (st.rhRearBaseMm - st.rhFrontBaseMm)
      local rakeFactor = clamp(1.0 + rakeMm * 0.015, 0.75, 1.30)
      local netGeFrac = compFrac * 0.24 * geSens * rakeFactor * (1.0 - floorStallFrac) * geScale
      if netGeFrac > 0.0 then
        local geGainN = dfTotalN * netGeFrac
        geBonusF = -geGainN * dfBiasF
        geBonusR = -geGainN * dfBiasR
      end
    end

    res.floorStallFrac = floorStallFrac
    res.floorStallPct = floorStallFrac * 100.0
  else
    st.stallHyst = 0.0
    st.kerbImpulse = 0.0
    res.floorStallFrac = 0.0
    res.floorStallPct = 0.0
  end

  res.geBonusFrontN = -geBonusF
  res.geBonusRearN = -geBonusR

  -- =========================================================================
  -- 2) Yaw Angle & Crosswind Aero Shift (Neutral / Slight Front-Biased)
  -- =========================================================================
  local yawAbsRad = math.abs(yawRad)
  local yawDfDrop = clamp(math.sin(yawAbsRad) * 0.32, 0.0, 0.18) * yawScale
  local yawFracF = clamp(yawDfDrop * 1.05, 0.0, 0.20)
  local yawFracR = clamp(yawDfDrop * 0.88, 0.0, 0.16)
  local yawDragAdd = dragTotalN * clamp(yawAbsRad * yawAbsRad * 1.6, 0.0, 0.32) * yawScale

  local latCoeff = 0.38 + openWheelF * 0.32
  local sideSign = (yawRad >= 0.0) and 1.0 or -1.0
  local totalLat = -sideSign * q * ((metrics and metrics.frontalArea or 1.45) * latCoeff) * math.min(0.65, yawAbsRad * 1.8) * yawScale
  local frontLat = totalLat * 0.44
  local rearLat = totalLat * 0.56

  res.yawDfDropFrac = yawDfDrop
  res.yawDragAddN = yawDragAdd
  res.frontLatForce = frontLat
  res.rearLatForce = rearLat

  -- =========================================================================
  -- 3) Smooth Bell-Curve DRS Closure Lag, Steer Front-Flap Crossflow & Brake Duct Fade
  -- =========================================================================
  if st.prevDrs and not drsNow then
    st.drsLagTimer = 0.18
  else
    st.drsLagTimer = math.max(0.0, st.drsLagTimer - safeDt)
  end
  st.prevDrs = drsNow

  local drsU = clamp(st.drsLagTimer / 0.18, 0.0, 1.0)
  local drsBell = 4.0 * drsU * (1.0 - drsU)
  res.drsLagFrac = drsU

  -- Smooth DRS closure lag & steer-induced front crossflow scaled by car's actual FW / RW surface split
  local fwScale = (sysidRes and sysidRes.surfFracFW and sysidRes.surfFracFW > 0.04) and clamp(sysidRes.surfFracFW / 0.28, 0.40, 1.45) or 1.0
  local rwScale = (sysidRes and sysidRes.surfFracRW and sysidRes.surfFracRW > 0.04) and clamp(sysidRes.surfFracRW / 0.24, 0.40, 1.45) or 1.0
  local frontFlapFrac = clamp(steerNorm * 0.025 * activeScale * fwScale, 0.0, 0.035)
  local drsLagFracR = clamp(drsBell * 0.09 * activeScale * rwScale, 0.0, 0.10)

  -- Brake duct drag + thermal fade in dirty air
  local ductOpenFrac = clamp((brakeTempC - 180.0) / 550.0, 0.10, 1.0)
  local brakeDuctDrag = dragTotalN * 0.015 * ductOpenFrac * (1.0 - wakeDeficit * 0.55) * activeScale
  res.brakeDuctDragN = math.max(0.0, brakeDuctDrag)

  local blockedDuctFrac = clamp(wakeDeficit * 0.85 + wakeTurb * 0.35, 0.0, 0.90)
  local latOffset = (wakeRes and wakeRes.wakeLatOffsetM) or 0.0
  local ductAsym = clamp((latOffset * 0.14) + (yawDeg * 0.025), -0.35, 0.35)
  local blockedL = clamp(blockedDuctFrac * (1.0 - ductAsym), 0.0, 0.95)
  local blockedR = clamp(blockedDuctFrac * (1.0 + ductAsym), 0.0, 0.95)
  local brakingNow = (car.brake or 0.0) > 0.15
  local brkFactor = brakingNow and (85.0 + speedMs * 0.90 * (car.brake or 0.0)) or 14.0
  st.brakeHeatL = clamp(st.brakeHeatL + ((brkFactor * blockedL * thermalRainScale) - (speedMs * 0.032 * (1.0 - blockedL * 0.85))) * safeDt, 0.0, 210.0)
  st.brakeHeatR = clamp(st.brakeHeatR + ((brkFactor * blockedR * thermalRainScale) - (speedMs * 0.032 * (1.0 - blockedR * 0.85))) * safeDt, 0.0, 210.0)
  st.brakeHeatExtra = 0.5 * (st.brakeHeatL + st.brakeHeatR)
  local tempFL = (w0 and w0.brakeTemperature and w0.brakeTemperature > 15.0) and w0.brakeTemperature or brakeTempC
  local tempFR = (w1 and w1.brakeTemperature and w1.brakeTemperature > 15.0) and w1.brakeTemperature or brakeTempC
  res.brakeTempL = tempFL + st.brakeHeatL
  res.brakeTempR = tempFR + st.brakeHeatR
  local baseHotFade = math.max(0.0, brakeTempC - 680.0) / 420.0
  local brakeFadeL = clamp((st.brakeHeatL / 140.0) * 0.22 + baseHotFade * 0.18, 0.0, 0.38)
  local brakeFadeR = clamp((st.brakeHeatR / 140.0) * 0.22 + baseHotFade * 0.18, 0.0, 0.38)
  local brakeFadeFrac = 0.5 * (brakeFadeL + brakeFadeR)
  st.lastBrakeFade = brakeFadeFrac
  res.brakeFadePct = brakeFadeFrac * 100.0
  res.brakeFadeDiffPct = (brakeFadeR - brakeFadeL) * 100.0

  -- =========================================================================
  -- 4) Rotating-Wheel Magnus Lift, Steered Exposure & Tyre Squirt
  -- =========================================================================
  local magnusFront = 0.0
  local magnusRear = 0.0
  if wheelScale > 0.001 then
    local tyreRadiusF = (metrics and metrics.frontTyreRadius) or 0.33
    local tyreWidthF = (metrics and metrics.frontTyreWidth) or 0.30
    local tyreRadiusR = (metrics and metrics.rearTyreRadius) or 0.34
    local tyreWidthR = (metrics and metrics.rearTyreWidth) or 0.36
    local magnusBase = 0.02 + openWheelF * 0.045
    local wakeAtten = 1.0 - wakeDeficit * 0.45

    if w0 and w1 then
      local omegaF = 0.5 * (math.abs(w0.angularSpeed or 0.0) + math.abs(w1.angularSpeed or 0.0))
      local vRimF = omegaF * tyreRadiusF
      magnusFront = 0.5 * rho * vRimF * speedMs * (tyreWidthF * tyreRadiusF * 2.0) * magnusBase * wakeAtten * wheelScale
    end
    if w2 and w3 then
      local omegaR = 0.5 * (math.abs(w2.angularSpeed or 0.0) + math.abs(w3.angularSpeed or 0.0))
      local vRimR = omegaR * tyreRadiusR
      magnusRear = 0.5 * rho * vRimR * speedMs * (tyreWidthR * tyreRadiusR * 2.0) * magnusBase * wakeAtten * wheelScale
    end
  end

  local steerExpose = steerNorm * (0.25 + openWheelF * 0.55)
  local wheelWakeDrag = dragTotalN * clamp(steerExpose * 0.06, 0.0, 0.09) * wheelScale
  local squirtFracR = clamp(steerNorm * 0.028 * (0.4 + openWheelF * 0.6) * wheelScale, 0.0, 0.045)

  res.magnusFrontLiftN = magnusFront
  res.magnusRearLiftN = magnusRear
  res.wheelWakeDragN = wheelWakeDrag

  -- =========================================================================
  -- 5) Dirty-Air Radiator Cooling Deficit & Thermal Engine Derate
  -- =========================================================================
  local radCoolDeficit = clamp((wakeDeficit * 0.72 + wakeTurb * 0.30) * 100.0 * thermalRainScale, 0.0, 88.0)
  st.radDeficit = radCoolDeficit

  local gasLoad = clamp(car.gas or 0.0, 0.0, 1.0)
  local rpmLim = (car.rpmLimiter and car.rpmLimiter > 3000) and car.rpmLimiter or 8500.0
  local rpmLoad = clamp((car.rpm or 0.0) / rpmLim, 0.25, 1.10)
  local baseEq = st.cleanWaterBaseC

  local heatRise = (radCoolDeficit * 0.01) * (4.5 + gasLoad * 10.5 * rpmLoad) * thermalRainScale
  local wetCoolingHelp = clamp(simRainW * 4.5 + simRainI * 3.0, 0.0, 5.0)
  local targetWater = clamp(baseEq + heatRise - wetCoolingHelp, baseEq - 3.0, baseEq + 18.0)
  local tauRate = (targetWater > st.simWaterTempC) and 0.035 or 0.065
  st.simWaterTempC = st.simWaterTempC + (targetWater - st.simWaterTempC) * clamp(safeDt * tauRate, 0.0, 1.0)

  local overheatDeg = math.max(0.0, st.simWaterTempC - (baseEq + 14.0))
  local restrictorPct = clamp(overheatDeg * 0.50 * thermalRainScale, 0.0, 6.0)

  res.simWaterTempC = st.simWaterTempC
  res.radCoolDeficitPct = radCoolDeficit
  res.engineRestrictorPct = restrictorPct

  -- =========================================================================
  -- 6) Wet-Track Standing Water Hydrodynamic Drag
  -- =========================================================================
  local wetFactor = clamp(simRainW * 0.85 + simWetness * 0.25 + simRainI * 0.20, 0.0, 1.6)
  local areaGuess = (metrics and metrics.frontalArea) or 1.48
  local ownRainDrag = q * areaGuess * 0.16 * wetFactor * thermalRainScale
  res.ownRainDragN = ownRainDrag

  -- =========================================================================
  -- 7) Progressive Plank Wear, Wall/Barrier Aero & Physical Brake Fade (+Z)
  -- =========================================================================
  if hasRh and speedMs > 50.0 and (st.rhFilteredF < 3.5 or st.rhFilteredR < 6.0) then
    st.plankWearMm = clamp(st.plankWearMm + safeDt * speedMs * 0.00018 * (1.0 + st.stallHyst), 0.0, 2.0)
  end
  res.plankWearMm = st.plankWearMm

  -- Trackside barrier / wall proximity side-cushion aero (reuses wallDistL/R computed above)
  if speedMs > 20.0 then
    local minWall = math.min(wallDistL, wallDistR)
    if minWall < 3.5 then
      wallProxPct = clamp((3.5 - minWall) / 3.0, 0.0, 1.0) * 100.0
      local fLWall = (wallDistL < 3.5) and -(1.0 - wallDistL / 3.5) or 0.0
      local fRWall = (wallDistR < 3.5) and (1.0 - wallDistR / 3.5) or 0.0
      wallSideForceN = q * frontalArea * 0.14 * (fLWall + fRWall) * yawScale
    end
  end
  res.wallDistL = wallDistL
  res.wallDistR = wallDistR
  res.wallProximityPct = wallProxPct
  res.wallSideForceN = wallSideForceN

  -- Physical brake-fade forward +Z counter-force & asymmetric L/R thermal brake pull
  local brakeFadeForceN, brakeFadeLatN = 0.0, 0.0
  local asymFront = vpmRes and vpmRes.asymFrontFrac or 0.0
  if brakingNow and speedMs > 10.0 and brakeFadeFrac > 0.005 then
    local decelG = math.max(0.0, -(car.acceleration and car.acceleration.z or 0.0))
    local massKg = (metrics and metrics.mass) or 800.0
    local totalBrkN = clamp(massKg * decelG * 9.81, 0.0, massKg * 40.0)
    brakeFadeForceN = totalBrkN * brakeFadeFrac * 0.55
    local thermPull = clamp((brakeFadeL - brakeFadeR) * 0.85, -0.20, 0.20)
    brakeFadeLatN = totalBrkN * clamp(brakeFadeFrac * asymFront * 0.25 + thermPull, -0.22, 0.22)
  end
  res.brakeFadeForceN = brakeFadeForceN
  res.brakeFadeLatN = brakeFadeLatN

  -- Dirty-air / exhaust wake front-tyre surface thermal delta
  local targetTyreHeat = clamp((wakeDeficit * 4.5 + frontTyreWake * 3.5) * thermalRainScale, 0.0, 8.0)
  st.tyreDirtyHeatC = st.tyreDirtyHeatC + (targetTyreHeat - st.tyreDirtyHeatC) * clamp(safeDt * 0.25, 0.0, 1.0)
  res.tyreDirtyHeatC = st.tyreDirtyHeatC

  -- =========================================================================
  -- Multiplicative Own-Car Aero Composition on Remaining DF + Output Smoothing
  -- =========================================================================
  local wheelHubMode = (not settings) or (settings.injectWheelHubs ~= false)
  local physBrakeMode = (not settings) or (settings.physicalBrakeFade ~= false)

  local dfRemF = math.max(0.0, dfFrontN - (wakeRes and wakeRes.frontLift or 0.0))
  local dfRemR = math.max(0.0, dfRearN - (wakeRes and wakeRes.rearLift or 0.0))
  local advFracF = clamp(1.0 - (1.0 - floorFracF) * (1.0 - kerbFrac * 0.5) * (1.0 - rollFrac * 0.5) * (1.0 - yawFracF) * (1.0 - frontFlapFrac), 0.0, 0.30)
  local advFracR = clamp(1.0 - (1.0 - floorFracR) * (1.0 - kerbFrac * 0.5) * (1.0 - rollFrac * 0.5) * (1.0 - yawFracR) * (1.0 - drsLagFracR) * (1.0 - squirtFracR), 0.0, 0.26)

  do
    local rawFront = geBonusF + dfRemF * advFracF
    local rawRear = geBonusR + dfRemR * advFracR
    local smA = 1.0 - math.exp(-safeDt / 0.045)
    st.smFrontLift = st.smFrontLift + (rawFront - st.smFrontLift) * smA
    st.smRearLift = st.smRearLift + (rawRear - st.smRearLift) * smA
  end

  res.wheelHubFL = magnusFront * 0.5
  res.wheelHubFR = magnusFront * 0.5
  res.wheelHubRL = magnusRear * 0.5
  res.wheelHubRR = magnusRear * 0.5
  res.wheelDragF = -wheelWakeDrag
  res.wheelDragR = 0.0

  res.frontLift = st.smFrontLift + (wheelHubMode and 0.0 or magnusFront)
  res.rearLift = st.smRearLift + (wheelHubMode and 0.0 or magnusRear)
  res.dragThrust = -(yawDragAdd + res.brakeDuctDragN + ownRainDrag + (wheelHubMode and 0.0 or wheelWakeDrag)) + (physBrakeMode and brakeFadeForceN or 0.0)
  res.frontLatForce = frontLat + wallSideForceN * 0.45 + (physBrakeMode and brakeFadeLatN or 0.0)
  res.rearLatForce = rearLat + wallSideForceN * 0.55

  -- Split chassis aero into FL / FR / RL / RR using VPM wake asymmetry + roll edge unsealing
  local asymF = asymFront * 0.5 + clamp(rollDeg / 8.0, -0.25, 0.25) * geSens
  local asymR = (vpmRes and vpmRes.asymRearFrac or 0.0) * 0.5 + clamp(rollDeg / 8.0, -0.25, 0.25) * geSens
  local flDelta = res.frontLift * 0.5 * clamp(asymF, -0.45, 0.45)
  local rlDelta = res.rearLift * 0.5 * clamp(asymR, -0.45, 0.45)
  res.frontLeftLift = res.frontLift * 0.5 + flDelta
  res.frontRightLift = res.frontLift * 0.5 - flDelta
  res.rearLeftLift = res.rearLift * 0.5 + rlDelta
  res.rearRightLift = res.rearLift * 0.5 - rlDelta

  local hwF = (metrics and metrics.frontTrackHalfW) or 0.78
  local hwR = (metrics and metrics.rearTrackHalfW) or 0.78
  local fZ = (metrics and metrics.frontAxleZ) or 1.60
  local rZ = (metrics and metrics.rearAxleZ) or -1.80
  res.aeroRollMomentNm = (res.frontRightLift - res.frontLeftLift) * hwF + (res.rearRightLift - res.rearLeftLift) * hwR
  res.aeroPitchMomentNm = -(res.frontLift * fZ + res.rearLift * rZ)
  res.aeroYawMomentNm = (res.frontLatForce * fZ + res.rearLatForce * rZ)

  res.frontLiftN = res.frontLift
  res.rearLiftN = res.rearLift
  res.dragThrustN = res.dragThrust
  res.frontLatN = res.frontLatForce
  res.rearLatN = res.rearLatForce
  res.floorStalled = (st.stallHyst >= 0.40 or res.floorStallFrac >= 0.45)
  res.frontRH = res.rhFrontMm * 0.001
  res.rearRH = res.rhRearMm * 0.001
  res.rakeMm = res.rhRearMm - res.rhFrontMm
  res.frontRHVelMs = rhVelF
  res.rearRHVelMs = rhVelR
  res.rollAsymLiftN = (dfRemF + dfRemR) * rollFrac * 0.5
  res.kerbImpulseLossN = (dfRemF + dfRemR) * kerbFrac * 0.5
  res.geFrontLiftN = geBonusF + dfRemF * clamp(floorFracF + (kerbFrac + rollFrac) * 0.5, 0.0, 0.25)
  res.geRearLiftN = geBonusR + dfRemR * clamp(floorFracR + (kerbFrac + rollFrac) * 0.5, 0.0, 0.25)
  res.geDragThrustN = 0.0
  res.yawFrontLiftN = dfRemF * yawFracF
  res.yawRearLiftN = dfRemR * yawFracR
  res.yawDragN = yawDragAdd
  res.crosswindFrontLatN = frontLat
  res.crosswindRearLatN = rearLat
  res.crosswindForceN = frontLat + rearLat
  res.drsLagRearLiftN = dfRemR * drsLagFracR
  res.drsLagDragThrustN = 0.0
  res.brakeFrontLiftN = dfRemF * frontFlapFrac
  res.frontFlapStallN = dfRemF * frontFlapFrac
  res.beamWingStallN = dfRemR * drsLagFracR
  res.tireSquirtLossN = dfRemR * squirtFracR
  res.squirtLossN = dfRemR * squirtFracR

  return res
end

function M.solve(dt, car, metrics, wakeRes, settings)
  return M.solveForCar(0, 0, dt, car, metrics, wakeRes, settings)
end

function M.getLastResult(slotIdx)
  local sIdx = clamp(slotIdx or 0, 0, M.MAX_SOLVE_SLOTS - 1)
  return slotResults[sIdx]
end

return M
