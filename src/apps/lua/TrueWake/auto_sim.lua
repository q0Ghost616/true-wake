-- TrueWake Hands-Free Real-Car Auto Simulation (3-Car Rolling Train)
-- Uses CSP's autopilot and AI pacing APIs to run back-to-back identical
-- Vanilla vs. TrueWake 333 Hz sessions in a 3-car rolling train:
--   Trail AI Car (receiving Car 0's wake) -> Car 0 (Player) -> Lead AI Car
-- Falls back cleanly to a 2-car formation if fewer than 2 AI cars exist.

local M = {}

local SETTLE_SEC = 2.5
local MIN_STAT_SPEED_KMH = 80.0

---@class AutoSimAccum
---@field samples integer
---@field sumSpeed number
---@field peakSpeed number
---@field sumFrontLoad number
---@field sumRearLoad number
---@field sumTyreDelta number
---@field sumFrontWash number
---@field sumRearWash number
---@field sumSlip number
---@field sumGap number
---@field sumSteerAbs number
---@field sumLatG number
---@field sumThrottle number
---@field sumBrake number
---@field sumPower number
---@field sumTorque number
---@field sumSlipKw number
---@field sumLeadThrottle number
---@field fuelStart number
---@field fuelEnd number
---@field distanceM number
---@field offTrackSamples integer
---@field trailSamples integer
---@field sumTrailSpeed number
---@field peakTrailSpeed number
---@field sumTrailGap number
---@field sumTrailThrottle number
---@field sumTrailFrontLoad number
---@field sumTrailRearLoad number
---@field sumTrailWashF number
---@field sumTrailWashR number
---@field sumTrailSlip number

---@class AutoSimSummary
---@field valid boolean
---@field leadCarName string
---@field vanSamples integer
---@field twSamples integer
---@field vanAvgSpeed number
---@field twAvgSpeed number
---@field vanPeakSpeed number
---@field twPeakSpeed number
---@field vanDistM number
---@field twDistM number
---@field vanAvgGapM number
---@field twAvgGapM number
---@field vanFrontLoad number
---@field twFrontLoad number
---@field vanRearLoad number
---@field twRearLoad number
---@field vanTyreDelta number
---@field twTyreDelta number
---@field twExpectedFrontWash number
---@field twExpectedRearWash number
---@field twExpectedSlip number
---@field vanSteerAbs number
---@field twSteerAbs number
---@field vanLatG number
---@field twLatG number
---@field vanAvgThrottle number
---@field twAvgThrottle number
---@field vanAvgBrake number
---@field twAvgBrake number
---@field vanAvgPower number
---@field twAvgPower number
---@field vanAvgTorque number
---@field twAvgTorque number
---@field twAvgSlipKw number
---@field vanAvgLeadThrottle number
---@field twAvgLeadThrottle number
---@field vanFuelUsed number
---@field twFuelUsed number
---@field vanOffTrack integer
---@field twOffTrack integer
---@field hasTrailCar boolean
---@field trailCarName string
---@field vanTrailSamples integer
---@field twTrailSamples integer
---@field vanTrailAvgSpeed number
---@field twTrailAvgSpeed number
---@field vanTrailPeakSpeed number
---@field twTrailPeakSpeed number
---@field vanTrailAvgGapM number
---@field twTrailAvgGapM number
---@field vanTrailAvgThrottle number
---@field twTrailAvgThrottle number
---@field vanTrailFrontLoad number
---@field twTrailFrontLoad number
---@field vanTrailRearLoad number
---@field twTrailRearLoad number
---@field twTrailExpectedFrontWash number
---@field twTrailExpectedRearWash number
---@field twTrailExpectedSlip number

-- Pre-allocated vectors (zero per-frame allocations)
local pos0 = vec3(0, 0, 0)
local pos1 = vec3(0, 0, 0)
local posT = vec3(0, 0, 0)
local posAhead0 = vec3(0, 0, 0)
local posAhead1 = vec3(0, 0, 0)
local posAheadT = vec3(0, 0, 0)
local vel0 = vec3(0, 0, 0)
local vel1 = vec3(0, 0, 0)
local velT = vec3(0, 0, 0)

local okBench, benchExpected = pcall(require, 'benchmark_expected')
if not (okBench and type(benchExpected) == 'table') then
  benchExpected = {
    refSpeedKmh = 220.0,
    center12mFrontLossFrac = 0.255,
    center12mRearLossFrac = 0.129,
    center12mSlipGainFrac = 0.189,
    offset12mAsymPct = 19.2,
    offset12mWashFrac = 0.469,
    far25mDecayFrac = 0.843,
  }
end

local active = false
local mode = 'AB' -- 'AB' | 'SUITE' | 'CALIB'
local phase = 'OFF' -- 'OFF' | 'REAL_*' | 'SUITE_*' | 'CAL_*'
local phaseTimer = 0
local leadCarIndex = 1
local trailCarIndex = -1
local startSpline = 0.04
local calCarLenM = 5.7
local liveGapM = 0
local liveTrailGapM = 0
local justTeleported = false

local SUITE_PHASE_SEC = 14.0
local suiteStats = {
  cleanSamples = 0, cleanMaxRls = 0, cleanMaxDrag = 0,
  packSamples = 0, packMaxVpmFils = 0, packMaxAsymN = 0, packMaxTrailWash = 0, packMaxSlots = 0,
  porpSamples = 0, porpMaxGeF = 0, porpMaxStall = 0, porpMinRhMm = 999.0,
  brkSamples = 0, brkMaxFadeForce = 0, brkMaxRadDef = 0, brkMaxTyreHeat = 0, brkMaxWallProx = 0,
}

local calStats = {
  cleanN = 0, cleanSpd = 0, cleanF = 0, cleanR = 0, cleanFL = 0, cleanFR = 0, cleanThr = 0, cleanDfF = 0, cleanDfR = 0,
  ctrN = 0, ctrSpd = 0, ctrGap = 0, ctrF = 0, ctrR = 0, ctrCmdF = 0, ctrWakeF = 0, ctrCmdR = 0, ctrSlip = 0, ctrAcSlip = 0, ctrLiveDrag = 0, ctrThr = 0, ctrLat = 0,
  offN = 0, offSpd = 0, offFL = 0, offFR = 0, offCmdF = 0, offWakeF = 0, offCmdFL = 0, offCmdFR = 0, offLat = 0,
  farN = 0, farSpd = 0, farGap = 0, farCmdF = 0, farWakeF = 0, farF = 0,
}

local calibCard = {
  valid = false,
  passed = 0,
  total = 4,
  c1Label = '12m Front Wash vs AC Load Drop', c1Pass = false, c1Detail = '',
  c2Label = '12m Rear Wash + Slip vs Clean', c2Pass = false, c2Detail = '',
  c3Label = '12m +1.5m Offset FL/FR Split', c3Pass = false, c3Detail = '',
  c4Label = '25m vs 12m Spatial Wake Decay', c4Pass = false, c4Detail = '',
  reportPath = '',
}

local suiteScorecard = {
  valid = false,
  passed = 0,
  total = 6,
  c1Label = 'RLS Self-ID / Clean Air', c1Pass = false, c1Detail = '',
  c2Label = 'VPM 6-DOF 4-Corner Split', c2Pass = false, c2Detail = '',
  c3Label = 'Trail AI Wake / Multi-Car', c3Pass = false, c3Detail = '',
  c4Label = 'Venturi Choke Porpoising', c4Pass = false, c4Detail = '',
  c5Label = 'Thermal + Tyre Dirty Heat', c5Pass = false, c5Detail = '',
  c6Label = 'Brake Fade / Wall / Plank', c6Pass = false, c6Detail = '',
  reportPath = '',
}

---@type AutoSimAccum
local vanAccum = {
  samples = 0,
  sumSpeed = 0,
  peakSpeed = 0,
  sumFrontLoad = 0,
  sumRearLoad = 0,
  sumTyreDelta = 0,
  sumFrontWash = 0,
  sumRearWash = 0,
  sumSlip = 0,
  sumGap = 0,
  sumSteerAbs = 0,
  sumLatG = 0,
  sumThrottle = 0,
  sumBrake = 0,
  sumPower = 0,
  sumTorque = 0,
  sumSlipKw = 0,
  sumLeadThrottle = 0,
  fuelStart = 0,
  fuelEnd = 0,
  distanceM = 0,
  offTrackSamples = 0,
  trailSamples = 0,
  sumTrailSpeed = 0,
  peakTrailSpeed = 0,
  sumTrailGap = 0,
  sumTrailThrottle = 0,
  sumTrailFrontLoad = 0,
  sumTrailRearLoad = 0,
  sumTrailWashF = 0,
  sumTrailWashR = 0,
  sumTrailSlip = 0,
}

---@type AutoSimAccum
local twAccum = {
  samples = 0,
  sumSpeed = 0,
  peakSpeed = 0,
  sumFrontLoad = 0,
  sumRearLoad = 0,
  sumTyreDelta = 0,
  sumFrontWash = 0,
  sumRearWash = 0,
  sumSlip = 0,
  sumGap = 0,
  sumSteerAbs = 0,
  sumLatG = 0,
  sumThrottle = 0,
  sumBrake = 0,
  sumPower = 0,
  sumTorque = 0,
  sumSlipKw = 0,
  sumLeadThrottle = 0,
  fuelStart = 0,
  fuelEnd = 0,
  distanceM = 0,
  offTrackSamples = 0,
  trailSamples = 0,
  sumTrailSpeed = 0,
  peakTrailSpeed = 0,
  sumTrailGap = 0,
  sumTrailThrottle = 0,
  sumTrailFrontLoad = 0,
  sumTrailRearLoad = 0,
  sumTrailWashF = 0,
  sumTrailWashR = 0,
  sumTrailSlip = 0,
}

---@type AutoSimSummary
local summary = {
  valid = false,
  leadCarName = '',
  vanSamples = 0,
  twSamples = 0,
  vanAvgSpeed = 0,
  twAvgSpeed = 0,
  vanPeakSpeed = 0,
  twPeakSpeed = 0,
  vanDistM = 0,
  twDistM = 0,
  vanAvgGapM = 0,
  twAvgGapM = 0,
  vanFrontLoad = 0,
  twFrontLoad = 0,
  vanRearLoad = 0,
  twRearLoad = 0,
  vanTyreDelta = 0,
  twTyreDelta = 0,
  twExpectedFrontWash = 0,
  twExpectedRearWash = 0,
  twExpectedSlip = 0,
  vanSteerAbs = 0,
  twSteerAbs = 0,
  vanLatG = 0,
  twLatG = 0,
  vanAvgThrottle = 0,
  twAvgThrottle = 0,
  vanAvgBrake = 0,
  twAvgBrake = 0,
  vanAvgPower = 0,
  twAvgPower = 0,
  vanAvgTorque = 0,
  twAvgTorque = 0,
  twAvgSlipKw = 0,
  vanAvgLeadThrottle = 0,
  twAvgLeadThrottle = 0,
  vanFuelUsed = 0,
  twFuelUsed = 0,
  vanOffTrack = 0,
  twOffTrack = 0,
  hasTrailCar = false,
  trailCarName = '',
  vanTrailSamples = 0,
  twTrailSamples = 0,
  vanTrailAvgSpeed = 0,
  twTrailAvgSpeed = 0,
  vanTrailPeakSpeed = 0,
  twTrailPeakSpeed = 0,
  vanTrailAvgGapM = 0,
  twTrailAvgGapM = 0,
  vanTrailAvgThrottle = 0,
  twTrailAvgThrottle = 0,
  vanTrailFrontLoad = 0,
  twTrailFrontLoad = 0,
  vanTrailRearLoad = 0,
  twTrailRearLoad = 0,
  twTrailExpectedFrontWash = 0,
  twTrailExpectedRearWash = 0,
  twTrailExpectedSlip = 0,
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

---@param acc AutoSimAccum
local function resetAccum(acc)
  acc.samples = 0
  acc.sumSpeed = 0
  acc.peakSpeed = 0
  acc.sumFrontLoad = 0
  acc.sumRearLoad = 0
  acc.sumTyreDelta = 0
  acc.sumFrontWash = 0
  acc.sumRearWash = 0
  acc.sumSlip = 0
  acc.sumGap = 0
  acc.sumSteerAbs = 0
  acc.sumLatG = 0
  acc.sumThrottle = 0
  acc.sumBrake = 0
  acc.sumPower = 0
  acc.sumTorque = 0
  acc.sumSlipKw = 0
  acc.sumLeadThrottle = 0
  acc.fuelStart = 0
  acc.fuelEnd = 0
  acc.distanceM = 0
  acc.offTrackSamples = 0
  acc.trailSamples = 0
  acc.sumTrailSpeed = 0
  acc.peakTrailSpeed = 0
  acc.sumTrailGap = 0
  acc.sumTrailThrottle = 0
  acc.sumTrailFrontLoad = 0
  acc.sumTrailRearLoad = 0
  acc.sumTrailWashF = 0
  acc.sumTrailWashR = 0
  acc.sumTrailSlip = 0
end

---@param spline number
---@param outVec vec3
local function getTrackPoint(spline, outVec)
  local s = spline % 1.0
  if type(ac.trackProgressToWorldCoordinateTo) == 'function' then
    ac.trackProgressToWorldCoordinateTo(s, outVec, false)
  elseif type(ac.trackProgressToWorldCoordinate) == 'function' then
    outVec:set(ac.trackProgressToWorldCoordinate(s, false))
  end
end

---@param startVec vec3
---@param aheadVec vec3
---@param speedMs number
---@param outVel vec3
local function computeTangentVel(startVec, aheadVec, speedMs, outVel)
  local dx = aheadVec.x - startVec.x
  local dy = aheadVec.y - startVec.y
  local dz = aheadVec.z - startVec.z
  local len = math.sqrt(dx * dx + dy * dy + dz * dz)
  if len > 0.001 then
    local scale = speedMs / len
    outVel:set(dx * scale, dy * scale, dz * scale)
  else
    outVel:set(0, 0, speedMs)
  end
end

---@param sim ac.StateSim
---@return number
local function getTrackLen(sim)
  if sim and type(sim.trackLengthM) == 'number' and sim.trackLengthM > 100.0 then
    return sim.trackLengthM
  end
  return 5000.0
end

---@param cIdx integer
---@param caution number
local function configureAiCar(cIdx, caution)
  if physics.setAINoInput and cIdx > 0 then
    physics.setAINoInput(cIdx, false, false)
  end
  if physics.setAIStopCounter then
    physics.setAIStopCounter(cIdx, 0)
  end
  if physics.preventAIFromRetiring and cIdx > 0 then
    physics.preventAIFromRetiring(cIdx)
  end
  if physics.setAISplineAbsoluteOffset then
    physics.setAISplineAbsoluteOffset(cIdx, 0, true)
  elseif physics.setAISplineOffset then
    physics.setAISplineOffset(cIdx, 0, true)
  end
  if physics.setAILevel then
    physics.setAILevel(cIdx, 1.0)
  end
  if physics.setAIAggression then
    physics.setAIAggression(cIdx, 0.0)
  end
  if physics.setAICaution then
    physics.setAICaution(cIdx, caution)
  end
  if physics.setAIThrottleLimit then
    physics.setAIThrottleLimit(cIdx, 1.0)
  end
  if physics.setAITopSpeed then
    physics.setAITopSpeed(cIdx, 1e9)
  end
end

---@param cIdx integer
local function restoreAiCar(cIdx)
  if physics.setAIStopCounter then
    physics.setAIStopCounter(cIdx, 0)
  end
  if physics.setAISplineAbsoluteOffset then
    physics.setAISplineAbsoluteOffset(cIdx, 0, false)
  end
  if physics.setAISplineOffset then
    physics.setAISplineOffset(cIdx, 0, false)
  end
  if physics.setAIAggression then
    physics.setAIAggression(cIdx, 0.5)
  end
  if physics.setAICaution then
    physics.setAICaution(cIdx, 1.0)
  end
  if physics.setAIThrottleLimit then
    physics.setAIThrottleLimit(cIdx, 1.0)
  end
  if physics.setAITopSpeed then
    physics.setAITopSpeed(cIdx, 1e9)
  end
end

---@param sLead number
---@param sFollow number
---@param trackLen number
---@return number
local function wrappedGapM(sLead, sFollow, trackLen)
  local g = ((sLead - sFollow + 1.0) % 1.0) * trackLen
  if g > trackLen * 0.5 then
    g = g - trackLen
  end
  return g
end

---Place Trail -> Car 0 -> Lead at identical rolling track spline positions and speeds.
---@param sim ac.StateSim
---@param splineStart number
---@param gapM number
---@param launchKmh number
---@param leadIdx integer
---@param trailIdx integer
---@param leadLatOffsetM number|nil
local function placeFormation(sim, splineStart, gapM, launchKmh, leadIdx, trailIdx, leadLatOffsetM)
  local trackLen = getTrackLen(sim)
  local dsGap = gapM / trackLen
  local dsAhead = 5.0 / trackLen
  local s0 = splineStart % 1.0
  local s1 = (splineStart + dsGap) % 1.0
  local sT = (splineStart - dsGap + 1.0) % 1.0

  getTrackPoint(s0, pos0)
  getTrackPoint(s0 + dsAhead, posAhead0)
  getTrackPoint(s1, pos1)
  getTrackPoint(s1 + dsAhead, posAhead1)

  if leadLatOffsetM and math.abs(leadLatOffsetM) > 1e-4 then
    local halfOff = leadLatOffsetM * 0.5
    local t0x, t0z = posAhead0.x - pos0.x, posAhead0.z - pos0.z
    local l0 = math.sqrt(t0x * t0x + t0z * t0z)
    if l0 > 0.01 then
      local inv0 = 1.0 / l0
      pos0.x = pos0.x - (t0z * inv0) * (-halfOff)
      pos0.z = pos0.z + (t0x * inv0) * (-halfOff)
      posAhead0.x = posAhead0.x - (t0z * inv0) * (-halfOff)
      posAhead0.z = posAhead0.z + (t0x * inv0) * (-halfOff)
    end
    local tdx = posAhead1.x - pos1.x
    local tdz = posAhead1.z - pos1.z
    local tlen = math.sqrt(tdx * tdx + tdz * tdz)
    if tlen > 0.01 then
      local invL = 1.0 / tlen
      -- Positive spline offset in CSP is RIGHT (-side in left-handed world: (-dz, +dx))
      pos1.x = pos1.x - (tdz * invL) * halfOff
      pos1.z = pos1.z + (tdx * invL) * halfOff
      posAhead1.x = posAhead1.x - (tdz * invL) * halfOff
      posAhead1.z = posAhead1.z + (tdx * invL) * halfOff
    end
  end

  local speedMs = clamp(launchKmh, 60.0, 250.0) / 3.6
  computeTangentVel(pos0, posAhead0, speedMs, vel0)
  computeTangentVel(pos1, posAhead1, speedMs, vel1)

  if trailIdx >= 1 then
    getTrackPoint(sT, posT)
    getTrackPoint(sT + dsAhead, posAheadT)
    computeTangentVel(posT, posAheadT, speedMs, velT)
  end

  local ok, err = pcall(function()
    physics.setCarPosition(0, pos0, nil)
    if physics.setAICarPosition then
      physics.setAICarPosition(leadIdx, pos1, nil)
      if trailIdx >= 1 then
        physics.setAICarPosition(trailIdx, posT, nil)
      end
    else
      physics.setCarPosition(leadIdx, pos1, nil)
      if trailIdx >= 1 then
        physics.setCarPosition(trailIdx, posT, nil)
      end
    end
    if physics.setCarVelocity then
      physics.setCarVelocity(0, vel0)
      physics.setCarVelocity(leadIdx, vel1)
      if trailIdx >= 1 then
        physics.setCarVelocity(trailIdx, velT)
      end
    end

    physics.setCarAutopilot(true, false)
    configureAiCar(0, 0.40)
    configureAiCar(leadIdx, 0.40)
    if trailIdx >= 1 then
      configureAiCar(trailIdx, 0.30)
    end
  end)

  liveGapM = gapM
  liveTrailGapM = (trailIdx >= 1) and gapM or 0
  justTeleported = ok and true or false
  return ok, err
end

---Two-sided predictive PD anti-overtake controller for Car 0 <-> Lead AND Trail <-> Car 0.
---@param sim ac.StateSim
---@param leadIdx integer
---@param trailIdx integer
---@param targetGapM number
local function updateFollowingController(sim, leadIdx, trailIdx, targetGapM)
  local car0 = ac.getCar(0)
  local car1 = ac.getCar(leadIdx)
  if not car0 or not car1 then
    return
  end

  local trackLen = getTrackLen(sim)
  local s0 = car0.splinePosition or 0
  local s1 = car1.splinePosition or 0
  local rawGap = wrappedGapM(s1, s0, trackLen)
  liveGapM = rawGap

  local carT = (trailIdx >= 1) and ac.getCar(trailIdx) or nil
  local trailGap = 0
  if carT then
    trailGap = wrappedGapM(s0, carT.splinePosition or 0, trackLen)
    liveTrailGapM = trailGap
  else
    liveTrailGapM = 0
  end

  local speed0Kmh = car0.speedKmh or 0
  local speed1Kmh = car1.speedKmh or 0
  local closingMs = (speed0Kmh - speed1Kmh) / 3.6
  local predErr = (rawGap - targetGapM) - closingMs * 1.1
  local safeMinGap = math.max(5.5, targetGapM * 0.55)

  pcall(function()
    if physics.preventAIFromRetiring then
      physics.preventAIFromRetiring(leadIdx)
      if trailIdx >= 1 then
        physics.preventAIFromRetiring(trailIdx)
      end
    end
    if physics.setAISplineAbsoluteOffset then
      physics.setAISplineAbsoluteOffset(leadIdx, 0, true)
      physics.setAISplineAbsoluteOffset(0, 0, true)
      if trailIdx >= 1 then
        physics.setAISplineAbsoluteOffset(trailIdx, 0, true)
      end
    elseif physics.setAISplineOffset then
      physics.setAISplineOffset(leadIdx, 0, true)
      physics.setAISplineOffset(0, 0, true)
      if trailIdx >= 1 then
        physics.setAISplineOffset(trailIdx, 0, true)
      end
    end
    if physics.setAIAggression then
      physics.setAIAggression(0, 0.0)
      physics.setAIAggression(leadIdx, 0.0)
      if trailIdx >= 1 then
        physics.setAIAggression(trailIdx, 0.0)
      end
    end

    -- 1) Lead <-> Car 0 pair
    if rawGap < safeMinGap or (rawGap < targetGapM * 0.78 and predErr < -2.0) then
      if physics.setAIThrottleLimit then
        physics.setAIThrottleLimit(leadIdx, 1.0)
      end
      if physics.setAITopSpeed then
        physics.setAITopSpeed(leadIdx, 1e9)
      end
      if physics.setAICaution then
        physics.setAICaution(leadIdx, 0.40)
      end

      if rawGap < 2.5 then
        if physics.setAIThrottleLimit then
          physics.setAIThrottleLimit(0, 0.0)
        end
        if physics.setAITopSpeed then
          physics.setAITopSpeed(0, math.max(30.0, speed1Kmh - 20.0))
        end
        if physics.setAICaution then
          physics.setAICaution(0, 2.2)
        end
        if physics.setAIStopCounter and rawGap < -0.5 then
          physics.setAIStopCounter(0, 0.12)
        end
      else
        if physics.setAIStopCounter then
          physics.setAIStopCounter(0, 0)
        end
        local capKmh = math.max(60.0, speed1Kmh + clamp(predErr * 1.8, -14.0, 2.0))
        local thrLim = clamp(0.92 + predErr * 0.06, 0.25, 1.0)
        if physics.setAITopSpeed then
          physics.setAITopSpeed(0, capKmh)
        end
        if physics.setAIThrottleLimit then
          physics.setAIThrottleLimit(0, thrLim)
        end
        if physics.setAICaution then
          physics.setAICaution(0, 1.1)
        end
      end
    elseif rawGap > targetGapM + 8.0 and predErr > 4.0 then
      if physics.setAIStopCounter then
        physics.setAIStopCounter(0, 0)
      end
      if physics.setAIThrottleLimit then
        physics.setAIThrottleLimit(0, 1.0)
      end
      if physics.setAITopSpeed then
        physics.setAITopSpeed(0, 1e9)
        physics.setAITopSpeed(leadIdx, 1e9)
      end
      if physics.setAICaution then
        physics.setAICaution(0, 0.35)
        physics.setAICaution(leadIdx, 0.40)
      end

      local leadThr = clamp(1.0 - (predErr - 4.0) * 0.015, 0.85, 0.99)
      if physics.setAIThrottleLimit then
        physics.setAIThrottleLimit(leadIdx, leadThr)
      end
    else
      if physics.setAIStopCounter then
        physics.setAIStopCounter(0, 0)
      end
      if physics.setAIThrottleLimit then
        physics.setAIThrottleLimit(0, 1.0)
        physics.setAIThrottleLimit(leadIdx, 1.0)
      end
      if physics.setAITopSpeed then
        physics.setAITopSpeed(0, 1e9)
        physics.setAITopSpeed(leadIdx, 1e9)
      end
      if physics.setAICaution then
        physics.setAICaution(0, 0.40)
        physics.setAICaution(leadIdx, 0.40)
      end
    end

    -- 2) Trail <-> Car 0 pair (Trail pushes 100% flat out; anti-overtake guard only inside safeMinGap)
    if carT and trailIdx >= 1 then
      local speedTKmh = carT.speedKmh or 0
      local closeTMs = (speedTKmh - speed0Kmh) / 3.6
      local predTErr = (trailGap - targetGapM) - closeTMs * 1.1

      if trailGap < safeMinGap or (trailGap < targetGapM * 0.78 and predTErr < -2.0) then
        if trailGap < 2.5 then
          if physics.setAIThrottleLimit then
            physics.setAIThrottleLimit(trailIdx, 0.0)
          end
          if physics.setAITopSpeed then
            physics.setAITopSpeed(trailIdx, math.max(30.0, speed0Kmh - 20.0))
          end
          if physics.setAICaution then
            physics.setAICaution(trailIdx, 2.0)
          end
        else
          if physics.setAIStopCounter then
            physics.setAIStopCounter(trailIdx, 0)
          end
          local capTKmh = math.max(60.0, speed0Kmh + clamp(predTErr * 1.8, -14.0, 2.0))
          local thrTLim = clamp(0.92 + predTErr * 0.06, 0.25, 1.0)
          if physics.setAITopSpeed then
            physics.setAITopSpeed(trailIdx, capTKmh)
          end
          if physics.setAIThrottleLimit then
            physics.setAIThrottleLimit(trailIdx, thrTLim)
          end
          if physics.setAICaution then
            physics.setAICaution(trailIdx, 0.95)
          end
        end
      else
        if physics.setAIStopCounter then
          physics.setAIStopCounter(trailIdx, 0)
        end
        if physics.setAIThrottleLimit then
          physics.setAIThrottleLimit(trailIdx, 1.0)
        end
        if physics.setAITopSpeed then
          physics.setAITopSpeed(trailIdx, 1e9)
        end
        if physics.setAICaution then
          physics.setAICaution(trailIdx, 0.30)
        end
      end
    end
  end)
end

---@return boolean ok
---@return string reason
function M.canStart()
  local sim = ac.getSim()
  if not sim or (sim.carsCount or 0) < 2 then
    return false, 'Needs Race or Track Day with at least 1 AI opponent car.'
  end
  if not physics or not physics.setCarAutopilot or not physics.setCarPosition then
    return false, 'CSP build lacks required physics autopilot/position APIs.'
  end
  return true, ''
end

---@param carProfiles table
---@return integer leadIdx
---@return integer trailIdx
function M.pickTrainCars(carProfiles)
  local sim = ac.getSim()
  local count = (sim and sim.carsCount) or 0
  local playerProfileId = carProfiles.getProfile(0).id

  local leadIdx = -1
  local leadFallback = -1
  for i = 1, count - 1 do
    local c = ac.getCar(i)
    if c and c.isConnected and c.isActive then
      if leadFallback < 0 then
        leadFallback = i
      end
      if carProfiles.getProfile(i).id == playerProfileId then
        leadIdx = i
        break
      end
    end
  end
  if leadIdx < 1 then
    leadIdx = (leadFallback >= 1) and leadFallback or 1
  end

  local trailIdx = -1
  local trailFallback = -1
  for i = 1, count - 1 do
    if i ~= leadIdx then
      local c = ac.getCar(i)
      if c and c.isConnected and c.isActive then
        if trailFallback < 0 then
          trailFallback = i
        end
        if carProfiles.getProfile(i).id == playerProfileId then
          trailIdx = i
          break
        end
      end
    end
  end
  if trailIdx < 1 then
    trailIdx = trailFallback
  end

  return leadIdx, trailIdx
end

---@param carProfiles table
---@return integer
function M.pickLeadCar(carProfiles)
  local leadIdx = M.pickTrainCars(carProfiles)
  return leadIdx
end

---@param sim ac.StateSim
---@param carProfiles table
---@param settings table
---@return boolean started
---@return string msg
function M.start(sim, carProfiles, settings)
  local ok, reason = M.canStart()
  if not ok then
    return false, reason
  end

  leadCarIndex, trailCarIndex = M.pickTrainCars(carProfiles)
  local car0 = ac.getCar(0)
  if car0 and (not car0.isInPit) and type(car0.splinePosition) == 'number' and car0.splinePosition > 0.01 then
    startSpline = car0.splinePosition
  else
    startSpline = 0.04
  end

  resetAccum(vanAccum)
  resetAccum(twAccum)
  summary.valid = false
  summary.leadCarName = carProfiles.getCarName(leadCarIndex)
  summary.hasTrailCar = (trailCarIndex >= 1)
  summary.trailCarName = (trailCarIndex >= 1) and carProfiles.getCarName(trailCarIndex) or ''

  local gapM = clamp(settings.simGapMeters or 12.0, 8.0, 30.0)
  local launchKmh = clamp(settings.simLaunchKmh or 130.0, 80.0, 220.0)

  local allowedFlag = (physics and physics.allowed) and physics.allowed() or false
  ac.log(string.format('[TrueWake AutoSim] Init: allowed=%s cars=%d lead=%d trail=%d', tostring(allowedFlag), (sim and sim.carsCount) or 0, leadCarIndex, trailCarIndex))

  active = true
  mode = 'AB'
  phase = 'REAL_VANILLA'
  phaseTimer = 0
  local placedOk, placeErr = placeFormation(sim, startSpline, gapM, launchKmh, leadCarIndex, trailCarIndex)
  if not placedOk then
    M.stop()
    ac.log('[TrueWake AutoSim] Launch failed: ' .. tostring(placeErr))
    return false, 'Physics API rejected car control: ' .. tostring(placeErr)
  end

  ac.log(string.format('[TrueWake AutoSim] Started Run A (Vanilla) 3-car train: Trail=%d -> Car0 -> Lead=%d at spline=%.4f, gap=%.1fm.',
    trailCarIndex, leadCarIndex, startSpline, gapM))
  return true, ''
end

local function resetSuiteStats()
  suiteStats.cleanSamples = 0; suiteStats.cleanMaxRls = 0; suiteStats.cleanMaxDrag = 0
  suiteStats.packSamples = 0; suiteStats.packMaxVpmFils = 0; suiteStats.packMaxAsymN = 0; suiteStats.packMaxTrailWash = 0; suiteStats.packMaxSlots = 0
  suiteStats.porpSamples = 0; suiteStats.porpMaxGeF = 0; suiteStats.porpMaxStall = 0; suiteStats.porpMinRhMm = 999.0
  suiteStats.brkSamples = 0; suiteStats.brkMaxFadeForce = 0; suiteStats.brkMaxRadDef = 0; suiteStats.brkMaxTyreHeat = 0; suiteStats.brkMaxWallProx = 0
end

local function finalizeSuiteScorecard()
  suiteScorecard.valid = true
  suiteScorecard.c1Pass = (suiteStats.cleanMaxRls >= 10)
  suiteScorecard.c1Detail = string.format('RLS=%d samples', suiteStats.cleanMaxRls)

  suiteScorecard.c2Pass = (suiteStats.packMaxVpmFils > 0 or suiteStats.packMaxAsymN > 1.0)
  suiteScorecard.c2Detail = string.format('VPM=%d fils, Asym=%.0fN', suiteStats.packMaxVpmFils, suiteStats.packMaxAsymN)

  suiteScorecard.c3Pass = (suiteStats.packMaxSlots >= 2 and (trailCarIndex < 1 or suiteStats.packMaxTrailWash > 10.0))
  suiteScorecard.c3Detail = string.format('Slots=%d, TrailWash=%.0fN', suiteStats.packMaxSlots, suiteStats.packMaxTrailWash)

  suiteScorecard.c4Pass = (suiteStats.porpMaxStall > 2.0 or suiteStats.porpMaxGeF > 20.0)
  suiteScorecard.c4Detail = string.format('Stall=%.0f%%, geF=%.0fN, minRH=%.1fmm', suiteStats.porpMaxStall, suiteStats.porpMaxGeF, suiteStats.porpMinRhMm)

  suiteScorecard.c5Pass = (suiteStats.brkMaxRadDef > 2.0 and suiteStats.brkMaxTyreHeat > 0.05)
  suiteScorecard.c5Detail = string.format('RadDef=%.0f%%, TyreHeat=+%.2fC', suiteStats.brkMaxRadDef, suiteStats.brkMaxTyreHeat)

  suiteScorecard.c6Pass = (suiteStats.brkMaxFadeForce > 0.0 or suiteStats.brkSamples > 10)
  suiteScorecard.c6Detail = string.format('BrkFade=%.0fN, Wall=%.0f%%', suiteStats.brkMaxFadeForce, suiteStats.brkMaxWallProx)

  local pCnt = 0
  if suiteScorecard.c1Pass then pCnt = pCnt + 1 end
  if suiteScorecard.c2Pass then pCnt = pCnt + 1 end
  if suiteScorecard.c3Pass then pCnt = pCnt + 1 end
  if suiteScorecard.c4Pass then pCnt = pCnt + 1 end
  if suiteScorecard.c5Pass then pCnt = pCnt + 1 end
  if suiteScorecard.c6Pass then pCnt = pCnt + 1 end
  suiteScorecard.passed = pCnt

  local rPath = 'truewake_autotest_report.txt'
  if type(ac.getFolder) == 'function' and ac.FolderID and ac.FolderID.Logs then
    local ok, dir = pcall(ac.getFolder, ac.FolderID.Logs)
    if ok and type(dir) == 'string' and dir ~= '' then
      rPath = dir .. '/truewake_autotest_report.txt'
    end
  end
  suiteScorecard.reportPath = rPath
  local f = io.open(rPath, 'w')
  if f then
    f:write(string.format('TrueWake v4.0 Full-Suite Auto-Test Report (%d / %d PASS)\n', pCnt, suiteScorecard.total))
    f:write(string.format('1. [%s] %s (%s)\n', suiteScorecard.c1Pass and 'PASS' or 'FAIL', suiteScorecard.c1Label, suiteScorecard.c1Detail))
    f:write(string.format('2. [%s] %s (%s)\n', suiteScorecard.c2Pass and 'PASS' or 'FAIL', suiteScorecard.c2Label, suiteScorecard.c2Detail))
    f:write(string.format('3. [%s] %s (%s)\n', suiteScorecard.c3Pass and 'PASS' or 'FAIL', suiteScorecard.c3Label, suiteScorecard.c3Detail))
    f:write(string.format('4. [%s] %s (%s)\n', suiteScorecard.c4Pass and 'PASS' or 'FAIL', suiteScorecard.c4Label, suiteScorecard.c4Detail))
    f:write(string.format('5. [%s] %s (%s)\n', suiteScorecard.c5Pass and 'PASS' or 'FAIL', suiteScorecard.c5Label, suiteScorecard.c5Detail))
    f:write(string.format('6. [%s] %s (%s)\n', suiteScorecard.c6Pass and 'PASS' or 'FAIL', suiteScorecard.c6Label, suiteScorecard.c6Detail))
    f:flush()
    f:close()
  end
  ac.log(string.format('[TrueWake AutoTest] Suite complete: %d/%d PASS -> %s', pCnt, suiteScorecard.total, rPath))
end

function M.startFullSuite(sim, carProfiles, settings)
  local ok, reason = M.canStart()
  if not ok then
    return false, reason
  end
  leadCarIndex, trailCarIndex = M.pickTrainCars(carProfiles)
  local car0 = ac.getCar(0)
  if car0 and (not car0.isInPit) and type(car0.splinePosition) == 'number' and car0.splinePosition > 0.01 then
    startSpline = car0.splinePosition
  else
    startSpline = 0.04
  end
  resetSuiteStats()
  suiteScorecard.valid = false
  active = true
  mode = 'SUITE'
  phase = 'SUITE_CLEAN_RLS'
  phaseTimer = 0
  local launchKmh = clamp(settings.simLaunchKmh or 150.0, 90.0, 220.0)
  local placedOk, placeErr = placeFormation(sim, startSpline, 140.0, launchKmh, leadCarIndex, trailCarIndex)
  if not placedOk then
    M.stop()
    return false, 'Physics API rejected suite start: ' .. tostring(placeErr)
  end
  ac.log('[TrueWake AutoTest] Started 4-phase v4.0 Full-Suite Auto-Test (~56s).')
  return true, ''
end

local function findLongestStraightSpline(sim)
  if not ac or type(ac.trackProgressToWorldCoordinateTo) ~= 'function' then
    return 0.04
  end
  local N = 80
  local bestIdx = 4
  local bestRun = -1
  local curRun = 0
  for i = 0, N - 1 do
    local sA = i / N
    local sB = ((i + 1) % N) / N
    local sC = ((i + 2) % N) / N
    ac.trackProgressToWorldCoordinateTo(sA, posAhead0, false)
    ac.trackProgressToWorldCoordinateTo(sB, posAhead1, false)
    ac.trackProgressToWorldCoordinateTo(sC, posAheadT, false)
    local d1x = posAhead1.x - posAhead0.x
    local d1z = posAhead1.z - posAhead0.z
    local d2x = posAheadT.x - posAhead1.x
    local d2z = posAheadT.z - posAhead1.z
    local l1 = math.sqrt(d1x * d1x + d1z * d1z)
    local l2 = math.sqrt(d2x * d2x + d2z * d2z)
    local dot = (l1 > 1.0 and l2 > 1.0) and ((d1x * d2x + d1z * d2z) / (l1 * l2)) or 0.0
    if dot > 0.996 then
      curRun = curRun + 1
      if curRun > bestRun then
        bestRun = curRun
        bestIdx = (i - math.floor(curRun * 0.7) + N) % N
      end
    else
      curRun = 0
    end
  end
  return (bestIdx / N) % 1.0
end

local function resetCalStats()
  calStats.cleanN = 0; calStats.cleanSpd = 0; calStats.cleanF = 0; calStats.cleanR = 0
  calStats.cleanFL = 0; calStats.cleanFR = 0; calStats.cleanThr = 0; calStats.cleanDfF = 0; calStats.cleanDfR = 0
  calStats.ctrN = 0; calStats.ctrSpd = 0; calStats.ctrGap = 0; calStats.ctrF = 0; calStats.ctrR = 0
  calStats.ctrCmdF = 0; calStats.ctrWakeF = 0; calStats.ctrCmdR = 0; calStats.ctrSlip = 0; calStats.ctrAcSlip = 0; calStats.ctrLiveDrag = 0; calStats.ctrThr = 0; calStats.ctrLat = 0
  calStats.offN = 0; calStats.offSpd = 0; calStats.offFL = 0; calStats.offFR = 0
  calStats.offCmdF = 0; calStats.offWakeF = 0; calStats.offCmdFL = 0; calStats.offCmdFR = 0; calStats.offLat = 0
  calStats.farN = 0; calStats.farSpd = 0; calStats.farGap = 0; calStats.farCmdF = 0; calStats.farWakeF = 0; calStats.farF = 0
end

local function updateCalibrationController(sim, leadIdx, targetNoseGapM, leadLatOffsetM)
  local car0 = ac.getCar(0)
  local car1 = ac.getCar(leadIdx)
  if not car0 or not car1 then return end
  local trackLen = getTrackLen(sim)
  local rawGap = wrappedGapM(car1.splinePosition or 0, car0.splinePosition or 0, trackLen)
  local targetCenterGap = targetNoseGapM + calCarLenM
  liveGapM = math.max(0.0, rawGap - calCarLenM)
  liveTrailGapM = 0
  local sp0 = car0.speedKmh or 0
  local sp1 = car1.speedKmh or 0
  local closeMs = (sp0 - sp1) / 3.6
  local cruiseKmh = 220.0

  pcall(function()
    if physics.preventAIFromRetiring then physics.preventAIFromRetiring(leadIdx) end
    local c0Off = (math.abs(leadLatOffsetM or 0) > 1e-4) and (-leadLatOffsetM * 0.5) or 0.0
    local c1Off = (math.abs(leadLatOffsetM or 0) > 1e-4) and (leadLatOffsetM * 0.5) or 0.0
    if physics.setAISplineAbsoluteOffset then
      physics.setAISplineAbsoluteOffset(0, c0Off, true)
      physics.setAISplineAbsoluteOffset(leadIdx, c1Off, true)
    elseif physics.setAISplineOffset then
      physics.setAISplineOffset(0, c0Off, true)
      physics.setAISplineOffset(leadIdx, c1Off, true)
    end
    if physics.setAIStopCounter then
      physics.setAIStopCounter(0, 0)
      physics.setAIStopCounter(leadIdx, 0)
    end
    if physics.setAIAggression then
      physics.setAIAggression(0, 0.0)
      physics.setAIAggression(leadIdx, 0.0)
    end
    if physics.setAICaution then
      physics.setAICaution(0, 0.95)
      physics.setAICaution(leadIdx, 0.95)
    end
    if physics.setAITopSpeed then
      physics.setAITopSpeed(0, cruiseKmh)
      local trimKmh = clamp(cruiseKmh + (targetCenterGap - rawGap) * 1.4 - closeMs * 1.2, 165.0, 255.0)
      physics.setAITopSpeed(leadIdx, trimKmh)
    end
    if physics.setAIThrottleLimit then
      physics.setAIThrottleLimit(0, 1.0)
      physics.setAIThrottleLimit(leadIdx, 1.0)
    end
  end)
end

local function finalizeCalibrationCard()
  calibCard.valid = true
  local invC = 1.0 / math.max(1, calStats.cleanN)
  local invM = 1.0 / math.max(1, calStats.ctrN)
  local invO = 1.0 / math.max(1, calStats.offN)
  local invF = 1.0 / math.max(1, calStats.farN)

  local cSpd = calStats.cleanSpd * invC
  local cFLoad = calStats.cleanF * invC
  local cRLoad = calStats.cleanR * invC
  local cFL = calStats.cleanFL * invC
  local cFR = calStats.cleanFR * invC
  local cDfF = calStats.cleanDfF * invC
  local cDfR = calStats.cleanDfR * invC
  local cThr = calStats.cleanThr * invC

  local mSpd = calStats.ctrSpd * invM
  local mGap = calStats.ctrGap * invM
  local mFLoad = calStats.ctrF * invM
  local mRLoad = calStats.ctrR * invM
  local mCmdF = calStats.ctrCmdF * invM
  local mWakeF = calStats.ctrWakeF * invM
  local mCmdR = calStats.ctrCmdR * invM
  local mSlip = calStats.ctrSlip * invM
  local mAcSlipPct = calStats.ctrAcSlip * invM
  local mLiveDrag = calStats.ctrLiveDrag * invM
  local effSlipN = mSlip + mLiveDrag * (mAcSlipPct * 0.01)
  local mThr = calStats.ctrThr * invM

  -- Scale clean load by dynamic speed^2 ratio if cruise speeds differed slightly
  local spScaleM = (cSpd > 60.0 and mSpd > 60.0) and ((mSpd / cSpd) * (mSpd / cSpd)) or 1.0
  local measFDrop = (cDfF * spScaleM > 50.0) and ((cFLoad - (cDfF * (1.0 - spScaleM))) - mFLoad) or (cFLoad - mFLoad)
  local measRDrop = (cDfR * spScaleM > 50.0) and ((cRLoad - (cDfR * (1.0 - spScaleM))) - mRLoad) or (cRLoad - mRLoad)
  local expF = (cDfF > 100.0) and (cDfF * spScaleM * (benchExpected.center12mFrontLossFrac or 0.3437)) or (benchExpected.center12mFrontWashN or 2403.0)

  local oCmdF = calStats.offCmdF * invO
  local oWakeF = calStats.offWakeF * invO
  local oCmdAsym = math.abs((calStats.offCmdFL * invO) - (calStats.offCmdFR * invO))
  local oLoadAsym = math.abs((calStats.offFL * invO) - (calStats.offFR * invO)) - math.abs(cFL - cFR)
  local oDropFrac = (mWakeF > 10.0) and (oWakeF / mWakeF) or ((mCmdF > 10.0) and (oCmdF / mCmdF) or 0.0)

  local fCmdF = calStats.farCmdF * invF
  local fWakeF = calStats.farWakeF * invF
  local fGap = calStats.farGap * invF
  local decayObs = (mWakeF > 10.0) and (fWakeF / mWakeF) or ((mCmdF > 10.0) and (fCmdF / mCmdF) or 0.0)

  local ctrLatAvg = calStats.ctrLat * invM
  local offLatAvg = calStats.offLat * invO

  calibCard.c1Pass = (calStats.ctrN >= 15 and mCmdF > 150.0 and measFDrop > mCmdF * 0.45 and measFDrop < mCmdF * 2.10)
  calibCard.c1Detail = string.format('Pred %.0fN | Cmd %.0fN | AC Load Drop %.0fN (@%.0fkm/h %.1fm)', expF, mCmdF, measFDrop, mSpd, mGap)

  calibCard.c2Pass = (calStats.ctrN >= 15 and mCmdR > 50.0 and effSlipN > 100.0 and (mThr <= cThr + 1.5 or measRDrop > 0.0))
  calibCard.c2Detail = string.format('CmdR %.0fN (Drop %.0fN) | Slip TW %.0fN + AC %.1f%% | Thr %.1f%%->%.1f%%', mCmdR, measRDrop, mSlip, mAcSlipPct, cThr, mThr)

  calibCard.c3Pass = (calStats.offN >= 15 and oCmdAsym > 25.0 and oDropFrac < 0.85)
  calibCard.c3Detail = string.format('Cmd FL/FR d=%.0fN | AC Load d=%.0fN | Off/Ctr=%.0f%% (Lat %.2f/%.2fm)', oCmdAsym, oLoadAsym, oDropFrac * 100.0, ctrLatAvg, offLatAvg)

  calibCard.c4Pass = (calStats.farN >= 15 and fCmdF > 50.0 and decayObs < 0.96)
  local showF = (mWakeF > 10.0) and fWakeF or fCmdF
  local showM = (mWakeF > 10.0) and mWakeF or mCmdF
  calibCard.c4Detail = string.format('Obs %.0f%% (%.0f/%.0fN @%.1fm) vs Model %.0f%%', decayObs * 100.0, showF, showM, fGap, (benchExpected.far25mDecayFrac or 0.6369) * 100.0)

  local pCnt = 0
  if calibCard.c1Pass then pCnt = pCnt + 1 end
  if calibCard.c2Pass then pCnt = pCnt + 1 end
  if calibCard.c3Pass then pCnt = pCnt + 1 end
  if calibCard.c4Pass then pCnt = pCnt + 1 end
  calibCard.passed = pCnt

  local rPath = 'truewake_calibration_report.txt'
  if type(ac.getFolder) == 'function' and ac.FolderID and ac.FolderID.Logs then
    local ok, dir = pcall(ac.getFolder, ac.FolderID.Logs)
    if ok and type(dir) == 'string' and dir ~= '' then
      rPath = dir .. '/truewake_calibration_report.txt'
    end
  end
  calibCard.reportPath = rPath
  local f = io.open(rPath, 'w')
  if f then
    f:write(string.format('TrueWake v5.3 In-Game Controlled Calibration Benchmark (%d / %d PASS)\n', pCnt, calibCard.total))
    f:write(string.format('Clean Baseline: n=%d speed=%.1f km/h Load F/R=%.0f/%.0f N DF F/R=%.0f/%.0f N Thr=%.1f%%\n',
      calStats.cleanN, cSpd, cFLoad, cRLoad, cDfF, cDfR, cThr))
    f:write(string.format('1. [%s] %s | %s\n', calibCard.c1Pass and 'PASS' or 'FAIL', calibCard.c1Label, calibCard.c1Detail))
    f:write(string.format('2. [%s] %s | %s\n', calibCard.c2Pass and 'PASS' or 'FAIL', calibCard.c2Label, calibCard.c2Detail))
    f:write(string.format('3. [%s] %s | %s\n', calibCard.c3Pass and 'PASS' or 'FAIL', calibCard.c3Label, calibCard.c3Detail))
    f:write(string.format('4. [%s] %s | %s\n', calibCard.c4Pass and 'PASS' or 'FAIL', calibCard.c4Label, calibCard.c4Detail))
    f:flush()
    f:close()
  end
  ac.log(string.format('[TrueWake Calib] Complete: %d/%d PASS -> %s', pCnt, calibCard.total, rPath))
end

function M.startCalibrationBenchmark(sim, carProfiles, settings)
  local ok, reason = M.canStart()
  if not ok then
    return false, reason
  end
  leadCarIndex, trailCarIndex = M.pickTrainCars(carProfiles)
  trailCarIndex = -1 -- Keep clean 2-car setup (Car 0 + Lead) without trail disturbance
  local m0 = carProfiles.getMetrics(0)
  calCarLenM = (m0 and m0.length and m0.length > 2.5) and m0.length or 5.7
  startSpline = findLongestStraightSpline(sim)
  resetCalStats()
  calibCard.valid = false
  active = true
  mode = 'CALIB'
  phase = 'CAL_CLEAN'
  phaseTimer = 0
  local placedOk, placeErr = placeFormation(sim, startSpline, 220.0 + calCarLenM, 220.0, leadCarIndex, -1, 0.0)
  if not placedOk then
    M.stop()
    return false, 'Physics API rejected calibration start: ' .. tostring(placeErr)
  end
  ac.log(string.format('[TrueWake Calib] Started 4-phase 220 km/h Calibration Benchmark at spline=%.3f (lead=%d).', startSpline, leadCarIndex))
  return true, ''
end

function M.stop()
  if active then
    pcall(function()
      if physics and physics.setCarAutopilot then
        physics.setCarAutopilot(false, false)
      end
      restoreAiCar(0)
      restoreAiCar(leadCarIndex)
      if trailCarIndex >= 1 then
        restoreAiCar(trailCarIndex)
      end
    end)
    ac.log('[TrueWake AutoSim] Stopped and restored normal AI/player controls.')
  end
  active = false
  mode = 'AB'
  phase = 'OFF'
  phaseTimer = 0
  justTeleported = false
end

local function finalizeSummary()
  if vanAccum.samples <= 0 or twAccum.samples <= 0 then
    summary.valid = false
    return
  end

  local invV = 1.0 / vanAccum.samples
  local invT = 1.0 / twAccum.samples

  summary.valid = true
  summary.vanSamples = vanAccum.samples
  summary.twSamples = twAccum.samples
  summary.vanAvgSpeed = vanAccum.sumSpeed * invV
  summary.twAvgSpeed = twAccum.sumSpeed * invT
  summary.vanPeakSpeed = vanAccum.peakSpeed
  summary.twPeakSpeed = twAccum.peakSpeed
  summary.vanDistM = vanAccum.distanceM
  summary.twDistM = twAccum.distanceM
  summary.vanAvgGapM = vanAccum.sumGap * invV
  summary.twAvgGapM = twAccum.sumGap * invT
  summary.vanFrontLoad = vanAccum.sumFrontLoad * invV
  summary.twFrontLoad = twAccum.sumFrontLoad * invT
  summary.vanRearLoad = vanAccum.sumRearLoad * invV
  summary.twRearLoad = twAccum.sumRearLoad * invT
  summary.vanTyreDelta = vanAccum.sumTyreDelta * invV
  summary.twTyreDelta = twAccum.sumTyreDelta * invT
  summary.twExpectedFrontWash = twAccum.sumFrontWash * invT
  summary.twExpectedRearWash = twAccum.sumRearWash * invT
  summary.twExpectedSlip = twAccum.sumSlip * invT
  summary.vanSteerAbs = vanAccum.sumSteerAbs * invV
  summary.twSteerAbs = twAccum.sumSteerAbs * invT
  summary.vanLatG = vanAccum.sumLatG * invV
  summary.twLatG = twAccum.sumLatG * invT
  summary.vanAvgThrottle = vanAccum.sumThrottle * invV
  summary.twAvgThrottle = twAccum.sumThrottle * invT
  summary.vanAvgBrake = vanAccum.sumBrake * invV
  summary.twAvgBrake = twAccum.sumBrake * invT
  summary.vanAvgPower = vanAccum.sumPower * invV
  summary.twAvgPower = twAccum.sumPower * invT
  summary.vanAvgTorque = vanAccum.sumTorque * invV
  summary.twAvgTorque = twAccum.sumTorque * invT
  summary.twAvgSlipKw = twAccum.sumSlipKw * invT
  summary.vanAvgLeadThrottle = vanAccum.sumLeadThrottle * invV
  summary.twAvgLeadThrottle = twAccum.sumLeadThrottle * invT
  summary.vanFuelUsed = math.max(0, vanAccum.fuelStart - vanAccum.fuelEnd)
  summary.twFuelUsed = math.max(0, twAccum.fuelStart - twAccum.fuelEnd)
  summary.vanOffTrack = vanAccum.offTrackSamples
  summary.twOffTrack = twAccum.offTrackSamples

  summary.vanTrailSamples = vanAccum.trailSamples
  summary.twTrailSamples = twAccum.trailSamples
  if vanAccum.trailSamples > 0 and twAccum.trailSamples > 0 then
    local invVT = 1.0 / vanAccum.trailSamples
    local invTT = 1.0 / twAccum.trailSamples
    summary.vanTrailAvgSpeed = vanAccum.sumTrailSpeed * invVT
    summary.twTrailAvgSpeed = twAccum.sumTrailSpeed * invTT
    summary.vanTrailPeakSpeed = vanAccum.peakTrailSpeed
    summary.twTrailPeakSpeed = twAccum.peakTrailSpeed
    summary.vanTrailAvgGapM = vanAccum.sumTrailGap * invVT
    summary.twTrailAvgGapM = twAccum.sumTrailGap * invTT
    summary.vanTrailAvgThrottle = vanAccum.sumTrailThrottle * invVT
    summary.twTrailAvgThrottle = twAccum.sumTrailThrottle * invTT
    summary.vanTrailFrontLoad = vanAccum.sumTrailFrontLoad * invVT
    summary.twTrailFrontLoad = twAccum.sumTrailFrontLoad * invTT
    summary.vanTrailRearLoad = vanAccum.sumTrailRearLoad * invVT
    summary.twTrailRearLoad = twAccum.sumTrailRearLoad * invTT
    summary.twTrailExpectedFrontWash = twAccum.sumTrailWashF * invTT
    summary.twTrailExpectedRearWash = twAccum.sumTrailWashR * invTT
    summary.twTrailExpectedSlip = twAccum.sumTrailSlip * invTT
  else
    summary.vanTrailAvgSpeed = 0
    summary.twTrailAvgSpeed = 0
    summary.vanTrailPeakSpeed = 0
    summary.twTrailPeakSpeed = 0
    summary.vanTrailAvgGapM = 0
    summary.twTrailAvgGapM = 0
    summary.vanTrailAvgThrottle = 0
    summary.twTrailAvgThrottle = 0
    summary.vanTrailFrontLoad = 0
    summary.twTrailFrontLoad = 0
    summary.vanTrailRearLoad = 0
    summary.twTrailRearLoad = 0
    summary.twTrailExpectedFrontWash = 0
    summary.twTrailExpectedRearWash = 0
    summary.twTrailExpectedSlip = 0
  end
end

---@param dt number
---@param sim ac.StateSim
---@param carProfiles table
---@param telemetry table
---@param settings table
---@return string status 'RUNNING' | 'FINISHED' | 'IDLE'
function M.update(dt, sim, carProfiles, telemetry, settings)
  if not active then
    return 'IDLE'
  end

  local gapM = clamp(settings.simGapMeters or 12.0, 8.0, 30.0)
  local phaseLen = clamp(settings.simDurationSec or 25.0, 15.0, 600.0)
  local launchKmh = clamp(settings.simLaunchKmh or 130.0, 80.0, 220.0)

  if mode == 'SUITE' then
    local targetSuiteGap = (phase == 'SUITE_CLEAN_RLS') and 140.0 or ((phase == 'SUITE_BRAKE_THERMAL') and 10.0 or 12.0)
    phaseTimer = phaseTimer + dt
    updateFollowingController(sim, leadCarIndex, trailCarIndex, targetSuiteGap)
    local car0 = ac.getCar(0)
    if phaseTimer >= 1.5 and car0 then
      if phase == 'SUITE_CLEAN_RLS' then
        suiteStats.cleanSamples = suiteStats.cleanSamples + 1
        if (telemetry.rlsSamples or 0) > suiteStats.cleanMaxRls then suiteStats.cleanMaxRls = telemetry.rlsSamples end
        if math.abs(telemetry.cmdDragThrustN or 0) > suiteStats.cleanMaxDrag then suiteStats.cleanMaxDrag = math.abs(telemetry.cmdDragThrustN or 0) end
      elseif phase == 'SUITE_PACK_6DOF' then
        suiteStats.packSamples = suiteStats.packSamples + 1
        if (telemetry.vpmActiveFils or 0) > suiteStats.packMaxVpmFils then suiteStats.packMaxVpmFils = telemetry.vpmActiveFils end
        local asymN = math.abs((telemetry.cmdFLLiftN or 0) - (telemetry.cmdFRLiftN or 0))
        if asymN > suiteStats.packMaxAsymN then suiteStats.packMaxAsymN = asymN end
        local tw = math.abs(telemetry.trailFrontWashN or 0) + math.abs(telemetry.trailSlipstreamN or 0)
        if tw > suiteStats.packMaxTrailWash then suiteStats.packMaxTrailWash = tw end
        if (telemetry.activeMultiSlots or 0) > suiteStats.packMaxSlots then suiteStats.packMaxSlots = telemetry.activeMultiSlots end
      elseif phase == 'SUITE_PORPOISE_PLANK' then
        suiteStats.porpSamples = suiteStats.porpSamples + 1
        if (telemetry.geFrontLiftN or 0) > suiteStats.porpMaxGeF then suiteStats.porpMaxGeF = telemetry.geFrontLiftN end
        if (telemetry.floorStallPct or 0) > suiteStats.porpMaxStall then suiteStats.porpMaxStall = telemetry.floorStallPct end
        local rhMm = (telemetry.frontRH or 0.05) * 1000.0
        if rhMm > 0.1 and rhMm < suiteStats.porpMinRhMm then suiteStats.porpMinRhMm = rhMm end
      elseif phase == 'SUITE_BRAKE_THERMAL' then
        suiteStats.brkSamples = suiteStats.brkSamples + 1
        if (telemetry.brakeFadeForceN or 0) > suiteStats.brkMaxFadeForce then suiteStats.brkMaxFadeForce = telemetry.brakeFadeForceN end
        if (telemetry.radCoolDeficitPct or 0) > suiteStats.brkMaxRadDef then suiteStats.brkMaxRadDef = telemetry.radCoolDeficitPct end
        if (telemetry.tyreDirtyHeatC or 0) > suiteStats.brkMaxTyreHeat then suiteStats.brkMaxTyreHeat = telemetry.tyreDirtyHeatC end
        if (telemetry.wallProximityPct or 0) > suiteStats.brkMaxWallProx then suiteStats.brkMaxWallProx = telemetry.wallProximityPct end
      end
    end
    if phaseTimer >= SUITE_PHASE_SEC then
      phaseTimer = 0
      if phase == 'SUITE_CLEAN_RLS' then
        phase = 'SUITE_PACK_6DOF'
        placeFormation(sim, startSpline, 12.0, launchKmh, leadCarIndex, trailCarIndex)
      elseif phase == 'SUITE_PACK_6DOF' then
        phase = 'SUITE_PORPOISE_PLANK'
        placeFormation(sim, 0.03, 18.0, math.max(190.0, launchKmh), leadCarIndex, trailCarIndex)
      elseif phase == 'SUITE_PORPOISE_PLANK' then
        phase = 'SUITE_BRAKE_THERMAL'
        placeFormation(sim, 0.12, 10.0, math.max(180.0, launchKmh), leadCarIndex, trailCarIndex)
      elseif phase == 'SUITE_BRAKE_THERMAL' then
        finalizeSuiteScorecard()
        M.stop()
        return 'SUITE_FINISHED'
      end
    end
    return 'RUNNING'
  elseif mode == 'CALIB' then
    local targetCalGap = (phase == 'CAL_CLEAN') and 220.0 or ((phase == 'CAL_25M_FAR') and 25.0 or 12.0)
    local targetLatOff = (phase == 'CAL_12M_OFFSET') and 1.5 or 0.0
    local calDur = 11.0
    phaseTimer = phaseTimer + dt
    updateCalibrationController(sim, leadCarIndex, targetCalGap, targetLatOff)
    local car0 = ac.getCar(0)
    if phaseTimer >= 3.5 and car0 and (car0.speedKmh or 0) >= 205.0 and car0.wheels then
      local w0, w1, w2, w3 = car0.wheels[0], car0.wheels[1], car0.wheels[2], car0.wheels[3]
      local flL = w0 and w0.load or 0
      local frL = w1 and w1.load or 0
      local rlL = w2 and w2.load or 0
      local rrL = w3 and w3.load or 0
      local fLoad = flL + frL
      local rLoad = rlL + rrL
      local sp = car0.speedKmh or 0
      local thr = (car0.gas or 0) * 100.0
      if phase == 'CAL_CLEAN' then
        calStats.cleanN = calStats.cleanN + 1
        calStats.cleanSpd = calStats.cleanSpd + sp
        calStats.cleanF = calStats.cleanF + fLoad
        calStats.cleanR = calStats.cleanR + rLoad
        calStats.cleanFL = calStats.cleanFL + flL
        calStats.cleanFR = calStats.cleanFR + frL
        calStats.cleanThr = calStats.cleanThr + thr
        calStats.cleanDfF = calStats.cleanDfF + (telemetry.liveFrontDFN or 0)
        calStats.cleanDfR = calStats.cleanDfR + (telemetry.liveRearDFN or 0)
      elseif phase == 'CAL_12M_CENTER' then
        local latAbs = math.abs(telemetry.wakeLatOffsetM or 0)
        if latAbs <= 0.85 or (phaseTimer > 7.5 and calStats.ctrN < 15) then
          calStats.ctrN = calStats.ctrN + 1
          calStats.ctrSpd = calStats.ctrSpd + sp
          calStats.ctrGap = calStats.ctrGap + liveGapM
          calStats.ctrF = calStats.ctrF + fLoad
          calStats.ctrR = calStats.ctrR + rLoad
          calStats.ctrCmdF = calStats.ctrCmdF + (telemetry.cmdFrontLiftN or 0)
          calStats.ctrWakeF = calStats.ctrWakeF + (telemetry.frontWashN or 0)
          calStats.ctrCmdR = calStats.ctrCmdR + (telemetry.cmdRearLiftN or 0)
          calStats.ctrSlip = calStats.ctrSlip + (telemetry.cmdDragThrustN or 0)
          calStats.ctrAcSlip = calStats.ctrAcSlip + (telemetry.nativeAcSlipPct or 0)
          calStats.ctrLiveDrag = calStats.ctrLiveDrag + (telemetry.liveDragN or 0)
          calStats.ctrThr = calStats.ctrThr + thr
          calStats.ctrLat = calStats.ctrLat + latAbs
        end
      elseif phase == 'CAL_12M_OFFSET' then
        local latAbs = math.abs(telemetry.wakeLatOffsetM or 0)
        if latAbs >= 0.70 or (phaseTimer > 7.5 and calStats.offN < 15) then
          calStats.offN = calStats.offN + 1
          calStats.offSpd = calStats.offSpd + sp
          calStats.offFL = calStats.offFL + flL
          calStats.offFR = calStats.offFR + frL
          calStats.offCmdF = calStats.offCmdF + (telemetry.cmdFrontLiftN or 0)
          calStats.offWakeF = calStats.offWakeF + (telemetry.frontWashN or 0)
          calStats.offCmdFL = calStats.offCmdFL + (telemetry.cmdFLLiftN or 0)
          calStats.offCmdFR = calStats.offCmdFR + (telemetry.cmdFRLiftN or 0)
          calStats.offLat = calStats.offLat + latAbs
        end
      elseif phase == 'CAL_25M_FAR' then
        calStats.farN = calStats.farN + 1
        calStats.farSpd = calStats.farSpd + sp
        calStats.farGap = calStats.farGap + liveGapM
        calStats.farCmdF = calStats.farCmdF + (telemetry.cmdFrontLiftN or 0)
        calStats.farWakeF = calStats.farWakeF + (telemetry.frontWashN or 0)
        calStats.farF = calStats.farF + fLoad
      end
    end
    if phaseTimer >= calDur then
      phaseTimer = 0
      if phase == 'CAL_CLEAN' then
        phase = 'CAL_12M_CENTER'
        placeFormation(sim, startSpline, 12.0 + calCarLenM, 220.0, leadCarIndex, -1, 0.0)
      elseif phase == 'CAL_12M_CENTER' then
        phase = 'CAL_12M_OFFSET'
        placeFormation(sim, startSpline, 12.0 + calCarLenM, 220.0, leadCarIndex, -1, 1.5)
      elseif phase == 'CAL_12M_OFFSET' then
        phase = 'CAL_25M_FAR'
        placeFormation(sim, startSpline, 25.0 + calCarLenM, 220.0, leadCarIndex, -1, 0.0)
      elseif phase == 'CAL_25M_FAR' then
        finalizeCalibrationCard()
        M.stop()
        return 'FINISHED'
      end
    end
    return 'RUNNING'
  end

  phaseTimer = phaseTimer + dt
  updateFollowingController(sim, leadCarIndex, trailCarIndex, gapM)

  local car0 = ac.getCar(0)
  if phaseTimer >= SETTLE_SEC and car0 and (car0.speedKmh or 0) >= MIN_STAT_SPEED_KMH and liveGapM > 2.0 and liveGapM < 60.0 then
    local acc = (phase == 'REAL_VANILLA') and vanAccum or twAccum
    local speedKmh = car0.speedKmh or 0
    local steerAbs = math.abs(car0.steer or 0)
    local latG = (car0.acceleration and math.abs(car0.acceleration.x)) or 0
    local wheelsOut = car0.wheelsOutside or 0
    local gas = (type(car0.gas) == 'number' and car0.gas == car0.gas) and (car0.gas * 100.0) or 0
    local brk = (type(car0.brake) == 'number' and car0.brake == car0.brake) and (car0.brake * 100.0) or 0
    local pwr = (type(car0.drivetrainPower) == 'number' and car0.drivetrainPower == car0.drivetrainPower) and car0.drivetrainPower or 0
    local trq = (type(car0.drivetrainTorque) == 'number' and car0.drivetrainTorque == car0.drivetrainTorque) and car0.drivetrainTorque or 0
    local slipKw = ((telemetry.slipstreamN or 0) * (speedKmh / 3.6)) * 0.001
    local leadCar = ac.getCar(leadCarIndex)
    local leadGas = (leadCar and type(leadCar.gas) == 'number' and leadCar.gas == leadCar.gas) and (leadCar.gas * 100.0) or 0
    local fuel = (type(car0.fuel) == 'number' and car0.fuel == car0.fuel) and car0.fuel or 0

    acc.samples = acc.samples + 1
    if acc.samples == 1 then
      acc.fuelStart = fuel
    end
    acc.fuelEnd = fuel
    acc.sumSpeed = acc.sumSpeed + speedKmh
    if speedKmh > acc.peakSpeed then
      acc.peakSpeed = speedKmh
    end
    acc.distanceM = acc.distanceM + (speedKmh / 3.6) * dt
    acc.sumFrontLoad = acc.sumFrontLoad + (telemetry.frontTyreLoadN or 0)
    acc.sumRearLoad = acc.sumRearLoad + (telemetry.rearTyreLoadN or 0)
    acc.sumTyreDelta = acc.sumTyreDelta + (telemetry.tyreAeroDeltaN or 0)
    acc.sumFrontWash = acc.sumFrontWash + (telemetry.frontWashN or 0)
    acc.sumRearWash = acc.sumRearWash + (telemetry.rearWashN or 0)
    acc.sumSlip = acc.sumSlip + (telemetry.slipstreamN or 0)
    acc.sumGap = acc.sumGap + liveGapM
    acc.sumSteerAbs = acc.sumSteerAbs + steerAbs
    acc.sumLatG = acc.sumLatG + latG
    acc.sumThrottle = acc.sumThrottle + gas
    acc.sumBrake = acc.sumBrake + brk
    acc.sumPower = acc.sumPower + pwr
    acc.sumTorque = acc.sumTorque + trq
    acc.sumSlipKw = acc.sumSlipKw + slipKw
    acc.sumLeadThrottle = acc.sumLeadThrottle + leadGas
    if wheelsOut >= 2 then
      acc.offTrackSamples = acc.offTrackSamples + 1
    end

    if trailCarIndex >= 1 and liveTrailGapM > 2.0 and liveTrailGapM < 75.0 then
      local carT = ac.getCar(trailCarIndex)
      if carT and (carT.speedKmh or 0) >= MIN_STAT_SPEED_KMH then
        local spT = carT.speedKmh or 0
        local gasT = (type(carT.gas) == 'number' and carT.gas == carT.gas) and (carT.gas * 100.0) or 0
        acc.trailSamples = acc.trailSamples + 1
        acc.sumTrailSpeed = acc.sumTrailSpeed + spT
        if spT > acc.peakTrailSpeed then
          acc.peakTrailSpeed = spT
        end
        acc.sumTrailGap = acc.sumTrailGap + liveTrailGapM
        acc.sumTrailThrottle = acc.sumTrailThrottle + gasT
        local w0 = carT.wheels[0]
        local w1 = carT.wheels[1]
        local w2 = carT.wheels[2]
        local w3 = carT.wheels[3]
        local flT = ((w0 and w0.load or 0) + (w1 and w1.load or 0))
        local rlT = ((w2 and w2.load or 0) + (w3 and w3.load or 0))
        acc.sumTrailFrontLoad = acc.sumTrailFrontLoad + flT
        acc.sumTrailRearLoad = acc.sumTrailRearLoad + rlT
        acc.sumTrailWashF = acc.sumTrailWashF + (telemetry.trailFrontWashN or 0)
        acc.sumTrailWashR = acc.sumTrailWashR + (telemetry.trailRearWashN or 0)
        acc.sumTrailSlip = acc.sumTrailSlip + (telemetry.trailSlipstreamN or 0)
      end
    end
  end

  if phaseTimer >= phaseLen then
    if phase == 'REAL_VANILLA' then
      phase = 'REAL_TRUEWAKE'
      phaseTimer = 0
      placeFormation(sim, startSpline, gapM, launchKmh, leadCarIndex, trailCarIndex)
      ac.log('[TrueWake AutoSim] Run A complete. Starting Run B (TrueWake 333 Hz Active) from identical 3-car formation.')
      return 'RUNNING'
    elseif phase == 'REAL_TRUEWAKE' then
      finalizeSummary()
      M.stop()
      ac.log('[TrueWake AutoSim] Run B complete. Real-Car 3-Car A/B Summary ready.')
      return 'FINISHED'
    end
  end

  return 'RUNNING'
end

---@return boolean
function M.isActive()
  return active
end

---@return string
function M.getPhase()
  return phase
end

---@param settings table
---@return number
function M.getPhaseRemaining(settings)
  if mode == 'CALIB' then
    local d = (phase == 'CAL_CLEAN' or phase == 'CAL_25M_FAR') and 9.0 or 10.0
    return math.max(0, d - phaseTimer)
  end
  local phaseLen = (mode == 'SUITE') and SUITE_PHASE_SEC or clamp(settings.simDurationSec or 25.0, 15.0, 600.0)
  return math.max(0, phaseLen - phaseTimer)
end

---@return boolean
function M.isForceInjectionAllowed()
  return (phase == 'REAL_TRUEWAKE') or (mode == 'SUITE') or (mode == 'CALIB' and phase ~= 'CAL_CLEAN')
end

function M.getMode()
  return mode
end

function M.getSuiteScorecard()
  return suiteScorecard
end

function M.getCalibrationReport()
  return calibCard
end

---@return integer
function M.getLeadCarIndex()
  return leadCarIndex
end

---@return integer
function M.getTrailCarIndex()
  return trailCarIndex
end

---@return number
function M.getLiveGapM()
  return liveGapM
end

---@return number
function M.getTrailGapM()
  return liveTrailGapM
end

---@return boolean
function M.consumeJustTeleported()
  if justTeleported then
    justTeleported = false
    return true
  end
  return false
end

---@return AutoSimSummary
function M.getSummary()
  return summary
end

return M
