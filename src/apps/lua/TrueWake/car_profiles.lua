-- TrueWake Car Class, Geometry & Live Aero Reader
-- Scans active session vehicles via CSP read-only metadata, AABB/wheel geometry,
-- and live CSP aero/physics telemetry without touching content/cars/.

---@class WakeCarProfile
---@field id string
---@field label string
---@field wakeDuration number
---@field wakeSpreadBonus number
---@field frontalFillFactor number
---@field maxFrontLoss number
---@field maxRearLoss number
---@field maxSlipstreamGain number
---@field buffetingScale number
---@field emissionScale number
---@field fallbackFrontCL number
---@field fallbackRearCL number
---@field fallbackCD number

---@class WakeCarMetrics
---@field width number
---@field height number
---@field length number
---@field frontalArea number
---@field sideArea number
---@field span number
---@field mass number
---@field frontAxleZ number
---@field rearAxleZ number
---@field wheelbase number
---@field rearEmitOffset number
---@field wakeHeightOffset number
---@field slipRadius number
---@field washRadius number
---@field emissionStrength number
---@field isOpenWheel boolean
---@field groundEffectFactor number
---@field hasDRS boolean
---@field hasBrakeTemps boolean
---@field hasActiveAero boolean
---@field frontTyreWidth number
---@field frontTyreRadius number
---@field rearTyreWidth number
---@field rearTyreRadius number
---@field frontZoneZ number
---@field frontZoneY number
---@field floorZoneZ number
---@field floorZoneY number
---@field rearZoneZ number
---@field rearZoneY number
---@field nomFrontRH number
---@field nomRearRH number
---@field nomRHSamples integer
---@field baseWingAngleSum number|nil
---@field baseAngleLocked boolean
---@field staticAeroFrontCL number
---@field staticAeroRearCL number
---@field staticAeroCD number
---@field wingZones table<integer, integer>|nil
---@field hasWingZones boolean
---@field hasNativeHeightLut boolean
---@field hasFrontBeamSplit boolean
---@field frontTrackHalfW number
---@field rearTrackHalfW number
---@field nomWaterTempC number
---@field frontEmitOffset number

---@class WakeLiveAero
---@field frontDownforceN number
---@field rearDownforceN number
---@field dragN number
---@field frontCL number
---@field rearCL number
---@field totalCL number
---@field cd number
---@field q number
---@field airDensity number
---@field frontTyreLoadN number
---@field rearTyreLoadN number
---@field tyreAeroDeltaN number
---@field drsActive boolean
---@field wingAngleDelta number
---@field frontRH number
---@field rearRH number
---@field source string

---@class WakeEmitterAero
---@field clTotal number
---@field cdTotal number
---@field diffuserCL number
---@field wingCL number
---@field emitFrontRH number
---@field emitRearRH number
---@field emitRakeMm number
---@field diffuserHeight number
---@field wingHeight number
---@field diffuserRadius number
---@field drsActive boolean
---@field wheelWakeFactor number
---@field span number
---@field wakeHeightOffset number
---@field tyreTrackHalfW number
---@field tyrePlumeStrength number
---@field tyrePlumeRadius number
---@field sprayFactor number
---@field emitWidth number
---@field source string

local M = {}

---@type table<string, WakeCarProfile>
M.PROFILES = {
  formula_lmp = {
    id = 'formula_lmp',
    label = 'Formula / Prototype',
    wakeDuration = 2.0,
    wakeSpreadBonus = 2.1,
    frontalFillFactor = 0.68,
    maxFrontLoss = 0.45,
    maxRearLoss = 0.30,
    maxSlipstreamGain = 0.28,
    buffetingScale = 1.0,
    emissionScale = 1.15,
    fallbackFrontCL = 1.35,
    fallbackRearCL = 1.85,
    fallbackCD = 0.95,
  },
  gt_touring = {
    id = 'gt_touring',
    label = 'GT / Touring',
    wakeDuration = 1.5,
    wakeSpreadBonus = 1.3,
    frontalFillFactor = 0.80,
    maxFrontLoss = 0.32,
    maxRearLoss = 0.22,
    maxSlipstreamGain = 0.32,
    buffetingScale = 0.60,
    emissionScale = 0.95,
    fallbackFrontCL = 0.48,
    fallbackRearCL = 0.72,
    fallbackCD = 0.78,
  },
  street_vintage = {
    id = 'street_vintage',
    label = 'Street / Drift / Vintage',
    wakeDuration = 1.0,
    wakeSpreadBonus = 0.75,
    frontalFillFactor = 0.82,
    maxFrontLoss = 0.20,
    maxRearLoss = 0.15,
    maxSlipstreamGain = 0.36,
    buffetingScale = 0.30,
    emissionScale = 0.78,
    fallbackFrontCL = 0.10,
    fallbackRearCL = 0.15,
    fallbackCD = 0.68,
  },
}

local FORMULA_PATTERNS = {
  'formula', 'f1', 'f2', 'f3', 'f4', 'gp2', 'gp3', 'indy', 'sf23', 'sf15',
  'exos', 'tatuus', 'dallara', 'openwheel', 'open%-wheel', 'open_wheel',
  'lmp', 'lmp1', 'lmp2', 'lmp3', 'lmh', 'lmdh', 'hypercar', 'prototype',
  'groupc', 'group_c', 'group c', 'canam', 'radical', 'x2010', 'redbull',
  'lotus_98t', 'lotus_79', 'ferrari_312t', 'f2004', 'sf70h', 'rss_formula',
  'vrc_formula', 'vrc_pt', 'rss_mph',
}

local GT_PATTERNS = {
  'gt3', 'gt2', 'gt4', 'gte', 'gt1', 'gtc', 'gt500', 'gt300', 'dtm', 'tcr',
  'wtcr', 'wtcc', 'btcc', 'v8sc', 'supercars', 'nascar', 'stockcar',
  'cup', 'challenge', 'trofeo', 'touring', 'race', 'lms', 'imsa', 'wec',
  'corvette_c7r', '488_gt', '911_gt3_r', '911_rsr', 'amg_gt3', 'r8_lms',
  'huracan_gt3', 'm4_gt3', 'm6_gt3', 'm8_gte',
}

local STREET_PATTERNS = {
  'street', 'road', 'drift', 'touge', 'vintage', 'classic', 'historic',
  'step1', 's1', 's2', 's3', 'tuned', 'stock', 'traffic', 'suv', 'truck',
  'sedan', 'hatch', 'coupe', 'muscle', 'jdm', 'kei', 'kart',
}

local CLOSED_PROTO_PATTERNS = {
  'lmp', 'lmh', 'lmdh', 'hypercar', 'prototype', 'groupc', 'group_c',
  'group c', 'gtp', 'dpi', 'daytona', '962', '787b', 'c9', 'r18', '919',
  'ts050', '499p', 'valkyrie', 'gt1', 'closed',
}

---@type table<integer, WakeCarProfile>
local cachedProfiles = {}
---@type table<integer, WakeCarMetrics>
local cachedMetrics = {}
---@type table<integer, string>
local cachedNames = {}
local scannedCount = 0
local sessionBaseAirDensity = 1.205
local baseAirDensityObserved = false
local sysIdProvider = nil

function M.setSysIdProvider(provider)
  sysIdProvider = provider
end

---@type WakeCarMetrics
local DEFAULT_METRICS = {
  width = 1.85,
  height = 1.25,
  length = 4.30,
  frontalArea = 1.85,
  sideArea = 3.85,
  span = 1.67,
  mass = 1250,
  frontAxleZ = 1.40,
  rearAxleZ = -1.40,
  wheelbase = 2.80,
  rearEmitOffset = 2.15,
  wakeHeightOffset = 0.52,
  slipRadius = 1.15,
  washRadius = 1.35,
  emissionStrength = 0.95,
  isOpenWheel = false,
  groundEffectFactor = 0.35,
  hasDRS = false,
  hasBrakeTemps = false,
  hasActiveAero = false,
  frontTyreWidth = 0.25,
  frontTyreRadius = 0.33,
  rearTyreWidth = 0.28,
  rearTyreRadius = 0.33,
  frontZoneZ = 2.00,
  frontZoneY = 0.20,
  floorZoneZ = -0.20,
  floorZoneY = 0.08,
  rearZoneZ = -1.90,
  rearZoneY = 0.78,
  nomFrontRH = 0.065,
  nomRearRH = 0.075,
  nomRHSamples = 0,
  baseWingAngleSum = nil,
  baseAngleLocked = false,
  staticAeroFrontCL = 0,
  staticAeroRearCL = 0,
  staticAeroCD = 0,
  wingZones = nil,
  hasWingZones = false,
  hasNativeHeightLut = false,
  hasFrontBeamSplit = false,
  frontTrackHalfW = 0.80,
  rearTrackHalfW = 0.82,
  nomWaterTempC = 90.0,
  frontEmitOffset = 2.15,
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

---@param fn function|nil
---@param arg any
---@return string
local function safeCallString(fn, arg)
  if type(fn) ~= 'function' then
    return ''
  end
  local ok, res = pcall(fn, arg)
  if not ok or res == nil then
    return ''
  end
  if type(res) == 'table' then
    local parts = {}
    for idx = 1, #res do
      parts[idx] = tostring(res[idx])
    end
    return table.concat(parts, ' ')
  end
  return tostring(res)
end

---@param text string
---@param patterns string[]
---@return boolean
local function matchesAny(text, patterns)
  for i = 1, #patterns do
    if string.find(text, patterns[i]) ~= nil then
      return true
    end
  end
  return false
end

---Read-only optional inspection of aero.ini wings via CSP in-memory API.
---@param carIndex integer
---@return integer wingCount
---@return number frontCL
---@return number rearCL
---@return number dragCD
---@return table<integer, integer>|nil wingZones
---@return boolean hasWingZones
---@return boolean hasNativeHeightLut
local function inspectAeroIni(carIndex)
  if not ac.INIConfig or type(ac.INIConfig.carData) ~= 'function' then
    return 0, 0, 0, 0, nil, false, false
  end
  local ok, ini = pcall(ac.INIConfig.carData, carIndex, 'aero.ini')
  if not ok or not ini then
    return 0, 0, 0, 0, nil, false, false
  end

  local wings = 0
  local frontCL = 0
  local rearCL = 0
  local dragCD = 0
  local wingZones = {}
  local hasWingZones = false
  local hasNativeHeightLut = false

  for idx = 0, 11 do
    local section = 'WING_' .. idx
    local areaOk, area = pcall(function()
      return ini:get(section, 'AREA', 0)
    end)
    if areaOk and type(area) == 'number' and area > 0.01 then
      wings = wings + 1
      local clGain = 0
      local cdGain = 0
      local posZ = 0
      local chord = 1.0
      local span = 1.0
      pcall(function()
        clGain = tonumber(ini:get(section, 'CL_GAIN', 0)) or 0
        cdGain = tonumber(ini:get(section, 'CD_GAIN', 0)) or 0
        local pos = ini:get(section, 'POSITION', nil)
        if type(pos) == 'table' and pos[3] then
          posZ = tonumber(pos[3]) or 0
        elseif (type(pos) == 'userdata' or type(pos) == 'table') and pos.z then
          posZ = pos.z
        end
        chord = tonumber(ini:get(section, 'CHORD', 1.0)) or 1.0
        span = tonumber(ini:get(section, 'SPAN', 1.0)) or 1.0
        local gh = ini:get(section, 'LUT_GH', '')
        local aoa = ini:get(section, 'LUT_AOA_CL', '')
        if (type(gh) == 'string' and gh ~= '') or type(gh) == 'table'
            or (type(aoa) == 'string' and aoa ~= '') or type(aoa) == 'table' then
          hasNativeHeightLut = true
        end
      end)
      if posZ > 0.15 then
        wingZones[idx] = 1
        hasWingZones = true
      elseif posZ < -0.15 then
        wingZones[idx] = -1
        hasWingZones = true
      else
        wingZones[idx] = 0
      end
      local effArea = (area > 0.05) and area or math.max(0.05, chord * span)
      local estCL = math.abs(clGain) * effArea * 0.65
      local estCD = math.abs(cdGain) * effArea * 0.35
      if posZ >= 0 then
        frontCL = frontCL + estCL
      else
        rearCL = rearCL + estCL
      end
      dragCD = dragCD + estCD
    end
  end

  return wings, frontCL, rearCL, dragCD, wingZones, hasWingZones, hasNativeHeightLut
end

---@param carIndex integer
---@param car ac.StateCar
---@param wingCount integer
---@return WakeCarProfile
local function classifyCar(carIndex, car, wingCount)
  local carId = safeCallString(ac.getCarID, carIndex)
  local carName = safeCallString(ac.getCarName, carIndex)
  local carBrand = safeCallString(ac.getCarBrand, carIndex)
  local carTags = safeCallString(ac.getCarTags, carIndex)

  local searchBlob = string.lower(carId .. ' ' .. carName .. ' ' .. carBrand .. ' ' .. carTags)

  if matchesAny(searchBlob, FORMULA_PATTERNS) then
    return M.PROFILES.formula_lmp
  end
  if matchesAny(searchBlob, GT_PATTERNS) then
    return M.PROFILES.gt_touring
  end
  if matchesAny(searchBlob, STREET_PATTERNS) then
    return M.PROFILES.street_vintage
  end

  local mass = (car and type(car.mass) == 'number' and car.mass > 0) and car.mass or 1300
  local height = (car and car.aabbSize and type(car.aabbSize.y) == 'number' and car.aabbSize.y > 0) and car.aabbSize.y or 1.25

  if (mass < 960 and height < 1.12) or wingCount >= 4 then
    return M.PROFILES.formula_lmp
  end

  if wingCount >= 2 or (mass < 1380 and height < 1.24) then
    return M.PROFILES.gt_touring
  end

  return M.PROFILES.street_vintage
end

---Measure real car dimensions, wheelbase, and wake footprint from StateCar.
---@param car ac.StateCar|nil
---@param profile WakeCarProfile
---@param staticFrontCL number
---@param staticRearCL number
---@param staticCD number
---@param wingZones table<integer, integer>|nil
---@param carIndex integer
---@param car ac.StateCar|nil
---@param profile WakeCarProfile
---@param staticFrontCL number
---@param staticRearCL number
---@param staticCD number
---@param wingZones table<integer, integer>|nil
---@param hasWingZones boolean
---@param hasNativeHeightLut boolean
---@return WakeCarMetrics
local function measureCar(carIndex, car, profile, staticFrontCL, staticRearCL, staticCD, wingZones, hasWingZones, hasNativeHeightLut)
  local width = DEFAULT_METRICS.width
  local height = DEFAULT_METRICS.height
  local length = DEFAULT_METRICS.length
  local mass = DEFAULT_METRICS.mass

  if car then
    if car.aabbSize then
      if type(car.aabbSize.x) == 'number' and car.aabbSize.x > 0.5 then
        width = clamp(car.aabbSize.x, 1.2, 2.6)
      end
      if type(car.aabbSize.y) == 'number' and car.aabbSize.y > 0.5 then
        height = clamp(car.aabbSize.y, 0.85, 2.4)
      end
      if type(car.aabbSize.z) == 'number' and car.aabbSize.z > 1.5 then
        length = clamp(car.aabbSize.z, 2.5, 6.5)
      end
    end
    if type(car.mass) == 'number' and car.mass > 200 then
      mass = car.mass
    end
  end

  local frontalArea = clamp(width * height * profile.frontalFillFactor, 1.0, 3.8)
  local frontAxleZ = clamp(length * 0.33, 0.8, 2.2)
  local rearAxleZ = -frontAxleZ
  local frontTrackHalfW = clamp(width * 0.43, 0.55, 1.15)
  local rearTrackHalfW = frontTrackHalfW

  -- Compute exact longitudinal & lateral wheel positions from wheel transforms when available
  if car and car.wheels and car.position and car.look then
    local w0 = car.wheels[0]
    local w1 = car.wheels[1]
    local w2 = car.wheels[2]
    local w3 = car.wheels[3]
    if w0 and w1 and w2 and w3 and w0.position and w1.position and w2.position and w3.position then
      local pos = car.position
      local look = car.look
      local p0 = (w0.position.x - pos.x) * look.x + (w0.position.y - pos.y) * look.y + (w0.position.z - pos.z) * look.z
      local p1 = (w1.position.x - pos.x) * look.x + (w1.position.y - pos.y) * look.y + (w1.position.z - pos.z) * look.z
      local p2 = (w2.position.x - pos.x) * look.x + (w2.position.y - pos.y) * look.y + (w2.position.z - pos.z) * look.z
      local p3 = (w3.position.x - pos.x) * look.x + (w3.position.y - pos.y) * look.y + (w3.position.z - pos.z) * look.z
      local frontAvg = 0.5 * (p0 + p1)
      local rearAvg = 0.5 * (p2 + p3)
      if frontAvg > 0.5 and frontAvg < 3.0 and rearAvg < -0.5 and rearAvg > -3.0 then
        frontAxleZ = frontAvg
        rearAxleZ = rearAvg
      end
      if car.side then
        local side = car.side
        local s0 = (w0.position.x - pos.x) * side.x + (w0.position.y - pos.y) * side.y + (w0.position.z - pos.z) * side.z
        local s1 = (w1.position.x - pos.x) * side.x + (w1.position.y - pos.y) * side.y + (w1.position.z - pos.z) * side.z
        local s2 = (w2.position.x - pos.x) * side.x + (w2.position.y - pos.y) * side.y + (w2.position.z - pos.z) * side.z
        local s3 = (w3.position.x - pos.x) * side.x + (w3.position.y - pos.y) * side.y + (w3.position.z - pos.z) * side.z
        local ft = 0.5 * math.abs(s0 - s1)
        local rt = 0.5 * math.abs(s2 - s3)
        if ft > 0.50 and ft < 1.25 then
          frontTrackHalfW = clamp(ft, 0.55, 1.15)
        end
        if rt > 0.50 and rt < 1.25 then
          rearTrackHalfW = clamp(rt, 0.55, 1.15)
        end
      end
    end
  end

  local nomWaterTempC = 92.0
  if car and type(car.waterTemperature) == 'number' and car.waterTemperature == car.waterTemperature
      and car.waterTemperature > 40.0 and car.waterTemperature < 130.0 then
    nomWaterTempC = clamp(car.waterTemperature, 88.0, 104.0)
  end

  local wheelbase = frontAxleZ - rearAxleZ
  local rearEmitOffset = length * 0.5
  local wakeHeightOffset = clamp(height * 0.42, 0.32, 0.95)
  local emissionStrength = clamp((frontalArea / 1.85) * profile.emissionScale, 0.40, 1.50)

  local sideArea = clamp(length * height * 0.72, 1.80, 7.20)
  local carObj = car
  local isOpenWheel = false
  if profile.id == 'formula_lmp' then
    local okId, rawId = pcall(ac.getCarID, carIndex)
    local okName, rawName = pcall(ac.getCarName, carIndex)
    local tagStr = string.lower(((okId and type(rawId) == 'string') and rawId or '') .. ' ' .. ((okName and type(rawName) == 'string') and rawName or ''))
    local isClosedProto = false
    for i = 1, #CLOSED_PROTO_PATTERNS do
      if string.find(tagStr, CLOSED_PROTO_PATTERNS[i], 1, true) then
        isClosedProto = true
        break
      end
    end
    isOpenWheel = not isClosedProto
  end

  local slipRadius = clamp(width * 0.48, 0.72, 1.20)
  local washRadius = clamp(width * (isOpenWheel and 0.78 or 0.70), 1.05, 1.85)

  local span = clamp(width * (isOpenWheel and 0.96 or 0.90), 1.20, 2.35)
  local groundEffectFactor = 0.18
  if profile.id == 'formula_lmp' then
    groundEffectFactor = isOpenWheel and 0.80 or 0.90
  elseif profile.id == 'gt_touring' then
    groundEffectFactor = 0.55
  end

  local hasDRS = (carObj ~= nil and carObj.drsPresent == true)
  local hasBrakeTemps = false
  local fTyreW = isOpenWheel and 0.305 or ((profile.id == 'gt_touring') and 0.285 or 0.225)
  local fTyreR = 0.330
  local rTyreW = isOpenWheel and 0.380 or ((profile.id == 'gt_touring') and 0.315 or 0.245)
  local rTyreR = isOpenWheel and 0.340 or 0.335

  if carObj and carObj.wheels then
    local w0 = carObj.wheels[0]
    local w2 = carObj.wheels[2]
    if w0 then
      if type(w0.tyreWidth) == 'number' and w0.tyreWidth > 0.10 and w0.tyreWidth < 0.70 then
        fTyreW = w0.tyreWidth
      end
      if type(w0.tyreRadius) == 'number' and w0.tyreRadius > 0.18 and w0.tyreRadius < 0.55 then
        fTyreR = w0.tyreRadius
      end
      if (type(w0.discTemperature) == 'number' and w0.discTemperature == w0.discTemperature)
          or (type(w0.brakeTemperature) == 'number' and w0.brakeTemperature == w0.brakeTemperature) then
        hasBrakeTemps = true
      end
    end
    if w2 then
      if type(w2.tyreWidth) == 'number' and w2.tyreWidth > 0.10 and w2.tyreWidth < 0.70 then
        rTyreW = w2.tyreWidth
      end
      if type(w2.tyreRadius) == 'number' and w2.tyreRadius > 0.18 and w2.tyreRadius < 0.55 then
        rTyreR = w2.tyreRadius
      end
    end
  end

  local nomFrontRH = (profile.id == 'formula_lmp') and 0.032 or ((profile.id == 'gt_touring') and 0.058 or 0.115)
  local nomRearRH = (profile.id == 'formula_lmp') and 0.045 or ((profile.id == 'gt_touring') and 0.072 or 0.125)
  if carObj and carObj.rideHeight then
    local rh0 = carObj.rideHeight[0]
    local rh1 = carObj.rideHeight[1]
    if type(rh0) == 'number' and rh0 == rh0 and rh0 > 0.008 and rh0 < 0.30 then
      nomFrontRH = rh0 * 0.90
    end
    if type(rh1) == 'number' and rh1 == rh1 and rh1 > 0.008 and rh1 < 0.30 then
      nomRearRH = rh1 * 0.90
    end
  end

  local frontZoneZ = math.min(length * 0.50, frontAxleZ + length * 0.14)
  local frontZoneY = clamp(height * 0.18, 0.10, 0.35)
  local floorZoneZ = (frontAxleZ + rearAxleZ) * 0.5 - length * 0.05
  local floorZoneY = clamp(height * 0.08, 0.04, 0.18)
  local rearZoneZ = math.max(-length * 0.52, rearAxleZ - length * 0.12)
  local rearZoneY = (profile.id == 'street_vintage') and clamp(height * 0.45, 0.35, 0.85) or clamp(height * 0.62, 0.45, 1.15)

  return {
    width = width,
    height = height,
    length = length,
    frontalArea = frontalArea,
    sideArea = sideArea,
    span = span,
    mass = mass,
    frontAxleZ = frontAxleZ,
    rearAxleZ = rearAxleZ,
    wheelbase = wheelbase,
    rearEmitOffset = rearEmitOffset,
    wakeHeightOffset = wakeHeightOffset,
    slipRadius = slipRadius,
    washRadius = washRadius,
    emissionStrength = emissionStrength,
    isOpenWheel = isOpenWheel,
    groundEffectFactor = groundEffectFactor,
    hasDRS = hasDRS,
    hasBrakeTemps = hasBrakeTemps,
    hasActiveAero = false,
    frontTyreWidth = fTyreW,
    frontTyreRadius = fTyreR,
    rearTyreWidth = rTyreW,
    rearTyreRadius = rTyreR,
    frontZoneZ = frontZoneZ,
    frontZoneY = frontZoneY,
    floorZoneZ = floorZoneZ,
    floorZoneY = floorZoneY,
    rearZoneZ = rearZoneZ,
    rearZoneY = rearZoneY,
    nomFrontRH = nomFrontRH,
    nomRearRH = nomRearRH,
    nomRHSamples = 0,
    baseWingAngleSum = nil,
    baseAngleLocked = false,
    staticAeroFrontCL = staticFrontCL,
    staticAeroRearCL = staticRearCL,
    staticAeroCD = staticCD,
    wingZones = wingZones,
    hasWingZones = hasWingZones,
    hasNativeHeightLut = hasNativeHeightLut == true,
    hasFrontBeamSplit = (profile.id == 'formula_lmp'),
    frontTrackHalfW = frontTrackHalfW,
    rearTrackHalfW = rearTrackHalfW,
    nomWaterTempC = nomWaterTempC,
    frontEmitOffset = length * 0.5,
  }
end

---Scan all cars currently loaded in the session and cache their profiles and metrics.
---@return integer count Number of cars scanned
function M.scanAllCars()
  local sim = ac.getSim()
  local count = (sim and sim.carsCount) or 0
  scannedCount = count

  local tAmb = (sim and type(sim.ambientTemperature) == 'number' and sim.ambientTemperature == sim.ambientTemperature)
    and clamp(sim.ambientTemperature, -20.0, 60.0) or nil
  sessionBaseAirDensity = tAmb and (101325.0 / (287.05 * (tAmb + 273.15))) or 1.205
  baseAirDensityObserved = false

  for i = 0, count - 1 do
    local car = ac.getCar(i)
    local wingCount, staticFrontCL, staticRearCL, staticCD, wingZones, hasWingZones, hasNativeHeightLut = inspectAeroIni(i)
    local profile = car and classifyCar(i, car, wingCount) or M.PROFILES.street_vintage
    cachedProfiles[i] = profile
    cachedMetrics[i] = measureCar(i, car, profile, staticFrontCL, staticRearCL, staticCD, wingZones, hasWingZones, hasNativeHeightLut)

    local displayName = safeCallString(ac.getCarName, i)
    if displayName == '' then
      displayName = safeCallString(ac.getCarID, i)
    end
    if displayName == '' then
      displayName = 'Car #' .. tostring(i)
    end
    cachedNames[i] = displayName
  end

  return count
end

---Zero-allocation runtime lookup for a car's assigned wake profile.
---@param carIndex integer
---@return WakeCarProfile
function M.getProfile(carIndex)
  return cachedProfiles[carIndex] or M.PROFILES.street_vintage
end

---Zero-allocation runtime lookup for a car's measured physical dimensions.
---@param carIndex integer
---@return WakeCarMetrics
function M.getMetrics(carIndex)
  return cachedMetrics[carIndex] or DEFAULT_METRICS
end

---Zero-allocation runtime lookup for a car's display name.
---@param carIndex integer
---@return string
function M.getCarName(carIndex)
  return cachedNames[carIndex] or ('Car #' .. tostring(carIndex))
end

---@return integer
function M.getScannedCount()
  return scannedCount
end

---@return number
function M.getBaseAirDensity()
  return sessionBaseAirDensity
end

---@param rho number
function M.observeAirDensity(rho)
  if type(rho) == 'number' and rho == rho and rho > 0.5 and rho < 1.45 then
    if (not baseAirDensityObserved) or rho > sessionBaseAirDensity then
      sessionBaseAirDensity = rho
      baseAirDensityObserved = true
    end
  end
end

---Populate `outAero` in-place with live downforce, drag, and tyre load telemetry (zero GC).
---@param carIndex integer
---@param speedSq number
---@param outAero WakeLiveAero
function M.readLiveAero(carIndex, speedSq, outAero)
  local car = ac.getCar(carIndex)
  local profile = M.getProfile(carIndex)
  local metrics = M.getMetrics(carIndex)
  local phys = (type(ac.getCarPhysics) == 'function') and ac.getCarPhysics(carIndex) or nil

  local airDensity = sessionBaseAirDensity
  if phys and phys.isAvailable and type(phys.airDensity) == 'number' and phys.airDensity > 0.5 then
    airDensity = phys.airDensity
    M.observeAirDensity(airDensity)
  end

  local q = 0.5 * airDensity * speedSq
  outAero.airDensity = airDensity
  outAero.q = q

  -- Live wheel loads (N)
  local frontLoad = 0
  local rearLoad = 0
  if car and car.wheels then
    local w0 = car.wheels[0]
    local w1 = car.wheels[1]
    local w2 = car.wheels[2]
    local w3 = car.wheels[3]
    if w0 and type(w0.load) == 'number' and w0.load == w0.load then
      frontLoad = frontLoad + w0.load
    end
    if w1 and type(w1.load) == 'number' and w1.load == w1.load then
      frontLoad = frontLoad + w1.load
    end
    if w2 and type(w2.load) == 'number' and w2.load == w2.load then
      rearLoad = rearLoad + w2.load
    end
    if w3 and type(w3.load) == 'number' and w3.load == w3.load then
      rearLoad = rearLoad + w3.load
    end
  end

  local staticWeightN = metrics.mass * 9.81
  outAero.frontTyreLoadN = frontLoad
  outAero.rearTyreLoadN = rearLoad
  outAero.tyreAeroDeltaN = (frontLoad + rearLoad) - staticWeightN

  -- Priority 1: Live CSP StateCar aero coefficients / forces
  if car then
    local fRaw = car.aeroLiftFront
    local rRaw = car.aeroLiftRear
    local dRaw = car.aeroDrag
    local fValid = type(fRaw) == 'number' and fRaw == fRaw
    local rValid = type(rRaw) == 'number' and rRaw == rRaw
    local dValid = type(dRaw) == 'number' and dRaw == dRaw

    if fValid and rValid and dValid then
      local fAbs = math.abs(fRaw)
      local rAbs = math.abs(rRaw)
      local dAbs = math.abs(dRaw)

      if fAbs > 0.005 or rAbs > 0.005 or dAbs > 0.02 then
        -- Handle both CL*A (<= 25) and direct Newton readings (> 25)
        if fAbs > 25.0 or rAbs > 25.0 or dAbs > 25.0 then
          outAero.frontDownforceN = fAbs
          outAero.rearDownforceN = rAbs
          outAero.dragN = dAbs
          local invQ = (q > 1.0) and (1.0 / q) or 0
          outAero.frontCL = fAbs * invQ
          outAero.rearCL = rAbs * invQ
          outAero.cd = dAbs * invQ
        else
          outAero.frontCL = fAbs
          outAero.rearCL = rAbs
          outAero.cd = dAbs
          outAero.frontDownforceN = q * fAbs
          outAero.rearDownforceN = q * rAbs
          outAero.dragN = q * dAbs
        end
        outAero.source = 'Live CSP'
        return
      end
    end
  end

  -- Priority 2: Live Physics Wings (ac.StateCarPhysics.wings)
  -- Note: AC wing.cl is positive for downforce and negative for lift.
  if phys and phys.isAvailable and phys.wings then
    local wingsCount = #phys.wings
    if wingsCount > 0 then
      local sumAllCL = 0
      local sumFrontCL = 0
      local sumRearCL = 0
      local sumCenterCL = 0
      local totalCD = 0
      local zones = metrics.wingZones
      local useZones = metrics.hasWingZones and zones ~= nil

      for wIdx = 0, wingsCount - 1 do
        local wing = phys.wings[wIdx]
        if wing then
          if type(wing.cl) == 'number' and wing.cl == wing.cl then
            local clVal = wing.cl
            sumAllCL = sumAllCL + clVal
            if useZones then
              local zone = zones[wIdx] or 0
              if zone == 1 then
                sumFrontCL = sumFrontCL + clVal
              elseif zone == -1 then
                sumRearCL = sumRearCL + clVal
              else
                sumCenterCL = sumCenterCL + clVal
              end
            end
          end
          if type(wing.cd) == 'number' and wing.cd == wing.cd and wing.cd > 0 then
            totalCD = totalCD + wing.cd
          end
        end
      end

      -- Auto-detect inverted convention if net CL is strongly negative while tyres show downforce
      if sumAllCL < -0.25 and outAero.tyreAeroDeltaN > 400 then
        sumAllCL = -sumAllCL
        sumFrontCL = -sumFrontCL
        sumRearCL = -sumRearCL
        sumCenterCL = -sumCenterCL
      end

      local netCL = math.max(0, sumAllCL)
      if netCL > 0.01 or totalCD > 0.01 then
        local frontShare = (profile.id == 'formula_lmp') and 0.43 or 0.42
        local rearShare = 1.0 - frontShare
        local fCL = netCL * frontShare
        local rCL = netCL * rearShare

        if useZones then
          local zFront = math.max(0, sumFrontCL + sumCenterCL * frontShare)
          local zRear = math.max(0, sumRearCL + sumCenterCL * rearShare)
          if netCL <= 0.3 or (zFront >= 0.05 * netCL and zRear >= 0.05 * netCL) then
            fCL = zFront
            rCL = zRear
          end
        end

        outAero.frontCL = fCL
        outAero.rearCL = rCL
        outAero.cd = math.max(totalCD, metrics.frontalArea * profile.fallbackCD * 0.65)
        outAero.frontDownforceN = q * outAero.frontCL
        outAero.rearDownforceN = q * outAero.rearCL
        outAero.dragN = q * outAero.cd
        outAero.source = 'Physics Wings'
        return
      end
    end
  end

  -- Priority 3: 4D KN5 Wind-Tunnel LUT + Online Clean-Air RLS Self-ID (works on encrypted mods too)
  if sysIdProvider and sysIdProvider.getCarSurfaceState then
    local sSt, sConf = sysIdProvider.getCarSurfaceState(carIndex)
    if sSt and (sSt.lutValid or (sConf >= 0.35 and sSt.estFrontCL > 0.02)) then
      outAero.frontCL = math.max(0.02, sSt.estFrontCL)
      outAero.rearCL = math.max(0.02, sSt.estRearCL)
      outAero.cd = math.max(0.18, sSt.estCD)
      outAero.frontDownforceN = q * outAero.frontCL
      outAero.rearDownforceN = q * outAero.rearCL
      outAero.dragN = q * outAero.cd
      if sSt.lutValid and sConf >= 0.35 then
        outAero.source = 'LUT+RLS'
      elseif sSt.lutValid then
        outAero.source = 'KN5 LUT'
      else
        outAero.source = 'RLS Cal'
      end
      return
    end
  end

  -- Priority 4: Geometry + Class Fallback (with optional static aero.ini blend)
  local estFrontCL = (metrics.staticAeroFrontCL > 0.05) and metrics.staticAeroFrontCL or (metrics.frontalArea * profile.fallbackFrontCL)
  local estRearCL = (metrics.staticAeroRearCL > 0.05) and metrics.staticAeroRearCL or (metrics.frontalArea * profile.fallbackRearCL)
  local estCD = (metrics.staticAeroCD > 0.10) and metrics.staticAeroCD or (metrics.frontalArea * profile.fallbackCD)

  outAero.frontCL = estFrontCL
  outAero.rearCL = estRearCL
  outAero.cd = estCD
  outAero.frontDownforceN = q * estFrontCL
  outAero.rearDownforceN = q * estRearCL
  outAero.dragN = q * estCD
  outAero.source = 'Geometry Est.'
end

local _baseReadLiveAero = M.readLiveAero

---Extends live aero snapshot with totalCL, DRS, wing angle delta, and ride heights.
---Accepts either (carIndex, outAero) or (carIndex, speedSq, outAero).
---@param carIndex integer
---@param arg2 number|WakeLiveAero
---@param arg3 WakeLiveAero|nil
function M.readLiveAero(carIndex, arg2, arg3)
  local speedSq
  local outAero
  if type(arg2) == 'table' then
    outAero = arg2
    local c = ac.getCar(carIndex)
    local sMs = (c and c.speedKmh or 0) / 3.6
    speedSq = sMs * sMs
  else
    speedSq = arg2 or 0
    outAero = arg3
  end
  if not outAero then
    return
  end

  _baseReadLiveAero(carIndex, speedSq, outAero)

  outAero.totalCL = (outAero.frontCL or 0) + (outAero.rearCL or 0)
  outAero.drsActive = false
  outAero.wingAngleDelta = 0
  outAero.frontRH = 0
  outAero.rearRH = 0

  local car = ac.getCar(carIndex)
  if not car then
    return
  end

  local profile = M.getProfile(carIndex)
  local metrics = M.getMetrics(carIndex)
  outAero.drsActive = (car.drsActive == true)
  if outAero.drsActive and not metrics.hasDRS then
    metrics.hasDRS = true
  end

  local fRH, rRH = 0, 0
  if car.rideHeight then
    local rh0 = car.rideHeight[0]
    local rh1 = car.rideHeight[1]
    if type(rh0) == 'number' and rh0 == rh0 then
      fRH = rh0
    end
    if type(rh1) == 'number' and rh1 == rh1 then
      rRH = rh1
    end
  end
  outAero.frontRH = fRH
  outAero.rearRH = rRH

  -- Learn nominal mid-speed ride height cleanly without poisoning from bottoming out
  local speedKmh = car.speedKmh or 0
  if speedKmh > 80 and speedKmh < 240 and fRH > 0.014 and fRH < 0.25 and rRH > 0.014 and rRH < 0.25 then
    local n = metrics.nomRHSamples
    if n < 120 then
      local w = (n == 0) and 1.0 or 0.04
      metrics.nomFrontRH = metrics.nomFrontRH * (1.0 - w) + fRH * w
      metrics.nomRearRH = metrics.nomRearRH * (1.0 - w) + rRH * w
      metrics.nomRHSamples = n + 1
    end
  end

  -- Sample active wing angles if car physics wings are exposed
  local phys = ac.getCarPhysics and ac.getCarPhysics(carIndex) or nil
  if phys and phys.isAvailable and phys.wings then
    local angleSum = 0
    local nWings = #phys.wings
    for wIdx = 0, nWings - 1 do
      local w = phys.wings[wIdx]
      if w and type(w.angle) == 'number' and w.angle == w.angle then
        angleSum = angleSum + w.angle
      end
    end
    if metrics.baseWingAngleSum == nil or (not metrics.baseAngleLocked and speedKmh < 60 and not outAero.drsActive) then
      metrics.baseWingAngleSum = angleSum
      if speedKmh >= 40 then
        metrics.baseAngleLocked = true
      end
    end
    local delta = angleSum - (metrics.baseWingAngleSum or angleSum)
    if math.abs(delta) > 0.4 then
      metrics.hasActiveAero = true
    end
    outAero.wingAngleDelta = delta
  end

  if outAero.drsActive and outAero.source == 'Geometry Est.' then
    outAero.rearCL = outAero.rearCL * 0.72
    outAero.totalCL = outAero.frontCL + outAero.rearCL
    outAero.cd = outAero.cd * 0.78
    outAero.rearDownforceN = outAero.q * outAero.rearCL
    outAero.dragN = outAero.q * outAero.cd
  end
  local _ = profile
end

---Reads compact zero-GC aero signature for any emitter car on track.
---@param carIndex integer
---@param outEmit WakeEmitterAero
---@return boolean
function M.readEmitterAero(carIndex, outEmit)
  local car = ac.getCar(carIndex)
  if not car or not car.isActive then
    return false
  end

  local profile = M.getProfile(carIndex)
  local metrics = M.getMetrics(carIndex)
  local speedMs = math.max(0, (car.speedKmh or 0) / 3.6)
  local q = 0.5 * 1.225 * speedMs * speedMs
  local drsActive = (car.drsActive == true)

  local clTotal = (metrics.staticAeroFrontCL > 0.05 or metrics.staticAeroRearCL > 0.05)
    and (metrics.staticAeroFrontCL + metrics.staticAeroRearCL)
    or (metrics.frontalArea * (profile.fallbackFrontCL + profile.fallbackRearCL))
  local cdTotal = (metrics.staticAeroCD > 0.10)
    and metrics.staticAeroCD
    or (metrics.frontalArea * profile.fallbackCD)
  local source = 'Geom'

  -- Priority 1: Live CSP StateCar aero coefficients (<= 25) or forces (> 25 N, requiring q >= 120)
  local fRaw = car.aeroLiftFront
  local rRaw = car.aeroLiftRear
  local dRaw = car.aeroDrag
  if type(fRaw) == 'number' and fRaw == fRaw
      and type(rRaw) == 'number' and rRaw == rRaw
      and type(dRaw) == 'number' and dRaw == dRaw then
    local fAbs = math.abs(fRaw)
    local rAbs = math.abs(rRaw)
    local dAbs = math.abs(dRaw)
    if fAbs > 0.005 or rAbs > 0.005 or dAbs > 0.02 then
      if fAbs > 25.0 or rAbs > 25.0 or dAbs > 25.0 then
        if q >= 120 then
          clTotal = clamp((fAbs + rAbs) / q, 0.0, 12.0)
          cdTotal = clamp(dAbs / q, 0.18, 6.0)
          source = 'CSP'
        end
      else
        clTotal = clamp(fAbs + rAbs, 0.0, 12.0)
        cdTotal = clamp(dAbs, 0.18, 6.0)
        source = 'CSP'
      end
    end
  end

  -- Priority 2: Physics Wings (available for cars with wing telemetry exposed)
  if source == 'Geom' and ac.getCarPhysics then
    local phys = ac.getCarPhysics(carIndex)
    if phys and phys.isAvailable and phys.wings then
      local sumCL = 0
      local sumCD = 0
      local nWings = #phys.wings
      for wIdx = 0, nWings - 1 do
        local w = phys.wings[wIdx]
        if w then
          if type(w.cl) == 'number' and w.cl == w.cl then
            sumCL = sumCL + w.cl
          end
          if type(w.cd) == 'number' and w.cd == w.cd and w.cd > 0 then
            sumCD = sumCD + w.cd
          end
        end
      end
      if sumCL > 0.02 or sumCD > 0.02 then
        clTotal = clamp(math.abs(sumCL), 0.0, 12.0)
        cdTotal = clamp(math.max(sumCD, metrics.frontalArea * profile.fallbackCD * 0.65), 0.18, 6.0)
        source = 'Wings'
      end
    end
  end

  -- Priority 3: 4D KN5 Wind-Tunnel LUT + Online RLS Self-ID (works on encrypted mods / fallback AI cars)
  local sSt, sConf = nil, 0.0
  if sysIdProvider and sysIdProvider.getCarSurfaceState then
    sSt, sConf = sysIdProvider.getCarSurfaceState(carIndex)
  end
  if source == 'Geom' and sSt and (sSt.lutValid or (sConf >= 0.35 and (sSt.estFrontCL + sSt.estRearCL) > 0.05)) then
    clTotal = clamp(sSt.estFrontCL + sSt.estRearCL, 0.0, 12.0)
    cdTotal = clamp(sSt.estCD, 0.18, 6.0)
    source = sSt.lutValid and 'LUT' or 'RLS'
  end

  if (source == 'Geom' or source == 'RLS') and drsActive then
    clTotal = clTotal * 0.80
    cdTotal = cdTotal * 0.78
  end

  local steerExposure = clamp(math.abs(car.steer or 0) / 140.0, 0.0, 1.0)
  local wheelBase = metrics.isOpenWheel and 1.0 or 0.35

  local emitFrontRH = metrics.nomFrontRH or 0.05
  local emitRearRH = metrics.nomRearRH or 0.065
  if car.rideHeight then
    local rh0 = car.rideHeight[0]
    local rh1 = car.rideHeight[1]
    if type(rh0) == 'number' and rh0 == rh0 and rh0 > 0.001 and rh0 < 0.40 then
      emitFrontRH = rh0
    end
    if type(rh1) == 'number' and rh1 == rh1 and rh1 > 0.001 and rh1 < 0.40 then
      emitRearRH = rh1
    end
  end
  local emitRakeMm = (emitRearRH - emitFrontRH) * 1000.0
  local diffuserHeight = clamp((emitRearRH > 0.005) and (emitRearRH + 0.14) or (metrics.height * 0.18), 0.14, 0.45)
  local wingHeight = clamp(metrics.height * 0.72, 0.55, 1.20)
  local diffuserRadius = clamp(metrics.width * 0.44, 0.55, 1.05)

  local diffShare = clamp((metrics.groundEffectFactor or 0.35) * 0.65, 0.10, 0.65)
  if sSt and sSt.lutValid and sSt.surfFracFloor and sSt.surfFracDiff then
    local surfGe = sSt.surfFracFloor + sSt.surfFracDiff
    if surfGe > 0.05 then
      diffShare = clamp(surfGe, 0.10, 0.72)
    end
  end
  if speedMs > 44.0 and (emitFrontRH < 0.0045 or emitRearRH < 0.0070) then
    diffShare = diffShare * 0.65
  end
  local diffuserCL = clTotal * diffShare
  local wingCL = math.max(0, clTotal - diffuserCL)

  local tyreTrackHalfW = 0.5 * ((metrics.frontTrackHalfW or 0.80) + (metrics.rearTrackHalfW or 0.82))
  local tyrePlumeRadius = clamp(math.max(metrics.frontTyreWidth or 0.25, metrics.rearTyreWidth or 0.28) * 1.15, 0.25, 0.65)
  local tyrePlumeStrength = (metrics.isOpenWheel and 1.0 or 0.32) * (1.0 + 0.35 * steerExposure * steerExposure)

  local sim = ac.getSim()
  local rainW = (sim and type(sim.rainWater) == 'number' and sim.rainWater == sim.rainWater) and sim.rainWater or 0
  local rainI = (sim and type(sim.rainIntensity) == 'number' and sim.rainIntensity == sim.rainIntensity) and sim.rainIntensity or 0
  local sprayFactor = clamp(rainW * 0.85 + rainI * 0.55, 0.0, 1.0)

  outEmit.clTotal = clTotal
  outEmit.cdTotal = cdTotal
  outEmit.diffuserCL = diffuserCL
  outEmit.wingCL = wingCL
  outEmit.emitFrontRH = emitFrontRH
  outEmit.emitRearRH = emitRearRH
  outEmit.emitRakeMm = emitRakeMm
  outEmit.diffuserHeight = diffuserHeight
  outEmit.wingHeight = wingHeight
  outEmit.diffuserRadius = diffuserRadius
  outEmit.drsActive = drsActive
  outEmit.wheelWakeFactor = wheelBase * (1.0 + 0.25 * steerExposure)
  outEmit.span = metrics.span
  outEmit.wakeHeightOffset = wingHeight
  outEmit.tyreTrackHalfW = tyreTrackHalfW
  outEmit.tyrePlumeStrength = tyrePlumeStrength
  outEmit.tyrePlumeRadius = tyrePlumeRadius
  outEmit.sprayFactor = sprayFactor
  outEmit.emitWidth = metrics.width
  outEmit.source = source
  return true
end

return M
