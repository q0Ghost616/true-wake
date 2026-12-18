-- TrueWake Physics Bridge (333 Hz Car Script)
-- Attached via extension/config/cars/common/truewake_hook.ini when included by a car config.
-- Reads wake forces computed by the TrueWake global Lua app over shared memory
-- and injects them cleanly onto the player vehicle (car.index == 0).

---@class TrueWakeSharedBridge
---@field enabled boolean
---@field injectForces boolean
---@field heartbeat number
---@field frontLift number
---@field rearLift number
---@field dragThrust number
---@field buffetingX number
---@field buffetingY number
---@field frontLatForce number
---@field rearLatForce number
---@field frontAxleZ number
---@field rearAxleZ number
---@field bridgeConnected boolean
---@field bridgeHeartbeat number
---@field workerConnected boolean
---@field workerHeartbeat number
---@field physicsStatus integer

local STATUS_ACTIVE = 1
local STATUS_EXTENDED_REQUIRED = 2
local STATUS_ERROR = 3

local HEARTBEAT_TIMEOUT_SEC = 0.15
local MAX_FORCE_N = 25000.0

---@type TrueWakeSharedBridge|nil
local shared = ac.connect({
  ac.StructItem.key('TrueWake_SharedBridge'),
  enabled = ac.StructItem.boolean(),
  injectForces = ac.StructItem.boolean(),
  heartbeat = ac.StructItem.double(),
  frontLift = ac.StructItem.float(),
  rearLift = ac.StructItem.float(),
  dragThrust = ac.StructItem.float(),
  buffetingX = ac.StructItem.float(),
  buffetingY = ac.StructItem.float(),
  frontLatForce = ac.StructItem.float(),
  rearLatForce = ac.StructItem.float(),
  frontAxleZ = ac.StructItem.float(),
  rearAxleZ = ac.StructItem.float(),
  bridgeConnected = ac.StructItem.boolean(),
  bridgeHeartbeat = ac.StructItem.double(),
  workerConnected = ac.StructItem.boolean(),
  workerHeartbeat = ac.StructItem.double(),
  physicsStatus = ac.StructItem.int32(),
}, true, ac.SharedNamespace.Global)

-- Pre-allocated vectors (zero per-frame allocations)
local posFront = vec3(0, 0, 1.35)
local posRear = vec3(0, 0, -1.35)
local posCG = vec3(0, 0, 0)
local forceFront = vec3(0, 0, 0)
local forceRear = vec3(0, 0, 0)
local forceCG = vec3(0, 0, 0)
local zeroVec = vec3(0, 0, 0)

local initialized = false
local addForceErrorLogged = false

---@param value number
---@param limit number
---@return number
local function sanitizeForce(value, limit)
  if value ~= value then
    return 0
  end
  if value > limit then
    return limit
  elseif value < -limit then
    return -limit
  end
  return value
end

---@param value number
---@param minVal number
---@param maxVal number
---@return number
local function clamp(value, minVal, maxVal)
  if value < minVal then
    return minVal
  elseif value > maxVal then
    return maxVal
  end
  return value
end

---Initialize axle application offsets and probe ac.addForce availability once.
local function initBridgeForPlayer()
  initialized = true

  local aabbZ = 4.1
  if car and car.aabbSize and car.aabbSize.z and car.aabbSize.z > 1.0 then
    aabbZ = car.aabbSize.z
  end
  local halfWheelbase = clamp(aabbZ * 0.33, 0.8, 2.2)
  posFront:set(0, 0, halfWheelbase)
  posRear:set(0, 0, -halfWheelbase)
  posCG:set(0, 0, 0)

  if not shared then
    return
  end

  shared.bridgeConnected = true

  if type(ac.addForce) ~= 'function' then
    shared.physicsStatus = STATUS_EXTENDED_REQUIRED
    ac.log('[TrueWake Bridge] ac.addForce unavailable; car/CSP build requires VERSION=extended-2 (Extended Physics). Running in Read-Only Telemetry mode.')
    return
  end

  -- CSP ac.addForce signature: ac.addForce(position, isLocalPos, force, isLocalForce)
  local ok, err = pcall(ac.addForce, posCG, true, zeroVec, true)
  if ok then
    shared.physicsStatus = STATUS_ACTIVE
    ac.log(string.format('[TrueWake Bridge] Connected and Active on car 0 (halfWheelbase=%.2fm).', halfWheelbase))
  else
    shared.physicsStatus = STATUS_EXTENDED_REQUIRED
    ac.log('[TrueWake Bridge] ac.addForce rejected (' .. tostring(err) .. '); ensure car.ini has VERSION=extended-2 / Extended Physics enabled. Falling back to Read-Only Telemetry.')
  end
end

---Safe wrapper executed inside pcall during physics ticks.
local function applyWakeForces()
  -- CSP ac.addForce signature: ac.addForce(position, isLocalPos, force, isLocalForce)
  ac.addForce(posFront, true, forceFront, true)
  ac.addForce(posRear, true, forceRear, true)
  ac.addForce(posCG, true, forceCG, true)
end

---@param dt number
function script.update(dt)
  if not car or car.index ~= 0 or not shared then
    return
  end

  local now = os.clock()
  shared.bridgeHeartbeat = now

  if not initialized then
    initBridgeForPlayer()
  end

  if shared.physicsStatus ~= STATUS_ACTIVE then
    return
  end

  -- Failsafe: disabled, force injection paused, or stale app heartbeat restores vanilla physics.
  if not shared.enabled or not shared.injectForces or shared.heartbeat <= 0 or (now - shared.heartbeat > HEARTBEAT_TIMEOUT_SEC) then
    return
  end

  local fZ = shared.frontAxleZ
  local rZ = shared.rearAxleZ
  if fZ == fZ and fZ >= 0.5 and fZ <= 2.5 then
    posFront:set(0, 0, fZ)
  end
  if rZ == rZ and rZ <= -0.5 and rZ >= -2.5 then
    posRear:set(0, 0, rZ)
  end

  local fLift = sanitizeForce(shared.frontLift, MAX_FORCE_N)
  local rLift = sanitizeForce(shared.rearLift, MAX_FORCE_N)
  local dThrust = sanitizeForce(shared.dragThrust, MAX_FORCE_N)
  local bufX = sanitizeForce(shared.buffetingX, MAX_FORCE_N)
  local bufY = sanitizeForce(shared.buffetingY, MAX_FORCE_N)
  local fLat = sanitizeForce(shared.frontLatForce, MAX_FORCE_N)
  local rLat = sanitizeForce(shared.rearLatForce, MAX_FORCE_N)

  if fLift == 0 and rLift == 0 and dThrust == 0 and bufX == 0 and bufY == 0 and fLat == 0 and rLat == 0 then
    return
  end

  forceFront:set(fLat + bufX * 0.6, fLift + bufY * 0.5, 0)
  forceRear:set(rLat + bufX * 0.4, rLift + bufY * 0.5, 0)
  forceCG:set(0, 0, dThrust)

  local ok, err = pcall(applyWakeForces)
  if not ok then
    shared.physicsStatus = STATUS_ERROR
    if not addForceErrorLogged then
      addForceErrorLogged = true
      ac.log('[TrueWake Bridge] Runtime force injection disabled due to error: ' .. tostring(err))
    end
  end
end
