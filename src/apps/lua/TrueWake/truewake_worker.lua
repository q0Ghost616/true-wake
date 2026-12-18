-- TrueWake 333 Hz Physics Worker
-- Launched via physics.startPhysicsWorker('truewake_worker', ...) from TrueWake.lua.
-- Probes physics.addForce directly on first tick and applies computed wake forces
-- at 333 Hz using physics.addForce(carIndex, pos, posLocal, force, forceLocal).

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

local STATUS_ACTIVE_CAR_BRIDGE = 1
local STATUS_ERROR = 3
local STATUS_ACTIVE_WORKER = 4
local STATUS_WORKER_BLOCKED = 6

local HEARTBEAT_TIMEOUT_SEC = 0.15
local BRIDGE_PRIORITY_TIMEOUT_SEC = 0.25
local MAX_FORCE_N = 15000.0
local MAX_MULTI_CARS = 24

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

local multi = ac.connect({
  ac.StructItem.key('TrueWake_MultiCarV4_24'),
  activeCount = ac.StructItem.int32(),
  aiInjectEnabled = ac.StructItem.boolean(),
  aiProbeDone = ac.StructItem.boolean(),
  aiProbeOk = ac.StructItem.boolean(),
  aiInjectedCount = ac.StructItem.int32(),
  workerTickUs = ac.StructItem.float(),
  applyThermal = ac.StructItem.boolean(),
  injectWheelHubs = ac.StructItem.boolean(),
  playerWaterTemp = ac.StructItem.float(),
  playerRestrictor = ac.StructItem.float(),
  carIdx = ac.StructItem.array(ac.StructItem.int32(), 24),
  frontAxleZ = ac.StructItem.array(ac.StructItem.float(), 24),
  rearAxleZ = ac.StructItem.array(ac.StructItem.float(), 24),
  halfTrackF = ac.StructItem.array(ac.StructItem.float(), 24),
  halfTrackR = ac.StructItem.array(ac.StructItem.float(), 24),
  flLift = ac.StructItem.array(ac.StructItem.float(), 24),
  frLift = ac.StructItem.array(ac.StructItem.float(), 24),
  rlLift = ac.StructItem.array(ac.StructItem.float(), 24),
  rrLift = ac.StructItem.array(ac.StructItem.float(), 24),
  dragThrust = ac.StructItem.array(ac.StructItem.float(), 24),
  buffetingX = ac.StructItem.array(ac.StructItem.float(), 24),
  buffetingY = ac.StructItem.array(ac.StructItem.float(), 24),
  frontLat = ac.StructItem.array(ac.StructItem.float(), 24),
  rearLat = ac.StructItem.array(ac.StructItem.float(), 24),
  whMagnusF = ac.StructItem.array(ac.StructItem.float(), 24),
  whMagnusR = ac.StructItem.array(ac.StructItem.float(), 24),
  whDragF = ac.StructItem.array(ac.StructItem.float(), 24),
  waterTemp = ac.StructItem.array(ac.StructItem.float(), 24),
  restrictor = ac.StructItem.array(ac.StructItem.float(), 24),
}, true, ac.SharedNamespace.Global)

-- Pre-allocated vectors (zero per-frame allocations at 333 Hz)
local posFront = vec3(0, 0, 1.40)
local posRear = vec3(0, 0, -1.40)
local posCG = vec3(0, 0, 0)
local forceFront = vec3(0, 0, 0)
local forceRear = vec3(0, 0, 0)
local forceCG = vec3(0, 0, 0)
local zeroVec = vec3(0, 0, 0)

local cornerPosFL = vec3(-0.78, 0, 1.40)
local cornerPosFR = vec3(0.78, 0, 1.40)
local cornerPosRL = vec3(-0.78, 0, -1.40)
local cornerPosRR = vec3(0.78, 0, -1.40)
local cornerForceFL = vec3(0, 0, 0)
local cornerForceFR = vec3(0, 0, 0)
local cornerForceRL = vec3(0, 0, 0)
local cornerForceRR = vec3(0, 0, 0)
local wheelForceF = vec3(0, 0, 0)
local wheelForceR = vec3(0, 0, 0)
local slotCarIdx = 0

local probeDone = false
local probeOk = false
local firstInjectLogged = false
local firstAiInjectLogged = false
local errorLogged = false
local playerHadRestrictor = false
local aiHadRestrictor = {}
for ci = 0, 63 do
  aiHadRestrictor[ci] = false
end
local smoothedTickUs = 0.0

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

local function injectWorkerForces()
  physics.addForce(0, posFront, true, forceFront, true)
  physics.addForce(0, posRear, true, forceRear, true)
  physics.addForce(0, posCG, true, forceCG, true)
end

local function injectSlot6DofForces()
  physics.addForce(slotCarIdx, cornerPosFL, true, cornerForceFL, true)
  physics.addForce(slotCarIdx, cornerPosFR, true, cornerForceFR, true)
  physics.addForce(slotCarIdx, cornerPosRL, true, cornerForceRL, true)
  physics.addForce(slotCarIdx, cornerPosRR, true, cornerForceRR, true)
  physics.addForce(slotCarIdx, posCG, true, forceCG, true)
  if multi and multi.injectWheelHubs then
    physics.addForce(slotCarIdx, posCG, true, wheelForceF, true, 0)
    physics.addForce(slotCarIdx, posCG, true, wheelForceF, true, 1)
    physics.addForce(slotCarIdx, posCG, true, wheelForceR, true, 2)
    physics.addForce(slotCarIdx, posCG, true, wheelForceR, true, 3)
  end
end

local function injectSlotAtIndex(s, cIdx, dtScale)
  local fZ = multi.frontAxleZ[s]
  local rZ = multi.rearAxleZ[s]
  local hwF = multi.halfTrackF[s]
  local hwR = multi.halfTrackR[s]
  if not (fZ == fZ and fZ >= 0.4 and fZ <= 2.6) then fZ = 1.40 end
  if not (rZ == rZ and rZ <= -0.4 and rZ >= -2.6) then rZ = -1.40 end
  if not (hwF == hwF and hwF >= 0.45 and hwF <= 1.25) then hwF = 0.78 end
  if not (hwR == hwR and hwR >= 0.45 and hwR <= 1.25) then hwR = 0.78 end

  local fl = sanitizeForce(multi.flLift[s], MAX_FORCE_N)
  local fr = sanitizeForce(multi.frLift[s], MAX_FORCE_N)
  local rl = sanitizeForce(multi.rlLift[s], MAX_FORCE_N)
  local rr = sanitizeForce(multi.rrLift[s], MAX_FORCE_N)
  local dT = sanitizeForce(multi.dragThrust[s], MAX_FORCE_N)
  local bX = sanitizeForce(multi.buffetingX[s], MAX_FORCE_N)
  local bY = sanitizeForce(multi.buffetingY[s], MAX_FORCE_N)
  local fLat = sanitizeForce(multi.frontLat[s], MAX_FORCE_N)
  local rLat = sanitizeForce(multi.rearLat[s], MAX_FORCE_N)
  local wMF = sanitizeForce(multi.whMagnusF[s], MAX_FORCE_N)
  local wMR = sanitizeForce(multi.whMagnusR[s], MAX_FORCE_N)
  local wDF = sanitizeForce(multi.whDragF[s], MAX_FORCE_N)

  if fl == 0 and fr == 0 and rl == 0 and rr == 0 and dT == 0 and bX == 0 and bY == 0 and fLat == 0 and rLat == 0 and wMF == 0 and wMR == 0 and wDF == 0 then
    return false, true
  end

  slotCarIdx = cIdx
  cornerPosFL:set(hwF, 0, fZ)
  cornerPosFR:set(-hwF, 0, fZ)
  cornerPosRL:set(hwR, 0, rZ)
  cornerPosRR:set(-hwR, 0, rZ)

  local latFHalf = (fLat + bX * 0.6) * 0.5 * dtScale
  local latRHalf = (rLat + bX * 0.4) * 0.5 * dtScale
  local bufYQuarter = bY * 0.25 * dtScale

  cornerForceFL:set(latFHalf, fl * dtScale + bufYQuarter, 0)
  cornerForceFR:set(latFHalf, fr * dtScale + bufYQuarter, 0)
  cornerForceRL:set(latRHalf, rl * dtScale + bufYQuarter, 0)
  cornerForceRR:set(latRHalf, rr * dtScale + bufYQuarter, 0)
  forceCG:set(0, 0, dT * dtScale)
  wheelForceF:set(0, wMF * 0.5 * dtScale, wDF * 0.5 * dtScale)
  wheelForceR:set(0, wMR * 0.5 * dtScale, 0)

  local ok, err = pcall(injectSlot6DofForces)
  return ok, false, err
end

local function resetAllRestrictors()
  if playerHadRestrictor and physics and physics.setCarRestrictor then
    pcall(physics.setCarRestrictor, 0, 0.0)
    playerHadRestrictor = false
  end
  if physics and physics.setCarRestrictor then
    for ci = 1, 63 do
      if aiHadRestrictor[ci] then
        pcall(physics.setCarRestrictor, ci, 0.0)
        aiHadRestrictor[ci] = false
      end
    end
  end
end

local function updateMultiCarInjection(dtScale)
  if not multi then
    return
  end

  if not multi.aiInjectEnabled then
    multi.aiInjectedCount = 0
    if physics and physics.setCarRestrictor then
      for ci = 1, 63 do
        if aiHadRestrictor[ci] then
          pcall(physics.setCarRestrictor, ci, 0.0)
          aiHadRestrictor[ci] = false
        end
      end
    end
    return
  end

  local count = multi.activeCount
  if count <= 0 then
    multi.aiInjectedCount = 0
    return
  end
  if count > MAX_MULTI_CARS then
    count = MAX_MULTI_CARS
  end

  local injected = 0
  for s = 0, count - 1 do
    local cIdx = multi.carIdx[s]
    if cIdx and cIdx > 0 and cIdx < 64 then
      if not multi.aiProbeDone then
        multi.aiProbeDone = true
        local okAi, errAi = pcall(physics.addForce, cIdx, posCG, true, zeroVec, true)
        multi.aiProbeOk = (okAi == true)
        ac.log(string.format('[TrueWake Worker] AI Probe addForce car=%d ok=%s err=%s', cIdx, tostring(okAi), tostring(errAi)))
      end

      if multi.aiProbeOk then
        local okSlot, wasZero = injectSlotAtIndex(s, cIdx, dtScale)
        if okSlot then
          injected = injected + 1
          if not firstAiInjectLogged then
            firstAiInjectLogged = true
            ac.log(string.format('[TrueWake Worker] First 6-DOF AI injection car=%d fl=%.1f fr=%.1f dT=%.1f', cIdx, multi.flLift[s], multi.frLift[s], multi.dragThrust[s]))
          end
        end
      end
    end
  end

  multi.aiInjectedCount = injected
end

local function runInitialProbe()
  probeDone = true
  local allowed = (physics and physics.allowed) and physics.allowed() or false

  if not physics or not physics.addForce then
    probeOk = false
    shared.physicsStatus = STATUS_WORKER_BLOCKED
    ac.log(string.format('[TrueWake Worker] Probe addForce: ok=false err=missing allowed=%s', tostring(allowed)))
    return
  end

  local ok, err = pcall(physics.addForce, 0, posCG, true, zeroVec, true)
  ac.log(string.format('[TrueWake Worker] Probe addForce: ok=%s err=%s allowed=%s', tostring(ok), tostring(err), tostring(allowed)))

  if ok then
    probeOk = true
    shared.physicsStatus = STATUS_ACTIVE_WORKER
  else
    probeOk = false
    shared.physicsStatus = STATUS_WORKER_BLOCKED
  end
end

---@param dt number
function script.update(dt)
  if not shared then
    return
  end

  local now = os.clock()
  shared.workerConnected = true
  shared.workerHeartbeat = now

  if not probeDone then
    runInitialProbe()
  end

  if not probeOk then
    return
  end

  -- Yield to car bridge if a car script is actively injecting forces
  if shared.bridgeConnected and (now - shared.bridgeHeartbeat <= BRIDGE_PRIORITY_TIMEOUT_SEC) and shared.physicsStatus == STATUS_ACTIVE_CAR_BRIDGE then
    return
  end

  if shared.physicsStatus ~= STATUS_ERROR then
    shared.physicsStatus = STATUS_ACTIVE_WORKER
  else
    resetAllRestrictors()
    return
  end

  -- Failsafe: disabled, injection paused, or stale app heartbeat restores vanilla physics
  if not shared.enabled or not shared.injectForces or shared.heartbeat <= 0 or (now - shared.heartbeat > HEARTBEAT_TIMEOUT_SEC) then
    if multi then
      multi.aiInjectedCount = 0
    end
    resetAllRestrictors()
    return
  end

  local dtScale = clamp((dt > 0 and dt or 0.003) / 0.003, 0.25, 4.0)

  -- Apply multi-car AI forces at 333 Hz if enabled
  updateMultiCarInjection(dtScale)

  -- Optional active thermal water temp & restrictor for Player (Car 0)
  if multi and multi.applyThermal and physics then
    if physics.setWaterTemperature then
      local wt0 = multi.playerWaterTemp
      if wt0 and wt0 > 30.0 and wt0 < 160.0 then
        pcall(physics.setWaterTemperature, 0, wt0)
      end
    end
    if physics.setCarRestrictor then
      local rst0 = clamp(multi.playerRestrictor or 0.0, 0.0, 0.25)
      if rst0 > 0.001 then
        pcall(physics.setCarRestrictor, 0, rst0)
        playerHadRestrictor = true
      elseif playerHadRestrictor then
        pcall(physics.setCarRestrictor, 0, 0.0)
        playerHadRestrictor = false
      end
    end
  elseif playerHadRestrictor and physics and physics.setCarRestrictor then
    pcall(physics.setCarRestrictor, 0, 0.0)
    playerHadRestrictor = false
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

  -- Prefer exact 6-DOF 4-corner + wheel-hub injection via MultiCarV4_24 slot 0 when active
  if multi and multi.activeCount > 0 and multi.carIdx[0] == 0 then
    local ok0, wasZero0, err0 = injectSlotAtIndex(0, 0, dtScale)
    if not wasZero0 then
      if ok0 then
        if not firstInjectLogged then
          firstInjectLogged = true
          ac.log(string.format(
            '[TrueWake Worker] First 6-DOF Player injection: dt=%.4f fl=%.1f fr=%.1f rl=%.1f rr=%.1f dT=%.1f',
            dt or 0, multi.flLift[0], multi.frLift[0], multi.rlLift[0], multi.rrLift[0], multi.dragThrust[0]
          ))
        end
      else
        shared.physicsStatus = STATUS_ERROR
        if not errorLogged then
          errorLogged = true
          ac.log('[TrueWake Worker] 6-DOF Force injection halted: ' .. tostring(err0))
        end
      end
    end
  elseif fLift ~= 0 or rLift ~= 0 or dThrust ~= 0 or bufX ~= 0 or bufY ~= 0 or fLat ~= 0 or rLat ~= 0 then
    forceFront:set((fLat + bufX * 0.6) * dtScale, (fLift + bufY * 0.5) * dtScale, 0)
    forceRear:set((rLat + bufX * 0.4) * dtScale, (rLift + bufY * 0.5) * dtScale, 0)
    forceCG:set(0, 0, dThrust * dtScale)

    local ok, err = pcall(injectWorkerForces)
    if ok then
      if not firstInjectLogged then
        firstInjectLogged = true
        ac.log(string.format(
          '[TrueWake Worker] First injection: dt=%.4f scale=%.2f fLift=%.1f rLift=%.1f dThrust=%.1f',
          dt or 0, dtScale, fLift, rLift, dThrust
        ))
      end
    else
      shared.physicsStatus = STATUS_ERROR
      if not errorLogged then
        errorLogged = true
        ac.log('[TrueWake Worker] Force injection halted due to error: ' .. tostring(err))
      end
    end
  end

  if multi then
    local tickUs = math.max(0.0, (os.clock() - now) * 1000000.0)
    smoothedTickUs = (smoothedTickUs <= 0.0) and tickUs or (smoothedTickUs + (tickUs - smoothedTickUs) * 0.15)
    multi.workerTickUs = smoothedTickUs
  end
end
